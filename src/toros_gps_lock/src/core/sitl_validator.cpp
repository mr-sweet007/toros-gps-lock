#include "toros_gps_lock/sitl_validator.hpp"

#include <algorithm>
#include <iomanip>
#include <limits>
#include <sstream>

#include "toros_gps_lock/geo_utils.hpp"

namespace toros_gps_lock {

SitlValidator::SitlValidator(const GpsLockConfig& cfg) : cfg_(cfg) {}

bool SitlValidator::openCsvLog(const std::string& csv_path) {
  csv_.open(csv_path, std::ios::out | std::ios::trunc);
  if (!csv_.is_open()) {
    return false;
  }
  csv_ << "time_sec,own_lat,own_lon,own_alt_m,own_speed_ms,"
          "enemy_lat,enemy_lon,enemy_alt_m,enemy_speed_ms,"
          "dist_3d_m,continuous_sec,cmd_mode,cmd_speed_ms,hss_avoid,min_hss_clearance_m,hss_violated\n";
  return true;
}

void SitlValidator::update(
    double timestamp_sec,
    const OwnState& own,
    const EnemyTelemetry& truth_target,
    const GuidanceCommand& cmd,
    const std::vector<HssZone>& hss_zones) {
  if (!own.valid) {
    return;
  }

  const double d3 = geo::distance3dM(
      own.lat_deg, own.lon_deg, own.alt_rel_m,
      truth_target.iha_enlem, truth_target.iha_boylam, truth_target.iha_irtifa);

  stats_.latest_distance_3d_m = d3;
  stats_.total_samples++;

  // Aktif HSS bolgelerine karsi gercek konumun en yakin sinir mesafesini (clearance) ve ihlali olc
  double cur_clearance = 9999.0;
  bool violated_now = false;
  for (const auto& z : hss_zones) {
    if (z.hss_yaricap_m <= 0.0) continue;
    const double d_c = geo::distance2dM(own.lat_deg, own.lon_deg, z.hss_enlem, z.hss_boylam);
    const double clearance = d_c - z.hss_yaricap_m;
    cur_clearance = std::min(cur_clearance, clearance);
    if (clearance < 0.0) {
      violated_now = true;
    }
  }
  if (!hss_zones.empty()) {
    stats_.min_hss_clearance_m = std::min(stats_.min_hss_clearance_m, cur_clearance);
  }
  if (cmd.hss_avoidance_active) {
    stats_.hss_avoidance_samples++;
  }
  if (violated_now) {
    stats_.hss_violation_samples++;
  }

  // Kesintisiz takip penceresi: Her iki ucak havada ucar durumda, GUIDED kilit aktif ve mesafe < limit (100 m)
  const bool airborne_flying =
      (own.groundspeed_ms >= 6.0) &&
      (truth_target.iha_hizi >= 6.0) &&
      (own.alt_rel_m >= 15.0);

  const bool in_band =
      airborne_flying &&
      (cmd.mode == CommandMode::kGuided) &&
      (cmd.selected_team_id == truth_target.takim_numarasi) &&
      (d3 < cfg_.validation_distance_limit_m);

  if (in_band) {
    active_streak_.push_back(Sample{timestamp_sec, d3});
    const double duration = active_streak_.back().timestamp_sec - active_streak_.front().timestamp_sec;
    stats_.current_continuous_sec = duration;

    if (duration >= stats_.best_continuous_sec && !active_streak_.empty()) {
      stats_.best_continuous_sec = duration;
      double sum = 0.0;
      double mn = std::numeric_limits<double>::max();
      double mx = 0.0;
      for (const auto& s : active_streak_) {
        sum += s.dist_3d_m;
        mn = std::min(mn, s.dist_3d_m);
        mx = std::max(mx, s.dist_3d_m);
      }
      stats_.best_window_avg_dist_m = sum / static_cast<double>(active_streak_.size());
      stats_.best_window_min_dist_m = mn;
      stats_.best_window_max_dist_m = mx;

      if (stats_.best_continuous_sec >= cfg_.validation_min_duration_sec &&
          stats_.best_window_avg_dist_m < cfg_.validation_distance_limit_m) {
        stats_.criteria_passed = true;
      }
    }
  } else {
    active_streak_.clear();
    stats_.current_continuous_sec = 0.0;
  }

  if (csv_.is_open()) {
    csv_ << std::fixed << std::setprecision(7)
         << timestamp_sec << ","
         << own.lat_deg << "," << own.lon_deg << ","
         << std::setprecision(2) << own.alt_rel_m << "," << own.groundspeed_ms << ","
         << std::setprecision(7) << truth_target.iha_enlem << "," << truth_target.iha_boylam << ","
         << std::setprecision(2) << truth_target.iha_irtifa << "," << truth_target.iha_hizi << ","
         << d3 << "," << stats_.current_continuous_sec << ","
         << (cmd.mode == CommandMode::kGuided ? "GUIDED" : "LOITER") << ","
         << cmd.target_speed_ms << ","
         << (cmd.hss_avoidance_active ? 1 : 0) << ","
         << std::setprecision(2) << cur_clearance << ","
         << (violated_now ? 1 : 0) << "\n";
  }
}

std::string SitlValidator::summaryReport() const {
  std::ostringstream oss;
  oss << std::fixed << std::setprecision(2);
  oss << "=== Y-04 GPS LOCK SITL DOGRULAMA RAPORU ===\n"
      << "Toplam Orneklem           : " << stats_.total_samples << "\n"
      << "En Uzun Kesintisiz Takip  : " << stats_.best_continuous_sec
      << " sn (Hedef: >= " << cfg_.validation_min_duration_sec << " sn)\n"
      << "Pencere Ortalama Mesafe   : " << stats_.best_window_avg_dist_m
      << " m  (Hedef: < " << cfg_.validation_distance_limit_m << " m)\n"
      << "Pencere Min / Maks Mesafe : " << stats_.best_window_min_dist_m
      << " m / " << stats_.best_window_max_dist_m << " m\n"
      << "HSS Kacinma / Ihlal Sayisi: " << stats_.hss_avoidance_samples
      << " / " << stats_.hss_violation_samples
      << " (Min Sinir Mesafesi: " << stats_.min_hss_clearance_m << " m)\n"
      << "Sonuc                     : "
      << ((stats_.criteria_passed && stats_.hss_violation_samples == 0)
              ? "BASARILI (PASS)"
              : "BASARISIZ (FAIL)") << "\n";
  return oss.str();
}

}  // namespace toros_gps_lock
