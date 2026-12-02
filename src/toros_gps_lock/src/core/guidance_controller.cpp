#include "toros_gps_lock/guidance_controller.hpp"

#include <algorithm>
#include <cmath>

#include "toros_gps_lock/geo_utils.hpp"

namespace toros_gps_lock {

GuidanceCommand GuidanceController::computeGuidance(
    const OwnState& own,
    const PredictedTarget& target,
    const GpsLockConfig& cfg) const {
  GuidanceCommand cmd{};
  if (!own.valid || !target.valid) {
    cmd.mode = CommandMode::kLoiter;
    cmd.reason = "Gecersiz kendi durum veya hedef tahmini";
    return cmd;
  }

  cmd.mode = CommandMode::kGuided;
  cmd.selected_team_id = target.team_id;

  const double dist_2d =
      geo::distance2dM(own.lat_deg, own.lon_deg, target.current_lat_deg, target.current_lon_deg);
  const double dist_3d = geo::distance3dM(
      own.lat_deg, own.lon_deg, own.alt_rel_m,
      target.current_lat_deg, target.current_lon_deg, target.current_alt_m);
  cmd.estimated_distance_3d_m = dist_3d;

  // Kendi ucagimizdan hedefe dogru lokal Kuzey-Dogu vektoru
  const auto [r_north, r_east] =
      geo::llaToLocalNe(own.lat_deg, own.lon_deg, target.current_lat_deg, target.current_lon_deg);

  const double psi_t = geo::degToRad(target.current_heading_deg);
  const double uf_n = std::cos(psi_t);
  const double uf_e = std::sin(psi_t);

  // along_gap_m > 0 ise rakip bizim onumuzdedir (biz arkasindayiz)
  const double along_gap_m = r_north * uf_n + r_east * uf_e;
  const double heading_diff_deg =
      std::abs(geo::wrapDeg180(own.heading_deg - target.current_heading_deg));

  // Rejim 1: Uzak yaklasma (Intercept / Lead Pursuit)
  if (dist_2d > cfg.close_pursuit_dist_m) {
    cmd.target_lat_deg = target.lead_lat_deg;
    cmd.target_lon_deg = target.lead_lon_deg;
    cmd.target_alt_rel_m = target.lead_alt_m;
    cmd.target_speed_ms = cfg.max_speed_ms;
    cmd.reason = "Uzak yaklasma (CTRV Lead Pursuit)";
    return cmd;
  }

  // Rejim 2: Yakin Kuyruk Takibi (Teget Telafili LOS Ray Projection + Isaretli Hiz Esleme)
  // ArduPlane GUIDED modda hedef noktasi etrafindaki WP_LOITER_RAD cemberinin sol tegetine ucar.
  // 1) Isini 260m+ uzatarak teget acisini kucultuyoruz (asin(R/D) < 5 deg),
  // 2) Kalan asin(WP_LOITER_RAD / ray_dist) acisini saga (+CW) on-telafi ederek burnu tam 0 deg hedefe kilitliyoruz!
  const double ray_dist = std::max(dist_2d + 220.0, 260.0);

  // Kisa sureli nisan ongorusu (hedef govdesinden fazla sapmadan gecikmeyi kapatir)
  const double short_lead_sec = std::clamp(dist_2d / 320.0, 0.10, 0.25);
  const double aim_n_off = target.speed_ms * std::cos(psi_t) * short_lead_sec;
  const double aim_e_off = target.speed_ms * std::sin(psi_t) * short_lead_sec;
  const auto [aim_lat, aim_lon] =
      geo::localNeToLla(target.current_lat_deg, target.current_lon_deg, aim_n_off, aim_e_off);

  double los_bearing_deg = target.current_heading_deg;
  if (dist_2d >= 14.0) {
    los_bearing_deg = geo::bearingDeg(own.lat_deg, own.lon_deg, aim_lat, aim_lon);
    // Cok yakin kuyruk hizasinda 1 Hz GPS adim titremesini yumusat (%70 LOS + %30 hedef yonu)
    if (dist_2d < 35.0 && heading_diff_deg < 15.0) {
      const double diff = geo::wrapDeg180(target.current_heading_deg - los_bearing_deg);
      los_bearing_deg = geo::wrapDeg360(los_bearing_deg + 0.30 * diff);
    }
  }

  // ArduPlane CW (pozitif WP_LOITER_RAD) teget sapmasini sifirlamak icin aci on-telafisi
  const double loiter_comp_deg =
      geo::radToDeg(std::asin(std::clamp(cfg.wp_loiter_rad_m / ray_dist, -0.35, 0.35)));
  const double compensated_bearing_deg = geo::wrapDeg360(los_bearing_deg + loiter_comp_deg);

  const auto [carrot_lat, carrot_lon] =
      geo::destinationPoint(own.lat_deg, own.lon_deg, compensated_bearing_deg, ray_dist);
  cmd.target_lat_deg = carrot_lat;
  cmd.target_lon_deg = carrot_lon;
  cmd.target_alt_rel_m = target.current_alt_m;

  // Kamera FOV + %6.0 kaplama hedefine gore dinamik standoff mesafesi
  const double fov_rad = geo::degToRad(std::clamp(cfg.camera_hfov_deg, 30.0, 120.0));
  const double cam_target_dist =
      cfg.target_wingspan_m / (2.0 * std::max(0.02, cfg.desired_frame_coverage) * std::tan(0.5 * fov_rad));
  const double min_safe_standoff = cfg.collision_avoid_dist_m + 3.5;  // en az 14.5 m guvenli taban
  const double aligned_standoff =
      std::clamp(std::min(cfg.desired_standoff_m, cam_target_dist), min_safe_standoff, cfg.desired_standoff_m);

  // Kuyruga hizaliyken (%6 kaplama mesafesine) yaklas, sert donuste 18 m guvenli mesafeye esne
  const double align_blend = std::clamp((heading_diff_deg - 15.0) / 30.0, 0.0, 1.0);
  const double active_standoff_m =
      aligned_standoff + align_blend * (cfg.desired_standoff_m - aligned_standoff);

  const double ref_enemy_speed = std::max(target.speed_ms, cfg.min_speed_ms);
  const double closing_vel = own.groundspeed_ms - ref_enemy_speed;
  if (heading_diff_deg < 75.0) {
    // +-1.5 m olu bant (deadband): hedef bant icindeyken gazi pompalamadan rakip hizinda sabit uc
    double signed_gap_error = along_gap_m - active_standoff_m;
    if (std::abs(signed_gap_error) < 1.5) {
      signed_gap_error = 0.0;
    } else {
      signed_gap_error -= (signed_gap_error > 0.0 ? 1.5 : -1.5);
    }
    cmd.target_speed_ms = ref_enemy_speed + cfg.speed_kp * signed_gap_error - cfg.speed_kd * closing_vel;
    cmd.reason = "Yakin kuyruk takibi (Kamera %5-6 hedef + yalpalamasiz hiz esleme)";
  } else {
    // Henuz kuyruk dogrultusuna donuyorsak yaklasma hizini koru
    const double gap_error = std::max(0.0, dist_2d - cfg.desired_standoff_m);
    cmd.target_speed_ms = ref_enemy_speed + cfg.speed_kp * gap_error;
    cmd.reason = "Kuyruga donus manevrasi (stern conversion)";
  }

  // Cok yaklasilirsa carpismayi onlemek icin emniyet irtifa ofseti birak
  if (dist_3d < cfg.collision_avoid_dist_m) {
    cmd.target_alt_rel_m += cfg.collision_alt_offset_m;
    cmd.target_speed_ms = std::min(cmd.target_speed_ms, std::max(cfg.min_speed_ms, ref_enemy_speed - 2.0));
    cmd.reason = "Yakin mesafe carpisma onleme ofseti";
  }

  return cmd;
}

}  // namespace toros_gps_lock
