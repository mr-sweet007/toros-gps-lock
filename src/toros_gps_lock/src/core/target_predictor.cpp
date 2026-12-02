#include "toros_gps_lock/target_predictor.hpp"

#include <algorithm>
#include <cmath>

#include "toros_gps_lock/geo_utils.hpp"

namespace toros_gps_lock {

namespace {

struct CtrvStepResult {
  double lat_deg{0.0};
  double lon_deg{0.0};
  double alt_m{0.0};
  double heading_deg{0.0};
  double turn_rate_rad_s{0.0};
  double vz_ms{0.0};
};

/// Sabit Hiz ve Donus Hizi (CTRV) kinematik projeksiyonu
CtrvStepResult propagateCtrv(
    double lat_deg,
    double lon_deg,
    double alt_m,
    double heading_deg,
    double speed_ms,
    double roll_deg,
    double pitch_deg,
    double dt_sec) {
  CtrvStepResult out{lat_deg, lon_deg, alt_m, geo::wrapDeg360(heading_deg), 0.0};
  if (dt_sec <= 1e-4 || speed_ms <= 0.5) {
    return out;
  }

  const double v = std::clamp(speed_ms, 8.0, 55.0);
  const double clamped_roll_deg = std::clamp(roll_deg, -60.0, 60.0);
  const double clamped_pitch_deg = std::clamp(pitch_deg, -25.0, 25.0);

  // Koordineli donus hizi: omega = g * tan(roll) / v  (45 deg @ 15 m/s ~= 0.65 rad/s -> 0.75 limit)
  double omega = 0.0;
  if (std::abs(clamped_roll_deg) > 3.0) {
    omega = (geo::kGravityMs2 * std::tan(geo::degToRad(clamped_roll_deg))) / std::max(v, 10.0);
    omega = std::clamp(omega, -0.75, 0.75);
  }
  out.turn_rate_rad_s = omega;

  const double psi0 = geo::degToRad(heading_deg);
  double d_north = 0.0;
  double d_east = 0.0;
  double psi1 = psi0;

  if (std::abs(omega) < 1e-3) {
    d_north = v * std::cos(psi0) * dt_sec;
    d_east = v * std::sin(psi0) * dt_sec;
  } else {
    psi1 = psi0 + omega * dt_sec;
    d_north = (v / omega) * (std::sin(psi1) - std::sin(psi0));
    d_east = (v / omega) * (-std::cos(psi1) + std::cos(psi0));
  }

  auto [next_lat, next_lon] = geo::localNeToLla(lat_deg, lon_deg, d_north, d_east);
  out.lat_deg = next_lat;
  out.lon_deg = next_lon;
  out.heading_deg = geo::wrapDeg360(geo::radToDeg(psi1));

  // Dikey hiz tahmini (asiri ekstrapolasyonu onlemek icin sinirli)
  const double vz_ms = std::clamp(v * std::sin(geo::degToRad(clamped_pitch_deg)) * 0.5, -4.0, 4.0);
  out.vz_ms = vz_ms;
  out.alt_m = alt_m + vz_ms * std::min(dt_sec, 2.5);
  return out;
}

}  // namespace

PredictedTarget TargetPredictor::predict(
    const OwnState& own,
    const EnemyTelemetry& enemy,
    double packet_age_sec,
    const GpsLockConfig& cfg) const {
  PredictedTarget pred{};
  pred.team_id = enemy.takim_numarasi;
  pred.speed_ms = std::max(0.0, enemy.iha_hizi);

  // 1. Sunucu `zaman_farki` (ms) + son paketin gelisinden beri gecen yerel gecikme
  const double server_lag_sec = std::clamp(enemy.zaman_farki_ms / 1000.0, 0.0, 5.0);
  const double local_lag_sec = std::clamp(packet_age_sec, 0.0, 5.0);
  const double total_lag_sec = server_lag_sec + local_lag_sec;

  const auto current_est = propagateCtrv(
      enemy.iha_enlem,
      enemy.iha_boylam,
      enemy.iha_irtifa,
      enemy.iha_yonelme,
      pred.speed_ms,
      enemy.iha_yatis,
      enemy.iha_dikilme,
      total_lag_sec);

  pred.current_lat_deg = current_est.lat_deg;
  pred.current_lon_deg = current_est.lon_deg;
  pred.current_alt_m = current_est.alt_m;
  pred.current_heading_deg = current_est.heading_deg;
  pred.turn_rate_rad_s = current_est.turn_rate_rad_s;
  pred.climb_rate_ms = current_est.vz_ms;

  // Konum belirsizligi tahmini: gecikme + manevra ivmesiyle buyur (0.25s -> ~4m, 2.0s -> ~20m+)
  const double maneuver_unc =
      0.35 * std::abs(current_est.turn_rate_rad_s) * pred.speed_ms * total_lag_sec;
  pred.uncertainty_m = std::clamp(2.0 + 7.5 * total_lag_sec + maneuver_unc, 2.0, 45.0);

  // 2. Mesafeye gore uyarlamali Lead Pursuit suresi
  const double dist_now = geo::distance3dM(
      own.lat_deg, own.lon_deg, own.alt_rel_m,
      pred.current_lat_deg, pred.current_lon_deg, pred.current_alt_m);

  const double alpha = std::clamp((dist_now - 50.0) / 300.0, 0.0, 1.0);
  const double lead_sec =
      cfg.min_lead_time_sec + alpha * (cfg.max_lead_time_sec - cfg.min_lead_time_sec);

  const auto lead_est = propagateCtrv(
      pred.current_lat_deg,
      pred.current_lon_deg,
      pred.current_alt_m,
      pred.current_heading_deg,
      pred.speed_ms,
      enemy.iha_yatis,
      enemy.iha_dikilme,
      lead_sec);

  pred.lead_lat_deg = lead_est.lat_deg;
  pred.lead_lon_deg = lead_est.lon_deg;
  pred.lead_alt_m = lead_est.alt_m;
  pred.valid = true;
  return pred;
}

}  // namespace toros_gps_lock
