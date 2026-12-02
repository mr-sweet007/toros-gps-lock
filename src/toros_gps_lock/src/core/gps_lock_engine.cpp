#include "toros_gps_lock/gps_lock_engine.hpp"

namespace toros_gps_lock {

GpsLockEngine::GpsLockEngine(const GpsLockConfig& cfg) : cfg_(cfg) {}

void GpsLockEngine::updateEnemies(const std::vector<EnemyTelemetry>& enemies, double recv_time_sec) {
  latest_enemies_ = enemies;
  last_enemy_recv_sec_ = recv_time_sec;
}

void GpsLockEngine::updateHssZones(const std::vector<HssZone>& zones) {
  hss_zones_ = zones;
}

GuidanceCommand GpsLockEngine::step(const OwnState& own, double now_sec) {
  GuidanceCommand failsafe{};
  failsafe.mode = CommandMode::kLoiter;
  failsafe.target_alt_rel_m = own.valid ? own.alt_rel_m : cfg_.min_alt_rel_m;
  failsafe.target_speed_ms = cfg_.min_speed_ms;

  if (!own.valid) {
    failsafe.reason = "Kendi IHA telemetrisi henuz gecerli degil";
    return failsafe;
  }

  const double packet_age_sec = now_sec - last_enemy_recv_sec_;
  if (packet_age_sec < 0.0 || packet_age_sec > cfg_.telemetry_timeout_sec) {
    selector_.reset();
    failsafe.reason = "Sunucu telemetri zaman asimi -> LOITER failsafe";
    return failsafe;
  }

  const auto selected = selector_.selectTarget(own, latest_enemies_, hss_zones_, cfg_);
  if (!selected.has_value()) {
    failsafe.reason = "Uygun/taze rakip hedef bulunamadi -> LOITER";
    return failsafe;
  }

  const auto predicted = predictor_.predict(own, *selected, packet_age_sec, cfg_);
  const auto raw_cmd = guidance_.computeGuidance(own, predicted, now_sec, cfg_);
  return safety_.apply(own, raw_cmd, hss_zones_, cfg_);
}

}  // namespace toros_gps_lock
