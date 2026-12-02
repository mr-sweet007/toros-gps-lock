#pragma once

#include <vector>

#include "toros_gps_lock/guidance_controller.hpp"
#include "toros_gps_lock/safety_filter.hpp"
#include "toros_gps_lock/target_predictor.hpp"
#include "toros_gps_lock/target_selector.hpp"
#include "toros_gps_lock/types.hpp"

namespace toros_gps_lock {

/// Tum GPS Lock boru hattini (Secim -> Ongoru -> Gudum -> Guvenlik) birlestiren ana C++ motoru.
class GpsLockEngine {
 public:
  explicit GpsLockEngine(const GpsLockConfig& cfg = GpsLockConfig{});

  void setConfig(const GpsLockConfig& cfg) { cfg_ = cfg; }
  const GpsLockConfig& config() const { return cfg_; }

  void updateEnemies(const std::vector<EnemyTelemetry>& enemies, double recv_time_sec);
  void updateHssZones(const std::vector<HssZone>& zones);

  /// Basarili kilitlenme tamamlandiginda cagrilir; art arda ayni IHA'ya kilitlenmeyi engeller.
  void markLockCompleted(int32_t team_id) { selector_.markLockCompleted(team_id); }
  void clearExcludedTarget() { selector_.clearExcludedTarget(); }

  /// 2-5 Hz kontrol dongusunde cagirilir ve ArduPlane'e gonderilecek guvenli komutu doner.
  GuidanceCommand step(const OwnState& own, double now_sec);

 private:
  GpsLockConfig cfg_;
  std::vector<EnemyTelemetry> latest_enemies_;
  std::vector<HssZone> hss_zones_;
  double last_enemy_recv_sec_{-1e9};

  TargetSelector selector_;
  TargetPredictor predictor_;
  GuidanceController guidance_;
  SafetyFilter safety_;
};

}  // namespace toros_gps_lock
