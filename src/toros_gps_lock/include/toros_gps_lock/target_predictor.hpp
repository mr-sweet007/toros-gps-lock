#pragma once

#include "toros_gps_lock/types.hpp"

namespace toros_gps_lock {

class TargetPredictor {
 public:
  TargetPredictor() = default;

  /// Sunucudaki `zaman_farki` + yerel gecikmeyi telafi eder ve CTRV modeliyle ileri hedef uretir.
  PredictedTarget predict(
      const OwnState& own,
      const EnemyTelemetry& enemy,
      double packet_age_sec,
      const GpsLockConfig& cfg) const;
};

}  // namespace toros_gps_lock
