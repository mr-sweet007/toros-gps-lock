#pragma once

#include "toros_gps_lock/types.hpp"

namespace toros_gps_lock {

class GuidanceController {
 public:
  GuidanceController() = default;

  /// Sabit kanat yaklasma gudumu:
  /// - Uzaktayken CTRV lead noktasina tam hiz yaklasma
  /// - Yakindayken ArduPlane WP_LOITER_RAD dairesine girmemek icin Virtual Carrot + hiz esleme
  GuidanceCommand computeGuidance(
      const OwnState& own,
      const PredictedTarget& target,
      const GpsLockConfig& cfg) const;
};

}  // namespace toros_gps_lock
