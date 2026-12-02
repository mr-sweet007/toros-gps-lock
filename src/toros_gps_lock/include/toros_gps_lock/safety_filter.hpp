#pragma once

#include <vector>

#include "toros_gps_lock/types.hpp"

namespace toros_gps_lock {

class SafetyFilter {
 public:
  SafetyFilter() = default;

  /// Irtifa/hiz limitleri, geofence ve HSS teget kacinma katmanini uygular.
  GuidanceCommand apply(
      const OwnState& own,
      const GuidanceCommand& raw_cmd,
      const std::vector<HssZone>& hss_zones,
      const GpsLockConfig& cfg) const;
};

}  // namespace toros_gps_lock
