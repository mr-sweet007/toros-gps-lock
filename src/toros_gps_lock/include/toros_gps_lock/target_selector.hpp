#pragma once

#include <optional>
#include <vector>

#include "toros_gps_lock/types.hpp"

namespace toros_gps_lock {

class TargetSelector {
 public:
  TargetSelector() = default;

  /// Rakip listesinden en uygun hedefi secer; histerezis ile hedef ziplamasini onler.
  std::optional<EnemyTelemetry> selectTarget(
      const OwnState& own,
      const std::vector<EnemyTelemetry>& enemies,
      const std::vector<HssZone>& hss_zones,
      const GpsLockConfig& cfg);

  int32_t currentTargetId() const { return locked_team_id_; }
  void reset() { locked_team_id_ = -1; }

 private:
  double scoreCandidate(
      const OwnState& own,
      const EnemyTelemetry& enemy,
      const std::vector<HssZone>& hss_zones,
      const GpsLockConfig& cfg) const;

  int32_t locked_team_id_{-1};
};

}  // namespace toros_gps_lock
