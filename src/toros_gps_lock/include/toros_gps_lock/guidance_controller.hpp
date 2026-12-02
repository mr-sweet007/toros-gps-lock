#pragma once

#include "toros_gps_lock/types.hpp"

namespace toros_gps_lock {

class GuidanceController {
 public:
  GuidanceController() = default;

  /// Sabit kanat yaklasma gudumu:
  /// - Uzaktayken CTRV lead noktasina tam hiz yaklasma
  /// - Yakindayken Teget Telafili LOS Ray + Belirsizlik Duyarli Standoff + 5 sn Kilitli CPA
  GuidanceCommand computeGuidance(
      const OwnState& own,
      const PredictedTarget& target,
      double now_sec,
      const GpsLockConfig& cfg);

  void reset() {
    cpa_latch_until_sec_ = -1e9;
    cpa_sep_sign_ = 1;
    cpa_head_on_latched_ = false;
  }

 private:
  double cpa_latch_until_sec_{-1e9};
  int cpa_sep_sign_{1};  // +1: yukari ayrisma, -1: asagi ayrisma
  bool cpa_head_on_latched_{false};
};

}  // namespace toros_gps_lock
