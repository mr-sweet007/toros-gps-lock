#pragma once

#include <deque>
#include <fstream>
#include <string>

#include "toros_gps_lock/types.hpp"

namespace toros_gps_lock {

/// SITL'de >=30 sn kesintisiz ve <100 m ortalama mesafe kriterini gercek zamanli dogrular.
class SitlValidator {
 public:
  explicit SitlValidator(const GpsLockConfig& cfg = GpsLockConfig{});

  bool openCsvLog(const std::string& csv_path);

  /// Her orneklemde gercek kendi IHA konumu, gercek rakip konumu ve aktif HSS'ler ile cagirilir.
  void update(
      double timestamp_sec,
      const OwnState& own,
      const EnemyTelemetry& truth_target,
      const GuidanceCommand& cmd,
      const std::vector<HssZone>& hss_zones = {});

  const ValidationStats& stats() const { return stats_; }
  std::string summaryReport() const;

 private:
  struct Sample {
    double timestamp_sec{0.0};
    double dist_3d_m{0.0};
  };

  GpsLockConfig cfg_;
  ValidationStats stats_{};
  std::deque<Sample> active_streak_;
  std::ofstream csv_;
};

}  // namespace toros_gps_lock
