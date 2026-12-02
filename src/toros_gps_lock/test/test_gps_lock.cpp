#include <cmath>
#include <cstdlib>
#include <iostream>
#include <vector>

#include "toros_gps_lock/geo_utils.hpp"
#include "toros_gps_lock/gps_lock_engine.hpp"
#include "toros_gps_lock/sitl_validator.hpp"

using namespace toros_gps_lock;

namespace {

void requireTrue(bool cond, const char* expr, int line) {
  if (!cond) {
    std::cerr << "[FAIL] Satir " << line << ": " << expr << "\n";
    std::exit(1);
  }
}

#define CHECK_TRUE(cond) requireTrue((cond), #cond, __LINE__)

void testGeoUtils() {
  const double lat0 = 41.508775;
  const double lon0 = 36.118335;
  auto [lat1, lon1] = geo::destinationPoint(lat0, lon0, 90.0, 100.0);  // 100m Dogu
  const double d = geo::distance2dM(lat0, lon0, lat1, lon1);
  CHECK_TRUE(std::abs(d - 100.0) < 0.25);
  const double brg = geo::bearingDeg(lat0, lon0, lat1, lon1);
  CHECK_TRUE(std::abs(brg - 90.0) < 0.2);
}

void testSelectionAndHysteresis() {
  GpsLockConfig cfg{};
  cfg.own_team_id = 1;
  cfg.max_stale_ms = 3000;
  cfg.hysteresis_bonus = 0.25;

  OwnState own{};
  own.lat_deg = 41.510000;
  own.lon_deg = 36.118000;
  own.alt_rel_m = 60.0;
  own.heading_deg = 0.0;
  own.groundspeed_ms = 20.0;
  own.valid = true;

  auto [e2_lat, e2_lon] = geo::localNeToLla(own.lat_deg, own.lon_deg, 180.0, 0.0);
  auto [e3_lat, e3_lon] = geo::localNeToLla(own.lat_deg, own.lon_deg, 175.0, 10.0);

  EnemyTelemetry self_pkt{1, own.lat_deg, own.lon_deg, 60.0, 0, 0, 0, 20.0, 20};
  EnemyTelemetry stale_pkt{4, e2_lat, e2_lon, 60.0, 0, 0, 0, 20.0, 4500};
  EnemyTelemetry e2{2, e2_lat, e2_lon, 60.0, 0, 0.0, 0, 18.0, 120};
  EnemyTelemetry e3{3, e3_lat, e3_lon, 60.0, 0, 180.0, 0, 18.0, 150};

  TargetSelector sel;
  auto chosen1 = sel.selectTarget(own, {self_pkt, stale_pkt, e2, e3}, {}, cfg);
  CHECK_TRUE(chosen1.has_value());
  CHECK_TRUE(chosen1->takim_numarasi == 2);

  std::tie(e3.iha_enlem, e3.iha_boylam) = geo::localNeToLla(own.lat_deg, own.lon_deg, 145.0, 0.0);
  e3.iha_yonelme = 0.0;
  auto chosen2 = sel.selectTarget(own, {e2, e3}, {}, cfg);
  CHECK_TRUE(chosen2.has_value());
  CHECK_TRUE(chosen2->takim_numarasi == 2);

  // Sartname kurali: Takim 2'ye kilitlenme tamamlandiktan sonra art arda tekrar Takim 2 secilmemeli!
  sel.markLockCompleted(2);
  auto chosen3 = sel.selectTarget(own, {e2, e3}, {}, cfg);
  CHECK_TRUE(chosen3.has_value());
  CHECK_TRUE(chosen3->takim_numarasi == 3);
}

void testHssAvoidanceAndClamping() {
  GpsLockConfig cfg{};
  cfg.min_alt_rel_m = 40.0;
  cfg.max_alt_rel_m = 120.0;
  cfg.min_speed_ms = 15.0;
  cfg.max_speed_ms = 26.0;
  cfg.hss_safety_margin_m = 25.0;

  OwnState own{};
  own.lat_deg = 40.230000;
  own.lon_deg = 29.000000;
  own.alt_rel_m = 60.0;
  own.valid = true;

  auto [hss_lat, hss_lon] = geo::localNeToLla(own.lat_deg, own.lon_deg, 150.0, 0.0);
  auto [tgt_lat, tgt_lon] = geo::localNeToLla(own.lat_deg, own.lon_deg, 300.0, 10.0);

  GuidanceCommand raw{};
  raw.mode = CommandMode::kGuided;
  raw.selected_team_id = 2;
  raw.target_lat_deg = tgt_lat;
  raw.target_lon_deg = tgt_lon;
  raw.target_alt_rel_m = 15.0;
  raw.target_speed_ms = 35.0;

  SafetyFilter sf;
  const auto safe = sf.apply(own, raw, {HssZone{0, hss_lat, hss_lon, 50.0}}, cfg);
  CHECK_TRUE(safe.hss_avoidance_active);
  CHECK_TRUE(safe.altitude_clamped && std::abs(safe.target_alt_rel_m - 40.0) < 1e-3);
  CHECK_TRUE(safe.speed_clamped && std::abs(safe.target_speed_ms - 26.0) < 1e-3);

  // Coklu yan yana HSS testi: biri tam onde (150m N, 0m E, R=50), digeri saginda (170m N, 95m E, R=55)
  // Uretilen rota IKISININ de (R + 25m) emniyet cemberini kesmemeli!
  auto [hss2_lat, hss2_lon] = geo::localNeToLla(own.lat_deg, own.lon_deg, 170.0, 95.0);
  const std::vector<HssZone> multi_hss = {
      HssZone{0, hss_lat, hss_lon, 50.0},
      HssZone{1, hss2_lat, hss2_lon, 55.0}};
  const auto safe_multi = sf.apply(own, raw, multi_hss, cfg);
  CHECK_TRUE(safe_multi.hss_avoidance_active);
  auto [sn, se] = geo::llaToLocalNe(own.lat_deg, own.lon_deg, safe_multi.target_lat_deg, safe_multi.target_lon_deg);
  for (const auto& z : multi_hss) {
    auto [cn, ce] = geo::llaToLocalNe(own.lat_deg, own.lon_deg, z.hss_enlem, z.hss_boylam);
    const double t = std::clamp((cn * sn + ce * se) / (sn * sn + se * se), 0.0, 1.0);
    const double seg_d = std::hypot(t * sn - cn, t * se - ce);
    CHECK_TRUE(seg_d >= (z.hss_yaricap_m + cfg.hss_safety_margin_m - 1.0));
  }

  // Cokgen (Polygon) Geofence testi: 400x400m kare disindaki hedef iceri cekilmeli
  GpsLockConfig poly_cfg = cfg;
  auto [p1_lat, p1_lon] = geo::localNeToLla(own.lat_deg, own.lon_deg, -200.0, -200.0);
  auto [p2_lat, p2_lon] = geo::localNeToLla(own.lat_deg, own.lon_deg,  200.0, -200.0);
  auto [p3_lat, p3_lon] = geo::localNeToLla(own.lat_deg, own.lon_deg,  200.0,  200.0);
  auto [p4_lat, p4_lon] = geo::localNeToLla(own.lat_deg, own.lon_deg, -200.0,  200.0);
  poly_cfg.polygon_geofence = {{p1_lat, p1_lon}, {p2_lat, p2_lon}, {p3_lat, p3_lon}, {p4_lat, p4_lon}};
  auto [far_lat, far_lon] = geo::localNeToLla(own.lat_deg, own.lon_deg, 500.0, 0.0);
  raw.target_lat_deg = far_lat;
  raw.target_lon_deg = far_lon;
  const auto safe_poly = sf.apply(own, raw, {}, poly_cfg);
  const double d_after = geo::distance2dM(own.lat_deg, own.lon_deg, safe_poly.target_lat_deg, safe_poly.target_lon_deg);
  CHECK_TRUE(d_after < 200.0);
}

void testClosedLoopKinematicPursuit() {
  GpsLockConfig cfg{};
  cfg.own_team_id = 1;
  cfg.desired_standoff_m = 42.0;

  GpsLockEngine engine(cfg);
  SitlValidator validator(cfg);

  OwnState own{};
  own.lat_deg = 41.505000;
  own.lon_deg = 36.115000;
  own.alt_rel_m = 60.0;
  own.heading_deg = 45.0;
  own.groundspeed_ms = 20.0;
  own.valid = true;

  auto [elat, elon] = geo::localNeToLla(own.lat_deg, own.lon_deg, 190.0, 110.0);
  double e_alt = 65.0;
  double e_hdg = 35.0;
  const double e_spd = 18.0;
  const double e_roll = 12.0;

  const double dt = 0.2;
  double last_srv = -1.0;

  for (int step = 0; step < 350; ++step) {
    const double t = step * dt;

    if ((t - last_srv) >= 1.0) {
      last_srv = t;
      EnemyTelemetry pkt{2, elat, elon, e_alt, 0.0, e_hdg, e_roll, e_spd, 200};
      engine.updateEnemies({pkt}, t);
    }

    const auto cmd = engine.step(own, t);
    EnemyTelemetry truth{2, elat, elon, e_alt, 0.0, e_hdg, e_roll, e_spd, 0};
    validator.update(t, own, truth, cmd);

    if (cmd.mode == CommandMode::kGuided) {
      const double desired_brg =
          geo::bearingDeg(own.lat_deg, own.lon_deg, cmd.target_lat_deg, cmd.target_lon_deg);
      const double hdg_err = geo::wrapDeg180(desired_brg - own.heading_deg);
      const double max_turn_deg = 22.0 * dt;
      own.heading_deg = geo::wrapDeg360(
          own.heading_deg + std::clamp(hdg_err, -max_turn_deg, max_turn_deg));
      own.groundspeed_ms += (cmd.target_speed_ms - own.groundspeed_ms) * (0.6 * dt);
      own.alt_rel_m += (cmd.target_alt_rel_m - own.alt_rel_m) * (0.8 * dt);
    }
    std::tie(own.lat_deg, own.lon_deg) = geo::destinationPoint(
        own.lat_deg, own.lon_deg, own.heading_deg, own.groundspeed_ms * dt);

    const double omega_deg =
        geo::radToDeg((geo::kGravityMs2 * std::tan(geo::degToRad(e_roll))) / e_spd);
    e_hdg = geo::wrapDeg360(e_hdg + omega_deg * dt);
    std::tie(elat, elon) = geo::destinationPoint(elat, elon, e_hdg, e_spd * dt);
  }

  std::cout << validator.summaryReport();
  CHECK_TRUE(validator.stats().criteria_passed);
  CHECK_TRUE(validator.stats().best_continuous_sec >= 30.0);
  CHECK_TRUE(validator.stats().best_window_avg_dist_m < 100.0);
}

}  // namespace

void testPredictiveCpaAndLatch() {
  GpsLockConfig cfg{};
  cfg.min_alt_rel_m = 35.0;
  cfg.max_alt_rel_m = 140.0;
  cfg.min_speed_ms = 12.5;
  cfg.max_speed_ms = 21.0;

  OwnState own{};
  own.lat_deg = 41.510000;
  own.lon_deg = 36.118000;
  own.alt_rel_m = 70.0;
  own.heading_deg = 0.0;
  own.groundspeed_ms = 18.0;
  own.valid = true;

  // Kafa kafaya (heading=180) 45 m onumuzde, 2 sn gecikmeli (uncertainty=18 m) ve tirmanan (+2 m/s) hedef!
  auto [tlat, tlon] = geo::localNeToLla(own.lat_deg, own.lon_deg, 45.0, 0.0);
  PredictedTarget pt{};
  pt.team_id = 2;
  pt.current_lat_deg = tlat;
  pt.current_lon_deg = tlon;
  pt.current_alt_m = 70.0;
  pt.current_heading_deg = 180.0;
  pt.speed_ms = 16.0;
  pt.climb_rate_ms = 2.0;    // Hedef tirmaniyor -> biz asagi kacmaliyiz (-12m -> 58m)!
  pt.uncertainty_m = 18.0;
  pt.valid = true;

  GuidanceController gc;
  const auto c1 = gc.computeGuidance(own, pt, 10.0, cfg);
  CHECK_TRUE(c1.target_alt_rel_m < 62.0);  // Hedef tirmandigi icin asagi ayrismali

  // 2 saniye sonra hedef uzaklassa bile 5 sn latch aktif kalmali (ac-kapa yapmamali!)
  std::tie(pt.current_lat_deg, pt.current_lon_deg) =
      geo::localNeToLla(own.lat_deg, own.lon_deg, 110.0, 0.0);
  pt.current_heading_deg = 0.0;
  const auto c2 = gc.computeGuidance(own, pt, 12.0, cfg);
  CHECK_TRUE(c2.target_alt_rel_m < 62.0);  // 10 + 5 = 15 sn'ye kadar kilitli

  // 5.5 sn sonra (t=15.5) latch acilip normal irtifaya (70 m) donmeli
  const auto c3 = gc.computeGuidance(own, pt, 15.5, cfg);
  CHECK_TRUE(std::abs(c3.target_alt_rel_m - 70.0) < 1.0);
}

int main() {
  testGeoUtils();
  testSelectionAndHysteresis();
  testHssAvoidanceAndClamping();
  testPredictiveCpaAndLatch();
  testClosedLoopKinematicPursuit();
  std::cout << "[OK] Tum GPS Lock C++ birim testleri basariyla gecti.\n";
  return 0;
}
