#include <chrono>
#include <csignal>
#include <deque>
#include <iomanip>
#include <iostream>
#include <string>
#include <thread>
#include <vector>

#include "toros_gps_lock/geo_utils.hpp"
#include "toros_gps_lock/gps_lock_engine.hpp"
#include "toros_gps_lock/mavlink_min.hpp"
#include "toros_gps_lock/sitl_validator.hpp"

namespace {

volatile std::sig_atomic_t g_stop = 0;
void handleSigint(int) { g_stop = 1; }

double steadyNowSec() {
  using Clock = std::chrono::steady_clock;
  static const auto t0 = Clock::now();
  return std::chrono::duration<double>(Clock::now() - t0).count();
}

struct DelayedSnapshot {
  double capture_sec{0.0};
  toros_gps_lock::OwnState truth{};
};

void printUsage(const char* prog) {
  std::cout << "Kullanim: " << prog << " [secenekler]\n"
            << "  --pursuer-uri <uri>   Takipci ArduPlane MAVLink URI (varsayilan: tcp://127.0.0.1:5772)\n"
            << "  --target-uri <uri>    Hedef ArduPlane MAVLink URI   (varsayilan: tcp://127.0.0.1:5762)\n"
            << "  --auto-flight         Iki ucagi otomatik TAKEOFF yapip hedefe rota/kacis yaptir\n"
            << "  --evasive             Hedef ucak sert kacis manevralari yapar (±75 deg, ±18m alt)\n"
            << "  --mild-evasive        Hedef ucak gercekci yumusak kacis yapar (±30 deg, ±7m alt)\n"
            << "  --hss-test            Rota uzerinde 3 aktif HSS bolgesiyle coklu-HSS kacinma testi\n"
            << "  --duration-sec <sn>   Maksimum test suresi (0 = sinirsiz, Ctrl+C ile durur)\n"
            << "  --csv <dosya>         Dogrulama CSV cikti yolu (varsayilan: sitl_gps_lock_log.csv)\n"
            << "  --exit-on-pass        >=30 sn & <100 m saglandiktan 5 sn sonra otomatik bitir\n";
}

}  // namespace

int main(int argc, char** argv) {
  std::signal(SIGINT, handleSigint);

  std::string pursuer_uri = "tcp://127.0.0.1:5772";
  std::string target_uri = "tcp://127.0.0.1:5762";
  std::string csv_path = "sitl_gps_lock_log.csv";
  double max_duration_sec = 140.0;
  double target_cruise_speed_ms = 15.0;
  double min_speed_ms = 12.5;
  double max_speed_ms = 23.0;
  double desired_standoff_m = 18.0;
  bool auto_flight = false;
  bool evasive_target = false;
  bool mild_evasive = false;
  bool hss_test = false;
  bool exit_on_pass = false;

  for (int i = 1; i < argc; ++i) {
    const std::string arg = argv[i];
    if (arg == "--pursuer-uri" && i + 1 < argc) pursuer_uri = argv[++i];
    else if (arg == "--target-uri" && i + 1 < argc) target_uri = argv[++i];
    else if (arg == "--csv" && i + 1 < argc) csv_path = argv[++i];
    else if (arg == "--duration-sec" && i + 1 < argc) max_duration_sec = std::stod(argv[++i]);
    else if (arg == "--target-speed" && i + 1 < argc) target_cruise_speed_ms = std::stod(argv[++i]);
    else if (arg == "--min-speed" && i + 1 < argc) min_speed_ms = std::stod(argv[++i]);
    else if (arg == "--max-speed" && i + 1 < argc) max_speed_ms = std::stod(argv[++i]);
    else if (arg == "--standoff" && i + 1 < argc) desired_standoff_m = std::stod(argv[++i]);
    else if (arg == "--auto-flight") auto_flight = true;
    else if (arg == "--evasive") evasive_target = true;
    else if (arg == "--mild-evasive") { evasive_target = true; mild_evasive = true; }
    else if (arg == "--hss-test") hss_test = true;
    else if (arg == "--exit-on-pass") exit_on_pass = true;
    else if (arg == "--help" || arg == "-h") {
      printUsage(argv[0]);
      return 0;
    }
  }

  using namespace toros_gps_lock;

  GpsLockConfig cfg{};
  cfg.own_team_id = 1;
  cfg.desired_standoff_m = desired_standoff_m;
  cfg.wp_loiter_rad_m = 20.0;
  cfg.carrot_lookahead_m = 260.0;
  cfg.camera_hfov_deg = 85.0;
  cfg.target_wingspan_m = 1.60;
  cfg.desired_frame_coverage = 0.060;
  cfg.speed_kp = 0.22;
  cfg.speed_kd = 0.0;
  cfg.collision_avoid_dist_m = 11.0;
  cfg.collision_alt_offset_m = 5.0;
  cfg.min_speed_ms = min_speed_ms;
  cfg.max_speed_ms = max_speed_ms;

  GpsLockEngine engine(cfg);
  SitlValidator validator(cfg);
  validator.openCsvLog(csv_path);

  mavlink::MavlinkConnection pursuer_conn;
  mavlink::MavlinkConnection target_conn;

  std::cout << "[Baglanti] Hedef IHA: " << target_uri
            << " | Takipci IHA: " << pursuer_uri << "\n";

  // SITL baslangicini bekleyerek yeniden denemeli soket acilisi (SYSID_MYGCS=255 uyumu)
  for (int attempt = 0; attempt < 30 && !g_stop; ++attempt) {
    if (target_conn.open(target_uri, 255, 190) && pursuer_conn.open(pursuer_uri, 255, 190)) {
      break;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(500));
  }

  // Heartbeat ve gecerli GPS bekle
  std::cout << "[Bekleniyor] Her iki ArduPlane SITL orneginden HEARTBEAT ve GPS bekleniyor...\n";
  bool streams_requested = false;
  const double wait_start = steadyNowSec();
  while (!g_stop && (steadyNowSec() - wait_start) < 40.0) {
    const double now = steadyNowSec();
    target_conn.poll(now);
    pursuer_conn.poll(now);
    target_conn.sendHeartbeat();
    pursuer_conn.sendHeartbeat();

    if (target_conn.hasHeartbeat() && pursuer_conn.hasHeartbeat() && !streams_requested) {
      target_conn.requestTelemetryStreams();
      pursuer_conn.requestTelemetryStreams();
      streams_requested = true;
    }
    if (target_conn.state().valid && pursuer_conn.state().valid) {
      break;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
  }

  if (!target_conn.state().valid || !pursuer_conn.state().valid) {
    std::cerr << "[HATA] SITL araclarindan gecerli telemetri alinamadi!\n";
    return 1;
  }

  const double home_lat = target_conn.state().lat_deg;
  const double home_lon = target_conn.state().lon_deg;
  std::cout << std::fixed << std::setprecision(6)
            << "[Hazir] Hedef Konum=(" << home_lat << ", " << home_lon << ") | "
            << "Takipci Konum=(" << pursuer_conn.state().lat_deg << ", "
            << pursuer_conn.state().lon_deg << ")\n";

  // Opsiyonel otomatik kalkis: EKF3 GPS hazirligini bekle -> mevcut burun yonunde GUIDED 60m tirmanis
  if (auto_flight) {
    std::cout << "[Oto-Ucus] EKF3 GPS hazirligi bekleniyor ve dogrusal GUIDED tirmanis baslatiliyor...\n";
    const double t_arm_start = steadyNowSec();
    double last_tkoff_cmd = -5.0;
    double last_tkoff_log = -5.0;
    bool takeoff_ok = false;

    bool climb_wp_set = false;
    bool target_airborne = false;
    bool pursuer_airborne = false;
    double t_climb_lat = 0.0, t_climb_lon = 0.0;
    double p_climb_lat = 0.0, p_climb_lon = 0.0;

    while (!g_stop && (steadyNowSec() - t_arm_start) < 85.0) {
      const double now = steadyNowSec();
      const double dt_wait = now - t_arm_start;
      target_conn.poll(now);
      pursuer_conn.poll(now);

      if ((now - last_tkoff_cmd) >= 0.30) {
        last_tkoff_cmd = now;
        target_conn.sendHeartbeat();
        pursuer_conn.sendHeartbeat();

        // Ilk 14 sn EKF3 GPS/AHRS yakinsamasini bekle, ardindan FBWA (ch2=1320 yukari + ch3=1900 tam gaz) ile 45m'ye tirman
        if (dt_wait >= 14.0) {
          if (!climb_wp_set) {
            std::tie(t_climb_lat, t_climb_lon) = geo::destinationPoint(
                target_conn.state().lat_deg, target_conn.state().lon_deg,
                target_conn.state().heading_deg, 1500.0);
            std::tie(p_climb_lat, p_climb_lon) = geo::destinationPoint(
                pursuer_conn.state().lat_deg, pursuer_conn.state().lon_deg,
                pursuer_conn.state().heading_deg, 1500.0);
            climb_wp_set = true;
          }

          const bool force_arm = (dt_wait > 18.0);

          // Hedef IHA (Mini Talon V-Tail yatay tekerlekli kalkis): TAKEOFF modu + ARM -> 45m ustunde GUIDED
          if (!target_airborne) {
            if (target_conn.state().alt_rel_m < 45.0) {
              if (target_conn.customMode() != mavlink::kPlaneModeTakeoff) {
                target_conn.setMode(mavlink::kPlaneModeTakeoff);
              }
              if (!target_conn.isArmed()) {
                target_conn.arm(true, force_arm);
              }
            } else {
              target_airborne = true;
              target_conn.setMode(mavlink::kPlaneModeGuided);
            }
          } else {
            if (target_conn.customMode() != mavlink::kPlaneModeGuided) {
              target_conn.setMode(mavlink::kPlaneModeGuided);
            }
            target_conn.sendGuidedPosition(t_climb_lat, t_climb_lon, 65.0);
            target_conn.sendSpeedCommand(target_cruise_speed_ms, false);
          }

          // Takipci IHA (Mini Talon V-Tail yatay tekerlekli kalkis): TAKEOFF modu + ARM -> 45m ustunde GUIDED
          if (!pursuer_airborne) {
            if (pursuer_conn.state().alt_rel_m < 45.0) {
              if (pursuer_conn.customMode() != mavlink::kPlaneModeTakeoff) {
                pursuer_conn.setMode(mavlink::kPlaneModeTakeoff);
              }
              if (!pursuer_conn.isArmed()) {
                pursuer_conn.arm(true, force_arm);
              }
            } else {
              pursuer_airborne = true;
              pursuer_conn.setMode(mavlink::kPlaneModeGuided);
            }
          } else {
            if (pursuer_conn.customMode() != mavlink::kPlaneModeGuided) {
              pursuer_conn.setMode(mavlink::kPlaneModeGuided);
            }
            pursuer_conn.sendGuidedPosition(p_climb_lat, p_climb_lon, 65.0);
            pursuer_conn.sendSpeedCommand(target_cruise_speed_ms + 2.0, false);
          }
        }
      }

      if ((now - last_tkoff_log) >= 4.0) {
        last_tkoff_log = now;
        std::cout << std::fixed << std::setprecision(1)
                  << "  [Kalkis t=" << dt_wait << "s] "
                  << "Hedef(mode=" << target_conn.customMode()
                  << ", arm=" << target_conn.isArmed()
                  << ", alt=" << target_conn.state().alt_rel_m
                  << "m, v=" << target_conn.state().groundspeed_ms
                  << "m/s, hdg=" << target_conn.state().heading_deg << ") | "
                  << "Takipci(mode=" << pursuer_conn.customMode()
                  << ", arm=" << pursuer_conn.isArmed()
                  << ", alt=" << pursuer_conn.state().alt_rel_m
                  << "m, v=" << pursuer_conn.state().groundspeed_ms << "m/s)\n";
        if (!target_conn.lastStatusText().empty()) {
          std::cout << "    [FCU-Hedef] " << target_conn.lastStatusText() << "\n";
        }
      }

      if (target_airborne && pursuer_airborne &&
          target_conn.state().alt_rel_m > 50.0 && pursuer_conn.state().alt_rel_m > 50.0 &&
          target_conn.state().groundspeed_ms > 11.0 && pursuer_conn.state().groundspeed_ms > 11.0) {
        target_conn.sendRcOverride(0, 0, 0, 0);
        pursuer_conn.sendRcOverride(0, 0, 0, 0);
        takeoff_ok = true;
        break;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }

    if (!takeoff_ok) {
      std::cerr << "[HATA] Ucaklar belirlenen surede havalanamadi!\n";
      return 1;
    }
    std::cout << "[Oto-Ucus] Her iki ucak havada! GPS Lock takibi baslatiliyor.\n";
  }

  // Hedef ucak icin genis sekizgen / dikdortgen yorunge (18 m/s sabit hizda hareketli hedef)
  struct WaypointNe { double n; double e; double alt; };
  const std::vector<WaypointNe> target_route = {
      {900.0,   0.0,  65.0},
      {1200.0,  500.0, 68.0},
      {900.0,  1100.0, 65.0},
      {100.0,  1100.0, 62.0},
      {-200.0,  500.0, 65.0},
      {100.0,    0.0,  65.0}
  };
  size_t target_wp_idx = 0;

  // Coklu HSS bolgeleri (dual_vtail_runway.sdf icindeki 3 kirmizi silindir ile birebir eslesir)
  std::vector<HssZone> active_hss_zones;
  if (hss_test) {
    auto [h0_lat, h0_lon] = geo::localNeToLla(home_lat, home_lon, 450.0, 0.0);
    auto [h1_lat, h1_lon] = geo::localNeToLla(home_lat, home_lon, 590.0, 135.0);
    auto [h2_lat, h2_lon] = geo::localNeToLla(home_lat, home_lon, 600.0, 1080.0);
    active_hss_zones = {
        HssZone{0, h0_lat, h0_lon, 55.0},
        HssZone{1, h1_lat, h1_lon, 65.0},
        HssZone{2, h2_lat, h2_lon, 75.0}};
    std::cout << "[Coklu-HSS] 3 aktif HSS bolgesi yuklendi (R=55m, 65m, 75m).\n";
  }
  engine.updateHssZones(active_hss_zones);

  std::deque<DelayedSnapshot> target_history;
  const double simulated_server_lag_sec = 0.25;  // 250 ms sunucu zaman_farki simülasyonu

  double last_server_pub_sec = -10.0;
  double last_control_sec = -10.0;
  double last_print_sec = -10.0;
  double last_speed_cmd_sec = -10.0;
  double last_sent_speed = -1.0;
  double passed_since_sec = -1.0;
  double last_jink_switch_sec = -10.0;
  int jink_side = 1;
  bool pilot_override_logged = false;

  const double sim_start_sec = steadyNowSec();
  while (!g_stop && (max_duration_sec <= 0.0 || (steadyNowSec() - sim_start_sec) < max_duration_sec)) {
    const double now = steadyNowSec();
    const double elapsed = now - sim_start_sec;

    target_conn.poll(now);
    pursuer_conn.poll(now);

    target_history.push_back(DelayedSnapshot{now, target_conn.state()});
    while (target_history.size() > 100) {
      target_history.pop_front();
    }

    // 1. Hedef ucak hareket yonetimi (normal parkur veya --evasive kacis manevralari)
    if (auto_flight && (now - last_control_sec) >= 0.20) {
      if (target_conn.customMode() != mavlink::kPlaneModeGuided) {
        target_conn.setMode(mavlink::kPlaneModeGuided);
      }
      if (evasive_target) {
        const auto& ts = target_conn.state();
        const auto& ps = pursuer_conn.state();
        const double dist_home = geo::distance2dM(home_lat, home_lon, ts.lat_deg, ts.lon_deg);
        const double dist_pursuer = geo::distance2dM(ts.lat_deg, ts.lon_deg, ps.lat_deg, ps.lon_deg);

        // Kacis yonu degisim periyodu (sert: 11 sn, yumusak: 18 sn)
        const double jink_period_sec = mild_evasive ? 18.0 : 11.0;
        if ((now - last_jink_switch_sec) >= jink_period_sec) {
          last_jink_switch_sec = now;
          jink_side = -jink_side;
        }

        double evade_hdg = ts.heading_deg;
        if (dist_home > 850.0) {
          // Ucus alani disina cikmamak icin merkeze dogru kivrilarak don
          evade_hdg = geo::bearingDeg(ts.lat_deg, ts.lon_deg, home_lat, home_lon);
        } else if (mild_evasive) {
          // Gercekci yumusak kacis: genis S-manevrasi (±28..35 deg)
          const double turn_deg = (dist_pursuer < 100.0) ? 34.0 : 22.0;
          evade_hdg = geo::wrapDeg360(ts.heading_deg + jink_side * turn_deg);
        } else if (dist_pursuer < 130.0) {
          // Sert kacis: takipcinin gelis acisina dik/ters sert kirilma donusu
          const double away_brg = geo::bearingDeg(ps.lat_deg, ps.lon_deg, ts.lat_deg, ts.lon_deg);
          evade_hdg = geo::wrapDeg360(away_brg + jink_side * 75.0);
        } else {
          evade_hdg = geo::wrapDeg360(ts.heading_deg + jink_side * 38.0);
        }

        const double alt_amp = mild_evasive ? 7.0 : 18.0;
        const double alt_freq = mild_evasive ? 0.12 : 0.22;
        const double spd_amp = mild_evasive ? 0.75 : 1.5;
        const double evade_alt = 69.0 + alt_amp * std::sin(elapsed * alt_freq);
        const double evade_spd = target_cruise_speed_ms + spd_amp * std::sin(elapsed * 0.25);

        auto [elat, elon] = geo::destinationPoint(ts.lat_deg, ts.lon_deg, evade_hdg, 260.0);
        target_conn.sendGuidedPosition(elat, elon, evade_alt, static_cast<uint32_t>(elapsed * 1000.0));
        target_conn.sendSpeedCommand(std::clamp(evade_spd, 13.0, 17.0), false);
      } else {
        const auto& wp = target_route[target_wp_idx];
        auto [wlat, wlon] = geo::localNeToLla(home_lat, home_lon, wp.n, wp.e);
        const double d_wp =
            geo::distance2dM(target_conn.state().lat_deg, target_conn.state().lon_deg, wlat, wlon);
        if (d_wp < 150.0) {
          target_wp_idx = (target_wp_idx + 1) % target_route.size();
          const auto& next_wp = target_route[target_wp_idx];
          std::tie(wlat, wlon) = geo::localNeToLla(home_lat, home_lon, next_wp.n, next_wp.e);
        }
        target_conn.sendGuidedPosition(wlat, wlon, wp.alt, static_cast<uint32_t>(elapsed * 1000.0));
        target_conn.sendSpeedCommand(target_cruise_speed_ms, false);
      }
    }

    // 2. TEKNOFEST 2026 Sunucu Simülasyonu (1.0 Hz `konumBilgileri` paketi + `zaman_farki`)
    if ((now - last_server_pub_sec) >= 1.0) {
      last_server_pub_sec = now;
      target_conn.sendHeartbeat();
      pursuer_conn.sendHeartbeat();

      // ~250 ms gecikmeli ornegi bul
      OwnState delayed = target_conn.state();
      double actual_lag = 0.0;
      for (auto it = target_history.rbegin(); it != target_history.rend(); ++it) {
        if ((now - it->capture_sec) >= simulated_server_lag_sec) {
          delayed = it->truth;
          actual_lag = now - it->capture_sec;
          break;
        }
      }

      EnemyTelemetry enemy_pkt{};
      enemy_pkt.takim_numarasi = 2;
      enemy_pkt.iha_enlem = delayed.lat_deg;
      enemy_pkt.iha_boylam = delayed.lon_deg;
      enemy_pkt.iha_irtifa = delayed.alt_rel_m;
      enemy_pkt.iha_dikilme = delayed.pitch_deg;
      enemy_pkt.iha_yonelme = delayed.heading_deg;
      enemy_pkt.iha_yatis = delayed.roll_deg;
      enemy_pkt.iha_hizi = delayed.groundspeed_ms;
      enemy_pkt.zaman_farki_ms = static_cast<int32_t>(std::llround(actual_lag * 1000.0));

      engine.updateEnemies({enemy_pkt}, now);
    }

    // 3. GPS Lock C++ Motoru (5.0 Hz kontrol ve dogrulama dongusu)
    if ((now - last_control_sec) >= 0.20) {
      last_control_sec = now;
      const GuidanceCommand cmd = engine.step(pursuer_conn.state(), now);

      // Sartname 6.1.7: Pilot modu GUIDED disina alirsa yazilim ASLA zorla GUIDED'a geri cekmez!
      if (pursuer_conn.customMode() != mavlink::kPlaneModeGuided) {
        if (!pilot_override_logged) {
          std::cout << "[Guvenlik] Takipci modu GUIDED disina (mode="
                    << pursuer_conn.customMode()
                    << ") alindi -> GPS Lock komut gondermeyi durdurdu.\n";
          pilot_override_logged = true;
        }
      } else {
        pilot_override_logged = false;
        if (cmd.mode == CommandMode::kGuided) {
          pursuer_conn.sendGuidedPosition(
              cmd.target_lat_deg,
              cmd.target_lon_deg,
              cmd.target_alt_rel_m,
              static_cast<uint32_t>(elapsed * 1000.0));

          if (std::abs(cmd.target_speed_ms - last_sent_speed) > 0.6 ||
              (now - last_speed_cmd_sec) >= 1.5) {
            pursuer_conn.sendSpeedCommand(cmd.target_speed_ms, false);
            last_sent_speed = cmd.target_speed_ms;
            last_speed_cmd_sec = now;
          }
        } else {
          pursuer_conn.setMode(mavlink::kPlaneModeLoiter);
        }
      }

      // Gercek (gecikmesiz) konumlar uzerinden Y-04 dogrulama metrigi guncelle
      const auto& t_truth = target_conn.state();
      EnemyTelemetry truth_e{};
      truth_e.takim_numarasi = 2;
      truth_e.iha_enlem = t_truth.lat_deg;
      truth_e.iha_boylam = t_truth.lon_deg;
      truth_e.iha_irtifa = t_truth.alt_rel_m;
      truth_e.iha_hizi = t_truth.groundspeed_ms;
      validator.update(elapsed, pursuer_conn.state(), truth_e, cmd, active_hss_zones);

      if (validator.stats().criteria_passed && passed_since_sec < 0.0) {
        passed_since_sec = now;
      }

      if ((now - last_print_sec) >= 2.0) {
        last_print_sec = now;
        const auto& st = validator.stats();
        std::cout << std::fixed << std::setprecision(1)
                  << "[t=" << std::setw(5) << elapsed << "s] "
                  << "Mesafe3D=" << std::setw(6) << st.latest_distance_3d_m << "m | "
                  << "Kesintisiz=" << std::setw(5) << st.current_continuous_sec << "s "
                  << "(EnIyi=" << std::setw(5) << st.best_continuous_sec << "s, "
                  << "Ort=" << st.best_window_avg_dist_m << "m) | "
                  << "Hiz(Biz/Rakip/Komut)=" << pursuer_conn.state().groundspeed_ms << "/"
                  << t_truth.groundspeed_ms << "/" << cmd.target_speed_ms << " m/s"
                  << (cmd.hss_avoidance_active ? " [HSS-KACINMA]" : "")
                  << (st.criteria_passed ? " [KRITER SAGLANDI]" : "") << "\n";
      }

      if (exit_on_pass && passed_since_sec > 0.0 && (now - passed_since_sec) >= 5.0) {
        break;
      }
    }

    std::this_thread::sleep_for(std::chrono::milliseconds(15));
  }

  std::cout << "\n" << validator.summaryReport() << std::endl;
  return validator.stats().criteria_passed ? 0 : 2;
}
