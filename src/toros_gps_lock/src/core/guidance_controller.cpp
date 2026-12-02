#include "toros_gps_lock/guidance_controller.hpp"

#include <algorithm>
#include <cmath>

#include "toros_gps_lock/geo_utils.hpp"

namespace toros_gps_lock {

GuidanceCommand GuidanceController::computeGuidance(
    const OwnState& own,
    const PredictedTarget& target,
    double now_sec,
    const GpsLockConfig& cfg) {
  GuidanceCommand cmd{};
  if (!own.valid || !target.valid) {
    cmd.mode = CommandMode::kLoiter;
    cmd.reason = "Gecersiz kendi durum veya hedef tahmini";
    return cmd;
  }

  cmd.mode = CommandMode::kGuided;
  cmd.selected_team_id = target.team_id;

  const double dist_2d =
      geo::distance2dM(own.lat_deg, own.lon_deg, target.current_lat_deg, target.current_lon_deg);
  const double dist_3d = geo::distance3dM(
      own.lat_deg, own.lon_deg, own.alt_rel_m,
      target.current_lat_deg, target.current_lon_deg, target.current_alt_m);
  cmd.estimated_distance_3d_m = dist_3d;

  // Kendi ucagimizdan hedefe dogru lokal Kuzey-Dogu vektoru
  const auto [r_north, r_east] =
      geo::llaToLocalNe(own.lat_deg, own.lon_deg, target.current_lat_deg, target.current_lon_deg);

  const double psi_t = geo::degToRad(target.current_heading_deg);
  const double uf_n = std::cos(psi_t);
  const double uf_e = std::sin(psi_t);

  // along_gap_m > 0 ise rakip bizim onumuzdedir (biz arkasindayiz)
  const double along_gap_m = r_north * uf_n + r_east * uf_e;
  const double heading_diff_deg =
      std::abs(geo::wrapDeg180(own.heading_deg - target.current_heading_deg));

  // Rejim 1: Uzak yaklasma (Intercept / Lead Pursuit)
  if (dist_2d > cfg.close_pursuit_dist_m) {
    cmd.target_lat_deg = target.lead_lat_deg;
    cmd.target_lon_deg = target.lead_lon_deg;
    cmd.target_alt_rel_m = target.lead_alt_m;
    cmd.target_speed_ms = cfg.max_speed_ms;
    cmd.reason = "Uzak yaklasma (CTRV Lead Pursuit)";
    return cmd;
  }

  // Rejim 2: Yakin Kuyruk Takibi (Teget Telafili LOS Ray Projection + Isaretli Hiz Esleme)
  // ArduPlane GUIDED modda hedef noktasi etrafindaki WP_LOITER_RAD cemberinin sol tegetine ucar.
  // 1) Isini 260m+ uzatarak teget acisini kucultuyoruz (asin(R/D) < 5 deg),
  // 2) Kalan asin(WP_LOITER_RAD / ray_dist) acisini saga (+CW) on-telafi ederek burnu tam 0 deg hedefe kilitliyoruz!
  const double ray_dist = std::max(dist_2d + 220.0, 260.0);

  // Kisa sureli nisan ongorusu (hedef govdesinden fazla sapmadan gecikmeyi kapatir)
  const double short_lead_sec = std::clamp(dist_2d / 320.0, 0.10, 0.25);
  const double aim_n_off = target.speed_ms * std::cos(psi_t) * short_lead_sec;
  const double aim_e_off = target.speed_ms * std::sin(psi_t) * short_lead_sec;
  const auto [aim_lat, aim_lon] =
      geo::localNeToLla(target.current_lat_deg, target.current_lon_deg, aim_n_off, aim_e_off);

  double los_bearing_deg = target.current_heading_deg;
  if (dist_2d >= 14.0) {
    los_bearing_deg = geo::bearingDeg(own.lat_deg, own.lon_deg, aim_lat, aim_lon);
    // Cok yakin kuyruk hizasinda 1 Hz GPS adim titremesini yumusat (%70 LOS + %30 hedef yonu)
    if (dist_2d < 35.0 && heading_diff_deg < 15.0) {
      const double diff = geo::wrapDeg180(target.current_heading_deg - los_bearing_deg);
      los_bearing_deg = geo::wrapDeg360(los_bearing_deg + 0.30 * diff);
    }
  }

  // ArduPlane CW (pozitif WP_LOITER_RAD) teget sapmasini sifirlamak icin aci on-telafisi
  const double loiter_comp_deg =
      geo::radToDeg(std::asin(std::clamp(cfg.wp_loiter_rad_m / ray_dist, -0.35, 0.35)));
  const double compensated_bearing_deg = geo::wrapDeg360(los_bearing_deg + loiter_comp_deg);

  const auto [carrot_lat, carrot_lon] =
      geo::destinationPoint(own.lat_deg, own.lon_deg, compensated_bearing_deg, ray_dist);
  cmd.target_lat_deg = carrot_lat;
  cmd.target_lon_deg = carrot_lon;
  cmd.target_alt_rel_m = target.current_alt_m;

  // Kamera FOV + %6.0 kaplama hedefine gore dinamik standoff mesafesi
  const double fov_rad = geo::degToRad(std::clamp(cfg.camera_hfov_deg, 30.0, 120.0));
  const double cam_target_dist =
      cfg.target_wingspan_m / (2.0 * std::max(0.02, cfg.desired_frame_coverage) * std::tan(0.5 * fov_rad));
  const double min_safe_standoff = cfg.collision_avoid_dist_m + 3.5;  // en az 14.5 m guvenli taban
  const double aligned_standoff =
      std::clamp(std::min(cfg.desired_standoff_m, cam_target_dist), min_safe_standoff, cfg.desired_standoff_m);

  // Kuyruga hizaliyken (%6 kaplama mesafesine) yaklas, sert donuste 18 m guvenli mesafeye esne;
  // tahmin belirsizligi (gecikme) buyudukce standoff mesafesini otomatik uzat.
  const double align_blend = std::clamp((heading_diff_deg - 15.0) / 30.0, 0.0, 1.0);
  const double uncertainty_pad_m = 0.60 * std::max(0.0, target.uncertainty_m - 5.0);
  const double active_standoff_m =
      aligned_standoff + align_blend * (cfg.desired_standoff_m - aligned_standoff) + uncertainty_pad_m;

  const double ref_enemy_speed = std::max(target.speed_ms, cfg.min_speed_ms);
  const double closing_vel = own.groundspeed_ms - ref_enemy_speed;
  if (heading_diff_deg < 75.0) {
    // +-1.5 m olu bant (deadband): hedef bant icindeyken gazi pompalamadan rakip hizinda sabit uc
    double signed_gap_error = along_gap_m - active_standoff_m;
    if (std::abs(signed_gap_error) < 1.5) {
      signed_gap_error = 0.0;
    } else {
      signed_gap_error -= (signed_gap_error > 0.0 ? 1.5 : -1.5);
    }
    cmd.target_speed_ms = ref_enemy_speed + cfg.speed_kp * signed_gap_error - cfg.speed_kd * closing_vel;
    cmd.reason = "Yakin kuyruk takibi (Kamera %5-6 hedef + yalpalamasiz hiz esleme)";
  } else {
    // Henuz kuyruk dogrultusuna donuyorsak yaklasma hizini koru
    const double gap_error = std::max(0.0, dist_2d - cfg.desired_standoff_m);
    cmd.target_speed_ms = ref_enemy_speed + cfg.speed_kp * gap_error;
    cmd.reason = "Kuyruga donus manevrasi (stern conversion)";
  }

  // 4 saniyelik ongorulu carpisma onleme (CPA - Closest Point of Approach)
  // Kendi ucagimiz ile rakibin donuslu yorungelerini 0.25 sn adimlarla 4.0 sn ileri tarayarak
  // olasi yakin gecisi (< 16 m) onceden yakalayip deterministik dikey ayrisma saglar.
  double min_future_dist_3d = dist_3d;
  const double own_v = std::max(own.groundspeed_ms, cfg.min_speed_ms);
  const double own_psi0 = geo::degToRad(own.heading_deg);
  const double own_roll_rad = geo::degToRad(std::clamp(own.roll_deg, -55.0, 55.0));
  const double own_omega =
      (std::abs(own.roll_deg) > 3.0)
          ? std::clamp((geo::kGravityMs2 * std::tan(own_roll_rad)) / own_v, -0.75, 0.75)
          : 0.0;

  double own_n = 0.0, own_e = 0.0, own_psi = own_psi0;
  double tgt_n = r_north, tgt_e = r_east, tgt_psi = psi_t;
  const double dz0 = target.current_alt_m - own.alt_rel_m;
  const double step_dt = 0.25;

  for (int k = 1; k <= 16; ++k) {  // 16 * 0.25 = 4.0 sn ufuk
    own_psi += own_omega * step_dt;
    own_n += own_v * std::cos(own_psi) * step_dt;
    own_e += own_v * std::sin(own_psi) * step_dt;

    tgt_psi += target.turn_rate_rad_s * step_dt;
    tgt_n += ref_enemy_speed * std::cos(tgt_psi) * step_dt;
    tgt_e += ref_enemy_speed * std::sin(tgt_psi) * step_dt;

    const double fut_d3 = std::sqrt(
        (tgt_n - own_n) * (tgt_n - own_n) +
        (tgt_e - own_e) * (tgt_e - own_e) +
        dz0 * dz0);
    min_future_dist_3d = std::min(min_future_dist_3d, fut_d3);
  }

  // Belirsizlik-duyarli CPA esigi: gecikme buyudukce esik otomatik genisler
  const double cpa_threshold_m =
      std::max(16.0, cfg.collision_avoid_dist_m + 5.0) + target.uncertainty_m;
  const bool cpa_triggered_now =
      (dist_3d < cfg.collision_avoid_dist_m) || (min_future_dist_3d < cpa_threshold_m);

  // 5 saniyelik kilitli (latched) ayrisma: ArduPlane TECS irtifa gecikmesini (1-1.5s) asmak icin
  // ayrisma basladiginda yon ve karar en az 5.0 sn boyunca kararli sekilde korunur.
  if (cpa_triggered_now) {
    const bool newly_triggered = (now_sec >= cpa_latch_until_sec_);
    cpa_latch_until_sec_ = now_sec + 5.0;
    if (newly_triggered) {
      // Ayrisma yonunu hedefin tirmanma/alcalma yonune TERS sec (ayni yone kacilmasin)
      if (target.climb_rate_ms > 0.8 && (target.current_alt_m - 12.0) >= cfg.min_alt_rel_m) {
        cpa_sep_sign_ = -1;  // Hedef tirmaniyor -> biz asagi kac
      } else if (target.climb_rate_ms < -0.8 && (target.current_alt_m + 12.0) <= cfg.max_alt_rel_m) {
        cpa_sep_sign_ = +1;  // Hedef alcaliyor -> biz yukari kac
      } else {
        cpa_sep_sign_ = (own.alt_rel_m >= target.current_alt_m) ? +1 : -1;
      }
      cpa_head_on_latched_ = (heading_diff_deg > 130.0);
    }
  }

  if (now_sec < cpa_latch_until_sec_) {
    const double sep_offset = std::max(12.0, cfg.collision_alt_offset_m * 2.4);
    cmd.target_alt_rel_m = target.current_alt_m + static_cast<double>(cpa_sep_sign_) * sep_offset;
    cmd.target_speed_ms =
        std::min(cmd.target_speed_ms, std::max(cfg.min_speed_ms, ref_enemy_speed - 2.0));

    // Kafa kafaya geciste havacilik kurali geregi saga (+35 deg) yanal kacinma da uygula
    if (cpa_head_on_latched_) {
      const double right_evade_brg = geo::wrapDeg360(compensated_bearing_deg + 35.0);
      auto [ev_lat, ev_lon] = geo::destinationPoint(own.lat_deg, own.lon_deg, right_evade_brg, ray_dist);
      cmd.target_lat_deg = ev_lat;
      cmd.target_lon_deg = ev_lon;
      cmd.reason = "5s kilitli CPA kafa kafaya dikey+yanal kacinma";
    } else {
      cmd.reason = "5s kilitli CPA belirsizlik-duyarli dikey ayrisma";
    }
  }

  return cmd;
}

}  // namespace toros_gps_lock
