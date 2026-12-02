#include "toros_gps_lock/safety_filter.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>

#include "toros_gps_lock/geo_utils.hpp"

namespace toros_gps_lock {

namespace {

struct LocalCircle {
  double n{0.0};
  double e{0.0};
  double r_safe{0.0};
  double dist_from_own{0.0};
};

/// (0,0) -> (tn, te) dogru parcasinin (cn, ce) merkezine en kisa mesafesini hesaplar
double segmentDistToPoint(double tn, double te, double cn, double ce) {
  const double len2 = tn * tn + te * te;
  if (len2 < 1e-6) {
    return std::hypot(cn, ce);
  }
  const double t = std::clamp((cn * tn + ce * te) / len2, 0.0, 1.0);
  return std::hypot(t * tn - cn, t * te - ce);
}

/// Verilen (tn, te) aday yonunun TUM HSS cemberlerinden gecerli guvenlik marjiyla gecip gecmedigini denetler
bool isSegmentClearOfAll(
    double tn, double te,
    const std::vector<LocalCircle>& circles,
    double extra_pad_m = 0.0) {
  for (const auto& c : circles) {
    if (segmentDistToPoint(tn, te, c.n, c.e) < (c.r_safe + extra_pad_m)) {
      return false;
    }
  }
  return true;
}

/// Ray-casting algoritmasi ile noktanin cokgen (polygon) icinde olup olmadigini test eder
bool pointInPolygonNe(
    double n, double e,
    const std::vector<std::pair<double, double>>& poly_ne) {
  bool inside = false;
  const size_t count = poly_ne.size();
  for (size_t i = 0, j = count - 1; i < count; j = i++) {
    const double ni = poly_ne[i].first;
    const double ei = poly_ne[i].second;
    const double nj = poly_ne[j].first;
    const double ej = poly_ne[j].second;
    const bool intersect =
        ((ei > e) != (ej > e)) &&
        (n < (nj - ni) * (e - ei) / ((ej - ei) + 1e-12) + ni);
    if (intersect) {
      inside = !inside;
    }
  }
  return inside;
}

}  // namespace

GuidanceCommand SafetyFilter::apply(
    const OwnState& own,
    const GuidanceCommand& raw_cmd,
    const std::vector<HssZone>& hss_zones,
    const GpsLockConfig& cfg) const {
  GuidanceCommand safe = raw_cmd;
  if (safe.mode != CommandMode::kGuided) {
    return safe;
  }

  auto [target_n, target_e] =
      geo::llaToLocalNe(own.lat_deg, own.lon_deg, safe.target_lat_deg, safe.target_lon_deg);

  // 1. Coklu HSS Cember Kacinma (tum HSS cemberlerine karsi ortak yol kontrolu)
  std::vector<LocalCircle> circles;
  circles.reserve(hss_zones.size());
  for (const auto& zone : hss_zones) {
    if (zone.hss_yaricap_m <= 0.0) continue;
    auto [cn, ce] = geo::llaToLocalNe(own.lat_deg, own.lon_deg, zone.hss_enlem, zone.hss_boylam);
    circles.push_back(LocalCircle{
        cn, ce, zone.hss_yaricap_m + cfg.hss_safety_margin_m, std::hypot(cn, ce)});
  }

  if (!circles.empty()) {
    // Kendi ucagimiz herhangi bir HSS emniyet cemberinin icinde mi?
    double esc_n = 0.0;
    double esc_e = 0.0;
    bool inside_any_margin = false;
    for (const auto& c : circles) {
      if (c.dist_from_own < c.r_safe) {
        inside_any_margin = true;
        const double inv_d = (c.dist_from_own > 1e-3) ? (1.0 / c.dist_from_own) : 1.0;
        const double weight = (c.r_safe - c.dist_from_own) + 10.0;
        esc_n += (-c.n * inv_d) * weight;
        esc_e += (-c.e * inv_d) * weight;
      }
    }

    if (inside_any_margin) {
      // Acil disari cikis: tum ihlal edilen HSS merkezlerinden disariya dogru 260m cikis noktasi
      safe.hss_avoidance_active = true;
      const double esc_len = std::hypot(esc_n, esc_e);
      if (esc_len > 1e-3) {
        target_n = (esc_n / esc_len) * 260.0;
        target_e = (esc_e / esc_len) * 260.0;
      }
    } else if (!isSegmentClearOfAll(target_n, target_e, circles, 0.0)) {
      // Kendi konumumuz guvende ama hedefe giden dogru en az bir HSS cemberini kesiyor:
      // Hedef yonunden baslayip 5 derecelik adimlarla (sag/sol) TUM HSS'lerden temiz gecen en yakin aciyi bul!
      safe.hss_avoidance_active = true;
      const double desired_ang = std::atan2(target_e, target_n);
      const double step_dist = std::max(260.0, std::hypot(target_n, target_e));

      bool found_clear = false;
      double best_n = target_n;
      double best_e = target_e;

      // ArduPlane CW (WP_LOITER_RAD) donusune uyum icin once teget acilarini ve 5..165 deg taramasini dene
      for (int deg = 5; deg <= 165; deg += 5) {
        const double d_rad = geo::degToRad(static_cast<double>(deg));
        // Her adimda hem sol (-d_rad) hem sag (+d_rad) adayini kontrol et
        const double candidates[2] = {desired_ang + d_rad, desired_ang - d_rad};
        for (double cand_ang : candidates) {
          const double cn = step_dist * std::cos(cand_ang);
          const double ce = step_dist * std::sin(cand_ang);
          if (isSegmentClearOfAll(cn, ce, circles, 8.0)) {
            best_n = cn;
            best_e = ce;
            found_clear = true;
            break;
          }
        }
        if (found_clear) break;
      }

      if (found_clear) {
        target_n = best_n;
        target_e = best_e;
      } else {
        // Tum yonler kapaliysa (asiri sikisik coklu HSS), en yakin cemberden ters yone acil
        const auto nearest = std::min_element(
            circles.begin(), circles.end(),
            [](const LocalCircle& a, const LocalCircle& b) {
              return a.dist_from_own < b.dist_from_own;
            });
        const double inv_d = (nearest->dist_from_own > 1e-3) ? (1.0 / nearest->dist_from_own) : 1.0;
        target_n = (-nearest->n * inv_d) * 260.0;
        target_e = (-nearest->e * inv_d) * 260.0;
      }
    }
  }

  if (safe.hss_avoidance_active) {
    auto [new_lat, new_lon] = geo::localNeToLla(own.lat_deg, own.lon_deg, target_n, target_e);
    safe.target_lat_deg = new_lat;
    safe.target_lon_deg = new_lon;
    safe.reason += " [Coklu-HSS kacinma aktif]";
  }

  // 2. Cokgen (Polygon) Ucus Alani Siniri (TEKNOFEST Sekil 3 mavi cerceve)
  if (cfg.polygon_geofence.size() >= 3) {
    std::vector<std::pair<double, double>> poly_ne;
    poly_ne.reserve(cfg.polygon_geofence.size());
    double sum_n = 0.0, sum_e = 0.0;
    for (const auto& pt : cfg.polygon_geofence) {
      auto [pn, pe] = geo::llaToLocalNe(own.lat_deg, own.lon_deg, pt.lat_deg, pt.lon_deg);
      poly_ne.push_back({pn, pe});
      sum_n += pn;
      sum_e += pe;
    }
    const auto [tn_cur, te_cur] =
        geo::llaToLocalNe(own.lat_deg, own.lon_deg, safe.target_lat_deg, safe.target_lon_deg);
    if (!pointInPolygonNe(tn_cur, te_cur, poly_ne)) {
      // Cokgen disindaysa alanin merkezine dogru guvenli bir noktaya cek
      const double cent_n = sum_n / static_cast<double>(poly_ne.size());
      const double cent_e = sum_e / static_cast<double>(poly_ne.size());
      auto [clat, clon] = geo::localNeToLla(own.lat_deg, own.lon_deg, cent_n, cent_e);
      safe.target_lat_deg = clat;
      safe.target_lon_deg = clon;
      safe.reason += " [Cokgen Geofence iceri cekildi]";
    }
  }

  // 3. Opsiyonel dairesel Geofence kontrolu
  if (cfg.geofence_radius_m > 50.0) {
    const double d_fence = geo::distance2dM(
        cfg.geofence_center_lat_deg, cfg.geofence_center_lon_deg,
        safe.target_lat_deg, safe.target_lon_deg);
    const double max_allowed = std::max(20.0, cfg.geofence_radius_m - 25.0);
    if (d_fence > max_allowed) {
      const double brg = geo::bearingDeg(
          cfg.geofence_center_lat_deg, cfg.geofence_center_lon_deg,
          safe.target_lat_deg, safe.target_lon_deg);
      auto [clamped_lat, clamped_lon] = geo::destinationPoint(
          cfg.geofence_center_lat_deg, cfg.geofence_center_lon_deg, brg, max_allowed);
      safe.target_lat_deg = clamped_lat;
      safe.target_lon_deg = clamped_lon;
      safe.reason += " [Geofence sinirlandi]";
    }
  }

  // 4. Irtifa sinirlamasi (Clamp)
  const double clamped_alt =
      std::clamp(safe.target_alt_rel_m, cfg.min_alt_rel_m, cfg.max_alt_rel_m);
  if (std::abs(clamped_alt - safe.target_alt_rel_m) > 1e-3) {
    safe.altitude_clamped = true;
    safe.target_alt_rel_m = clamped_alt;
  }

  // 5. Guvenli hiz sinirlamasi (Stall ve asiri hiz korumasi)
  const double clamped_spd =
      std::clamp(safe.target_speed_ms, cfg.min_speed_ms, cfg.max_speed_ms);
  if (std::abs(clamped_spd - safe.target_speed_ms) > 1e-3) {
    safe.speed_clamped = true;
    safe.target_speed_ms = clamped_spd;
  }

  return safe;
}

}  // namespace toros_gps_lock
