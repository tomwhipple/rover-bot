// pi/slam/tof_world.hpp: a small model of what the time-of-flight sensor returns in a flat world with vertical walls and posts, for the host
// tests (test_tof, test_explorer_tof). The twin's model (sim/tof_model.py) is the same rule on MuJoCo's rays; this one is on 2.5-D objects, with
// a seeded generator. Not used by roverslam.
//
// THE RULE (docs/2026-12-09-tof-slam-side.md, "The twin's model"): a zone is a cone, sampled by 5 x 5 rays. Each ray's nearest hit is the
// floor or an object. A TARGET is one surface in the zone: its share of the zone is the share of the rays that hit it, its range their mean.
// A target is DETECTED when the range at which a target filling the whole zone would give the same signal (range / sqrt(share), the signal
// being share * reflectance / range^2) is within the sensor's maximum range for its reflectance in the light: table 19 of the datasheet
// (8 x 8, 15 Hz), interpolated in reflectance between 17, 54 and 88 %, and in the ambient light between dark and 5 kLux. The edge of the
// maximum range is a logistic, so that about 90 % of the measurements at the maximum range are detections (the datasheet's definition).
// The nearest detected target is the zone's range, with the datasheet's sd; the status is 5, or 9 when the zone holds a second target within
// 0.2 m of it or the target fills under half of the zone ("large pulse, may be a merged target"); nothing detected is 255, range 0.
// A shiny wall answers only within 20 degrees of its normal.
#ifndef ROVER_SLAM_TOF_WORLD_HPP
#define ROVER_SLAM_TOF_WORLD_HPP

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <random>
#include <vector>

#include "tof_frame.hpp"
#include "tof_geometry.hpp"

namespace rover {
namespace slam {

struct TofObject {
  bool post = false;               // a vertical cylinder (cx, cy, r) in place of a wall segment (x0, y0) to (x1, y1)
  double x0 = 0, y0 = 0, x1 = 0, y1 = 0;
  double cx = 0, cy = 0, r = 0;
  double height = 1.0;             // from the floor
  double rho = 0.5;                // reflectance
  bool shiny = false;
};

struct TofWorldParams {
  double floor_rho = 0.30;
  double ambient_klux = 0.0;
  double noise_scale = 1.0;                    // 0: no noise (the tests that pin geometry)
  double detect_edge = 0.05;                   // the logistic's width as a share of the maximum range
  bool deterministic_detection = false;        // detect exactly inside the maximum range (no logistic)
};

// The maximum range (m) on a target of reflectance rho (0..1) in `klux` of ambient light: table 19, the mean of "typical" and "minimum", inner zones.
inline double tof_max_range_m(double rho, double klux) {
  static const double kRho[3] = {0.17, 0.54, 0.88};
  static const double kDark[3] = {1.95, 2.80, 4.00};
  static const double kLight[3] = {1.02, 1.20, 1.32};  // 5 kLux
  const auto along = [&](const double* v) {
    if (rho <= kRho[0]) return v[0] * std::sqrt(std::max(rho, 1e-3) / kRho[0]);
    if (rho >= kRho[2]) return v[2];
    const int k = rho < kRho[1] ? 0 : 1;
    return v[k] + (v[k + 1] - v[k]) * (rho - kRho[k]) / (kRho[k + 1] - kRho[k]);
  };
  const double dark = along(kDark), light = along(kLight);
  if (klux <= 5.0) return dark + (light - dark) * std::max(klux, 0.0) / 5.0;
  return light * std::sqrt(5.0 / klux);
}

class TofWorld {
 public:
  std::vector<TofObject> objects;
  TofWorldParams p;

  // One frame from a sensor at (sx, sy) whose x axis points along `yaw` (the zones' rays are in the head's frame turned by it); the height
  // and the pitch are the geometry's.
  TofFrame frame(const TofGeometry& g, double sx, double sy, double yaw, std::uint64_t boot_ns, std::mt19937_64* rng) const {
    TofFrame f;
    f.boot_ns = boot_ns;
    f.side = static_cast<std::uint8_t>(g.side());
    const double cyaw = std::cos(yaw), syaw = std::sin(yaw);
    const double hz = g.mount().height_m;
    const double pitch_zone = g.mount().fov_deg / g.side() * 3.14159265358979323846 / 180.0;
    std::normal_distribution<double> nd(0.0, 1.0);
    std::uniform_real_distribution<double> ud(0.0, 1.0);
    for (int i = 0; i < g.side(); ++i) {
      for (int j = 0; j < g.side(); ++j) {
        const TofZone& z = g.zone(i, j);
        int ids[25], cnt[25];
        double sum[25];
        int nt = 0;
        for (int a = 0; a < 5; ++a) {
          for (int b = 0; b < 5; ++b) {
            const double da = ((a + 0.5) / 5.0 - 0.5) * pitch_zone, de = ((b + 0.5) / 5.0 - 0.5) * pitch_zone;
            const double az = std::atan2(static_cast<double>(z.dy), static_cast<double>(z.dx)) + da;
            const double el = static_cast<double>(z.el) + de;
            const double dxh = std::cos(el) * std::cos(az), dyh = std::cos(el) * std::sin(az), dzh = std::sin(el);
            const TofHit h = cast(sx, sy, hz, cyaw * dxh - syaw * dyh, syaw * dxh + cyaw * dyh, dzh);
            if (h.id == -2) continue;
            int m = 0;
            while (m < nt && ids[m] != h.id) ++m;
            if (m == nt) {
              ids[nt] = h.id;
              cnt[nt] = 0;
              sum[nt] = 0;
              ++nt;
            }
            ++cnt[m];
            sum[m] += h.t;
          }
        }
        double best_r = 1e9, best_share = 0, second_r = 1e9;
        for (int m = 0; m < nt; ++m) {
          const double share = cnt[m] / 25.0, r = sum[m] / cnt[m];
          const TofObject* o = ids[m] >= 0 ? &objects[static_cast<std::size_t>(ids[m])] : nullptr;
          if (o != nullptr && o->shiny && !within_normal(*o, sx, sy)) continue;
          const double rho = o != nullptr ? o->rho : p.floor_rho;
          const double rmax = std::min(4.0, tof_max_range_m(rho, p.ambient_klux));
          const double x = r / std::sqrt(share);
          bool det = r <= 4.0;
          if (det) {
            if (p.noise_scale == 0.0) det = x <= rmax;
            else det = ud(*rng) < 1.0 / (1.0 + std::exp((x - 1.1 * rmax) / (p.detect_edge * rmax)));
          }
          if (!det) continue;
          if (r < best_r) {
            second_r = best_r;
            best_r = r;
            best_share = share;
          } else if (r < second_r) {
            second_r = r;
          }
        }
        const std::size_t k = static_cast<std::size_t>(i * g.side() + j);
        if (best_r > 1e8 || best_r < 0.02) {
          f.range_mm[k] = 0;
          f.sigma_mm[k] = 0;
          f.status[k] = 255;
          f.valid[k] = 0;
          continue;
        }
        const double sd = std::max(0.004, 0.0185 * best_r) * (1.0 + 0.2 * std::min(p.ambient_klux, 5.0) / 5.0);
        const double r = std::max(0.02, best_r + p.noise_scale * sd * nd(*rng));
        f.range_mm[k] = static_cast<std::uint16_t>(std::lround(r * 1000.0));
        f.sigma_mm[k] = static_cast<std::uint16_t>(std::lround(sd * 1000.0));
        f.status[k] = (second_r - best_r < 0.2 || best_share < 0.5) ? 9 : 5;
        f.valid[k] = 1;
      }
    }
    return f;
  }

 private:
  struct TofHit {
    int id;
    double t;
  };

  // The angle off the wall's normal from the sensor's place: a shiny wall answers inside 20 degrees only (posts are taken as diffuse).
  static bool within_normal(const TofObject& o, double sx, double sy) {
    if (o.post) return true;
    const double ex = o.x1 - o.x0, ey = o.y1 - o.y0;
    const double l = std::hypot(ex, ey);
    const double nx = -ey / l, ny = ex / l;
    const double px = (o.x0 + o.x1) * 0.5 - sx, py = (o.y0 + o.y1) * 0.5 - sy;
    return std::fabs(px * nx + py * ny) / std::hypot(px, py) >= std::cos(20.0 * 3.14159265358979323846 / 180.0);
  }

  // The nearest hit along a ray from (sx, sy, hz) with direction (dx, dy, dz): the floor (id -1) or an object, or nothing (-2).
  TofHit cast(double sx, double sy, double hz, double dx, double dy, double dz) const {
    TofHit best{-2, 1e9};
    if (dz < -1e-9) best = TofHit{-1, hz / -dz};
    for (std::size_t k = 0; k < objects.size(); ++k) {
      const TofObject& o = objects[k];
      double t = 1e9;
      if (o.post) {
        const double ox = sx - o.cx, oy = sy - o.cy;
        const double a = dx * dx + dy * dy;
        if (a < 1e-12) continue;
        const double b = ox * dx + oy * dy, c = ox * ox + oy * oy - o.r * o.r;
        const double disc = b * b - a * c;
        if (disc < 0) continue;
        const double t1 = (-b - std::sqrt(disc)) / a;
        if (t1 > 1e-6) t = t1;
      } else {
        const double ex = o.x1 - o.x0, ey = o.y1 - o.y0;
        const double den = dx * ey - dy * ex;
        if (std::fabs(den) < 1e-12) continue;
        const double qx = o.x0 - sx, qy = o.y0 - sy;
        const double tt = (qx * ey - qy * ex) / den;
        const double u = (qx * dy - qy * dx) / den;
        if (tt > 1e-6 && u >= 0 && u <= 1) t = tt;
      }
      if (t >= best.t) continue;
      const double z = hz + t * dz;
      if (z < 0 || z > o.height) continue;
      best = TofHit{static_cast<int>(k), t};
    }
    return best;
  }
};

}  // namespace slam
}  // namespace rover

#endif  // ROVER_SLAM_TOF_WORLD_HPP
