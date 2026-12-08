// pi/slam/test_sonar_faults.hpp: the real sonar's faults as the host tests stand them in, a C++ copy of sim/sonar_faults.py (read that file for
// where each number comes from: the recordings of 2026-12-07 and docs/2026-12-07-sonar-no-echo.md). A room of straight wall segments; the
// sensor fires a fan of rays across its axis (+-30 deg, 2 deg apart) and one object answers:
//   * a segment marked soft never answers (a wall under a desk with cables, a curtain: the firmware's 999, "no range" on the bus);
//   * a segment seen at more than graze_deg off its normal does not answer (the echo goes away from the sensor);
//   * of the segments that answer, the nearest does, except in a jump: with the rate and the bursts measured (12.6 % of the readings
//     with nothing moving, 151 <-> 260 cm, bursts of about two) the next one farther answers instead, if there is one;
//   * nothing beyond 4 m (the twin's RANGE_MAX_CM).
// Deterministic: a xorshift generator with a seed, so a test run is the same each time.
#ifndef ROVER_SLAM_TEST_SONAR_FAULTS_HPP
#define ROVER_SLAM_TEST_SONAR_FAULTS_HPP

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <vector>

namespace rover {
namespace slam {
namespace testsonar {

struct Wall {
  double x0, y0, x1, y1;
  bool soft = false;  // never answers
};

struct Faults {
  bool on = true;
  double graze_deg = 60.0;     // a wall seen at more than this off its normal does not answer (0 or more: 90 = never)
  double jump_p = 0.126;       // the share of readings that are a jump (tape-leg1: 27 of 215 with the rover still)
  double burst_continue = 0.5; // a jump goes on with this probability (bursts of about two readings)
};

struct Reading {
  bool valid = false;
  double cm = 0;
};

class Sonar {
 public:
  explicit Sonar(std::uint64_t seed = 1) : s_(seed * 2654435761u + 88172645463325252ull) {}

  // The reading from (ox, oy) with the axis at `axis` rad.
  Reading read(const std::vector<Wall>& walls, double ox, double oy, double axis, const Faults& f) {
    const double kPi = 3.14159265358979323846;
    const std::size_t n = walls.size();
    std::vector<double> nearest(n, 1e9);
    for (int k = -15; k <= 15; ++k) {
      const double a = axis + k * (30.0 * kPi / 180.0) / 15.0;
      const double dx = std::cos(a), dy = std::sin(a);
      for (std::size_t i = 0; i < n; ++i) {
        const Wall& w = walls[i];
        if (f.on && w.soft) continue;
        double d = 0;
        if (!hit(w, ox, oy, dx, dy, &d)) continue;
        if (f.on) {
          const double ex = w.x1 - w.x0, ey = w.y1 - w.y0, len = std::hypot(ex, ey);
          const double c = std::fabs(dx * (-ey / len) + dy * (ex / len));  // cos of the angle off the normal
          if (std::acos(std::min(1.0, c)) * 180.0 / kPi > f.graze_deg) continue;
        }
        nearest[i] = std::min(nearest[i], d);
      }
    }
    std::vector<double> d;
    for (double v : nearest)
      if (v < 4.0) d.push_back(v);
    Reading r;
    if (d.empty()) return r;
    std::sort(d.begin(), d.end());
    bool jump = false;
    if (f.on && d.size() >= 2) {
      // bursts of mean length L = 1 / (1 - burst_continue) starting with probability ps per reading give the share jump_p of jumps:
      // ps = jump_p / (L (1 - jump_p) + jump_p)
      const double len = 1.0 / (1.0 - f.burst_continue);
      if (in_jump_) {
        jump = true;
        in_jump_ = uniform() < f.burst_continue;
      } else if (uniform() < f.jump_p / (len * (1.0 - f.jump_p) + f.jump_p)) {
        jump = true;
        in_jump_ = uniform() < f.burst_continue;
      }
    } else {
      in_jump_ = false;
    }
    r.valid = true;
    r.cm = std::round((jump ? d[1] : d[0]) * 100.0);
    return r;
  }

 private:
  static bool hit(const Wall& w, double ox, double oy, double dx, double dy, double* t) {
    const double ex = w.x1 - w.x0, ey = w.y1 - w.y0;
    const double den = dx * ey - dy * ex;
    if (std::fabs(den) < 1e-12) return false;
    const double qx = w.x0 - ox, qy = w.y0 - oy;
    const double d = (qx * ey - qy * ex) / den;
    const double u = (qx * dy - qy * dx) / den;
    if (d <= 0 || u < 0 || u > 1) return false;
    *t = d;
    return true;
  }
  double uniform() {
    s_ ^= s_ << 13;
    s_ ^= s_ >> 7;
    s_ ^= s_ << 17;
    return static_cast<double>(s_ >> 11) / 9007199254740992.0;
  }
  std::uint64_t s_;
  bool in_jump_ = false;
};

}  // namespace testsonar
}  // namespace slam
}  // namespace rover

#endif
