// pi/slam/match_truth.hpp: the twin's truth log (sim/rover_twin.py --truth-log: boot_ns, sim_t, x, y, yaw, pan_deg, ...) and what
// it says about two stations: the true relative pose, to hold the matcher's answers against (docs/2026-12-07-match-truth.md).
// For slam-match's --truth and the tests; plain C++, reads one file.
#ifndef ROVER_SLAM_MATCH_TRUTH_HPP
#define ROVER_SLAM_MATCH_TRUTH_HPP

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <vector>

namespace rover {
namespace slam {

namespace twin {  // (map_score.hpp has a TruthRow of its own)

struct TruthRow {
  std::int64_t t_ns = 0;
  double x = 0, y = 0, yaw = 0, pan_deg = 0;
};

class TruthLog {
 public:
  // The header line is skipped; false when the file cannot be read or holds no rows.
  bool load(const std::string& path) {
    std::FILE* f = std::fopen(path.c_str(), "r");
    if (f == nullptr) return false;
    const bool ok = load_file(f);
    std::fclose(f);
    return ok;
  }

  bool load_file(std::FILE* f) {
    rows_.clear();
    char line[512];
    bool first = true;
    while (std::fgets(line, sizeof line, f) != nullptr) {
      if (first) {
        first = false;
        continue;
      }
      long long t = 0;
      double sim_t = 0, x = 0, y = 0, yaw = 0, pan = 0;
      if (std::sscanf(line, "%lld,%lf,%lf,%lf,%lf,%lf", &t, &sim_t, &x, &y, &yaw, &pan) != 6) continue;
      TruthRow r;
      r.t_ns = t;
      r.x = x;
      r.y = y;
      r.yaw = yaw;
      r.pan_deg = pan;
      rows_.push_back(r);
    }
    return !rows_.empty();
  }

  bool empty() const { return rows_.empty(); }

  // The row nearest to boot time t_ns, the pose and the pan interpolated between its neighbours.
  TruthRow at(std::int64_t t_ns) const {
    if (rows_.empty()) return TruthRow();
    const auto it = std::lower_bound(rows_.begin(), rows_.end(), t_ns, [](const TruthRow& r, std::int64_t t) { return r.t_ns < t; });
    if (it == rows_.begin()) return *it;
    if (it == rows_.end()) return rows_.back();
    const TruthRow& b = *it;
    const TruthRow& a = *(it - 1);
    const double span = static_cast<double>(b.t_ns - a.t_ns);
    const double f = span > 0 ? static_cast<double>(t_ns - a.t_ns) / span : 0.0;
    TruthRow r;
    r.t_ns = t_ns;
    r.x = a.x + (b.x - a.x) * f;
    r.y = a.y + (b.y - a.y) * f;
    r.yaw = a.yaw + (b.yaw - a.yaw) * f;
    r.pan_deg = a.pan_deg + (b.pan_deg - a.pan_deg) * f;
    return r;
  }

 private:
  std::vector<TruthRow> rows_;
};

// The true placement of station B in station A's frame: B's origin (x, y) and heading change, and the camera's move
// (the head's pan axis `head_ahead_m` ahead of the origin: t = disp + (R(delta) - I) h) as a length and a direction.
struct TruePair {
  double dx = 0, dy = 0, delta = 0;
  double cam_len = 0, cam_alpha = 0;
};

inline double wrap_pi(double a) {
  while (a > 3.14159265358979323846) a -= 2 * 3.14159265358979323846;
  while (a <= -3.14159265358979323846) a += 2 * 3.14159265358979323846;
  return a;
}

inline TruePair true_pair(const TruthRow& a, const TruthRow& b, double head_ahead_m) {
  TruePair p;
  const double c = std::cos(-a.yaw), s = std::sin(-a.yaw);
  const double ex = b.x - a.x, ey = b.y - a.y;
  p.dx = c * ex - s * ey;
  p.dy = s * ex + c * ey;
  p.delta = wrap_pi(b.yaw - a.yaw);
  const double cd = std::cos(p.delta), sd = std::sin(p.delta);
  const double tx = p.dx + (cd - 1.0) * head_ahead_m, ty = p.dy + sd * head_ahead_m;
  p.cam_len = std::hypot(tx, ty);
  p.cam_alpha = std::atan2(ty, tx);
  return p;
}

}  // namespace twin
}  // namespace slam
}  // namespace rover

#endif  // ROVER_SLAM_MATCH_TRUTH_HPP
