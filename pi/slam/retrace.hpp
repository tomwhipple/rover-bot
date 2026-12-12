// pi/slam/retrace.hpp: the way home as the path the rover drove, backwards (rover-bot#149, docs/2026-12-12-go-home-retrace.md).
//
// The trail (trail.hpp) is the rover's own driven path: kept poses 5 cm / 5 degrees apart, a segment start where the estimate was corrected
// (a jump) and where it began. Floor the rover drove over is floor, whatever the floor model says of it now, so Go home follows that path
// back toward the map's origin instead of planning a way over the map's cells. This header is the geometry and nothing else: it copies the
// trail once (load), and plan() makes ONE plan per go-home run (and per rejoin): no input, no output, no locks, no exceptions, every array
// a member of fixed size (the owner of a Retrace allocates it once, with the Explorer; nothing is allocated by plan()).
//
// THE GRAPH. The trail's kept points are the nodes. Two nodes are joined when they are consecutive and the second does not start a segment
// (so a jump breaks the path there), and when they lie within `corridor_m` of each other whatever their places in the trail are. The second
// kind is what skips a loop (where the path passes within the corridor of an earlier part of itself, the shortest way jumps to the earlier
// part) and what bridges a jump whose two sides are within the corridor of each other in the current frame. An edge costs its length.
//
// THE STAGING POINT. Among the nodes the start can reach, the one whose distance from the marker is nearest the staging distance, from
// within [stage_min_m, stage_max_m] (where the detector finds the marker), with a clear line of sight to it (the caller's `sees`), and not
// near a point the run gave up (`bad`). The rover left home along the trail, so its first metre qualifies almost always.
//
// THE LEGS. The shortest path over the graph from the node nearest the rover to the staging node is thinned to waypoints: from each
// anchor, the farthest later node of the path that is within leg_max_m and whose straight line from the anchor stays within corridor_m of
// the driven path (corners are cut only where the straight line is inside the driven corridor).
#ifndef ROVER_SLAM_RETRACE_HPP
#define ROVER_SLAM_RETRACE_HPP

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>

#include "trail.hpp"

namespace rover {
namespace slam {

struct RetraceParams {
  double corridor_m = 0.10;    // a place within this of the driven path is on it (the body's half width)
  double leg_max_m = 1.0;      // a leg is no longer than this
  double join_m = 0.60;        // the rover is on the path when the nearest trail point is within this
  double stage_m = 0.85;       // the staging point is this far from the marker, or as near that as the path has
  double stage_min_m = 0.62;   // ... and never nearer than this nor farther than the next (the range the detector finds the marker in)
  double stage_max_m = 1.30;
  double bad_r_m = 0.30;       // a staging point near one the run gave up is not taken
};

enum class RetraceStatus : std::uint8_t {
  kOk,
  kNoTrail,    // fewer than two points
  kNotOnPath,  // the nearest trail point is farther than join_m
  kNoStage,    // no point of the driven path the rover can follow to is in range of the marker with a clear line of sight
  kTooLong     // more waypoints than the plan holds
};

template <std::size_t N, std::size_t W = 384>
class Retrace {
 public:
  static constexpr std::size_t kNodes = N;
  static constexpr std::size_t kWaypoints = W;

  // Copies the trail (the one piece of work that depends on its size: O(N)).
  void load(const Trail<N>& t) {
    n_ = t.size();
    for (std::size_t i = 0; i < n_; ++i) {
      x_[i] = t[i].x_m;
      y_[i] = t[i].y_m;
      brk_[i] = (t[i].flags & kTrailSegmentStart) != 0 ? 1 : 0;
    }
  }
  std::size_t nodes() const { return n_; }

  // `sees(x, y)`: true when the marker can be seen from there (a template parameter: no std::function, no allocation).
  template <class Sees>
  RetraceStatus plan(double px, double py, double mx, double my, const RetraceParams& p, const Sees& sees, const double* bad_x, const double* bad_y,
                     std::size_t n_bad) {
    nway_ = 0;
    path_m_ = 0;
    stage_ok_ = false;
    if (n_ < 2) return RetraceStatus::kNoTrail;
    // The start: the trail point nearest the rover.
    std::size_t s = 0;
    double best = 1e18;
    for (std::size_t i = 0; i < n_; ++i) {
      const double d = d2(x_[i], y_[i], px, py);
      if (d < best) {
        best = d;
        s = i;
      }
    }
    start_gap_m_ = std::sqrt(best);
    if (start_gap_m_ > p.join_m) return RetraceStatus::kNotOnPath;
    dijkstra(s, p.corridor_m);
    // The staging point.
    // (done_ is reused here: 1 = a point the staging pose may be; the nearest to the staging distance wins, and of those within 3 cm of it the one
    // the shortest way from the rover)
    double t_score = 1e18;
    for (std::size_t i = 0; i < n_; ++i) {
      done_[i] = 0;
      if (!(dist_[i] < kInf)) continue;
      const double dm = std::sqrt(d2(x_[i], y_[i], mx, my));
      if (dm < p.stage_min_m || dm > p.stage_max_m) continue;
      bool bad = false;
      for (std::size_t k = 0; k < n_bad; ++k)
        if (d2(x_[i], y_[i], bad_x[k], bad_y[k]) <= p.bad_r_m * p.bad_r_m) bad = true;
      if (bad || !sees(static_cast<double>(x_[i]), static_cast<double>(y_[i]))) continue;
      done_[i] = 1;
      t_score = std::fmin(t_score, std::fabs(dm - p.stage_m));
    }
    std::size_t t = n_;
    for (std::size_t i = 0; i < n_; ++i) {
      if (done_[i] == 0) continue;
      if (std::fabs(std::sqrt(d2(x_[i], y_[i], mx, my)) - p.stage_m) > t_score + 0.03) continue;
      if (t == n_ || dist_[i] < dist_[t]) t = i;
    }
    if (t == n_) return RetraceStatus::kNoStage;
    stage_dist_m_ = std::sqrt(d2(x_[t], y_[t], mx, my));
    stage_ok_ = true;
    stage_x_ = x_[t];
    stage_y_ = y_[t];
    path_m_ = dist_[t];
    // The path, start first.
    std::size_t len = 0;
    for (std::size_t i = t;; i = prev_[i]) {
      order_[len++] = static_cast<std::uint16_t>(i);
      if (i == s) break;
    }
    for (std::size_t a = 0, b = len - 1; a < b; ++a, --b) {
      const std::uint16_t tmp = order_[a];
      order_[a] = order_[b];
      order_[b] = tmp;
    }
    // The waypoints.
    wx_[0] = x_[order_[0]];
    wy_[0] = y_[order_[0]];
    nway_ = 1;
    std::size_t a = 0;
    while (a + 1 < len) {
      if (nway_ >= W) {
        nway_ = 0;
        return RetraceStatus::kTooLong;
      }
      // the farthest candidate: within leg_max_m of the anchor by the straight line and 2 leg_max_m by the path
      std::size_t kmax = a + 1;
      double arc = 0;
      for (std::size_t k = a + 1; k < len; ++k) {
        arc += std::sqrt(d2(x_[order_[k - 1]], y_[order_[k - 1]], x_[order_[k]], y_[order_[k]]));
        if (arc > 2.0 * p.leg_max_m) break;
        if (std::sqrt(d2(x_[order_[a]], y_[order_[a]], x_[order_[k]], y_[order_[k]])) <= p.leg_max_m) kmax = k;
      }
      std::size_t pick = a + 1;
      for (std::size_t k = kmax; k > a + 1; --k) {
        if (in_corridor(x_[order_[a]], y_[order_[a]], x_[order_[k]], y_[order_[k]], p.corridor_m)) {
          pick = k;
          break;
        }
      }
      wx_[nway_] = x_[order_[pick]];
      wy_[nway_] = y_[order_[pick]];
      ++nway_;
      a = pick;
    }
    return RetraceStatus::kOk;
  }

  // ---- the plan ----
  std::size_t waypoints() const { return nway_; }
  double wx(std::size_t i) const { return static_cast<double>(wx_[i]); }
  double wy(std::size_t i) const { return static_cast<double>(wy_[i]); }
  bool has_stage() const { return stage_ok_; }
  double stage_x() const { return static_cast<double>(stage_x_); }
  double stage_y() const { return static_cast<double>(stage_y_); }
  double stage_dist_m() const { return stage_dist_m_; }  // from the marker
  double path_m() const { return path_m_; }              // along the graph's shortest path, start to staging point
  double start_gap_m() const { return start_gap_m_; }    // the rover to the nearest trail point at the plan

  // The distance from a place to the nearest driven path (a trail edge; an isolated point counts as itself).
  double gap_to_path(double x, double y) const {
    double best = 1e18;
    for (std::size_t i = 0; i < n_; ++i) best = std::fmin(best, edge_d2(i, static_cast<float>(x), static_cast<float>(y)));
    return std::sqrt(best);
  }
  // True when the straight line from A to B stays within `corridor_m` of the driven path, sampled every 4 cm.
  bool in_corridor(double ax, double ay, double bx, double by, double corridor_m) const {
    const double len = std::sqrt(d2(ax, ay, bx, by));
    const int steps = static_cast<int>(std::ceil(len / 0.04));
    const double c2 = corridor_m * corridor_m;
    for (int k = 0; k <= steps; ++k) {
      const double f = steps > 0 ? static_cast<double>(k) / steps : 0.0;
      const float sx = static_cast<float>(ax + (bx - ax) * f), sy = static_cast<float>(ay + (by - ay) * f);
      bool near = false;
      for (std::size_t i = 0; i < n_ && !near; ++i) near = edge_d2(i, sx, sy) <= c2;
      if (!near) return false;
    }
    return true;
  }

 private:
  static constexpr float kInf = 1e30f;

  static double d2(double ax, double ay, double bx, double by) {
    const double dx = ax - bx, dy = ay - by;
    return dx * dx + dy * dy;
  }

  // The squared distance from (sx, sy) to the edge that ends at node i (its previous node to it), or to the point itself when it starts a segment.
  double edge_d2(std::size_t i, float sx, float sy) const {
    if (i == 0 || brk_[i] != 0) return d2(x_[i], y_[i], sx, sy);
    const double ax = x_[i - 1], ay = y_[i - 1], bx = x_[i], by = y_[i];
    const double ex = bx - ax, ey = by - ay;
    const double l2 = ex * ex + ey * ey;
    double u = l2 > 0 ? ((sx - ax) * ex + (sy - ay) * ey) / l2 : 0.0;
    u = u < 0 ? 0 : (u > 1 ? 1 : u);
    return d2(ax + u * ex, ay + u * ey, sx, sy);
  }

  // Shortest distances from node s over the graph (consecutive points that are not a segment start, and any two within the corridor): O(n^2), once.
  void dijkstra(std::size_t s, double link_m) {
    const float link2 = static_cast<float>(link_m * link_m);
    for (std::size_t i = 0; i < n_; ++i) {
      dist_[i] = kInf;
      done_[i] = 0;
      prev_[i] = 0;
    }
    dist_[s] = 0;
    for (std::size_t it = 0; it < n_; ++it) {
      std::size_t u = n_;
      float best = kInf;
      for (std::size_t i = 0; i < n_; ++i)
        if (done_[i] == 0 && dist_[i] < best) {
          best = dist_[i];
          u = i;
        }
      if (u == n_) break;
      done_[u] = 1;
      for (std::size_t v = 0; v < n_; ++v) {
        if (done_[v] != 0 || v == u) continue;
        const bool next = (v == u + 1 && brk_[v] == 0) || (u == v + 1 && brk_[u] == 0);
        const float dx = x_[u] - x_[v], dy = y_[u] - y_[v];
        const float q = dx * dx + dy * dy;
        if (!next && q > link2) continue;
        const float nd = best + std::sqrt(q);
        if (nd < dist_[v]) {
          dist_[v] = nd;
          prev_[v] = static_cast<std::uint16_t>(u);
        }
      }
    }
  }

  std::array<float, N> x_{}, y_{}, dist_{};
  std::array<std::uint8_t, N> brk_{}, done_{};
  std::array<std::uint16_t, N> prev_{}, order_{};
  std::array<float, W> wx_{}, wy_{};
  std::size_t n_ = 0, nway_ = 0;
  bool stage_ok_ = false;
  float stage_x_ = 0, stage_y_ = 0;
  double stage_dist_m_ = 0, path_m_ = 0, start_gap_m_ = 0;
};

}  // namespace slam
}  // namespace rover

#endif  // ROVER_SLAM_RETRACE_HPP
