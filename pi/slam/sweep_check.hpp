// pi/slam/sweep_check.hpp: the sonar sweeps of two stations against each other, the independent check on a keyframe
// match (docs/slam.md, "Staying right: correction": "weak alone, useful to refuse a wrong keyframe match").
// Plain C++, no allocation after the constructors' vectors, nothing read from a clock.
//
// WHAT A SWEEP SAYS. Each sonar reading at pan p with range r says: nothing nearer than r anywhere in a cone of 30 degrees
// to each side of the sonar's axis (the axis is the pan direction turned axis_offset_deg left), and something at r
// somewhere on the arc (docs/slam.md, "What is around it: the map"). So a sweep from station A is a set of cones
// that each hold a free region and a sonar point at the arc's centre.
//
// THE CHECK. A keyframe match gives a heading change delta and the direction alpha of the move but not its length (the
// length is what odometry knows, loosely). For a length lambda the match places B's sweep in A's frame, and then:
//   - a point B saw (the centre of a reading's arc) that lies INSIDE A's free region (in A's cone, nearer than that
//     reading's range by more than margin_m) is a contradiction: A looked there and saw nothing nearer;
//   - a point B saw that lies on A's own arc (within support_m of A's range in an A cone) is support;
//   - the same the other way round (A's points against B's cones).
// A point counts only when some cone of the other sweep covers it (otherwise the other station did not look there). A
// point is a contradiction when more than half of the cones that cover it, and at least two, call it free: the sonar
// flips between objects in a cone (a nearer thin object is missed now and then), so one cone is not a verdict.
//   violation = contradictions / (contradictions + supports)  over both directions, pooled
// lambda is scanned between lo and hi and the length with the best (supports - 2 contradictions) is the one tested:
// the check asks "is there ANY length at which the two sweeps do not contradict each other", which is the most that
// two wide-beam sonar sweeps can be asked. It vetoes when even the best length has a violation above veto_violation
// with at least min_points points to judge, and it says "inconclusive" (no veto, no support) when fewer points than
// that overlap at all. The numbers (veto_violation, margin) were set on the twin's true poses and on wrong placements,
// docs/2026-12-06-station-matching.md.
#ifndef ROVER_SLAM_SWEEP_CHECK_HPP
#define ROVER_SLAM_SWEEP_CHECK_HPP

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <utility>
#include <vector>

#include "station.hpp"

namespace rover {
namespace slam {

struct SweepCheckParams {
  double head_ahead_m = 0.08;       // the pan axis ahead of the axle's middle (the station's pose)
  double sonar_ahead_m = 0.055;     // the sonar ahead of the pan axis along the pan direction
  double axis_offset_deg = 8.0;     // the sonar's axis left of the pan direction
  double cone_half_deg = 30.0;      // the beam's reach
  double cone_use_deg = 24.0;       // a point must be this far inside a cone to be judged by it (the edge is soft)
  double max_range_m = 3.0;         // readings at or beyond this are "no echo": they free the cone but give no point
  double min_range_m = 0.06;
  double margin_m = 0.20;           // free by more than this: a contradiction
  double support_m = 0.15;          // on the arc within this: support
  double veto_violation = 0.25;
  int min_points = 8;               // fewer judged points than this: inconclusive
  double lambda_lo = 0.05, lambda_hi = 6.0, lambda_step = 0.05;
  int max_readings = 120;           // a sweep is thinned to this many readings
  // Where the head really pointed when a reading was taken (station.hpp head_pan_at): State's pan after the lag, trailed by the head's
  // own time constant (0 = none). Without it a reading's direction is off by the rate times the lag: 3 degrees on the real head, 10 on the twin's.
  std::int64_t pan_lag_ns = 0, pan_tau_ns = 0;
  // The scan's preferred length is believed only when it beats every length 0.3 m or more away by this much (supported - 2 violated points).
  // On the twin's truth the right lengths had margins of 130 to 200 and the wrong ones 5 to 19; the real floor-02#0 / floor-03#0 pair
  // (0.09 m apart) preferred 1.45 m by 30: a wall's sweep fits at every shift along it (docs/2026-12-07-match-truth.md).
  double min_peak_margin = 60.0;
};

struct SweepReading {
  double ox = 0, oy = 0;  // the sonar's place, the station's body frame (x ahead, y left)
  double dx = 1, dy = 0;  // the axis direction (unit)
  double r = 0;           // metres; >= max_range_m: no echo
  bool echo = false;
};

class SweepSet {
 public:
  SweepSet() = default;
  SweepSet(const Station& st, const SweepCheckParams& p) { build(st, p); }

  void build(const Station& st, const SweepCheckParams& p) {
    rd_.clear();
    const std::size_t n = st.n_sweep;
    // Thin by taking every k-th sample that has a range: the head moves 62 degrees a second and State comes at 20 Hz,
    // so neighbours are 3 degrees apart and the cones overlap heavily.
    std::vector<std::size_t> idx;
    for (std::size_t i = 0; i < n; ++i)
      if (st.sweep[i].range_cm >= 0) idx.push_back(i);
    const std::size_t stride = std::max<std::size_t>(1, (idx.size() + static_cast<std::size_t>(p.max_readings) - 1) / static_cast<std::size_t>(p.max_readings));
    for (std::size_t k = 0; k < idx.size(); k += stride) {
      const SweepSample& s = st.sweep[idx[k]];
      double pan_deg = static_cast<double>(s.pan_deg);
      if (p.pan_lag_ns != 0 || p.pan_tau_ns != 0) {
        double hp = 0;
        if (head_pan_at(st, s.t_ns, p.pan_lag_ns, p.pan_tau_ns, &hp)) pan_deg = hp;
      }
      const double pan = pan_deg * kRad;
      const double r = static_cast<double>(s.range_cm) * 0.01;
      if (r < p.min_range_m) continue;
      SweepReading q;
      q.ox = p.head_ahead_m + p.sonar_ahead_m * std::cos(pan);
      q.oy = p.sonar_ahead_m * std::sin(pan);
      const double ax = pan + p.axis_offset_deg * kRad;
      q.dx = std::cos(ax);
      q.dy = std::sin(ax);
      q.r = r;
      q.echo = r < p.max_range_m;
      rd_.push_back(q);
    }
  }

  const std::vector<SweepReading>& readings() const { return rd_; }
  std::size_t size() const { return rd_.size(); }

  static constexpr double kRad = 3.14159265358979323846 / 180.0;

 private:
  std::vector<SweepReading> rd_;
};

struct SweepVerdict {
  bool conclusive = false;
  bool veto = false;
  int supported = 0, violated = 0;   // points, pooled over both directions, at the best length
  double violation = 0;              // violated / (supported + violated)
  double lambda = 0;                 // the best length, metres (the camera's move)
  int judged_at_best = 0;
  // How much better (supported - 2 x violated) the best length scored than any length 0.3 m or more away from it: small
  // means the sweeps do not pick a length (near-identical views, a symmetric room), and then a length from here is an
  // artefact of the scan, not a measurement.
  double peak_margin = 0;
  // The best length is a measurement (peak_margin >= SweepCheckParams::min_peak_margin) and not an artefact of the scan: callers that
  // want a length from the sonar use it only then. The veto does not depend on it.
  bool length_decided = false;
};

namespace sweep_detail {

struct Tally {
  int supported = 0, violated = 0;
};

// Points of `from` (placed into `into`'s frame by x' = c x - s y + tx, y' = s x + c y + ty) judged by the cones of `into`.
inline void judge(const SweepSet& from, const SweepSet& into, double c, double s, double tx, double ty, const SweepCheckParams& p, Tally* t) {
  const double cos_use = std::cos(p.cone_use_deg * SweepSet::kRad);
  for (const SweepReading& q : from.readings()) {
    if (!q.echo) continue;
    // The wall point is somewhere on the arc (the cone's edge to edge at range r), not on the axis: a flat wall seen
    // 30 degrees off the axis puts the axis point 15 % of r in front of the wall. So the reading is judged by five points
    // on the arc: violated only when every covered one is free in the other station's cones, supported when one is on
    // the other's surface.
    int arc_cover = 0, arc_free = 0, arc_on = 0;
    for (int a = -2; a <= 2; ++a) {
      const double ang = a * (p.cone_use_deg * 0.5) * SweepSet::kRad;
      const double ca = std::cos(ang), sa = std::sin(ang);
      const double ux = q.dx * ca - q.dy * sa, uy = q.dx * sa + q.dy * ca;
      const double hx = q.ox + q.r * ux, hy = q.oy + q.r * uy;
      const double X = c * hx - s * hy + tx, Y = s * hx + c * hy + ty;
      int cover = 0, free_n = 0, on_arc = 0;
      for (const SweepReading& k : into.readings()) {
        const double vx = X - k.ox, vy = Y - k.oy;
        const double dist = std::sqrt(vx * vx + vy * vy);
        if (dist < 0.05 || dist > p.max_range_m) continue;
        if ((vx * k.dx + vy * k.dy) < cos_use * dist) continue;  // outside this cone's used part
        ++cover;
        if (dist < k.r - p.margin_m) ++free_n;
        else if (std::fabs(dist - k.r) < p.support_m && k.echo) ++on_arc;
      }
      if (cover == 0) continue;
      ++arc_cover;
      if (free_n >= 2 && free_n * 2 > cover) ++arc_free;
      else if (on_arc >= 1 && free_n == 0) ++arc_on;
    }
    if (arc_on >= 1) ++t->supported;
    else if (arc_cover >= 2 && arc_free >= 2) ++t->violated;
  }
}

}  // namespace sweep_detail

// B's sweep against A's, for B at (heading change delta, camera move of length lambda in direction alpha, both in A's
// frame), the camera at (head_ahead, 0) of each station's body frame.
inline void sweep_tally(const SweepSet& A, const SweepSet& B, double delta, double alpha, double lambda, const SweepCheckParams& p, int* supported,
                        int* violated) {
  const double c = std::cos(delta), s = std::sin(delta);
  // B's origin in A's frame: t - (R(delta) - I) h, with t = lambda (cos alpha, sin alpha) the camera's move and h = (head_ahead, 0)
  const double tx = lambda * std::cos(alpha) - ((c - 1.0) * p.head_ahead_m);
  const double ty = lambda * std::sin(alpha) - (s * p.head_ahead_m);
  sweep_detail::Tally t;
  sweep_detail::judge(B, A, c, s, tx, ty, p, &t);
  // and A's points in B's frame: the inverse placement
  const double ix = -(c * tx + s * ty), iy = -(-s * tx + c * ty);
  sweep_detail::judge(A, B, c, -s, ix, iy, p, &t);
  *supported = t.supported;
  *violated = t.violated;
}

// Scans the length. `lo`/`hi` bound it (odometry's idea of the move, loosely); when `direction_known` is false the
// check is done at alpha only (callers with no direction use check_pose below).
inline SweepVerdict check_match(const SweepSet& A, const SweepSet& B, double delta, double alpha, double lo, double hi, const SweepCheckParams& p) {
  SweepVerdict v;
  lo = std::max(lo, p.lambda_lo);
  hi = std::min(hi, p.lambda_hi);
  double best_score = -1e18;
  std::vector<std::pair<double, double>> scan;  // (length, score) where enough points were judged
  const int n_lam = hi + 1e-9 >= lo ? static_cast<int>(std::floor((hi + 1e-9 - lo) / p.lambda_step)) + 1 : 0;
  for (int li = 0; li < n_lam; ++li) {
    const double lam = lo + li * p.lambda_step;
    int s = 0, w = 0;
    sweep_tally(A, B, delta, alpha, lam, p, &s, &w);
    const double score = s - 2.0 * w;
    if (s + w >= p.min_points) scan.emplace_back(lam, score);
    if (s + w >= p.min_points && score > best_score) {
      best_score = score;
      v.supported = s;
      v.violated = w;
      v.lambda = lam;
      v.judged_at_best = s + w;
    }
  }
  if (v.judged_at_best < p.min_points) return v;  // nothing overlaps enough at any length: inconclusive
  double rival = -1e18;
  for (const std::pair<double, double>& e : scan)
    if (std::fabs(e.first - v.lambda) >= 0.3 && e.second > rival) rival = e.second;
  v.peak_margin = rival > -1e17 ? best_score - rival : best_score;
  v.conclusive = true;
  v.violation = static_cast<double>(v.violated) / static_cast<double>(v.judged_at_best);
  v.veto = v.violation > p.veto_violation;
  v.length_decided = v.peak_margin >= p.min_peak_margin;
  return v;
}

// The same check at one known placement (a full relative pose, for the tests and the replay's truth runs):
// A's frame, B at (x, y, heading change delta).
inline SweepVerdict check_pose(const SweepSet& A, const SweepSet& B, double delta, double bx, double by, const SweepCheckParams& p) {
  SweepVerdict v;
  const double c = std::cos(delta), s = std::sin(delta);
  const double tx = bx, ty = by;
  sweep_detail::Tally t;
  sweep_detail::judge(B, A, c, s, tx, ty, p, &t);
  const double ix = -(c * tx + s * ty), iy = -(-s * tx + c * ty);
  sweep_detail::judge(A, B, c, -s, ix, iy, p, &t);
  v.supported = t.supported;
  v.violated = t.violated;
  v.judged_at_best = t.supported + t.violated;
  v.lambda = std::hypot(bx, by);
  if (v.judged_at_best < p.min_points) return v;
  v.conclusive = true;
  v.violation = static_cast<double>(v.violated) / static_cast<double>(v.judged_at_best);
  v.veto = v.violation > p.veto_violation;
  return v;
}

}  // namespace slam
}  // namespace rover

#endif  // ROVER_SLAM_SWEEP_CHECK_HPP
