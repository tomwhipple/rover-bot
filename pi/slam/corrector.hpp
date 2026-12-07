// pi/slam/corrector.hpp: the station corrector (docs/slam.md, "staying right"): the stations' poses as a graph, new
// stations matched against the old ones, the graph solved, and what changed told to whoever draws the map.
//
// WHAT IT KEEPS. Per station: its features (a StationRec: keyframes with their ORB descriptors and attitudes, and the sonar
// sweep), the pose the odometry gave it in the ODOMETRY frame (continuous, never corrected) and the pose the graph now says in
// the MAP frame. The odometry frame is what the filter runs in; the map frame is what the map is drawn in.
//
//   map_pose = C o odom_pose,   C the correction: the corrected pose of the newest station composed with the inverse of its
//   odometry pose. Until the next correction a pose between stations is the odometry's, moved by C. A correction changes C
//   (a small jump of map_pose; odom_pose does not jump), and every station whose map pose moved is in `moved`, so that the grid
//   can be redrawn from their stored sweeps (the mapper's job) and the bus told (`map/stations`, the pose message's correction flag).
//
// WHAT A NEW STATION DOES (add_station). An odometry edge from the station before it; the candidates among the older stations
// (their graph poses within near_m plus three standard deviations, the cheap screen over their strongest features, the best few);
// the full match of each (`match_pair`: matches, two-view geometry, the sonar veto); an accepted match becomes an edge with its
// standard deviations multiplied by `sigma_inflate` (the synthetic rooms of test_match_geometry say the claimed sd is optimistic
// by about 1.5), its direction dropped when the pair is heading-only (weak parallax, the near-planar case) or when the pair is
// only a few centimetres from where the graph puts it; then one robust solve (pose_graph.hpp: Cauchy kernel, wrong edges
// switched off in rounds). Nothing is moved when no edge was added.
//
// The matcher is a function member so that a test, or a twin run with true poses, can stand in for it.
//
// Host code and the Pi's: it allocates (stations come a few a minute) and runs on the station worker's thread, never the core's.
#ifndef ROVER_SLAM_CORRECTOR_HPP
#define ROVER_SLAM_CORRECTOR_HPP

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <deque>
#include <functional>
#include <utility>
#include <vector>

#include "pose_graph.hpp"
#include "station_match.hpp"

namespace rover {
namespace slam {

struct CorrectorConfig {
  StationMatchParams match;
  graph::SolveOptions solve;
  bool screen = true;              // false (tests with a stand-in matcher): every station in reach is a candidate
  double sigma_inflate = 1.5;      // multiplies a match's heading and direction sd
  double min_baseline_m = 0.10;    // a match whose stations the graph puts closer than this keeps its heading only
  double moved_m = 0.03;           // a station that moved more than this (or moved_rad) is `moved`
  double moved_rad = 0.017;
  double odo_sd_floor_m = 0.02;    // the odometry edge's covariance never goes below this (a covariance of a leg made of two filter covariances can come out non-positive)
  double odo_sd_floor_rad = 0.005;
  // What a leg really costs, added to the filter's covariance (corrector.hpp add_station): per metre of path, per leg and per radian turned.
  double odo_m_per_m = 0.03, odo_rad_per_leg = 0.05, odo_rad_per_rad = 0.10;
};

struct Pose2 {
  double x = 0, y = 0, h = 0;
};

// c = a o b: the pose b (given in a's frame) in the frame a is in.
inline Pose2 compose(const Pose2& a, const Pose2& b) {
  const double c = std::cos(a.h), s = std::sin(a.h);
  return {a.x + c * b.x - s * b.y, a.y + s * b.x + c * b.y, geom::wrap(a.h + b.h)};
}

// a^-1 o b: b in a's frame.
inline Pose2 between(const Pose2& a, const Pose2& b) {
  const double c = std::cos(a.h), s = std::sin(a.h);
  const double dx = b.x - a.x, dy = b.y - a.y;
  return {c * dx + s * dy, -s * dx + c * dy, geom::wrap(b.h - a.h)};
}

struct CorrectionReport {
  int node = -1;                 // the new station's index
  int candidates = 0, matched = 0, refused = 0, edges_added = 0, edges_rejected = 0;
  const char* why = "";          // the first reason a candidate pair was refused (a static string)
  int agree_refused = 0;        // matches that passed and were dropped because another candidate disagreed with them (repeated structure)
  bool solved = false;
  double max_move_m = 0, max_turn_rad = 0;   // over all stations
  std::vector<int> moved;        // stations whose map pose changed by more than moved_m / moved_rad
  bool correction_changed = false;  // C changed: the pose message says "corrected" for a while
};

class Corrector {
 public:
  using MatchFn = std::function<PairMatch(const StationRec& a, const StationRec& b, bool has_odo, double odo_delta, double odo_dx, double odo_dy)>;

  explicit Corrector(const CorrectorConfig& cfg = CorrectorConfig()) : cfg_(cfg) { use_default_matcher(); }

  void set_matcher(MatchFn f) { match_ = std::move(f); }
  void use_default_matcher() {
    match_ = [this](const StationRec& a, const StationRec& b, bool has_odo, double d, double dx, double dy) {
      return match_pair(a, b, cfg_.match, &scratch_, has_odo, d, dx, dy);
    };
  }

  const CorrectorConfig& config() const { return cfg_; }
  std::size_t size() const { return entries_.size(); }
  const StationRec& rec(int i) const { return entries_[static_cast<std::size_t>(i)].rec; }
  Pose2 map_pose_of(int i) const {
    const graph::Node& n = graph_.nodes()[static_cast<std::size_t>(i)];
    return {n.x, n.y, n.h};
  }
  Pose2 odom_pose_of(int i) const { return entries_[static_cast<std::size_t>(i)].odom; }
  const graph::PoseGraph& graph() const { return graph_; }

  // The correction now: map_pose = correction() o odom_pose. The identity before the first station.
  Pose2 correction() const { return c_; }
  Pose2 to_map(const Pose2& odom) const { return compose(c_, odom); }

  // A station is complete. odom: its pose in the odometry frame; leg_cov: the covariance (x, y, heading, row-major) of the odometry
  // leg from the station before it, in that station's frame (ignored for the first). Returns what happened.
  CorrectionReport add_station(StationRec rec, const Pose2& odom, const double* leg_cov) {
    CorrectionReport rep;
    const int j = static_cast<int>(entries_.size());
    rep.node = j;
    Pose2 guess = odom;
    if (j > 0) {
      const Pose2 leg = between(entries_.back().odom, odom);
      guess = compose(map_pose_of(j - 1), leg);
    } else {
      guess = to_map(odom);
    }
    Entry e;
    e.rec = std::move(rec);
    e.odom = odom;
    entries_.push_back(std::move(e));
    graph_.add_node(guess.x, guess.y, guess.h, entries_.back().rec.id);
    if (j == 0) return rep;

    const Pose2 leg = between(entries_[static_cast<std::size_t>(j - 1)].odom, odom);
    double cov[9];
    for (int k = 0; k < 9; ++k) cov[k] = leg_cov != nullptr ? leg_cov[k] : 0.0;
    cov[0] = std::max(cov[0], cfg_.odo_sd_floor_m * cfg_.odo_sd_floor_m);
    cov[4] = std::max(cov[4], cfg_.odo_sd_floor_m * cfg_.odo_sd_floor_m);
    cov[8] = std::max(cov[8], cfg_.odo_sd_floor_rad * cfg_.odo_sd_floor_rad);
    {  // the filter's own covariance is overconfident about a leg (the twin, with its gyro: heading 6 to 25 degrees off at stations that
       // the filter put at 0.2 to 4 degrees sd): the edge says what the legs really cost, a share of the path and of the turn
      const double len = std::hypot(leg.x, leg.y);
      cov[0] += cfg_.odo_m_per_m * cfg_.odo_m_per_m * len * len;
      cov[4] += cfg_.odo_m_per_m * cfg_.odo_m_per_m * len * len;
      cov[8] += cfg_.odo_rad_per_leg * cfg_.odo_rad_per_leg + cfg_.odo_rad_per_rad * cfg_.odo_rad_per_rad * leg.h * leg.h;
    }
    for (int k = 0; k < 9; ++k) entries_.back().leg_cov[k] = cov[k];
    graph_.add_odometry(j - 1, j, leg.x, leg.y, leg.h, cov);

    // the candidates: near the graph's idea of where the new station is, by the cheap screen
    struct Cand {
      int i;
      int score;
    };
    std::vector<Cand> cands;
    const Pose2 here = map_pose_of(j);
    const double reach = cfg_.match.near_m + 3.0 * std::sqrt(std::max(cov[0], cov[4])) * std::sqrt(static_cast<double>(j));
    for (int i = 0; i < j; ++i) {
      const Pose2 there = map_pose_of(i);
      if (std::hypot(there.x - here.x, there.y - here.y) > reach) continue;
      const int sc = cfg_.screen ? screen_score(entries_[static_cast<std::size_t>(i)].rec, entries_[static_cast<std::size_t>(j)].rec, cfg_.match, &scratch_)
                                 : cfg_.match.screen_min;
      if (sc >= cfg_.match.screen_min) cands.push_back({i, sc});
    }
    std::sort(cands.begin(), cands.end(), [](const Cand& a, const Cand& b) { return a.score > b.score; });
    if (static_cast<int>(cands.size()) > cfg_.match.max_candidates) cands.resize(static_cast<std::size_t>(cfg_.match.max_candidates));
    rep.candidates = static_cast<int>(cands.size());

    struct Acc {
      int i;
      Pose2 rel;
      PairMatch pm;
      Pose2 implied;       // the new station as this match puts it, in the graph's frame
      bool has_pos;
      bool keep = true;
    };
    std::vector<Acc> acc;
    for (const Cand& c : cands) {
      const Pose2 rel = between(map_pose_of(c.i), map_pose_of(j));
      PairMatch pm = match_(entries_[static_cast<std::size_t>(c.i)].rec, entries_[static_cast<std::size_t>(j)].rec, true, rel.h, rel.x, rel.y);
      if (!pm.ok) {
        ++rep.refused;
        if (rep.why[0] == '\0') rep.why = pm.why;
        continue;
      }
      ++rep.matched;
      Acc a{c.i, rel, std::move(pm), Pose2(), false};
      const Pose2 gi = map_pose_of(c.i);
      a.implied.h = geom::wrap(gi.h + a.pm.tv.delta);
      // (a sonar-derived length is only used where the image geometry and the graph both say the stations are apart: the real pair
      // floor-02#0 / floor-03#0, 9 cm apart by the calibration board, got 1.45 m from a sweep comparison)
      if (a.pm.tv.translation && !a.pm.tv.heading_only && !a.pm.tv.rotation_only && a.pm.sweep.lambda > 0 && a.pm.sweep.length_decided &&
          std::hypot(rel.x, rel.y) >= cfg_.min_baseline_m) {
        const double cd = std::cos(a.pm.tv.delta), sd = std::sin(a.pm.tv.delta), h = cfg_.match.sweep.head_ahead_m;
        const Pose2 in_a{a.pm.sweep.lambda * std::cos(a.pm.tv.alpha) - (cd - 1.0) * h, a.pm.sweep.lambda * std::sin(a.pm.tv.alpha) - sd * h, 0};
        const Pose2 g = compose(gi, in_a);
        a.implied.x = g.x;
        a.implied.y = g.y;
        a.has_pos = true;
      }
      acc.push_back(std::move(a));
    }
    // Repeated structure: matches that both pass and put the new station in different places refuse each other (two posters alike on
    // different walls each match the other's wall). Both go; an honest second look at the place comes with the next station.
    for (std::size_t p = 0; p < acc.size(); ++p)
      for (std::size_t q = p + 1; q < acc.size(); ++q) {
        const bool far = acc[p].has_pos && acc[q].has_pos && std::hypot(acc[p].implied.x - acc[q].implied.x, acc[p].implied.y - acc[q].implied.y) > cfg_.match.agree_m;
        const bool turned = std::fabs(geom::wrap(acc[p].implied.h - acc[q].implied.h)) > cfg_.match.agree_deg * 3.14159265358979323846 / 180.0;
        if (far || turned) acc[p].keep = acc[q].keep = false;
      }
    for (const Acc& a : acc) {
      if (!a.keep) {
        ++rep.agree_refused;
        continue;
      }
      const bool far_enough = std::hypot(a.rel.x, a.rel.y) >= cfg_.min_baseline_m;
      const bool dir = a.pm.tv.translation && !a.pm.tv.heading_only && !a.pm.tv.rotation_only && far_enough;
      graph_.add_match(a.i, j, a.pm.tv.delta, a.pm.tv.sd_delta * cfg_.sigma_inflate, dir, a.pm.tv.alpha, a.pm.tv.sd_alpha * cfg_.sigma_inflate,
                       static_cast<std::uint32_t>(a.i) << 16 | static_cast<std::uint32_t>(j));
      ++rep.edges_added;
    }
    if (rep.edges_added == 0) {
      // no match: the new station sits where the odometry put it (the node's guess); the correction is unchanged
      return rep;
    }
    const std::vector<graph::Node> before = graph_.nodes();
    const graph::SolveStats st = graph_.solve(cfg_.solve);
    rep.solved = st.ok;
    for (const graph::Edge& g : graph_.edges())
      if (g.kind == graph::Edge::kMatch && g.rejected) ++rep.edges_rejected;
    if (!st.ok) {
      graph_.nodes() = before;
      return rep;
    }
    for (std::size_t k = 0; k < before.size(); ++k) {
      const graph::Node& a = before[k];
      const graph::Node& b = graph_.nodes()[k];
      const double mv = std::hypot(b.x - a.x, b.y - a.y), tn = std::fabs(geom::wrap(b.h - a.h));
      rep.max_move_m = std::max(rep.max_move_m, mv);
      rep.max_turn_rad = std::max(rep.max_turn_rad, tn);
      if (mv > cfg_.moved_m || tn > cfg_.moved_rad) rep.moved.push_back(static_cast<int>(k));
    }
    const Pose2 old_c = c_;
    c_ = correction_from(map_pose_of(j), odom);
    rep.correction_changed = std::hypot(c_.x - old_c.x, c_.y - old_c.y) > 1e-4 || std::fabs(geom::wrap(c_.h - old_c.h)) > 1e-5;
    return rep;
  }

  // The leg that ended at station i (its covariance as the graph has it: floored), for saving.
  const double* leg_cov_of(int i) const { return entries_[static_cast<std::size_t>(i)].leg_cov; }

  // ---- a map that was saved (the keeper's revision): the graph as it was, node by node and edge by edge ----
  // A station as the saved map has it: its pose in the odometry frame (the one the odometry edges are in), its pose in the map frame,
  // the covariance of the leg from the station before (null for the first). The odometry edge is made as add_station makes it.
  void restore_station(StationRec rec, const Pose2& odom, const Pose2& map, const double* leg_cov) {
    const int j = static_cast<int>(entries_.size());
    Entry e;
    e.rec = std::move(rec);
    e.odom = odom;
    entries_.push_back(std::move(e));
    graph_.add_node(map.x, map.y, map.h, entries_.back().rec.id);
    if (j == 0) return;
    const Pose2 leg = between(entries_[static_cast<std::size_t>(j - 1)].odom, odom);
    double cov[9] = {0.0004, 0, 0, 0, 0.0004, 0, 0, 0, 0.000025};
    if (leg_cov != nullptr)
      for (int k = 0; k < 9; ++k) cov[k] = leg_cov[k];
    for (int k = 0; k < 9; ++k) entries_.back().leg_cov[k] = cov[k];
    graph_.add_odometry(j - 1, j, leg.x, leg.y, leg.h, cov);
  }
  void restore_match(int i, int j, double delta, double sd_delta, bool has_dir, double alpha, double sd_alpha, std::uint32_t tag) {
    graph_.add_match(i, j, delta, sd_delta, has_dir, alpha, sd_alpha, tag);
  }
  void restore_correction(const Pose2& c) { c_ = c; }

 private:
  struct Entry {
    StationRec rec;
    Pose2 odom;
    double leg_cov[9] = {0, 0, 0, 0, 0, 0, 0, 0, 0};
  };

  // C with C o odom = last
  static Pose2 correction_from(const Pose2& last, const Pose2& odom) {
    const double h = geom::wrap(last.h - odom.h);
    const double c = std::cos(h), s = std::sin(h);
    return {last.x - (c * odom.x - s * odom.y), last.y - (s * odom.x + c * odom.y), h};
  }

  CorrectorConfig cfg_;
  graph::PoseGraph graph_;
  std::deque<Entry> entries_;
  MatchScratch scratch_;
  MatchFn match_;
  Pose2 c_;
};

}  // namespace slam
}  // namespace rover

#endif  // ROVER_SLAM_CORRECTOR_HPP
