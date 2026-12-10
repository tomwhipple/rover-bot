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

#include "odometry.hpp"
#include "pose_graph.hpp"
#include "station_match.hpp"

namespace rover {
namespace slam {

// The gate on using an accepted match as a FIX of the pose (and of the filter's covariance): docs/2026-12-08-pose-corrections.md says where each number
// comes from. enabled = false: no fixes, no near edges, the corrector as it was.
struct FixGateConfig {
  bool enabled = false;
  // With the fixes on, ONLY a match that passes the gate reaches the graph (the near edge): the twin's camera-only runs took 93 matches with a
  // direction, 26 of 119 accepted pairs had a heading 3 to 20 degrees wrong, and the map-frame pose error at the end of a run rose from 0.22 to 0.35 m.
  bool only = true;
  bool act = true;              // false (shadow): the gate is evaluated and traced, nothing is used
  int min_inliers = 120;         // real accepted heading-only pairs: 72 to 368 inliers
  int min_cells = 30;             // distinct 81-pixel cells holding an inlier
  int min_kf_pairs = 2;           // keyframe pairs with at least 10 inliers each: a second, different pair of views must agree
  double min_az_span_deg = 60.0;  // the inliers' azimuth span (the matcher's own floor is 60; the twin's +-45 deg sweep gives 62 to 96)
  double head_k = 3.0, head_floor_deg = 4.0;  // the match's heading against the gyro's: within k sd (the match's and the legs'), at least this
  double near_sd_m = 0.15;        // a heading-only match: the cameras within this per axis (1 sd); the real pairs' baselines were 0.003 to 0.128 m
  double nis_gate = 11.8;         // the place against the odometry's idea of it, chi-square (2 dof) at 99.7 %
};

// The home marker's sighting as a statement about the station made at the stop where it was held (home_fix.hpp): the rigid transform T of the map
// frame that puts the rover where the triangle says (T(pose) = implied pose, the triangle at (0, 0), its point along +x), and how well. The new
// station's graph pose is where the graph has it BEFORE the solve; T of that is where the sighting says it is: a Prior on the node
// (pose_graph.hpp), so that the graph's correction and the home fix are ONE move of the frame, never two (docs/2026-12-10-landmark-matching-real.md).
struct HomeAnchor {
  double turn = 0, tx = 0, ty = 0;   // T(p) = R(turn) p + (tx, ty)
  bool heading = false;              // the sighting read the triangle's point: T's turn is a measurement
  double sd_m = 0.1;                 // of the implied place
  double sd_h = 0.05;                // of the implied heading, rad (used when `heading`)
  bool on_odom = false;              // T is of the odometry frame itself (a SHADOW corrector, whose own correction was never applied), not of the corrected one
  std::int64_t t_ns = 0;             // when the sighting was held (the keeper drops a stale one)
  std::uint32_t tag = 0;
};

struct CorrectorConfig {
  StationMatchParams match;
  double anchor_min_sd_m = 0.05;    // the least a sighting is believed to, whatever its finds' scatter (the truth from the real triangle is good to 0.05 to 0.15)
  double anchor_min_sd_rad = 0.035;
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
  FixGateConfig fix;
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

// One candidate pair as the matcher and the gate saw it (the trace, docs/2026-12-08-pose-corrections.md): the graph's own relative pose of the
// stations (j in i's frame) when the pair was matched, what the matcher said, and what the gate made of it.
struct PairLog {
  int i = 0;
  double rel_x = 0, rel_y = 0, rel_h = 0;
  bool ok = false;
  const char* why = "";
  double delta = 0, sd_delta = 0, alpha = 0, sd_alpha = 0;
  bool translation = false, heading_only = false, rotation_only = false;
  int inliers = 0, matches = 0, cells = 0, second_inliers = 0, kf_pairs = 0, raw = 0, unique = 0;
  double az_span_deg = 0, rot_fraction = 0;
  bool sweep_conclusive = false, sweep_veto = false;
  // the gate (corrector.hpp FixGate): 1 = used as a fix, 0 = not; the reason when not
  int fix = 0;
  const char* fix_why = "";
  double gate_head_dev = 0, gate_nis = 0;
};

struct CorrectionReport {
  std::vector<PairLog> pairs;    // every candidate pair of this station, in order
  int node = -1;                 // the new station's index
  int candidates = 0, matched = 0, refused = 0, edges_added = 0, edges_rejected = 0;
  const char* why = "";          // the first reason a candidate pair was refused (a static string)
  int agree_refused = 0;        // matches that passed and were dropped because another candidate disagreed with them (repeated structure)
  bool solved = false;
  double max_move_m = 0, max_turn_rad = 0;   // over all stations
  bool have_fix = false;         // a pair passed the fix gate and its near edge was kept by the graph: `fix` is for the filter (odometry.hpp apply_fix)
  PoseFix fix;
  int fix_pair = -1;             // its index in `pairs`
  std::vector<int> moved;        // stations whose map pose changed by more than moved_m / moved_rad
  bool correction_changed = false;  // C changed: the pose message says "corrected" for a while
  // The home marker's anchor (add_station's `anchor`): put on this station's node (anchored), how far the graph's solve left the node from it (anchor_chi, in sd),
  // how far the sighting asked the node to move (anchor_move_m), and the new match edges the solve rejected or outweighed (their weight under 0.3: the anchor held).
  bool anchored = false;
  double anchor_chi = 0, anchor_move_m = 0;
  int new_edges_rejected = 0;
  bool anchor_ignored = false;   // an anchor came with the first station: the map's frame is that station's, it holds nothing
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
  CorrectionReport add_station(StationRec rec, const Pose2& odom, const double* leg_cov, const HomeAnchor* anchor = nullptr) {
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
    e.pvar = std::max(rec.cov[0], rec.cov[4]);
    e.hvar = rec.cov[8];
    e.rec = std::move(rec);
    e.odom = odom;
    entries_.push_back(std::move(e));
    graph_.add_node(guess.x, guess.y, guess.h, entries_.back().rec.id);
    if (j == 0) {
      rep.anchor_ignored = anchor != nullptr;
      return rep;
    }
    int anchor_prior = -1;
    if (anchor != nullptr) {  // the sighting: where T puts this station, from where the graph has it now
      const double c = std::cos(anchor->turn), s = std::sin(anchor->turn);
      graph::Prior p;
      p.node = j;
      const Pose2 base = anchor->on_odom ? odom : guess;
      p.x = c * base.x - s * base.y + anchor->tx;
      p.y = s * base.x + c * base.y + anchor->ty;
      p.h = geom::wrap(base.h + anchor->turn);
      p.sd_m = std::max(anchor->sd_m, cfg_.anchor_min_sd_m);
      p.has_h = anchor->heading;
      p.sd_h = std::max(anchor->sd_h, cfg_.anchor_min_sd_rad);
      p.tag = anchor->tag;
      anchor_prior = graph_.add_prior(p);
      rep.anchored = true;
      rep.anchor_move_m = std::hypot(p.x - guess.x, p.y - guess.y);  // (from where the graph has it: for a shadow, from where C would have it)
    }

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
      int log = -1;        // its index in rep.pairs
      bool fix = false;    // passed the fix gate: the graph gets a near edge, the filter a fix
      int edge = -1;       // the graph edge made for it
      double inno_x = 0, inno_y = 0, inno_h = 0;  // what the match moves station j by, in the map frame (pre-solve), heading in rad
    };
    const Pose2 c_before = c_;
    std::vector<Acc> acc;
    for (const Cand& c : cands) {
      const Pose2 rel = between(map_pose_of(c.i), map_pose_of(j));
      PairMatch pm = match_(entries_[static_cast<std::size_t>(c.i)].rec, entries_[static_cast<std::size_t>(j)].rec, true, rel.h, rel.x, rel.y);
      {
        PairLog pl;
        pl.i = c.i;
        pl.rel_x = rel.x;
        pl.rel_y = rel.y;
        pl.rel_h = rel.h;
        pl.ok = pm.ok;
        pl.why = pm.why;
        pl.delta = pm.tv.delta;
        pl.sd_delta = pm.tv.sd_delta;
        pl.alpha = pm.tv.alpha;
        pl.sd_alpha = pm.tv.sd_alpha;
        pl.translation = pm.tv.translation;
        pl.heading_only = pm.tv.heading_only;
        pl.rotation_only = pm.tv.rotation_only;
        pl.inliers = pm.tv.n_inliers;
        pl.matches = pm.tv.n_matches;
        pl.cells = pm.inlier_cells;
        pl.second_inliers = pm.tv.second_inliers;
        pl.raw = pm.raw_matches;
        pl.unique = pm.unique_matches;
        pl.az_span_deg = pm.tv.az_span_deg;
        pl.rot_fraction = pm.tv.rot_fraction;
        pl.sweep_conclusive = pm.sweep.conclusive;
        pl.sweep_veto = pm.sweep.veto;
        for (const PairMatch::Used& u : pm.used)
          if (u.inliers >= 10) ++pl.kf_pairs;
        rep.pairs.push_back(pl);
      }
      if (!pm.ok) {
        ++rep.refused;
        if (rep.why[0] == '\0') rep.why = pm.why;
        continue;
      }
      ++rep.matched;
      Acc a{c.i, rel, std::move(pm), Pose2(), false};
      a.log = static_cast<int>(rep.pairs.size()) - 1;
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
    for (Acc& a : acc) {
      if (!a.keep) {
        ++rep.agree_refused;
        if (a.log >= 0) rep.pairs[static_cast<std::size_t>(a.log)].fix_why = "repeated structure";
        continue;
      }
      const bool far_enough = std::hypot(a.rel.x, a.rel.y) >= cfg_.min_baseline_m;
      const bool dir = a.pm.tv.translation && !a.pm.tv.heading_only && !a.pm.tv.rotation_only && far_enough;
      // The fix gate (FixGateConfig): a heading-only match is a statement that the stations are the same place; believed only when the picture is
      // rich enough, the heading agrees with the gyro's, and the place is where the filter's own covariance allows.
      a.fix = false;
      if (cfg_.fix.enabled && a.log >= 0) {
        PairLog& pl = rep.pairs[static_cast<std::size_t>(a.log)];
        pl.fix_why = fix_gate(a.i, j, a.rel, a.pm, &pl.gate_head_dev, &pl.gate_nis);
        const bool passes = pl.fix_why[0] == '\0';
        a.fix = passes && cfg_.fix.act;
        pl.fix = passes ? (cfg_.fix.act ? 1 : 2) : 0;  // 2: would pass, the gate only watching (shadow mode: the trace and the evidence)
        if (a.fix) {
          const Pose2 gi = map_pose_of(a.i), gj = map_pose_of(j);
          const double hh = cfg_.solve.head_ahead_m;
          const double cix = gi.x + std::cos(gi.h) * hh, ciy = gi.y + std::sin(gi.h) * hh;
          const double cjx = gj.x + std::cos(gj.h) * hh, cjy = gj.y + std::sin(gj.h) * hh;
          a.inno_x = cix - cjx;
          a.inno_y = ciy - cjy;
          a.inno_h = geom::wrap(gi.h + a.pm.tv.delta - gj.h);
        }
      }
      if (cfg_.fix.enabled && cfg_.fix.act && cfg_.fix.only && !a.fix) {  // fixes only: a match that did not pass the gate does not touch the map either
        ++rep.agree_refused;
        continue;
      }
      a.edge = graph_.add_match(a.i, j, a.pm.tv.delta, a.pm.tv.sd_delta * cfg_.sigma_inflate, a.fix ? false : dir, a.pm.tv.alpha, a.pm.tv.sd_alpha * cfg_.sigma_inflate,
                                static_cast<std::uint32_t>(a.i) << 16 | static_cast<std::uint32_t>(j), a.fix ? cfg_.fix.near_sd_m : 0.0);
      ++rep.edges_added;
    }
    if (rep.edges_added == 0 && !rep.anchored) {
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
    for (const Acc& a : acc)
      if (a.edge >= 0 && graph_.edges()[static_cast<std::size_t>(a.edge)].rejected) ++rep.new_edges_rejected;
    if (anchor_prior >= 0) rep.anchor_chi = graph_.prior_chi(anchor_prior);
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
    {  // the fix for the filter: the best passing match whose near edge the graph kept
      int best = -1;
      for (std::size_t k = 0; k < acc.size(); ++k) {
        const Acc& a = acc[k];
        if (!a.fix || a.edge < 0) continue;
        if (graph_.edges()[static_cast<std::size_t>(a.edge)].rejected) {
          rep.pairs[static_cast<std::size_t>(a.log)].fix = 0;
          rep.pairs[static_cast<std::size_t>(a.log)].fix_why = "rejected by the graph";
          continue;
        }
        if (best < 0 || entries_[static_cast<std::size_t>(a.i)].pvar < entries_[static_cast<std::size_t>(acc[static_cast<std::size_t>(best)].i)].pvar) best = static_cast<int>(k);
      }
      if (best >= 0) {
        const Acc& a = acc[static_cast<std::size_t>(best)];
        const Entry& ei = entries_[static_cast<std::size_t>(a.i)];
        const double ch = std::cos(-c_before.h), sh = std::sin(-c_before.h);
        const double dx = ch * a.inno_x - sh * a.inno_y, dy = sh * a.inno_x + ch * a.inno_y;  // map -> odometry axes
        const double vp = cfg_.fix.near_sd_m * cfg_.fix.near_sd_m + ei.pvar;
        const double sdh = a.pm.tv.sd_delta * cfg_.sigma_inflate;
        const double vh = sdh * sdh + ei.hvar;
        PoseFix& f = rep.fix;
        f = PoseFix();
        f.n = 3;
        f.rows[0].ax = 1;
        f.rows[0].innov = dx;
        f.rows[0].var = vp;
        f.rows[1].ay = 1;
        f.rows[1].innov = dy;
        f.rows[1].var = vp;
        f.rows[2].ah = 1;
        f.rows[2].innov = a.inno_h;
        f.rows[2].var = vh;
        const Entry& ej = entries_.back();
        for (int k = 0; k < 9; ++k) f.cov_then[k] = ej.rec.cov[k];
        f.have_then = true;
        f.station = ej.rec.id;
        f.other = ei.rec.id;
        rep.have_fix = true;
        rep.fix_pair = a.log;
        entries_.back().pvar = vp;
        entries_.back().hvar = vh;
      }
    }
    return rep;
  }

  // The gate for using an accepted match as a FIX (a statement that station j is where station i was): "" when it passes, else the reason.
  // `rel`: the graph's own relative pose of j in i's frame BEFORE the match (the odometry's, carried by the corrections so far).
  const char* fix_gate(int i, int j, const Pose2& rel, const PairMatch& pm, double* head_dev, double* nis) const {
    const FixGateConfig& g = cfg_.fix;
    // 1. the picture must say "no baseline to speak of": a match with parallax carries a direction, and the direction is not trusted (the real
    // table: up to 33 degrees wrong at 5 to 16 cm, claimed 5 to 14)
    if (!(pm.tv.heading_only || pm.tv.rotation_only)) return "has parallax: a direction, no place";
    if (pm.tv.n_inliers < g.min_inliers) return "too few inliers";
    if (pm.inlier_cells < g.min_cells) return "inliers in too few places";
    int kfp = 0;
    for (const PairMatch::Used& u : pm.used)
      if (u.inliers >= 10) ++kfp;
    if (kfp < g.min_kf_pairs) return "not confirmed by a second pair of views";
    if (pm.tv.az_span_deg < g.min_az_span_deg) return "inliers span too little of the view";
    // 2. the heading agrees with the gyro's: the graph's relative heading is the filter's, and the filter's heading is the gyro's
    double sh2 = 0, sp2 = 0;
    for (int k = i + 1; k <= j; ++k) {
      const double* lc = entries_[static_cast<std::size_t>(k)].leg_cov;
      sh2 += lc[8];
      sp2 += std::max(lc[0], lc[4]);
    }
    const double sdm = pm.tv.sd_delta * cfg_.sigma_inflate;
    const double dev = std::fabs(geom::wrap(pm.tv.delta - rel.h));
    const double tol = std::max(g.head_floor_deg * 3.14159265358979323846 / 180.0, g.head_k * std::sqrt(sdm * sdm + sh2));
    if (head_dev != nullptr) *head_dev = dev;
    if (dev > tol) return "heading disagrees with the gyro's";
    // 3. the place is where the odometry's own covariance allows: the cameras within near_sd, the legs between them allow the rest
    const double hh = cfg_.solve.head_ahead_m;
    const double tx = rel.x + (std::cos(rel.h) - 1.0) * hh, ty = rel.y + std::sin(rel.h) * hh;
    const double var = g.near_sd_m * g.near_sd_m + sp2;
    const double n2 = (tx * tx + ty * ty) / var;
    if (nis != nullptr) *nis = n2;
    if (n2 > g.nis_gate) return "too far from the odometry's idea of the place";
    return "";
  }

  // The leg that ended at station i (its covariance as the graph has it: floored), for saving.
  const double* leg_cov_of(int i) const { return entries_[static_cast<std::size_t>(i)].leg_cov; }

  // ---- a map that was saved (the keeper's revision): the graph as it was, node by node and edge by edge ----
  // A station as the saved map has it: its pose in the odometry frame (the one the odometry edges are in), its pose in the map frame,
  // the covariance of the leg from the station before (null for the first). The odometry edge is made as add_station makes it.
  void restore_station(StationRec rec, const Pose2& odom, const Pose2& map, const double* leg_cov) {
    const int j = static_cast<int>(entries_.size());
    Entry e;
    e.pvar = std::max(rec.cov[0], rec.cov[4]);
    e.hvar = rec.cov[8];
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
    // How well the station's own pose is known (the filter's covariance when it was made, or what the fix that placed it left): position variance
    // (the larger axis) and heading variance. A fix to this station says no more than this plus the match's own.
    double pvar = 0, hvar = 0;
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
