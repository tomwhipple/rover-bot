// pi/slam/landmark_eval.hpp: judging the station matcher against truth made from home-marker sightings (rover-bot#45,
// docs/2026-12-10-landmark-matching-real.md). Plain C++ (no OpenCV), tested by test_landmark_eval.cpp.
//
// THE TRUTH RULE. An agreeing sighting of the home triangle (home_fix.hpp: four sharp finds in 1.5 s that agree on its place) says where the rover
// was: a rigid transform T of the filter's own frame takes the filter's pose at the sighting to the pose the finds imply (the triangle is at the map's
// origin, +x along its point). T is believed for a pose that is within `max_path_m` of PATH (metres the odometry drove, which is the only
// thing that makes the odometry's small error between the two grow) of the sighting, on either side of it: the nearest sighting by path decides, and
// the pose is T(raw pose). The start of the first run is a sighting too (the rover was set on the marker): the identity, position only.
//   position sd  = sqrt(sigma_fix^2 + (path_per_m * d)^2)        (sigma_fix: the finds' own, at least 0.03 m; path_per_m 0.05)
//   heading      known only when the sighting read the triangle's point (the fix's heading), sd max(sigma_turn, 2 deg) + 0.03 rad per metre
// A pair of stations has a true relative pose when both stations have a truth.
#ifndef ROVER_SLAM_LANDMARK_EVAL_HPP
#define ROVER_SLAM_LANDMARK_EVAL_HPP

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <vector>

namespace rover {
namespace slam {
namespace lm {

constexpr double kPiL = 3.14159265358979323846;
inline double wrapa(double a) {
  while (a > kPiL) a -= 2 * kPiL;
  while (a <= -kPiL) a += 2 * kPiL;
  return a;
}
inline double deg(double r) { return r * 180.0 / kPiL; }

struct Se2 {
  double x = 0, y = 0, h = 0;
};

// One sighting: where the filter's frame has to be moved (turn, then translate) to put the rover where the sighting says.
struct Sighting {
  std::int64_t t_ns = 0;
  double path_m = 0;          // the odometry's path length at the sighting, over all the runs
  double turn = 0, tx = 0, ty = 0;
  bool heading = false;       // the point was read: the turn is a measurement (else 0 and unknown)
  double sigma_m = 0.05, sigma_turn = 0.035;
  int run = 0;
  bool start = false;         // the rover was set on the marker
};

inline Se2 apply(const Sighting& s, const Se2& p) {
  const double c = std::cos(s.turn), sn = std::sin(s.turn);
  return {c * p.x - sn * p.y + s.tx, sn * p.x + c * p.y + s.ty, wrapa(p.h + s.turn)};
}

struct StationTruth {
  bool have = false;
  Se2 pose;                   // the true pose (the raw pose carried by the nearest sighting)
  bool heading_known = false;
  double sd_m = 0, sd_h = 0;
  double d_path_m = 0;        // to the sighting it comes from
  int sighting = -1;
};

struct TruthRule {
  double max_path_m = 0.4;      // a pose this near (by path) to a sighting takes that sighting's transform
  double interp_gap_m = 0.0;    // 0: nearest only. Else: a pose BETWEEN two sightings no more than this far apart (by path) takes the two transforms
                                // blended by path (the odometry's drift is mostly slow: a heading bias and a scale; what the blend gets wrong is the part
                                // of the drift that is not linear between the two), with sd also growing with the gap
  double path_sd_per_m = 0.05;
  double heading_sd_per_m = 0.03;
  double interp_sd_per_m = 0.03;  // of the gap
};

inline StationTruth truth_for(const std::vector<Sighting>& all, double path_m, const Se2& raw, const TruthRule& rule) {
  StationTruth t;
  int best = -1;
  double bd = 1e300;
  int before = -1, after = -1;
  for (std::size_t k = 0; k < all.size(); ++k) {
    const double d = std::fabs(all[k].path_m - path_m);
    if (d < bd) {
      bd = d;
      best = static_cast<int>(k);
    }
    if (all[k].path_m <= path_m && (before < 0 || all[k].path_m > all[static_cast<std::size_t>(before)].path_m)) before = static_cast<int>(k);
    if (all[k].path_m > path_m && (after < 0 || all[k].path_m < all[static_cast<std::size_t>(after)].path_m)) after = static_cast<int>(k);
  }
  if (rule.interp_gap_m > 0 && before >= 0 && after >= 0) {
    const Sighting& a = all[static_cast<std::size_t>(before)];
    const Sighting& b = all[static_cast<std::size_t>(after)];
    const double gap = b.path_m - a.path_m;
    if (gap <= rule.interp_gap_m && gap > 1e-9) {
      const double f = (path_m - a.path_m) / gap;
      const Se2 pa = apply(a, raw), pb = apply(b, raw);
      t.have = true;
      t.sighting = bd == std::fabs(a.path_m - path_m) ? before : after;
      t.d_path_m = bd;
      t.pose.x = pa.x + (pb.x - pa.x) * f;
      t.pose.y = pa.y + (pb.y - pa.y) * f;
      t.pose.h = wrapa(pa.h + wrapa(pb.h - pa.h) * f);
      const double sf = std::max(std::max(a.sigma_m, b.sigma_m), 0.03);
      t.sd_m = std::sqrt(sf * sf + rule.path_sd_per_m * rule.path_sd_per_m * bd * bd + rule.interp_sd_per_m * rule.interp_sd_per_m * gap * gap);
      t.heading_known = a.heading && b.heading && !a.start && !b.start;
      t.sd_h = std::max(std::max(a.sigma_turn, b.sigma_turn), 2.0 * kPiL / 180.0) + rule.heading_sd_per_m * (bd + gap * 0.5);
      return t;
    }
  }
  if (best < 0 || bd > rule.max_path_m) return t;
  const Sighting& s = all[static_cast<std::size_t>(best)];
  t.have = true;
  t.sighting = best;
  t.d_path_m = bd;
  t.pose = apply(s, raw);
  const double sf = std::max(s.sigma_m, 0.03);
  t.sd_m = std::sqrt(sf * sf + rule.path_sd_per_m * rule.path_sd_per_m * bd * bd);
  t.heading_known = s.heading && !s.start;
  t.sd_h = std::max(s.sigma_turn, 2.0 * kPiL / 180.0) + rule.heading_sd_per_m * bd;
  return t;
}

// The pose of b in a's frame.
inline Se2 between_se2(const Se2& a, const Se2& b) {
  const double c = std::cos(a.h), s = std::sin(a.h);
  const double dx = b.x - a.x, dy = b.y - a.y;
  return {c * dx + s * dy, -s * dx + c * dy, wrapa(b.h - a.h)};
}

// What a match claims, from a relative pose: the heading change and the direction of b's camera from a's, in a's frame (the head `head_ahead_m`
// ahead of the axle, as the corrector's graph and the matcher say it).
struct RelClaim {
  double delta = 0, alpha = 0, baseline = 0;  // baseline: the distance between the stations' axles
};
inline RelClaim claim_of(const Se2& rel, double head_ahead_m) {
  RelClaim c;
  c.delta = rel.h;
  const double tx = rel.x + (std::cos(rel.h) - 1.0) * head_ahead_m, ty = rel.y + std::sin(rel.h) * head_ahead_m;
  c.alpha = std::atan2(ty, tx);
  c.baseline = std::hypot(rel.x, rel.y);
  return c;
}

// One pair's verdict against truth.
struct PairJudgement {
  bool ok = false;               // the matcher accepted it
  bool claims_dir = false;       // it claimed a direction (translation, not heading only)
  double err_delta = 0, err_alpha = 0;     // |claimed - true|, radians (err_alpha 0 when no direction)
  double sd_delta = 0, sd_alpha = 0;       // the claimed sds (inflated or not: the caller's)
  double odo_err_delta = 0, odo_err_alpha = 0;  // |odometry's - true|
  bool heading_in_2sd = false, dir_in_2sd = false;
  bool wrong = false;            // an error over the rule and over twice the truth's own uncertainty
  bool wrong_raw = false;        // heading over wrong_delta_rad, or a claimed direction over wrong_alpha_rad
  bool pulls_heading_right = false, pulls_dir_right = false;
};

struct WrongRule {
  double delta_rad = 3.0 * kPiL / 180.0;   // docs/2026-12-07-match-real.md: heading over 3 degrees or direction over 20 degrees
  double alpha_rad = 20.0 * kPiL / 180.0;
};

// How well the truth itself knows a pair's relative heading and the direction of the move (the direction is in the first station's frame).
inline double truth_delta_sd(const StationTruth& a, const StationTruth& b) {
  const auto sd = [](const StationTruth& t) { return t.heading_known ? t.sd_h : 0.07 + 0.03 * t.d_path_m; };  // unread: the odometry's own (the fixes' turns were 1 to 6 degrees)
  return std::hypot(sd(a), sd(b));
}
inline double truth_dir_sd(const StationTruth& a, const StationTruth& b, double baseline_m) {
  const double base = std::max(baseline_m, 0.05);
  return std::hypot(std::hypot(a.sd_m, b.sd_m) / base, a.heading_known ? a.sd_h : 0.07 + 0.03 * a.d_path_m);
}

// `wrong` is an error beyond both the rule AND twice what the truth itself can say (a truth good to 4 degrees cannot call a 5 degree error wrong);
// `wrong_raw` is the rule alone.
inline PairJudgement judge(bool ok, bool translation, bool heading_only, bool rotation_only, double delta, double sd_delta, double alpha, double sd_alpha,
                           const RelClaim& truth, const RelClaim& odo, double truth_dir_sd_, double truth_delta_sd_, const WrongRule& rule) {
  const double truth_dir_sd = truth_dir_sd_;
  PairJudgement j;
  j.ok = ok;
  j.claims_dir = translation && !heading_only && !rotation_only;
  j.sd_delta = sd_delta;
  j.sd_alpha = sd_alpha;
  j.err_delta = std::fabs(wrapa(delta - truth.delta));
  j.odo_err_delta = std::fabs(wrapa(odo.delta - truth.delta));
  if (j.claims_dir) {
    j.err_alpha = std::fabs(wrapa(alpha - truth.alpha));
    j.odo_err_alpha = std::fabs(wrapa(odo.alpha - truth.alpha));
  }
  j.heading_in_2sd = j.err_delta <= 2.0 * sd_delta;
  j.dir_in_2sd = !j.claims_dir || j.err_alpha <= 2.0 * std::hypot(sd_alpha, truth_dir_sd);
  j.wrong_raw = j.err_delta > rule.delta_rad || (j.claims_dir && j.err_alpha > rule.alpha_rad);
  j.wrong = j.err_delta > std::max(rule.delta_rad, 2.0 * truth_delta_sd_) || (j.claims_dir && j.err_alpha > std::max(rule.alpha_rad, 2.0 * truth_dir_sd));
  j.pulls_heading_right = j.err_delta < j.odo_err_delta;
  j.pulls_dir_right = j.claims_dir && j.err_alpha < j.odo_err_alpha;
  return j;
}

// A bin of the tables.
struct Bin {
  int tried = 0, accepted = 0, right = 0, wrong = 0, wrong_raw = 0, with_dir = 0, within_2sd = 0;
  double worst_delta = 0, worst_alpha = 0;
  double odo_err_delta_sum = 0, match_err_delta_sum = 0;   // over the accepted: how much of the heading error the matches would remove
  int pull_right = 0, pull_wrong = 0;
  double odo_err_alpha_sum = 0, match_err_alpha_sum = 0;   // over the accepted with a direction
  int dir_pull_right = 0, dir_pull_wrong = 0;
  void add(const PairJudgement& j) {
    ++tried;
    if (!j.ok) return;
    ++accepted;
    if (j.wrong) ++wrong;
    else ++right;
    if (j.wrong_raw) ++wrong_raw;
    if (j.heading_in_2sd && j.dir_in_2sd) ++within_2sd;
    worst_delta = std::max(worst_delta, j.err_delta);
    odo_err_delta_sum += j.odo_err_delta;
    match_err_delta_sum += j.err_delta;
    (j.pulls_heading_right ? pull_right : pull_wrong)++;
    if (j.claims_dir) {
      ++with_dir;
      worst_alpha = std::max(worst_alpha, j.err_alpha);
      odo_err_alpha_sum += j.odo_err_alpha;
      match_err_alpha_sum += j.err_alpha;
      (j.pulls_dir_right ? dir_pull_right : dir_pull_wrong)++;
    }
  }
};

inline int baseline_bin(double m) { return m < 0.3 ? 0 : m < 0.7 ? 1 : m < 1.5 ? 2 : 3; }
inline int view_bin(double rad) {
  const double d = deg(std::fabs(rad));
  return d < 15 ? 0 : d < 30 ? 1 : d < 60 ? 2 : 3;
}

}  // namespace lm
}  // namespace slam
}  // namespace rover

#endif  // ROVER_SLAM_LANDMARK_EVAL_HPP
