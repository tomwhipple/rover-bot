// pi/slam/map_join.hpp: joining two saved maps into one (rover-bot#164, docs/slam.md "Joining two maps"). Offline: the lab server's
// slam-join (slam_join.cpp) reads two map directories (map_dir.hpp) and writes a third; the two it read are never written. Host code: it
// allocates and does I/O, and never runs on rs-core.
//
// 1. THE TRANSFORM (estimate_join). T takes map B's frame to map A's (A's pose = T o B's pose), from the evidence there is, each piece with
//    its own uncertainty:
//      home       both maps were begun on the home marker (manifest "home 1"): both origins are the triangle, T is the identity, as good as
//                 two hand placements (home_sd_m, home_sd_rad each);
//      hand-over  the operator's word that B was begun where A ended (the restart case): T is A's saved last pose (B's frame starts at the
//                 identity), checked by matching A's last station against B's first; a check that disagrees refuses the join, one that
//                 finds no match leaves the hand-over unused unless handover_unchecked_ok;
//      matches    the corrector's matcher (Corrector::MatchFn: station_match.hpp match_pair by default) on B's stations against the A stations
//                 that look alike (screen_score, the best max_candidates); every accepted match says what T's heading is (its delta), and a
//                 heading-only (or rotation-only) match that the two cameras stood at one place (within place_sd_m); a match with parallax
//                 says the direction from one camera to the other (a line) only with use_directions (not trusted on real pictures). A consensus (every single place match and every pair of matches is a
//                 hypothesis, the one most matches agree with wins, refitted on them) gives T and its covariance from the agreeing matches;
//                 the others CONTRADICT it.
//    Refused, with the numbers: a source that contradicts another (their T's further apart than agree_chi2 allows), any accepted match that
//    contradicts the transform chosen (more than max_contradicting), matches that agree but are too few (min_support, from min_support_stations
//    stations of B) or leave the place unfixed, a transform whose sd is over max_sd_m / max_sd_rad, and no evidence at all.
//
// 2. THE JOIN (join_maps). One graph: A's stations, B's (started at T o their pose), each map's own legs (as the keeper restores them: the
//    saved poses, the saved legs' covariances) and its own kept match edges, and the INTER-MAP edges: the home's (A's first station to B's
//    first, a full relative pose), the hand-over's (A's last to B's first) and every agreeing match (a match edge as the corrector makes it:
//    heading, "near" for a place match, the direction with use_directions). Solved once (pose_graph.hpp: robust, A's first station held).
//    THE GRID IS RE-DRAWN, NOT PASTED: every cell of each map moves with the stations it was drawn from. A cell of the joined map takes, from
//    each source map, the cell its nearest warp_nearest stations (by their joined place) map it back to: each station's correction
//    D = joined o saved^-1, blended by 1 / (d^2 + warp_soft_m^2). So a map that the graph bends is bent cell by cell, not moved as one rigid
//    piece (3 degrees across a room is 15 cm at 3 m). The two maps' log-odds then add, clamped as the mapper clamps ([-50, 100]). The stations'
//    sonar sweeps are not drawn again: the saved cells already hold them, and the camera's cells (most of a map with no range sensor) are kept
//    nowhere else. The surface layer is the mean where both have it, the stuck layer the larger mark; off-limits rectangles move with the
//    station nearest them (their bounding box, so a turned rectangle grows); one home: A's origin when A has home, else B's when B has (the
//    joined map is then written in B's frame), else none. Station and keyframe objects are written again in the joined map's frame (B's ids
//    after A's), the JPEGs copied byte for byte. The joined map is a NEW map (its own id, revision 1, not clean, no boot id): a start never
//    takes its pose as verified.
#ifndef ROVER_SLAM_MAP_JOIN_HPP
#define ROVER_SLAM_MAP_JOIN_HPP

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <map>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "corrector.hpp"
#include "map_dir.hpp"
#include "off_limits.hpp"

namespace rover {
namespace slam {

struct JoinConfig {
  CorrectorConfig corr;  // the matcher's settings (corrector_setup.hpp), the solve's, sigma_inflate and min_baseline_m
  bool use_home = true;
  // Each map's origin on the triangle: as well as the corrector believes a home sighting at best (CorrectorConfig anchor_min_sd_m, anchor_min_sd_rad).
  double home_sd_m = 0.05, home_sd_rad = 0.035;
  bool handover = false;                          // the operator's word: B was begun where A ended
  bool handover_unchecked_ok = false;             // ... used even when A's last station and B's first do not match
  double handover_sd_m = 0.05, handover_sd_rad = 0.035;
  bool use_matches = true;
  // A match with parallax claims a direction from one camera to the other; on real pictures that direction is not trusted (corrector.hpp FixGateConfig:
  // "a match with parallax carries a direction, no place"; 18 of 34 real direction claims between two lab maps of 2026-12-10 were 25 to 172 degrees
  // off the transform the rest agreed on, docs/2026-12-14-join-maps.md). false: such a match says T's heading only.
  bool use_directions = false;
  double place_sd_m = 0.15;   // a heading-only match: the cameras within this per axis (corrector.hpp FixGateConfig near_sd_m)
  int min_support = 3;        // agreeing matches the transform needs
  int min_support_stations = 2;  // ... from this many stations of B
  int max_contradicting = 0;  // accepted matches that disagree with the transform: more refuses the join
  double gate_k = 3.0;        // a match agrees in heading and direction within this many sd
  double place_chi2 = 11.8;   // ... and in place within this chi-square (2 dof, 99.7 %)
  double agree_chi2 = 14.2;   // two sources of T agree within this chi-square (3 dof, 99.7 %)
  double max_sd_m = 0.30, max_sd_rad = 0.10;  // a transform less certain than this is too thin
  int clamp_lo = -50, clamp_hi = 100;          // the mapper's clamp (mapper.hpp MapConfig)
  double warp_soft_m = 0.5;
  int warp_nearest = 3;
  std::size_t max_tiles = 1024;                // per layer of a map read
};

// One saved map as the join reads it: the newest revision that checks out, and each station as the matcher sees it.
struct JoinSide {
  std::string root, id;
  LoadedMap map;
  std::vector<StationRec> recs;  // manifest order; pose the map frame's (as saved)
  bool home() const { return map.info.has_home && map.info.home_marker; }
  std::size_t size() const { return map.info.stations.size(); }
  Pose2 pose(std::size_t k) const {
    const StationRow& r = map.info.stations[k];
    return {r.x, r.y, r.heading};
  }
};

// Reads a map and its stations' keyframe features (as LiveCorrector::restore does). False with why.
inline bool open_join_side(const std::string& root, const std::string& id, const JoinConfig& cfg, JoinSide* out, std::string* why) {
  out->root = root;
  out->id = id;
  if (!load_map(root, id, cfg.max_tiles, &out->map, why)) {
    *why = "map " + id + ": " + *why;
    return false;
  }
  const std::string dir = root + "/" + id;
  const RevisionInfo& info = out->map.info;
  out->recs.clear();
  for (std::size_t k = 0; k < info.stations.size(); ++k) {
    const StationRow& row = info.stations[k];
    StationRec rec;
    rec.id = row.id;
    rec.x = row.x;
    rec.y = row.y;
    rec.heading = row.heading;
    for (int c = 0; c < 9; ++c) rec.cov[c] = out->map.stations[k]->cov[c];
    for (const std::uint32_t kid : row.keyframe_ids) {
      KeyframeRow kr;
      std::int64_t t_boot = 0;
      FeatureSet fs;
      if (!read_keyframe_object(map_dir_detail::object_path(dir, "kf", kid, "rvkf"), &kr, &t_boot, &fs)) {
        *why = "map " + id + ": keyframe " + std::to_string(kid) + " cannot be read";
        return false;
      }
      KeyframeFeat kf;
      kf.pan_rad = kr.pan_deg * geom::kPi / 180.0;
      kf.att_valid = kr.att_valid;
      kf.att_pitch_rad = kr.att_pitch_rad;
      kf.att_roll_rad = kr.att_roll_rad;
      kf.width = fs.width;
      kf.height = fs.height;
      kf.pts = std::move(fs.points);
      kf.desc = std::move(fs.descriptors);
      rec.kf.push_back(std::move(kf));
    }
    rec.sweep.build(*out->map.stations[k], cfg.corr.match.sweep);
    rec.finish(cfg.corr.match.screen_features);
    out->recs.push_back(std::move(rec));
  }
  return true;
}

inline Pose2 inverse(const Pose2& p) { return between(p, Pose2{}); }

// An accepted match between a station of A and one of B, and what the transform chosen makes of it.
struct JoinMatch {
  int a = 0, b = 0;  // station indices (manifest order)
  std::uint32_t a_id = 0, b_id = 0;
  double delta = 0, sd_delta = 0;  // heading of b minus heading of a (sd inflated by sigma_inflate)
  bool place = false;              // heading-only or rotation-only: the cameras at one place
  bool dir = false;                // a direction from a's camera to b's is claimed
  double alpha = 0, sd_alpha = 0;  // in a's frame (sd inflated)
  int inliers = 0;
  // the geometry: the heading of T this match says, the cameras (a's in A's frame, b's in B's), the direction's angle in A's frame
  double th = 0, ax = 0, ay = 0, bx = 0, by = 0, phi = 0;
  // against the transform chosen
  bool agrees = false;
  double head_dev_deg = 0, place_dev_m = 0, dir_dev_deg = 0;
};

// One source of the transform.
struct JoinSource {
  std::string kind;  // "home", "hand-over", "matches"
  bool usable = false;
  Pose2 t;
  double cov[9] = {0, 0, 0, 0, 0, 0, 0, 0, 0};
  std::string note;  // what it says, in words
};

struct JoinTransform {
  bool ok = false;
  std::string why;  // the refusal, with the numbers
  Pose2 t;
  double cov[9] = {0, 0, 0, 0, 0, 0, 0, 0, 0};
  std::vector<JoinSource> sources;
  std::vector<JoinMatch> matches;  // every accepted match
  int screened = 0, tried = 0, accepted = 0, support = 0, contradicting = 0, support_stations = 0;
  bool home = false, handover = false, handover_checked = false;
  int handover_match = -1;  // the hand-over check's match in `matches` (-1: none)
};

namespace join_detail {

// A number or a few into text: every argument goes as a double (the formats here are all %f's).
template <typename... Args>
std::string fmt(const char* f, Args... args) {
  char buf[256];
  // (cppcheck checks the pack's size of one call against the format of another; each call here gives as many numbers as its format has %f's)
  // cppcheck-suppress wrongPrintfScanfArgNum
  std::snprintf(buf, sizeof buf, f, static_cast<double>(args)...);
  return buf;
}

inline double deg(double r) { return r * 180.0 / geom::kPi; }

// The covariance of a pose turned by th (its x, y block and the cross terms).
inline void rotate_cov(const double* in, double th, double* out) {
  const double c = std::cos(th), s = std::sin(th);
  const double R[3][3] = {{c, -s, 0}, {s, c, 0}, {0, 0, 1}};
  double t[3][3];
  for (int i = 0; i < 3; ++i)
    for (int j = 0; j < 3; ++j) {
      t[i][j] = 0;
      for (int k = 0; k < 3; ++k) t[i][j] += R[i][k] * in[k * 3 + j];
    }
  for (int i = 0; i < 3; ++i)
    for (int j = 0; j < 3; ++j) {
      double v = 0;
      for (int k = 0; k < 3; ++k) v += t[i][k] * R[j][k];
      out[i * 3 + j] = v;
    }
}

// The camera's place on the body (head_ahead along the heading).
inline void camera_of(const Pose2& p, double hh, double* x, double* y) {
  *x = p.x + std::cos(p.h) * hh;
  *y = p.y + std::sin(p.h) * hh;
}

// T fitted to a set of matches: the heading their weighted circular mean, the place the least-squares point of their place and line rows.
struct Fit {
  bool ok = false;     // the heading and the place are both fixed
  Pose2 t;
  double cov[9] = {0, 0, 0, 0, 0, 0, 0, 0, 0};
  double min_info = 0;  // the place's information along its weakest direction, 1/m^2
};

inline Fit fit(const std::vector<JoinMatch>& m, const std::vector<int>& set, const JoinConfig& cfg) {
  Fit f;
  if (set.empty()) return f;
  double ss = 0, sc = 0, sw = 0;
  for (const int k : set) {
    const JoinMatch& j = m[static_cast<std::size_t>(k)];
    const double w = 1.0 / (j.sd_delta * j.sd_delta);
    ss += w * std::sin(j.th);
    sc += w * std::cos(j.th);
    sw += w;
  }
  const double h = std::atan2(ss, sc), var_h = 1.0 / sw;
  const double c = std::cos(h), s = std::sin(h);
  const double ps2 = cfg.place_sd_m * cfg.place_sd_m;
  double tx = 0, ty = 0;
  bool have_xy = false;
  double N[3] = {0, 0, 0}, J[2] = {0, 0};  // N = [n00 n01; n01 n11]
  for (int it = 0; it < 4; ++it) {
    N[0] = N[1] = N[2] = 0;
    double r0 = 0, r1 = 0, s0 = 0, s1 = 0;
    for (const int k : set) {
      const JoinMatch& j = m[static_cast<std::size_t>(k)];
      const double rbx = c * j.bx - s * j.by, rby = s * j.bx + c * j.by;  // R(h) b
      const double dbx = -s * j.bx - c * j.by, dby = c * j.bx - s * j.by;  // dR(h)/dh b
      double W[3] = {0, 0, 0};
      if (j.place) {
        W[0] = W[2] = 1.0 / ps2;
      } else if (j.dir) {
        const double nx = -std::sin(j.phi), ny = std::cos(j.phi);
        double len = 1.0;
        if (have_xy) len = std::max(std::hypot(tx + rbx - j.ax, ty + rby - j.ay), cfg.corr.min_baseline_m);
        const double w = 1.0 / (len * len * j.sd_alpha * j.sd_alpha);
        W[0] = w * nx * nx;
        W[1] = w * nx * ny;
        W[2] = w * ny * ny;
      } else {
        continue;
      }
      // rows: W (t + R b - a) = 0
      const double ex = j.ax - rbx, ey = j.ay - rby;
      N[0] += W[0];
      N[1] += W[1];
      N[2] += W[2];
      r0 += W[0] * ex + W[1] * ey;
      r1 += W[1] * ex + W[2] * ey;
      s0 -= W[0] * dbx + W[1] * dby;  // d(rhs)/dh
      s1 -= W[1] * dbx + W[2] * dby;
    }
    const double det = N[0] * N[2] - N[1] * N[1];
    const double tr = N[0] + N[2];
    f.min_info = 0.5 * (tr - std::sqrt(std::max(tr * tr - 4.0 * det, 0.0)));
    if (!(det > 1e-12) || !(f.min_info > 0)) return f;
    tx = (N[2] * r0 - N[1] * r1) / det;
    ty = (N[0] * r1 - N[1] * r0) / det;
    J[0] = (N[2] * s0 - N[1] * s1) / det;
    J[1] = (N[0] * s1 - N[1] * s0) / det;
    have_xy = true;
  }
  const double det = N[0] * N[2] - N[1] * N[1];
  f.t = {tx, ty, h};
  f.cov[0] = N[2] / det + J[0] * J[0] * var_h;
  f.cov[1] = f.cov[3] = -N[1] / det + J[0] * J[1] * var_h;
  f.cov[4] = N[0] / det + J[1] * J[1] * var_h;
  f.cov[2] = f.cov[6] = J[0] * var_h;
  f.cov[5] = f.cov[7] = J[1] * var_h;
  f.cov[8] = var_h;
  f.ok = true;
  return f;
}

// Whether a match agrees with T (whose own covariance widens the gates), and its deviations (filled into j).
inline bool agrees(JoinMatch* j, const Pose2& t, const double* tcov, const JoinConfig& cfg) {
  const double vt_xy = 0.5 * (tcov[0] + tcov[4]), vt_h = tcov[8];
  const double dh = geom::wrap(j->th - t.h);
  j->head_dev_deg = deg(dh);
  bool ok = std::fabs(dh) <= cfg.gate_k * std::sqrt(j->sd_delta * j->sd_delta + vt_h);
  const double c = std::cos(t.h), s = std::sin(t.h);
  const double px = t.x + c * j->bx - s * j->by - j->ax, py = t.y + s * j->bx + c * j->by - j->ay;  // b's camera from a's, A's frame
  const double dist = std::hypot(px, py);
  const double bvar = vt_h * (j->bx * j->bx + j->by * j->by);  // T's heading moves b's camera too
  j->place_dev_m = dist;
  j->dir_dev_deg = 0;
  if (j->place) {
    ok = ok && dist * dist / (cfg.place_sd_m * cfg.place_sd_m + vt_xy + bvar) <= cfg.place_chi2;
  } else if (j->dir && dist >= cfg.corr.min_baseline_m) {
    const double da = geom::wrap(std::atan2(py, px) - j->phi);
    j->dir_dev_deg = deg(da);
    ok = ok && std::fabs(da) <= cfg.gate_k * std::sqrt(j->sd_alpha * j->sd_alpha + (vt_xy + bvar) / (dist * dist));
  }
  j->agrees = ok;
  return ok;
}

// The chi-square of the difference of two transforms (3 dof) with their covariances added.
inline double chi2_between(const Pose2& a, const double* ca, const Pose2& b, const double* cb, double* dm, double* dd) {
  double S[9], Si[9];
  for (int k = 0; k < 9; ++k) S[k] = ca[k] + cb[k];
  graph::inv3(S, Si);
  const double d[3] = {a.x - b.x, a.y - b.y, geom::wrap(a.h - b.h)};
  double q = 0;
  for (int i = 0; i < 3; ++i)
    for (int k = 0; k < 3; ++k) q += d[i] * Si[i * 3 + k] * d[k];
  *dm = std::hypot(d[0], d[1]);
  *dd = deg(d[2]);
  return q;
}

inline std::string pose_text(const Pose2& t, const double* cov) {
  const double sdm = std::sqrt(std::max(0.0, std::max(cov[0], cov[4])));
  return fmt("(%.3f, %.3f) m, %.2f deg, sd %.3f m", t.x, t.y, deg(t.h), sdm) + fmt(" %.2f deg", deg(std::sqrt(std::max(cov[8], 0.0))));
}

}  // namespace join_detail

// Step 1: the transform from B's frame to A's, or the refusal and why. `match`: the matcher (Corrector::MatchFn's signature; null: match_pair with
// cfg.corr.match), called as match(A's station, B's station, has_odo, odo_delta, odo_dx, odo_dy).
inline JoinTransform estimate_join(const JoinSide& A, const JoinSide& B, const JoinConfig& cfg, Corrector::MatchFn match = nullptr) {
  using namespace join_detail;
  JoinTransform out;
  MatchScratch scratch;
  if (!match) {
    match = [&cfg, &scratch](const StationRec& a, const StationRec& b, bool has_odo, double d, double dx, double dy) {
      return match_pair(a, b, cfg.corr.match, &scratch, has_odo, d, dx, dy);
    };
  }
  const double hh = cfg.corr.solve.head_ahead_m;
  const auto make_match = [&](int a, int b, const PairMatch& pm) {
    JoinMatch j;
    j.a = a;
    j.b = b;
    j.a_id = A.recs[static_cast<std::size_t>(a)].id;
    j.b_id = B.recs[static_cast<std::size_t>(b)].id;
    j.delta = pm.tv.delta;
    j.sd_delta = std::max(pm.tv.sd_delta, 1e-4) * cfg.corr.sigma_inflate;
    j.place = pm.tv.heading_only || pm.tv.rotation_only || !pm.tv.translation;
    j.dir = !j.place && cfg.use_directions;
    j.alpha = pm.tv.alpha;
    j.sd_alpha = std::max(pm.tv.sd_alpha, 1e-4) * cfg.corr.sigma_inflate;
    j.inliers = pm.tv.n_inliers;
    const Pose2 pa = A.pose(static_cast<std::size_t>(a)), pb = B.pose(static_cast<std::size_t>(b));
    j.th = geom::wrap(pa.h + j.delta - pb.h);
    camera_of(pa, hh, &j.ax, &j.ay);
    camera_of(pb, hh, &j.bx, &j.by);
    j.phi = geom::wrap(pa.h + j.alpha);
    return j;
  };

  // ---- the sources that need no matching ----
  if (cfg.use_home && A.home() && B.home()) {
    JoinSource s;
    s.kind = "home";
    s.usable = true;
    s.cov[0] = s.cov[4] = 2.0 * cfg.home_sd_m * cfg.home_sd_m;
    s.cov[8] = 2.0 * cfg.home_sd_rad * cfg.home_sd_rad;
    s.note = "both maps were begun on the home marker: T " + pose_text(s.t, s.cov);
    out.home = true;
    out.sources.push_back(s);
  }
  if (cfg.handover) {
    JoinSource s;
    s.kind = "hand-over";
    out.handover = true;
    if (!A.map.info.have_last_pose) {
      s.note = "A's revision has no last pose: no hand-over";
    } else {
      s.t = {A.map.info.last_x, A.map.info.last_y, A.map.info.last_heading};
      s.cov[0] = s.cov[4] = cfg.handover_sd_m * cfg.handover_sd_m;
      s.cov[8] = cfg.handover_sd_rad * cfg.handover_sd_rad;
      s.usable = true;
      s.note = "B was begun where A ended: T " + pose_text(s.t, s.cov);
      if (A.size() > 0 && B.size() > 0) {  // the check: A's last station against B's first
        // Matched without the hand-over as the estimate (has_odo false): the matcher's own placement gate (#45) would otherwise refuse a pair
        // the hand-over gets wrong, and a wrong hand-over would read "not checked" rather than "contradicted" with the numbers.
        const int a = static_cast<int>(A.size()) - 1;
        const PairMatch pm = match(A.recs.back(), B.recs.front(), false, 0, 0, 0);
        ++out.tried;
        if (pm.ok) {
          JoinMatch j = make_match(a, 0, pm);
          const bool ok = agrees(&j, s.t, s.cov, cfg);
          out.matches.push_back(j);
          out.handover_match = static_cast<int>(out.matches.size()) - 1;
          if (!ok) {
            out.why = "the hand-over is contradicted: A's last station and B's first match " +
                      fmt("%.1f deg and %.2f m from where the hand-over puts them", j.head_dev_deg, j.place_dev_m) +
                      (j.dir ? fmt(" (direction %.1f deg off)", j.dir_dev_deg) : std::string());
            s.note += "; " + out.why;
            out.sources.push_back(s);
            return out;
          }
          out.handover_checked = true;
          s.note += fmt("; checked: A's last station and B's first match within %.1f deg and %.2f m", j.head_dev_deg, j.place_dev_m);
        } else {
          s.note += std::string("; NOT checked: A's last station and B's first do not match (") + pm.why + ")";
          if (!cfg.handover_unchecked_ok) {
            s.usable = false;
            s.note += ", so it is not used";
          }
        }
      } else if (!cfg.handover_unchecked_ok) {
        s.usable = false;
        s.note += "; NOT checked (a map has no station), so it is not used";
      }
    }
    out.sources.push_back(s);
  }

  // ---- the matches: B's stations against the A stations that look alike ----
  if (cfg.use_matches && A.size() > 0 && B.size() > 0) {
    for (std::size_t b = 0; b < B.size(); ++b) {
      struct Cand {
        int a, score;
      };
      std::vector<Cand> cands;
      for (std::size_t a = 0; a < A.size(); ++a) {
        if (out.handover_match >= 0 && a + 1 == A.size() && b == 0) continue;  // (the hand-over's check, done)
        const int sc = cfg.corr.screen ? screen_score(A.recs[a], B.recs[b], cfg.corr.match, &scratch) : cfg.corr.match.screen_min;
        ++out.screened;
        if (sc >= cfg.corr.match.screen_min) cands.push_back({static_cast<int>(a), sc});
      }
      std::sort(cands.begin(), cands.end(), [](const Cand& x, const Cand& y) { return x.score > y.score; });
      if (static_cast<int>(cands.size()) > cfg.corr.match.max_candidates) cands.resize(static_cast<std::size_t>(cfg.corr.match.max_candidates));
      for (const Cand& c : cands) {
        const PairMatch pm = match(A.recs[static_cast<std::size_t>(c.a)], B.recs[b], false, 0, 0, 0);
        ++out.tried;
        if (pm.ok) out.matches.push_back(make_match(c.a, static_cast<int>(b), pm));
      }
    }
  }
  out.accepted = static_cast<int>(out.matches.size());

  // the consensus: every place match alone and every pair of matches is a hypothesis; the one most matches agree with, refitted on them. A match
  // agrees with a hypothesis within its own sd (the hypothesis's own uncertainty does not widen the gates: a hypothesis that fixes little would
  // otherwise gather every match).
  JoinSource ms;
  const double kExact[9] = {0, 0, 0, 0, 0, 0, 0, 0, 0};
  ms.kind = "matches";
  {
    const std::size_t n = out.matches.size();
    std::vector<int> best;  // the matches that agree with `f`, always the pair of them
    Fit f;
    double best_cost = 0;
    const auto support_of = [&](const Fit& h, double* cost) {
      std::vector<int> sup;
      *cost = 0;
      for (std::size_t k = 0; k < n; ++k) {
        JoinMatch j = out.matches[k];
        if (agrees(&j, h.t, kExact, cfg)) {
          sup.push_back(static_cast<int>(k));
          *cost += j.place_dev_m + std::fabs(j.head_dev_deg) / 10.0;
        }
      }
      return sup;
    };
    const auto try_set = [&](const std::vector<int>& set) {
      const Fit h = fit(out.matches, set, cfg);
      if (!h.ok || h.min_info < 1.0) return;  // the place not fixed to a metre
      double cost = 0;
      const std::vector<int> sup = support_of(h, &cost);
      if (sup.size() > best.size() || (sup.size() == best.size() && !sup.empty() && cost < best_cost)) {
        best = sup;
        best_cost = cost;
        f = h;
      }
    };
    for (std::size_t k = 0; k < n; ++k) {
      if (out.matches[k].place) try_set({static_cast<int>(k)});
      for (std::size_t l = k + 1; l < n; ++l) try_set({static_cast<int>(k), static_cast<int>(l)});
    }
    for (int round = 0; round < 4 && !best.empty(); ++round) {  // refit on the support while that keeps or grows it
      const Fit h = fit(out.matches, best, cfg);
      if (!h.ok) break;
      double cost = 0;
      const std::vector<int> sup = support_of(h, &cost);
      if (sup.size() < best.size()) break;
      const bool same = sup == best;
      best = sup;
      f = h;
      if (same) break;
    }
    if (!best.empty() && f.ok) {
      int places = 0;
      for (std::size_t k = 0; k < n; ++k) agrees(&out.matches[k], f.t, kExact, cfg);
      for (const int k : best) places += out.matches[static_cast<std::size_t>(k)].place ? 1 : 0;
      std::vector<int> bs;
      for (const int k : best) bs.push_back(out.matches[static_cast<std::size_t>(k)].b);
      std::sort(bs.begin(), bs.end());
      out.support = static_cast<int>(best.size());
      out.support_stations = static_cast<int>(std::unique(bs.begin(), bs.end()) - bs.begin());
      out.contradicting = static_cast<int>(n) - out.support;
      ms.t = f.t;
      for (int k = 0; k < 9; ++k) ms.cov[k] = f.cov[k];
      const double sdm = std::sqrt(std::max(f.cov[0], f.cov[4])), sdh = std::sqrt(f.cov[8]);
      ms.usable = out.support >= cfg.min_support && out.support_stations >= cfg.min_support_stations && sdm <= cfg.max_sd_m && sdh <= cfg.max_sd_rad;
      ms.note = fmt("%.0f pairs tried, %.0f accepted, %.0f agree (%.0f of them one place, the rest ", out.tried, out.accepted, out.support, places) +
                (cfg.use_directions ? "a direction or a heading)" : "a heading only)") +
                fmt(" (from %.0f stations of B), %.0f contradict: T ", out.support_stations, out.contradicting) + pose_text(f.t, f.cov);
      if (!ms.usable)
        ms.note += fmt("; too thin (needs %.0f agreeing from %.0f stations, sd within %.2f m and %.1f deg)", cfg.min_support, cfg.min_support_stations, cfg.max_sd_m,
                       deg(cfg.max_sd_rad));
    } else {
      out.contradicting = 0;
      ms.note = fmt("%.0f pairs tried, %.0f accepted; no transform: ", out.tried, out.accepted) +
                (n == 0 ? std::string("no match") : std::string("the matches do not fix the place"));
    }
    if (cfg.use_matches) out.sources.push_back(ms);
  }

  // ---- refusals: contradicting matches, sources that disagree, too little ----
  std::vector<const JoinSource*> use;
  for (const JoinSource& s : out.sources)
    if (s.usable) use.push_back(&s);
  if (out.support > 0 && out.contradicting > cfg.max_contradicting) {
    out.why = fmt("the matches disagree: %.0f of %.0f accepted matches contradict the transform the other %.0f agree on", out.contradicting, out.accepted, out.support);
    return out;
  }
  for (const JoinSource* s : use) {  // every accepted match against every source that is not the matches' own
    if (s->kind == "matches") continue;
    int against = 0;
    for (const JoinMatch& m0 : out.matches) {
      JoinMatch j = m0;
      if (!agrees(&j, s->t, s->cov, cfg)) ++against;
    }
    if (against > cfg.max_contradicting) {
      out.why = fmt("the evidence disagrees: %.0f of %.0f accepted matches contradict ", against, out.accepted) + s->kind + " (T " + pose_text(s->t, s->cov) + ")";
      return out;
    }
  }
  for (std::size_t p = 0; p < use.size(); ++p)
    for (std::size_t q = p + 1; q < use.size(); ++q) {
      double dm = 0, dd = 0;
      const double c2 = chi2_between(use[p]->t, use[p]->cov, use[q]->t, use[q]->cov, &dm, &dd);
      if (c2 > cfg.agree_chi2) {
        out.why = "the evidence disagrees: " + use[p]->kind + " and " + use[q]->kind + fmt(" are %.3f m and %.2f deg apart (chi-square %.1f, the limit %.1f)", dm, dd, c2, cfg.agree_chi2);
        return out;
      }
    }
  if (use.empty()) {
    out.why = "too little evidence: ";
    std::string parts;
    if (!out.home) parts += std::string(A.home() || B.home() ? "only one map was begun on the home marker" : "neither map was begun on the home marker");
    for (const JoinSource& s : out.sources) parts += (parts.empty() ? "" : "; ") + s.kind + ": " + s.note;
    out.why += parts;
    return out;
  }
  // ---- the transform: the sources' information added ----
  double I[9] = {0, 0, 0, 0, 0, 0, 0, 0, 0}, v[3] = {0, 0, 0};
  const double h0 = use.front()->t.h;
  for (const JoinSource* s : use) {
    double C[9], Ci[9];
    for (int k = 0; k < 9; ++k) C[k] = s->cov[k];
    for (std::size_t k = 0; k < 9; k += 4) C[k] = std::max(C[k], 1e-12);
    graph::inv3(C, Ci);
    const double t[3] = {s->t.x, s->t.y, geom::wrap(s->t.h - h0)};
    for (int k = 0; k < 9; ++k) I[k] += Ci[k];
    for (int i = 0; i < 3; ++i)
      for (int k = 0; k < 3; ++k) v[i] += Ci[i * 3 + k] * t[k];
  }
  graph::inv3(I, out.cov);
  double t[3] = {0, 0, 0};
  for (int i = 0; i < 3; ++i)
    for (int k = 0; k < 3; ++k) t[i] += out.cov[i * 3 + k] * v[k];
  out.t = {t[0], t[1], geom::wrap(t[2] + h0)};
  const double sdm = std::sqrt(std::max(out.cov[0], out.cov[4])), sdh = std::sqrt(out.cov[8]);
  if (sdm > cfg.max_sd_m || sdh > cfg.max_sd_rad) {
    out.why = fmt("too uncertain: T has sd %.3f m and %.2f deg (the limits %.2f m and %.1f deg)", sdm, deg(sdh), cfg.max_sd_m, deg(cfg.max_sd_rad));
    return out;
  }
  for (JoinMatch& j : out.matches) agrees(&j, out.t, out.cov, cfg);
  out.ok = true;
  return out;
}

// What the join did.
struct JoinResult {
  bool ok = false;
  std::string why;
  std::string out_id;
  std::size_t stations_a = 0, stations_b = 0, keyframes = 0, tiles = 0, surface_tiles = 0, stuck_tiles = 0, off_limits = 0;
  int inter_edges = 0, inter_rejected = 0, iterations = 0;
  double cost_before = 0, cost_after = 0;
  double max_move_a_m = 0, max_move_b_m = 0;  // how far the solve moved A's stations from where they were saved, and B's from T o saved
  bool home = false, frame_is_b = false;      // the joined map's home, and whether it is in B's frame (B had home, A had not)
  std::uint64_t cells_both = 0;               // cells both maps had something in
  // Of the cells where one map is occupied (log-odds at least 8, the planner's occupied_min): how many the other also has occupied, and how many it
  // has free (at most -8). A measure of how well the two maps lie on each other (a wall of one on the free floor of the other is a conflict).
  std::uint64_t occ_agree = 0, occ_conflict = 0;
};

namespace join_detail {

struct Warp {  // one map's cells into the joined map's frame
  std::vector<Pose2> joined;   // the stations' joined poses, the joined map's frame
  std::vector<Pose2> back;     // per station: saved o joined^-1 (the joined frame to the map's own)
  Pose2 whole_back;            // with no station: the one transform back
  const TileGrid* layer[3] = {nullptr, nullptr, nullptr};

  // The map's own place of a point of the joined frame: the nearest stations' corrections, blended.
  void to_source(double qx, double qy, int nearest, double soft2, double* px, double* py) const {
    if (joined.empty()) {
      const double c = std::cos(whole_back.h), s = std::sin(whole_back.h);
      *px = whole_back.x + c * qx - s * qy;
      *py = whole_back.y + s * qx + c * qy;
      return;
    }
    int idx[8];
    double d2[8];
    int got = 0;
    const int want = std::min(std::max(nearest, 1), 8);
    for (std::size_t k = 0; k < joined.size(); ++k) {
      const double dx = joined[k].x - qx, dy = joined[k].y - qy, e = dx * dx + dy * dy;
      if (got < want) {
        idx[got] = static_cast<int>(k);
        d2[got] = e;
        ++got;
      } else {
        int worst = 0;
        for (int i = 1; i < got; ++i)
          if (d2[i] > d2[worst]) worst = i;
        if (e >= d2[worst]) continue;
        idx[worst] = static_cast<int>(k);
        d2[worst] = e;
      }
    }
    double sx = 0, sy = 0, sw = 0;
    for (int i = 0; i < got; ++i) {
      const Pose2& b = back[static_cast<std::size_t>(idx[i])];
      const double c = std::cos(b.h), s = std::sin(b.h), w = 1.0 / (d2[i] + soft2);
      sx += w * (b.x + c * qx - s * qy);
      sy += w * (b.y + s * qx + c * qy);
      sw += w;
    }
    *px = sx / sw;
    *py = sy / sw;
  }
};

using Tile = std::array<std::int8_t, TileGrid::kTileCells>;
using Tiles = std::map<std::pair<int, int>, Tile>;

inline void put(Tiles* t, int cx, int cy, std::int8_t v) {
  Tile& tile = (*t)[{TileGrid::tile_of(cx), TileGrid::tile_of(cy)}];  // (a new tile is all zero: unknown)
  tile[static_cast<std::size_t>(TileGrid::in_tile(cy)) * TileGrid::kTileSide + static_cast<std::size_t>(TileGrid::in_tile(cx))] = v;
}

inline std::vector<MapStore::TileRef> refs(const Tiles& t) {
  std::vector<MapStore::TileRef> out;
  for (const auto& kv : t) out.push_back(MapStore::TileRef{kv.first.first, kv.first.second, 1, kv.second.data()});
  return out;
}

inline bool copy_file_bytes(const std::string& from, std::vector<unsigned char>* bytes) { return map_dir_detail::read_whole(from, bytes, std::size_t{64} << 20); }

}  // namespace join_detail

// Step 2: A and B joined by T into a new map <out_root>/<out_id> (which must not exist). `name`: the saved map's name ("" none). `now_wall_ns`:
// the revision's time. A and B are only read.
inline JoinResult join_maps(const JoinSide& A, const JoinSide& B, const JoinTransform& T, const JoinConfig& cfg, const std::string& out_root, const std::string& out_id,
                            const std::string& name, std::int64_t now_wall_ns) {
  using namespace join_detail;
  JoinResult res;
  res.out_id = out_id;
  if (!T.ok) {
    res.why = "no transform: " + T.why;
    return res;
  }
  if (!valid_map_id(out_id)) {
    res.why = "not a usable map id: " + out_id;
    return res;
  }
  if (map_dir_detail::is_dir(out_root + "/" + out_id)) {
    res.why = out_root + "/" + out_id + " exists already: a join writes a new map";
    return res;
  }
  if (std::fabs(static_cast<double>(A.map.info.cell_m) - static_cast<double>(B.map.info.cell_m)) > 1e-6) {
    res.why = fmt("the maps' cells differ (%.3f m and %.3f m)", static_cast<double>(A.map.info.cell_m), static_cast<double>(B.map.info.cell_m));
    return res;
  }
  const std::size_t na = A.size(), nb = B.size();
  res.stations_a = na;
  res.stations_b = nb;

  // ---- the graph: both maps' stations, their own edges, the inter-map edges; solved once ----
  graph::PoseGraph g;
  std::vector<Pose2> placed;  // where each node started: A's saved, T o B's saved
  for (std::size_t k = 0; k < na; ++k) placed.push_back(A.pose(k));
  for (std::size_t k = 0; k < nb; ++k) placed.push_back(compose(T.t, B.pose(k)));
  for (std::size_t k = 0; k < placed.size(); ++k)
    g.add_node(placed[k].x, placed[k].y, placed[k].h, k < na ? A.map.info.stations[k].id : B.map.info.stations[k - na].id);
  const auto own_edges = [&](const JoinSide& M, int base) {
    for (std::size_t k = 1; k < M.size(); ++k) {
      const StationRow& row = M.map.info.stations[k];
      double cov[9] = {0.0004, 0, 0, 0, 0.0004, 0, 0, 0, 0.000025};  // (corrector.hpp restore_station's, for a manifest with no leg)
      if (row.has_odom)
        for (int c = 0; c < 9; ++c) cov[c] = row.leg_cov[c];
      cov[0] = std::max(cov[0], cfg.corr.odo_sd_floor_m * cfg.corr.odo_sd_floor_m);
      cov[4] = std::max(cov[4], cfg.corr.odo_sd_floor_m * cfg.corr.odo_sd_floor_m);
      cov[8] = std::max(cov[8], cfg.corr.odo_sd_floor_rad * cfg.corr.odo_sd_floor_rad);
      const Pose2 leg = between(M.pose(k - 1), M.pose(k));
      g.add_odometry(base + static_cast<int>(k) - 1, base + static_cast<int>(k), leg.x, leg.y, leg.h, cov);
    }
    for (const MatchRow& m : M.map.info.matches) {
      if (m.rejected || m.i >= M.size() || m.j >= M.size()) continue;
      g.add_match(base + static_cast<int>(m.i), base + static_cast<int>(m.j), m.delta, m.sd_delta, m.has_dir, m.alpha, m.sd_alpha, m.tag);
    }
  };
  own_edges(A, 0);
  own_edges(B, static_cast<int>(na));
  struct Inter {
    int edge;
    int a, b;  // node indices
    bool match;
    const JoinMatch* m;
  };
  std::vector<Inter> inter;
  const auto pose_edge = [&](int a, int b, const JoinSource& s, double extra_m, double extra_rad) {  // a full relative pose from the source's T
    const Pose2 pa = A.pose(static_cast<std::size_t>(a)), pb = compose(s.t, B.pose(static_cast<std::size_t>(b)));
    const Pose2 z = between(pa, pb);
    const double* ca = A.map.stations[static_cast<std::size_t>(a)]->cov;
    const double* cb = B.map.stations[static_cast<std::size_t>(b)]->cov;
    double cov[9] = {0, 0, 0, 0, 0, 0, 0, 0, 0};
    const Pose2 bb = B.pose(static_cast<std::size_t>(b));
    const double r2 = bb.x * bb.x + bb.y * bb.y;  // T's heading moves b by its distance from B's origin
    const double vxy = 0.5 * (s.cov[0] + s.cov[4]) + extra_m * extra_m + std::max(ca[0], ca[4]) + std::max(cb[0], cb[4]) + s.cov[8] * r2;
    cov[0] = cov[4] = vxy;
    cov[8] = s.cov[8] + extra_rad * extra_rad + ca[8] + cb[8];
    inter.push_back({g.add_odometry(a, static_cast<int>(na) + b, z.x, z.y, z.h, cov), a, static_cast<int>(na) + b, false, nullptr});
  };
  if (na > 0 && nb > 0) {
    for (const JoinSource& s : T.sources) {
      if (!s.usable) continue;
      if (s.kind == "home") pose_edge(0, 0, s, 0, 0);
      if (s.kind == "hand-over") {
        const Pose2 last{A.map.info.last_x, A.map.info.last_y, A.map.info.last_heading};
        const Pose2 leg = between(A.pose(na - 1), last);
        pose_edge(static_cast<int>(na) - 1, 0, s, cfg.corr.odo_m_per_m * std::hypot(leg.x, leg.y),
                  std::hypot(cfg.corr.odo_rad_per_leg, cfg.corr.odo_rad_per_rad * leg.h));
      }
    }
    for (const JoinMatch& m : T.matches) {
      if (!m.agrees) continue;
      const int nbj = static_cast<int>(na) + m.b;
      const Pose2 pa = placed[static_cast<std::size_t>(m.a)], pb = placed[static_cast<std::size_t>(nbj)];
      const bool dir = m.dir && std::hypot(pa.x - pb.x, pa.y - pb.y) >= cfg.corr.min_baseline_m;
      const int e = g.add_match(m.a, nbj, m.delta, m.sd_delta, dir, m.alpha, m.sd_alpha, m.a_id << 16 | (m.b_id & 0xffffu), m.place ? cfg.place_sd_m : 0.0);
      inter.push_back({e, m.a, nbj, true, &m});
    }
  }
  res.inter_edges = static_cast<int>(inter.size());
  std::vector<Pose2> joined = placed;
  if (!placed.empty() && g.edges().size() > 0) {
    const graph::SolveStats st = g.solve(cfg.corr.solve);
    res.iterations = st.iterations;
    res.cost_before = st.cost_before;
    res.cost_after = st.cost_after;
    if (!st.ok) {
      res.why = "the joined graph did not solve";
      return res;
    }
    for (std::size_t k = 0; k < placed.size(); ++k) {
      const graph::Node& n = g.nodes()[k];
      joined[k] = {n.x, n.y, n.h};
      const double mv = std::hypot(n.x - placed[k].x, n.y - placed[k].y);
      (k < na ? res.max_move_a_m : res.max_move_b_m) = std::max(k < na ? res.max_move_a_m : res.max_move_b_m, mv);
    }
    int match_edges = 0;
    for (const Inter& e : inter) {
      if (!e.match) continue;
      ++match_edges;
      if (g.edges()[static_cast<std::size_t>(e.edge)].rejected) ++res.inter_rejected;
    }
    if (match_edges > 0 && res.inter_rejected == match_edges && res.inter_edges == match_edges) {
      res.why = fmt("the joined graph rejected every one of the %.0f inter-map match edges", match_edges);
      return res;
    }
  }

  // ---- the joined map's frame: A's, or B's when only B was begun on the home marker ----
  Pose2 G;  // joined (A's frame) -> the output frame
  res.home = A.home() || B.home();
  if (!A.home() && B.home()) {
    res.frame_is_b = true;
    // B's origin in the joined frame: through the station of B nearest it (its correction), or T alone
    Pose2 origin = T.t;
    if (nb > 0) {
      std::size_t best = 0;
      for (std::size_t k = 1; k < nb; ++k)
        if (std::hypot(B.pose(k).x, B.pose(k).y) < std::hypot(B.pose(best).x, B.pose(best).y)) best = k;
      origin = compose(joined[na + best], inverse(B.pose(best)));
    }
    G = inverse(origin);
  }
  std::vector<Pose2> out_pose(joined.size());
  for (std::size_t k = 0; k < joined.size(); ++k) out_pose[k] = compose(G, joined[k]);
  const Pose2 frame_a = G, frame_b = compose(G, T.t);  // each map's own frame into the output's (the objects' measured poses)

  // ---- the warps and the grid re-drawn ----
  Warp wa, wb;
  for (std::size_t k = 0; k < na; ++k) {
    wa.joined.push_back(out_pose[k]);
    wa.back.push_back(compose(A.pose(k), inverse(out_pose[k])));
  }
  for (std::size_t k = 0; k < nb; ++k) {
    wb.joined.push_back(out_pose[na + k]);
    wb.back.push_back(compose(B.pose(k), inverse(out_pose[na + k])));
  }
  wa.whole_back = inverse(frame_a);
  wb.whole_back = inverse(frame_b);
  wa.layer[0] = A.map.grid.get();
  wa.layer[1] = A.map.surface.get();
  wa.layer[2] = A.map.stuck.get();
  wb.layer[0] = B.map.grid.get();
  wb.layer[1] = B.map.surface.get();
  wb.layer[2] = B.map.stuck.get();
  const double cell = static_cast<double>(A.map.info.cell_m);
  // the region: every source tile's corners carried forward (by the inverse of the nearest back-warp: the station's own correction)
  double x0 = 1e300, y0 = 1e300, x1 = -1e300, y1 = -1e300;
  const auto forward = [&](const JoinSide& M, const Warp& w, const Pose2& whole, double sx, double sy) {
    Pose2 f = whole;
    if (M.size() > 0) {
      std::size_t best = 0;
      double bd = 1e300;
      for (std::size_t k = 0; k < M.size(); ++k) {
        const double d = std::hypot(M.pose(k).x - sx, M.pose(k).y - sy);
        if (d < bd) {
          bd = d;
          best = k;
        }
      }
      f = inverse(w.back[best]);
    }
    const Pose2 q = compose(f, Pose2{sx, sy, 0});
    x0 = std::min(x0, q.x);
    y0 = std::min(y0, q.y);
    x1 = std::max(x1, q.x);
    y1 = std::max(y1, q.y);
  };
  for (int side = 0; side < 2; ++side) {
    const JoinSide& M = side == 0 ? A : B;
    const Warp& w = side == 0 ? wa : wb;
    for (int l = 0; l < 3; ++l) {
      if (w.layer[l] == nullptr) continue;
      w.layer[l]->for_each_tile([&](int tx, int ty, const std::int8_t*) {
        const double ex = static_cast<double>(tx) * TileGrid::kTileSide * cell, ey = static_cast<double>(ty) * TileGrid::kTileSide * cell;
        const double span = TileGrid::kTileSide * cell;
        for (int cx = 0; cx < 2; ++cx)
          for (int cy = 0; cy < 2; ++cy) forward(M, w, side == 0 ? frame_a : frame_b, ex + cx * span, ey + cy * span);
      });
    }
  }
  Tiles occ, surf, stuck;
  if (x0 <= x1) {
    const int cx0 = TileGrid::cell_of(static_cast<float>(x0), A.map.info.cell_m) - 10, cx1 = TileGrid::cell_of(static_cast<float>(x1), A.map.info.cell_m) + 10;
    const int cy0 = TileGrid::cell_of(static_cast<float>(y0), A.map.info.cell_m) - 10, cy1 = TileGrid::cell_of(static_cast<float>(y1), A.map.info.cell_m) + 10;
    if (static_cast<double>(cx1 - cx0) * static_cast<double>(cy1 - cy0) > 4e7) {
      res.why = fmt("the joined map would be %.0f by %.0f cells: too large", cx1 - cx0, cy1 - cy0);
      return res;
    }
    const double soft2 = cfg.warp_soft_m * cfg.warp_soft_m;
    for (int cy = cy0; cy <= cy1; ++cy)
      for (int cx = cx0; cx <= cx1; ++cx) {
        const double qx = (cx + 0.5) * cell, qy = (cy + 0.5) * cell;
        int v[2][3] = {{0, 0, 0}, {0, 0, 0}};
        for (int side = 0; side < 2; ++side) {
          const Warp& w = side == 0 ? wa : wb;
          if (w.layer[0] == nullptr && w.layer[1] == nullptr && w.layer[2] == nullptr) continue;
          double px = 0, py = 0;
          w.to_source(qx, qy, cfg.warp_nearest, soft2, &px, &py);
          const int sx = static_cast<int>(std::floor(px / cell)), sy = static_cast<int>(std::floor(py / cell));
          for (int l = 0; l < 3; ++l)
            if (w.layer[l] != nullptr) v[side][l] = w.layer[l]->get(sx, sy) + 0;  // (arithmetic promotes the signed byte; a plain int = int8_t trips bugprone-signed-char-misuse)
        }
        if (v[0][0] != 0 && v[1][0] != 0) ++res.cells_both;
        if (v[0][0] >= 8 || v[1][0] >= 8) {
          if (v[0][0] >= 8 && v[1][0] >= 8) ++res.occ_agree;
          else if (v[0][0] <= -8 || v[1][0] <= -8) ++res.occ_conflict;
        }
        const int o = std::min(cfg.clamp_hi, std::max(cfg.clamp_lo, v[0][0] + v[1][0]));
        if (o != 0) put(&occ, cx, cy, static_cast<std::int8_t>(o));
        const int sa = v[0][1], sb = v[1][1];
        const int so = sa != 0 && sb != 0 ? static_cast<int>(std::lround(0.5 * (sa + sb))) : (sa != 0 ? sa : sb);
        if (so != 0) put(&surf, cx, cy, static_cast<std::int8_t>(so));
        const int ko = std::max(v[0][2], v[1][2]);
        if (ko != 0) put(&stuck, cx, cy, static_cast<std::int8_t>(ko));
      }
  }
  res.tiles = occ.size();
  res.surface_tiles = surf.size();
  res.stuck_tiles = stuck.size();

  // ---- the off-limits rectangles: each moved with the station nearest it, its bounding box ----
  OffLimits off;
  bool any_off = false;
  for (int side = 0; side < 2; ++side) {
    const JoinSide& M = side == 0 ? A : B;
    const Warp& w = side == 0 ? wa : wb;
    if (!M.map.info.has_off_limits) continue;
    any_off = true;
    OffLimits src;
    if (!src.from_text(M.map.info.off_limits_text)) continue;
    for (std::size_t i = 0; i < src.size(); ++i) {
      const OffRect& r = src.at(i);
      const double mx = 0.5 * (r.x0 + r.x1), my = 0.5 * (r.y0 + r.y1);
      Pose2 f = side == 0 ? frame_a : frame_b;
      if (M.size() > 0) {
        std::size_t best = 0;
        for (std::size_t k = 1; k < M.size(); ++k)
          if (std::hypot(M.pose(k).x - mx, M.pose(k).y - my) < std::hypot(M.pose(best).x - mx, M.pose(best).y - my)) best = k;
        f = inverse(w.back[best]);
      }
      double bx0 = 1e300, by0 = 1e300, bx1 = -1e300, by1 = -1e300;
      for (int c = 0; c < 4; ++c) {
        const Pose2 q = compose(f, Pose2{c & 1 ? r.x1 : r.x0, c & 2 ? r.y1 : r.y0, 0});
        bx0 = std::min(bx0, q.x);
        by0 = std::min(by0, q.y);
        bx1 = std::max(bx1, q.x);
        by1 = std::max(by1, q.y);
      }
      if (off.add(bx0, by0, bx1, by1) != 0) ++res.off_limits;
    }
  }

  // ---- the objects and the revision ----
  MapDir md(out_root, out_id);
  std::uint64_t seq = 0;
  if (!md.open(&seq)) {
    res.why = md.error();
    return res;
  }
  RevisionInfo info;
  info.seq = seq;
  info.map_revision = 1;
  info.saved_wall_ns = now_wall_ns;
  info.clean = false;
  info.cell_m = A.map.info.cell_m;
  info.has_home = true;
  info.home_marker = res.home;
  std::uint32_t st_off = 0, kf_off = 0;
  for (const StationRow& r : A.map.info.stations) st_off = std::max(st_off, r.id + 1);
  for (const KeyframeRow& r : A.map.info.keyframes) kf_off = std::max(kf_off, r.id + 1);
  for (int side = 0; side < 2; ++side) {
    const JoinSide& M = side == 0 ? A : B;
    const std::size_t base = side == 0 ? 0 : na;
    const std::uint32_t sid_off = side == 0 ? 0 : st_off, kid_off = side == 0 ? 0 : kf_off;
    const Pose2 frame = side == 0 ? frame_a : frame_b;
    const std::string src = M.root + "/" + M.id;
    std::map<std::uint32_t, const KeyframeRow*> kfrows;
    for (const KeyframeRow& r : M.map.info.keyframes) kfrows[r.id] = &r;
    for (std::size_t k = 0; k < M.size(); ++k) {
      const StationRow& row = M.map.info.stations[k];
      const Pose2 corr = compose(out_pose[base + k], inverse(M.pose(k)));  // the station's correction, its own frame to the output's
      std::unique_ptr<Station> st(new Station(*M.map.stations[k]));
      const Pose2 measured = compose(frame, Pose2{st->x, st->y, st->heading});
      double c[9];
      rotate_cov(st->cov, frame.h, c);
      st->x = measured.x;
      st->y = measured.y;
      st->heading = measured.h;
      for (int i = 0; i < 9; ++i) st->cov[i] = c[i];
      st->id = row.id + sid_off;
      for (std::uint32_t i = 0; i < st->n_keyframes; ++i) st->keyframe_ids[i] += kid_off;
      std::int64_t stamp = row.stamp_wall_ns;
      {
        Station tmp;
        std::int64_t s2 = 0;
        if (read_station_object(map_dir_detail::object_path(src, "st", row.id, "rvst"), &tmp, &s2)) stamp = s2;
      }
      if (!md.write_station(*st, stamp)) {
        res.why = md.error();
        return res;
      }
      StationRow out = row;
      out.id = st->id;
      out.x = out_pose[base + k].x;
      out.y = out_pose[base + k].y;
      out.heading = out_pose[base + k].h;
      rotate_cov(row.cov, corr.h, out.cov);
      for (std::uint32_t& kid : out.keyframe_ids) kid += kid_off;
      out.has_odom = true;
      out.odom_x = out.x;
      out.odom_y = out.y;
      out.odom_h = out.heading;
      if (side == 1 && k == 0 && na > 0) {  // the leg a restore makes from A's last station to B's first: the join's own uncertainty
        const Pose2 leg = between(out_pose[na - 1], out_pose[na]);
        for (double& v : out.leg_cov) v = 0;
        out.leg_cov[0] = out.leg_cov[4] = 0.5 * (T.cov[0] + T.cov[4]) + T.cov[8] * (leg.x * leg.x + leg.y * leg.y);
        out.leg_cov[8] = T.cov[8];
      }
      info.stations.push_back(out);
      for (const std::uint32_t kid : row.keyframe_ids) {
        const auto it = kfrows.find(kid);
        if (it == kfrows.end()) {
          res.why = "map " + M.id + ": station " + std::to_string(row.id) + " names keyframe " + std::to_string(kid) + ", which its manifest does not list";
          return res;
        }
        KeyframeRow kr = *it->second;
        KeyframeRow obj;
        std::int64_t t_boot = 0;
        FeatureSet fs;
        std::vector<unsigned char> jpeg;
        if (!read_keyframe_object(map_dir_detail::object_path(src, "kf", kid, "rvkf"), &obj, &t_boot, &fs) ||
            !copy_file_bytes(map_dir_detail::object_path(src, "kf", kid, "jpg"), &jpeg)) {
          res.why = "map " + M.id + ": keyframe " + std::to_string(kid) + " cannot be read";
          return res;
        }
        const Pose2 kp = compose(corr, Pose2{kr.x, kr.y, kr.heading});
        kr.id = kid + kid_off;
        kr.station_id = st->id;
        kr.x = kp.x;
        kr.y = kp.y;
        kr.heading = kp.h;
        if (!md.write_keyframe(&kr, t_boot, jpeg.data(), jpeg.size(), fs)) {
          res.why = md.error();
          return res;
        }
        info.keyframes.push_back(kr);
        ++res.keyframes;
      }
    }
    for (const MatchRow& m : M.map.info.matches) {
      MatchRow o = m;
      o.i += static_cast<std::uint32_t>(base);
      o.j += static_cast<std::uint32_t>(base);
      info.matches.push_back(o);
    }
  }
  for (const Inter& e : inter) {  // the inter-map match edges, kept like the corrector's own
    if (!e.match) continue;
    const graph::Edge& ge = g.edges()[static_cast<std::size_t>(e.edge)];
    MatchRow o;
    o.i = static_cast<std::uint32_t>(e.a);
    o.j = static_cast<std::uint32_t>(e.b);
    o.tag = ge.tag;
    o.delta = ge.delta;
    o.sd_delta = ge.sd_delta;
    o.has_dir = ge.has_dir;
    o.alpha = ge.alpha;
    o.sd_alpha = ge.sd_alpha;
    o.rejected = ge.rejected;
    info.matches.push_back(o);
  }
  // the last pose: the newer map's, carried by its nearest station
  {
    const bool b_newer = B.map.info.saved_wall_ns >= A.map.info.saved_wall_ns;
    const JoinSide& M = b_newer ? B : A;
    const Warp& w = b_newer ? wb : wa;
    if (M.map.info.have_last_pose) {
      const Pose2 lp{M.map.info.last_x, M.map.info.last_y, M.map.info.last_heading};
      Pose2 f = b_newer ? frame_b : frame_a;
      if (M.size() > 0) {
        std::size_t best = 0;
        for (std::size_t k = 1; k < M.size(); ++k)
          if (std::hypot(M.pose(k).x - lp.x, M.pose(k).y - lp.y) < std::hypot(M.pose(best).x - lp.x, M.pose(best).y - lp.y)) best = k;
        f = inverse(w.back[best]);
      }
      const Pose2 q = compose(f, lp);
      info.have_last_pose = true;
      info.last_x = q.x;
      info.last_y = q.y;
      info.last_heading = q.h;
    }
    const RevisionInfo& n = M.map.info;
    const RevisionInfo& o = (b_newer ? A : B).map.info;
    if (n.has_floors || o.has_floors) {
      info.has_floors = true;
      for (int k = 0; k < 4; ++k) info.floors[k] = n.has_floors ? n.floors[k] : o.floors[k];
    }
  }
  if (any_off) {
    info.has_off_limits = true;
    info.off_limits_text = off.to_text();
  }
  const bool b_newer = B.map.info.saved_wall_ns >= A.map.info.saved_wall_ns;
  const std::vector<unsigned char>& fm = !(b_newer ? B : A).map.floor_model.empty() ? (b_newer ? B : A).map.floor_model : (b_newer ? A : B).map.floor_model;
  const std::vector<MapStore::TileRef> to = refs(occ), ts = refs(surf), tk = refs(stuck);
  if (!md.commit(&info, to.data(), to.size(), &ts, &tk, 1, 1, &fm)) {
    res.why = md.error();
    return res;
  }
  if (!name.empty()) {
    std::string err;
    if (!map_dir_detail::atomic_write(out_root + "/" + out_id + "/name", name.data(), name.size(), &err)) {
      res.why = "joined, but the name was not written: " + err;
      return res;
    }
  }
  res.ok = true;
  return res;
}

}  // namespace slam
}  // namespace rover

#endif  // ROVER_SLAM_MAP_JOIN_HPP
