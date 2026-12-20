// pi/slam/map_find.hpp: where on a saved map is the rover, from a standing sweep or a few (rover-bot#45 Next 5, docs/2026-12-18-find-on-map.md)?
// Given the sweeps' keyframes as StationRecs (pans known; their poses only against each other, the odometry's over the last legs) and the map's
// stations at their saved poses: a pose on the map, or "not found" with the reason. Pure (no I/O, no clock): slam_find.cpp runs it over saved maps.
// It allocates (about 2 MB a station matched): never on rs-core.
// NOT USED BY THE ROVER TO FIND ITSELF (a join with an operator's alignment looks B's stations up with it, and asks three that agree with each other
// and with the operator: map_join.hpp search_check, docs/2026-12-20-join-guided.md): on held-out maps 4 of its 285 finds on the twin were wrong (about 1 m, along a wall whose texture repeats) and at least 2 on real
// maps; away from the runs' common start it was 4 of 87. The bar for a start that trusts it was none. Read the record before wiring it.
//
// WHY NOT match_pair'S VERDICTS. With no estimate there is no odometry gate (station_match.hpp odometry_disagrees), a pair gives no distance, and
// the matcher accepts few pairs of two different visits (on the twin 72 % of sweeps have no accepted pair at all, 1 % have three). But a pair the
// matcher refuses still holds matches of the true motion. So the pairs do not each give a verdict here: all their matches vote for ONE pose.
//
// 1. THE MATCHES. The map's stations that look most like the sweep (screen_score, the best `candidates`) are matched with it (pool_matches: the
//    matcher's own descriptor matches, twins and duplicates out; the ratio test looser, the vote can stand wrong matches), as rays.
// 2. A PAIR'S VOTE. A match fits a motion (delta the heading change, alpha the direction of travel) when its epipolar constraint
//    a . (t x R b) = 0 holds (match_geometry.hpp). For a given alpha that is A cos(delta) + B sin(delta) + C = 0: at most two deltas, in closed form.
//    So each match marks, for every alpha (5 degrees), the deltas (1 degree) it fits within inlier_rad, in front of both cameras: a table of inlier
//    counts over all motions, with no sampling. THE DISTANCE comes in through what a point can be: for a distance between the cameras the match is a
//    point at a depth in metres, and one under the floor (the lens is low: a third of the picture looks down), nearer than near_m or past
//    far_point_m does not count. So there is a table for each bin of distance. A map bends (its saved poses are its odometry's), so a pose asks each
//    station for the best count within a tolerance: slack_head of heading, and slack_m of place (all round when the two are at one place: no
//    parallax, no direction).
// 3. A COUNT'S WORTH. c of a station's n matches fit by chance at a share p0 (the mean of its own table). Its worth is the binomial log likelihood
//    ratio L = n KL(c/n || p0), in nats, damped to worth_soft ln(1 + L / worth_soft): one station, however many matches, is one witness (a repeated
//    texture fits a wrong motion with a hundred matches). Damped, not cut off: a cut makes every pose round a good one tie.
// 4. THE POSE. Every pose round the map's stations (pos_step, 1 degree) is scored by the sum of the stations' worths, over all the sweeps, each at its
//    own place from that pose: the best is the answer, and the best one that is another place (over rival_m or rival_deg away) is the runner-up. The
//    pose given is the mean of exp(score) round the best.
// 5. FOUND only when at least min_agree stations agree (a worth of agree_worth or more) and some of them stand apart (spread_m), the score is at
//    least min_score, and it leads the runner-up's by min_lead (scores are log likelihoods: what counts is the difference). A wrong "found" is
//    much worse than "not found" (the rover would draw into the wrong place of a saved map).
#ifndef ROVER_SLAM_MAP_FIND_HPP
#define ROVER_SLAM_MAP_FIND_HPP

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <string>
#include <vector>

#include "corrector.hpp"
#include "station_match.hpp"

namespace rover {
namespace slam {

struct FindConfig {
  StationMatchParams match;        // the matcher's settings (corrector_setup.hpp); a station with a camera of its own is matched through it
  double head_ahead_m = 0.08;      // the pan axis ahead of the body's centre
  int candidates = 24;             // the stations matched with each sweep: those that look most alike
  double ratio = 1.0;              // the descriptor matches' ratio test (the matcher's own is 0.8); they must still be mutual
  int min_matches = 5;             // a station with fewer says nothing
  double inlier_rad = 0.005;       // a match fits a motion within this (Sampson distance)
  double max_delta_tol_deg = 3.0;  // a match whose delta is looser than this at an alpha says nothing there
  double slack_head_deg = 1.0;     // how far a station's saved heading may be off its neighbours' (the map's drift)
  double slack_m = 0.12;           // ... and its place, with the sweep's own place in the grid
  double worth_soft = 25.0;        // a station's worth grows as the logarithm past this (nats)
  double pos_step_m = 0.10;
  double reach_m = 2.0;            // poses are tried this far outside the box round the stations matched
  // What a triangulated point may be: the lens's height over the floor (a station with a camera of its own has its own), the least distance, the
  // furthest, and how far the floor and the body's level are trusted.
  double cam_height_m = 0.119;
  double near_m = 0.10, far_point_m = 8.0;
  double floor_slack_m = 0.03, floor_slack_rad = 0.03;
  double rival_m = 0.5, rival_deg = 15.0;
  // The verdict, for ONE sweep (set on the tuning half of docs/2026-12-18-find-on-map.md, where it gave no wrong "found"; several sweeps add their
  // scores and their leads up, and these numbers are too low for them).
  double agree_worth = 5.0;
  int min_agree = 3;
  double spread_m = 0.3;           // two agreeing stations at least this far apart
  int min_places = 1;              // the agreeing stations stand at this many places (FindResult::places); 1: off. 3 was tried AFTER the held-out run
                                   // (the record, section 3): it takes out 2 of the 4 wrong finds, so it is no cure, and its gain is not evidence
  double min_score = 160.0;
  double min_lead = 40.0;          // over the runner-up's score
};

struct FindWitness {
  int index = 0;                   // the station (index into the map's)
  std::uint32_t id = 0;
  double worth = 0;                // nats, at the best pose, of the sweep it agrees with best
  double matches = 0, inliers = 0; // pooled, and those that fit the pose's motion
  double dist_m = 0;               // from the sweep's camera to the station's
};

struct FindResult {
  bool found = false;
  std::string why;                 // !found: the reason
  Pose2 pose;                      // the body's at the last sweep, in the map's frame (the best, also when not found)
  double sd_m = 0, sd_rad = 0;
  double score = 0;
  Pose2 rival;
  double rival_score = 0;
  int agree = 0;
  double spread_m = 0;             // the furthest apart two agreeing stations are
  int places = 0;                  // the agreeing stations, best first, that stand over FindConfig::spread_m from every one counted before
  std::vector<FindWitness> witnesses;  // worth > 0 at the best pose, best first
  int screened = 0, matched = 0;
};

namespace find_detail {

constexpr int kAlpha = 72, kDelta = 360;  // 5 degrees and 1 degree
constexpr double kAlphaStep = 2 * geom::kPi / kAlpha, kDeltaStep = 2 * geom::kPi / kDelta;
constexpr std::size_t kRow = static_cast<std::size_t>(kDelta), kTable = static_cast<std::size_t>(kAlpha) * kRow;
// The distance between the two cameras, in bins (metres, the last one's end is as far as a station says anything).
constexpr int kBins = 8;
constexpr double kEdge[kBins + 1] = {0.0, 0.15, 0.30, 0.50, 0.75, 1.05, 1.50, 2.10, 3.00};

inline int wrap_index(int k, int n) {
  k %= n;
  return k < 0 ? k + n : k;
}

inline int heading_index(double h) { return wrap_index(static_cast<int>(std::lround(h / kDeltaStep)), kDelta); }

inline int bin_at(double dist) {
  for (int b = 0; b < kBins; ++b)
    if (dist < kEdge[b + 1]) return b;
  return -1;
}

// A station's pair with a sweep: tables over [distance bin][alpha][delta].
struct Vote {
  int index = 0;
  double ax = 0, ay = 0, ah = 0;   // the station's camera and heading in the map
  int turn = 0;                    // its heading in steps of delta
  int n = 0;                       // matches with a say
  std::vector<float> worth[kBins];
  std::vector<std::uint16_t> count[kBins];
};

// The distances between the cameras at which a match, fitting a motion with the point `depth` (per metre moved) along the ray, is a point that can
// be: not nearer than near_m, not under the floor (a ray going down meets it at height / -z), not beyond far_point_m. The depth is as uncertain as
// the angle between the two rays (about 1 / depth).
inline void distance_range(double depth, double z, double height, const FindConfig& cfg, double* lo, double* hi) {
  const double ang = 1.0 / depth, e = 2.0 * cfg.inlier_rad;
  const double least = 1.0 / (ang + e), most = ang > e ? 1.0 / (ang - e) : 1e9;
  double end = cfg.far_point_m;
  if (-z > cfg.floor_slack_rad) end = std::min(end, (height + cfg.floor_slack_m) / (-z - cfg.floor_slack_rad));
  *hi = std::min(*hi, end / least);
  *lo = std::max(*lo, cfg.near_m / most);
}

// The matches' counts over the motions: count[bin][alpha * kDelta + delta].
inline void count_motions(const std::vector<geom::RayMatch>& rays, double height_a, double height_b, const FindConfig& cfg, std::vector<std::uint16_t>* count) {
  // (as differences along the bins first: a match fits a run of them)
  std::vector<std::int16_t> diff((kBins + 1) * kTable, 0);
  const double tol_cap = cfg.max_delta_tol_deg * geom::kPi / 180.0;
  for (int ia = 0; ia < kAlpha; ++ia) {
    const double alpha = ia * kAlphaStep, ca = std::cos(alpha), sa = std::sin(alpha);
    for (const geom::RayMatch& m : rays) {
      const double A = m.a.z * (ca * m.b.y - sa * m.b.x), B = m.a.z * (ca * m.b.x + sa * m.b.y), C = m.b.z * (m.a.x * sa - m.a.y * ca);
      const double R = std::hypot(A, B);
      if (R < 1e-6 || std::fabs(C) > R) continue;
      const double phi = std::atan2(B, A), half = std::acos(-C / R);
      for (int sgn = -1; sgn <= 1; sgn += 2) {
        const double delta = geom::wrap(phi + sgn * half);
        const geom::detail::Eval e = geom::detail::eval(m, delta, alpha);
        if (!(e.depth_a > 0 && e.depth_b > 0)) continue;
        double lo = 0, hi = kEdge[kBins];
        distance_range(e.depth_a, m.a.z, height_a, cfg, &lo, &hi);
        distance_range(e.depth_b, m.b.z, height_b, cfg, &lo, &hi);
        int b0 = 0, b1 = kBins;
        while (b0 < kBins && kEdge[b0 + 1] <= lo) ++b0;
        while (b1 > b0 && kEdge[b1 - 1] >= hi) --b1;
        if (b0 >= b1) continue;
        const double h = 1e-4;
        const double slope = std::fabs(geom::detail::eval(m, delta + h, alpha).d - geom::detail::eval(m, delta - h, alpha).d) / (2 * h);
        if (slope * tol_cap < cfg.inlier_rad) continue;  // says next to nothing of delta at this alpha
        const double tol = cfg.inlier_rad / slope;
        const int d0 = static_cast<int>(std::ceil((delta - tol) / kDeltaStep - 0.5)), d1 = static_cast<int>(std::floor((delta + tol) / kDeltaStep + 0.5));
        for (int k = d0; k <= d1; ++k) {
          const std::size_t at = static_cast<std::size_t>(ia) * kRow + static_cast<std::size_t>(wrap_index(k, kDelta));
          ++diff[static_cast<std::size_t>(b0) * kTable + at];
          --diff[static_cast<std::size_t>(b1) * kTable + at];
        }
      }
    }
  }
  std::vector<std::int16_t> run(kTable, 0);
  for (int b = 0; b < kBins; ++b) {
    count[b].resize(kTable);
    const std::int16_t* d = &diff[static_cast<std::size_t>(b) * kTable];
    for (std::size_t i = 0; i < kTable; ++i) {
      run[i] = static_cast<std::int16_t>(run[i] + d[i]);
      count[b][i] = static_cast<std::uint16_t>(run[i]);
    }
  }
}

// The largest count within `da` steps of alpha and `dd` of delta, in place.
inline void spread_counts(std::vector<std::uint16_t>* c, int da, int dd, std::vector<std::uint16_t>* tmp) {
  std::vector<std::uint16_t>& v = *c;
  tmp->assign(kTable, 0);
  for (int a = 0; a < kAlpha; ++a) {  // along delta
    const std::uint16_t* in = &v[static_cast<std::size_t>(a) * kRow];
    std::uint16_t* out = &(*tmp)[static_cast<std::size_t>(a) * kRow];
    for (int k = -dd; k <= dd; ++k) {
      const int off = wrap_index(k, kDelta);
      for (int d = 0; d < kDelta - off; ++d) out[d] = std::max(out[d], in[d + off]);
      for (int d = kDelta - off; d < kDelta; ++d) out[d] = std::max(out[d], in[d + off - kDelta]);
    }
  }
  std::fill(v.begin(), v.end(), static_cast<std::uint16_t>(0));
  const bool all = 2 * da + 1 >= kAlpha;
  for (int a = 0; a < (all ? 1 : kAlpha); ++a) {  // along alpha
    std::uint16_t* out = &v[static_cast<std::size_t>(a) * kRow];
    for (int k = all ? 0 : -da; k <= (all ? kAlpha - 1 : da); ++k) {
      const std::uint16_t* in = &(*tmp)[static_cast<std::size_t>(wrap_index(a + k, kAlpha)) * kRow];
      for (int d = 0; d < kDelta; ++d) out[d] = std::max(out[d], in[d]);
    }
  }
  for (int a = 1; all && a < kAlpha; ++a) std::copy(v.begin(), v.begin() + kDelta, v.begin() + static_cast<long>(a) * kDelta);
}

inline void make_vote(const std::vector<geom::RayMatch>& rays, double height_a, double height_b, const FindConfig& cfg, Vote* v) {
  v->n = static_cast<int>(rays.size());
  count_motions(rays, height_a, height_b, cfg, v->count);
  const int dd = static_cast<int>(std::lround(cfg.slack_head_deg * geom::kPi / 180.0 / kDeltaStep));
  std::vector<std::uint16_t> tmp;
  for (int b = 0; b < kBins; ++b) {
    std::vector<std::uint16_t>& c = v->count[b];
    const double mid = 0.5 * (kEdge[b] + kEdge[b + 1]);  // how far off the direction may be: the place's slack seen from the station
    spread_counts(&c, b == 0 || mid <= cfg.slack_m ? kAlpha : static_cast<int>(std::ceil(std::asin(cfg.slack_m / mid) / kAlphaStep)), dd, &tmp);
    double sum = 0;
    for (const std::uint16_t x : c) sum += x;
    const double n = std::max(1, v->n);
    const double p0 = std::min(0.9, std::max(sum / static_cast<double>(kTable) / n, 0.5 / n));
    std::vector<float> of(static_cast<std::size_t>(v->n) * 2 + 1, 0.0f);  // (a match whose two roots meet counts twice there: capped at n)
    for (std::size_t k = 0; k < of.size(); ++k) {
      const double q = std::min(1.0, static_cast<double>(k) / n);
      if (q <= p0) continue;
      const double kl = q * std::log(q / p0) + (q < 1.0 ? (1 - q) * std::log((1 - q) / (1 - p0)) : 0.0);
      of[k] = static_cast<float>(cfg.worth_soft * std::log1p(n * kl / cfg.worth_soft));
    }
    v->worth[b].resize(kTable);
    for (std::size_t i = 0; i < kTable; ++i) v->worth[b][i] = of[c[i]];
  }
}

// The row (over delta) of a station's table for a sweep's camera at (x, y); -1: too far to say.
inline int row_at(const Vote& v, double x, double y, int* bin) {
  const double dx = x - v.ax, dy = y - v.ay;
  *bin = bin_at(std::hypot(dx, dy));
  if (*bin < 0) return -1;
  return wrap_index(static_cast<int>(std::lround((std::atan2(dy, dx) - v.ah) / kAlphaStep)), kAlpha) * kDelta;
}

// The poses tried: cells of pos_step, kDelta headings each.
struct Grid {
  double x0 = 0, y0 = 0, step = 0.1;
  int nx = 0, ny = 0;
  std::size_t cells() const { return static_cast<std::size_t>(nx) * static_cast<std::size_t>(ny); }
  std::size_t at(int ix, int iy) const { return (static_cast<std::size_t>(iy) * static_cast<std::size_t>(nx) + static_cast<std::size_t>(ix)) * kRow; }
  Pose2 pose(std::size_t k) const {
    const std::size_t c = k / kRow, width = static_cast<std::size_t>(nx), ix = c % width, iy = c / width;
    return {x0 + static_cast<double>(ix) * step, y0 + static_cast<double>(iy) * step, geom::wrap(static_cast<double>(k % kRow) * kDeltaStep)};
  }
};

// One sweep's scores with its CAMERA at each cell.
inline void score_sweep(const std::vector<Vote>& votes, const Grid& g, std::vector<float>* score) {
  score->assign(g.cells() * kRow, 0.0f);
  for (int iy = 0; iy < g.ny; ++iy)
    for (int ix = 0; ix < g.nx; ++ix) {
      float* s = &(*score)[g.at(ix, iy)];
      for (const Vote& v : votes) {
        int bin = 0;
        const int row = row_at(v, g.x0 + ix * g.step, g.y0 + iy * g.step, &bin);
        if (row < 0) continue;
        // heading h of the sweep is delta = h - the station's: the row turned by the station's heading
        const float* w = &v.worth[bin][static_cast<std::size_t>(row)];
        for (int h = v.turn; h < kDelta; ++h) s[h] += w[h - v.turn];
        for (int h = 0; h < v.turn; ++h) s[h] += w[h - v.turn + kDelta];
      }
    }
}

}  // namespace find_detail

// `stations`: the map's, at their saved poses (StationRec x, y, heading). `sweeps`: the rover's, oldest first, at their poses in one frame of their
// own (only how they lie to each other counts; one sweep: any pose). `skip` (empty, or one flag a station): left out, for a hold-out.
inline FindResult find_on_map(const std::vector<StationRec>& stations, const std::vector<StationRec>& sweeps, const FindConfig& cfg,
                              const std::vector<char>& skip = {}) {
  using namespace find_detail;
  FindResult out;
  if (sweeps.empty()) {
    out.why = "no sweep";
    return out;
  }
  MatchScratch scratch;
  StationMatchParams mp = cfg.match;
  mp.desc.ratio = cfg.ratio;
  const auto height = [&](const StationRec& s) { return s.own_camera && s.camera.mounted ? s.camera.mount.pivot_height_m : cfg.cam_height_m; };
  struct Cand {
    int score, index;
  };
  std::vector<std::vector<Vote>> votes(sweeps.size());
  std::vector<char> voted(stations.size(), 0);
  double x0 = 1e9, y0 = 1e9, x1 = -1e9, y1 = -1e9;
  for (std::size_t q = 0; q < sweeps.size(); ++q) {
    std::vector<Cand> cands;
    for (std::size_t k = 0; k < stations.size(); ++k) {
      if (k < skip.size() && skip[k]) continue;
      const int s = screen_score(stations[k], sweeps[q], cfg.match, &scratch);
      ++out.screened;
      if (s >= cfg.match.screen_min) cands.push_back({s, static_cast<int>(k)});
    }
    std::stable_sort(cands.begin(), cands.end(), [](const Cand& a, const Cand& b) { return a.score > b.score; });
    if (static_cast<int>(cands.size()) > cfg.candidates) cands.resize(static_cast<std::size_t>(cfg.candidates));
    for (const Cand& c : cands) {
      const StationRec& st = stations[static_cast<std::size_t>(c.index)];
      PairMatch pm;
      std::vector<geom::RayMatch> rays, kept;
      pool_matches(st, sweeps[q], mp, &scratch, &pm, &rays);
      ++out.matched;
      for (const geom::RayMatch& r : rays)
        if (std::fabs(r.a.z) + std::fabs(r.b.z) >= cfg.match.two_view.min_leverage) kept.push_back(r);  // (the horizon fits any motion)
      if (static_cast<int>(kept.size()) < cfg.min_matches) continue;
      Vote v;
      v.index = c.index;
      v.ah = st.heading;
      v.turn = heading_index(st.heading);
      v.ax = st.x + std::cos(st.heading) * cfg.head_ahead_m;
      v.ay = st.y + std::sin(st.heading) * cfg.head_ahead_m;
      make_vote(kept, height(st), height(sweeps[q]), cfg, &v);
      x0 = std::min(x0, v.ax);
      y0 = std::min(y0, v.ay);
      x1 = std::max(x1, v.ax);
      y1 = std::max(y1, v.ay);
      voted[static_cast<std::size_t>(c.index)] = 1;
      votes[q].push_back(std::move(v));
    }
  }
  const int n_voted = static_cast<int>(std::count(voted.begin(), voted.end(), 1));
  if (n_voted < cfg.min_agree) {
    out.why = "too few stations look like the view (" + std::to_string(n_voted) + ")";
    return out;
  }

  // The last sweep's camera over the grid; the sweeps before it each at its own place from there.
  Grid g;
  g.step = cfg.pos_step_m;
  g.x0 = x0 - cfg.reach_m;
  g.y0 = y0 - cfg.reach_m;
  g.nx = static_cast<int>((x1 - x0 + 2 * cfg.reach_m) / g.step) + 1;
  g.ny = static_cast<int>((y1 - y0 + 2 * cfg.reach_m) / g.step) + 1;
  const auto camera = [&](const StationRec& s) {
    return Pose2{s.x + std::cos(s.heading) * cfg.head_ahead_m, s.y + std::sin(s.heading) * cfg.head_ahead_m, s.heading};
  };
  std::vector<Pose2> from_last;  // each sweep's camera in the last one's
  for (const StationRec& s : sweeps) from_last.push_back(between(camera(sweeps.back()), camera(s)));
  std::vector<float> score, part;
  score_sweep(votes.back(), g, &score);
  for (std::size_t q = 0; q + 1 < sweeps.size(); ++q) {
    if (votes[q].empty()) continue;
    score_sweep(votes[q], g, &part);
    const Pose2& r = from_last[q];
    const int turn = heading_index(r.h);
    for (int d = 0; d < kDelta; ++d) {
      const double c = std::cos(d * kDeltaStep), s = std::sin(d * kDeltaStep);
      const int ox = static_cast<int>(std::lround((c * r.x - s * r.y) / g.step)), oy = static_cast<int>(std::lround((s * r.x + c * r.y) / g.step));
      const std::size_t dq = static_cast<std::size_t>(wrap_index(d + turn, kDelta));
      for (int iy = std::max(0, -oy); iy < std::min(g.ny, g.ny - oy); ++iy)
        for (int ix = std::max(0, -ox); ix < std::min(g.nx, g.nx - ox); ++ix)
          score[g.at(ix, iy) + static_cast<std::size_t>(d)] += part[g.at(ix + ox, iy + oy) + dq];
    }
  }
  std::size_t best = 0;
  for (std::size_t k = 1; k < score.size(); ++k)
    if (score[k] > score[best]) best = k;
  out.score = static_cast<double>(score[best]);
  const Pose2 b = g.pose(best);

  // the pose: the mean of exp(score) over this place; the runner-up: the best of any other
  double sw = 0, sx = 0, sy = 0, sh = 0, sxx = 0, shh = 0, rival_score = -1;
  std::size_t rival = 0;
  for (std::size_t c = 0; c < score.size(); c += kRow) {
    const Pose2 p = g.pose(c);
    const double dx = p.x - b.x, dy = p.y - b.y;
    const bool near = std::hypot(dx, dy) <= cfg.rival_m;
    for (std::size_t d = 0; d < kRow; ++d) {
      const double s = static_cast<double>(score[c + d]);
      if (s <= rival_score && s < out.score - 12.0) continue;
      const double dh = geom::wrap(static_cast<double>(d) * kDeltaStep - b.h);
      if (near && std::fabs(dh) <= cfg.rival_deg * geom::kPi / 180.0) {
        const double w = std::exp(s - out.score);
        sw += w;
        sx += w * dx;
        sy += w * dy;
        sh += w * dh;
        sxx += w * (dx * dx + dy * dy);
        shh += w * dh * dh;
      } else if (s > rival_score) {
        rival_score = s;
        rival = c + d;
      }
    }
  }
  const double mx = sx / sw, my = sy / sw, mh = sh / sw;
  const auto body = [&](const Pose2& cam) {
    return Pose2{cam.x - std::cos(cam.h) * cfg.head_ahead_m, cam.y - std::sin(cam.h) * cfg.head_ahead_m, cam.h};
  };
  out.pose = body({b.x + mx, b.y + my, geom::wrap(b.h + mh)});
  const double var_m = std::max(0.0, 0.5 * (sxx / sw - mx * mx - my * my)), var_h = std::max(0.0, shh / sw - mh * mh);
  const double floor_h = cfg.match.two_view.sd_floor_delta_deg * geom::kPi / 180.0;
  out.sd_m = std::sqrt(var_m + cfg.slack_m * cfg.slack_m);
  out.sd_rad = std::sqrt(var_h + floor_h * floor_h);
  out.rival_score = std::max(0.0, rival_score);
  out.rival = body(g.pose(rival));

  // who agrees: each station once, by the sweep it agrees with best
  for (std::size_t q = 0; q < sweeps.size(); ++q) {
    const Pose2 cam = compose(b, from_last[q]);
    for (const Vote& v : votes[q]) {
      int bin = 0;
      const int row = row_at(v, cam.x, cam.y, &bin);
      if (row < 0) continue;
      const std::size_t i = static_cast<std::size_t>(row) + static_cast<std::size_t>(wrap_index(heading_index(cam.h) - v.turn, kDelta));
      FindWitness w;
      w.index = v.index;
      w.id = stations[static_cast<std::size_t>(v.index)].id;
      w.worth = static_cast<double>(v.worth[bin][i]);
      w.matches = v.n;
      w.inliers = v.count[bin][i];
      w.dist_m = std::hypot(cam.x - v.ax, cam.y - v.ay);
      if (!(w.worth > 0)) continue;
      const auto same = std::find_if(out.witnesses.begin(), out.witnesses.end(), [&](const FindWitness& o) { return o.index == w.index; });
      if (same == out.witnesses.end()) out.witnesses.push_back(w);
      else if (same->worth < w.worth) *same = w;
    }
  }
  std::stable_sort(out.witnesses.begin(), out.witnesses.end(), [](const FindWitness& p, const FindWitness& q) { return p.worth > q.worth; });
  std::vector<const StationRec*> places;
  for (std::size_t i = 0; i < out.witnesses.size() && out.witnesses[i].worth >= cfg.agree_worth; ++i) {
    ++out.agree;
    const StationRec& p = stations[static_cast<std::size_t>(out.witnesses[i].index)];
    for (std::size_t k = 0; k < i; ++k) {
      const StationRec& q = stations[static_cast<std::size_t>(out.witnesses[k].index)];
      out.spread_m = std::max(out.spread_m, std::hypot(p.x - q.x, p.y - q.y));
    }
    if (std::all_of(places.begin(), places.end(), [&](const StationRec* q) { return std::hypot(p.x - q->x, p.y - q->y) > cfg.spread_m; })) places.push_back(&p);
  }
  out.places = static_cast<int>(places.size());
  if (out.agree < cfg.min_agree) out.why = "too few stations agree on a pose";
  else if (out.spread_m < cfg.spread_m) out.why = "the stations that agree all stand at one place";
  else if (out.places < cfg.min_places) out.why = "the stations that agree stand at too few places";
  else if (out.score < cfg.min_score) out.why = "the stations' agreement is too weak";
  else if (out.score - out.rival_score < cfg.min_lead) out.why = "ambiguous: another place fits nearly as well";
  out.found = out.why.empty();
  return out;
}

}  // namespace slam
}  // namespace rover

#endif  // ROVER_SLAM_MAP_FIND_HPP
