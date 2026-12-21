// Host test of the station corrector (pi/slam/corrector.hpp) with a stand-in matcher that knows the true poses: a square tour of
// ten stations whose odometry drifts (3 % too long, 2 degrees of turn bias a leg), loop closures that the matcher reports with
// noise, and a wrong match that the graph must throw out. Checks the end error and the mean station error against the truth with and
// without corrections, the correction C (map = C o odom), and which stations are reported as moved. Then the match look (rover-bot#45 Next 2) on a
// synthetic room with the real matcher: two stations facing apart give no candidate, the look's station facing the earlier one's way is matched and
// gets its edge, and wrong pairs (a heading or a place the estimate cannot have got that wrong, two candidates that disagree) are still refused.
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <vector>

#include "corrector.hpp"

namespace {

using namespace rover::slam;

int failures = 0;
void check(bool ok, const char* what, double got = 0, double want = 0) {
  if (!ok) {
    std::fprintf(stderr, "FAIL: %s (got %g, want %g)\n", what, got, want);
    ++failures;
  }
}

struct Rnd {
  std::uint64_t s = 0x9E3779B97F4A7C15ull;
  double u() {
    s ^= s << 13;
    s ^= s >> 7;
    s ^= s << 17;
    return static_cast<double>(s >> 11) / 9007199254740992.0;
  }
  double n() {
    const double a = std::max(u(), 1e-12), b = u();
    return std::sqrt(-2 * std::log(a)) * std::cos(6.283185307179586 * b);
  }
};

constexpr double kPi = 3.14159265358979323846;
double rad(double d) { return d * kPi / 180.0; }

std::vector<Pose2> tour() {
  return {{0, 0, 0},     {1.5, 0, 0},     {3, 0, kPi / 2},   {3, 1.5, kPi / 2}, {3, 3, kPi},
          {1.5, 3, kPi}, {0, 3, -kPi / 2}, {0, 1.5, -kPi / 2}, {0.04, 0.06, rad(3)}, {1.45, 0.08, rad(-2)}};
}

// what a matcher would say of two true poses (heading change, direction of B's camera from A's, the camera 8 cm ahead of the axle)
PairMatch truth_match(const Pose2& a, const Pose2& b, Rnd* r, double noise_deg) {
  PairMatch pm;
  const Pose2 rel = between(a, b);
  const double dh = rel.h;
  const double tx = rel.x + (std::cos(dh) - 1.0) * 0.08, ty = rel.y + std::sin(dh) * 0.08;
  pm.ok = true;
  pm.tv.ok = true;
  pm.tv.delta = geom::wrap(dh + rad(noise_deg) * r->n());
  pm.tv.sd_delta = rad(1.0);
  pm.tv.translation = true;
  pm.tv.alpha = geom::wrap(std::atan2(ty, tx) + rad(noise_deg) * r->n());
  pm.tv.sd_alpha = rad(2.0);
  return pm;
}

struct Run {
  double end_err = 0, mean_err = 0;
  int moved_last = 0, edges = 0, rejected = 0;
  bool c_changed = false;
};

Run run(bool corrections, bool wrong_match, double* c_err) {
  const std::vector<Pose2> truth = tour();
  Rnd r;
  CorrectorConfig cfg;
  cfg.screen = false;
  Corrector cor(cfg);
  cor.set_matcher([&](const StationRec& a, const StationRec& b, bool, double, double, double) {
    const int i = static_cast<int>(a.id), j = static_cast<int>(b.id);
    const Pose2& ta = truth[static_cast<std::size_t>(i)];
    const Pose2& tb = truth[static_cast<std::size_t>(j)];
    PairMatch pm;
    if (!corrections) {
      pm.ok = false;
      return pm;
    }
    if (std::abs(i - j) < 2) {
      pm.ok = false;
      return pm;
    }
    if (wrong_match && i == 5 && j == 7) {  // the repeated-structure case: a confident wrong claim, heading 80 degrees off
      pm = truth_match(ta, tb, &r, 0.5);
      pm.tv.delta = geom::wrap(pm.tv.delta + rad(80));
      pm.tv.alpha = geom::wrap(pm.tv.alpha + rad(60));
      return pm;
    }
    if (std::hypot(ta.x - tb.x, ta.y - tb.y) > 1.2) {  // not the same place: nothing matches
      pm.ok = false;
      return pm;
    }
    return truth_match(ta, tb, &r, 1.0);
  });
  Pose2 odom{0, 0, 0};
  Run out;
  std::vector<Pose2> odoms;
  for (std::size_t k = 0; k < truth.size(); ++k) {
    if (k > 0) {
      Pose2 rel = between(truth[k - 1], truth[k]);
      rel.x *= 1.03;
      rel.y *= 1.03;
      rel.h = geom::wrap(rel.h + rad(2.0));
      odom = compose(odom, rel);
    }
    odoms.push_back(odom);
    StationRec rec;
    rec.id = static_cast<std::uint32_t>(k);
    const double cov[9] = {0.0025, 0, 0, 0, 0.0025, 0, 0, 0, 0.0012};
    const CorrectionReport rep = cor.add_station(rec, odom, cov);
    out.edges += rep.edges_added;
    out.rejected += rep.edges_rejected;
    // (the largest number of stations any one closure moved: with the leg's own cost added to the filter's covariance the first
    // closure takes most of the error out, and the last has little left to move)
    out.moved_last = std::max(out.moved_last, static_cast<int>(rep.moved.size()));
    if (rep.correction_changed) out.c_changed = true;
  }
  // the errors are measured after aligning the first station (the map frame is the first station's)
  double sum = 0;
  for (std::size_t k = 0; k < truth.size(); ++k) {
    const Pose2 m = cor.map_pose_of(static_cast<int>(k));
    const double e = std::hypot(m.x - truth[k].x, m.y - truth[k].y);
    sum += e;
    if (k + 1 == truth.size()) out.end_err = e;
  }
  out.mean_err = sum / static_cast<double>(truth.size());
  // C o odom of the last station is its map pose
  const Pose2 viaC = cor.to_map(odoms.back());
  const Pose2 m = cor.map_pose_of(static_cast<int>(truth.size()) - 1);
  *c_err = std::hypot(viaC.x - m.x, viaC.y - m.y) + std::fabs(geom::wrap(viaC.h - m.h));
  return out;
}


// ---- the match look (rover-bot#45 Next 2, explorer.hpp MatchLookConfig, docs/2026-12-21-station-overlap.md) on a synthetic room ----
// Points on the walls of a box, each with a random descriptor, seen by the real matcher (match_pair: descriptors, two-view geometry, the odometry gate)
// from stations of five keyframes (pixels rounded, descriptor bits flipped, a third of the points missing from each view), as test_map_find.cpp makes them.

struct Point {
  double x = 0, y = 0, z = 0;
  unsigned char desc[32] = {};
};

struct Bits {
  std::uint64_t s;
  explicit Bits(std::uint64_t seed) : s(seed) {}
  std::uint64_t next() {
    s ^= s << 13;
    s ^= s >> 7;
    s ^= s << 17;
    return s;
  }
  double u() { return static_cast<double>(next() >> 11) / 9007199254740992.0; }
};

std::vector<Point> room(double x0, double y0, double x1, double y1, int n, std::uint64_t seed) {
  Bits r(seed);
  std::vector<Point> out;
  for (int k = 0; k < n; ++k) {
    Point p;
    const double a = r.u(), b = r.u();
    switch (k % 4) {
      case 0: p.x = x0 + a * (x1 - x0), p.y = y0; break;
      case 1: p.x = x0 + a * (x1 - x0), p.y = y1; break;
      case 2: p.x = x0, p.y = y0 + a * (y1 - y0); break;
      default: p.x = x1, p.y = y0 + a * (y1 - y0); break;
    }
    p.z = 1.6 * b;
    for (unsigned char& c : p.desc) c = static_cast<unsigned char>(r.next() >> 24);
    out.push_back(p);
  }
  return out;
}

// What a rover standing at `at` sees in a sweep of five keyframes at `pans` (degrees); the record's pose is `at` too.
StationRec sweep_at(const std::vector<Point>& world, const Pose2& at, std::uint32_t id, const StationMatchParams& mp, const double* pans) {
  constexpr double kLens = 0.119, kHead = 0.08;
  Bits r(0x9E3779B97F4A7C15ull + id * 7919ull);
  StationRec s;
  s.id = id;
  s.x = at.x;
  s.y = at.y;
  s.heading = at.h;
  const double cx = at.x + kHead * std::cos(at.h), cy = at.y + kHead * std::sin(at.h);
  for (int q = 0; q < 5; ++q) {
    KeyframeFeat k;
    k.pan_rad = rad(pans[q]);
    const double h = at.h + k.pan_rad, c = std::cos(h), sn = std::sin(h);
    for (const Point& p : world) {
      const double dx = p.x - cx, dy = p.y - cy, fwd = c * dx + sn * dy, left = -sn * dx + c * dy;
      if (fwd < 0.15 || r.u() < 0.33) continue;
      const double u = mp.cam.cx - mp.cam.f * left / fwd, v = mp.cam.cy - mp.cam.f * (p.z - kLens) / fwd;
      if (u < 4 || v < 4 || u > 644 || v > 482 || k.pts.size() >= 400) continue;
      KeyPointRec kp;
      kp.x = static_cast<float>(std::lround(u));
      kp.y = static_cast<float>(std::lround(v));
      kp.response = static_cast<float>(1.0 + p.desc[0]);
      k.pts.push_back(kp);
      unsigned char d[32];
      std::memcpy(d, p.desc, 32);
      for (int f = 0; f < 10; ++f) d[r.next() % 32] ^= static_cast<unsigned char>(1u << (r.next() % 8));
      k.desc.insert(k.desc.end(), d, d + 32);
    }
    s.kf.push_back(std::move(k));
  }
  s.finish(mp.screen_features);
  return s;
}

// match_pair of b against a, the estimate's placement of b in a's frame being `est_rel` (the leg certain: the records' cov are zero).
PairMatch pair_at(const StationRec& a, const StationRec& b, const StationMatchParams& mp, const Pose2& est_rel) {
  MatchScratch sc;
  return match_pair(a, b, mp, &sc, true, est_rel.h, est_rel.x, est_rel.y);
}

int match_look_tests() {
  int before = failures;
  CorrectorConfig cfg;
  const StationMatchParams& mp = cfg.match;
  const std::vector<Point> world = room(0, 0, 3.4, 2.6, 900, 23);
  const double pans[5] = {-60, -30, 0, 30, 60};  // the twin sweep's keyframes (+-70, 10 degrees inside each end)
  // A faces east; the rover comes back 0.5 m on facing west (B); the look turns it to A's heading at the same place (B2).
  const Pose2 pa{1.0, 1.3, 0.0}, pb{1.5, 1.15, kPi}, pb2{1.5, 1.15, rad(2)};
  const StationRec A = sweep_at(world, pa, 0, mp, pans);
  const StationRec B = sweep_at(world, pb, 1, mp, pans);
  const StationRec B2 = sweep_at(world, pb2, 2, mp, pans);
  {
    MatchScratch sc;
    const int scr_b = screen_score(A, B, mp, &sc), scr_b2 = screen_score(A, B2, mp, &sc);
    const PairMatch m_b = pair_at(A, B, mp, between(pa, pb));
    const PairMatch m_b2 = pair_at(A, B2, mp, between(pa, pb2));
    const Pose2 t = between(pa, pb2);
    const double hh = mp.sweep.head_ahead_m;
    const double true_alpha = std::atan2(t.y + std::sin(t.h) * hh, t.x + (std::cos(t.h) - 1.0) * hh);
    std::printf("match look, synthetic room: A-B (facing apart) screen %d, %d matches, %s; A-B2 (the look) screen %d, %d matches, %d inliers, %s, "
                "heading %+.2f deg (true %+.2f), direction %+.1f deg (true %+.1f)\n",
                scr_b, m_b.raw_matches, m_b.ok ? "ACCEPTED" : m_b.why, scr_b2, m_b2.raw_matches, m_b2.tv.n_inliers, m_b2.ok ? "accepted" : m_b2.why,
                m_b2.tv.delta * 180 / kPi, t.h * 180 / kPi, m_b2.tv.alpha * 180 / kPi, true_alpha * 180 / kPi);
    check(scr_b < mp.screen_min, "facing apart: the screen finds too little to make A a candidate for B", scr_b, mp.screen_min);
    check(!m_b.ok, "facing apart: and the full match refuses the pair");
    check(scr_b2 >= mp.screen_min, "the look: A is a candidate for B2 by the screen", scr_b2, mp.screen_min);
    check(m_b2.ok && m_b2.tv.translation, "the look: the pair is accepted, with a direction");
    check(std::fabs(geom::wrap(m_b2.tv.delta - t.h)) < rad(1.0), "the look: its heading change is right to 1 degree", m_b2.tv.delta * 180 / kPi, t.h * 180 / kPi);
    check(std::fabs(geom::wrap(m_b2.tv.alpha - true_alpha)) < rad(5.0), "the look: its direction is right to 5 degrees", m_b2.tv.alpha * 180 / kPi, true_alpha * 180 / kPi);
  }
  {  // the corrector: B gets no edge to A, B2 does (A is the new candidate the look makes)
    Corrector cor(cfg);
    const double zero[9] = {0, 0, 0, 0, 0, 0, 0, 0, 0};
    const double leg[9] = {0.0004, 0, 0, 0, 0.0004, 0, 0, 0, 0.0003};
    CorrectionReport r0 = cor.add_station(A, pa, zero);
    (void)r0;
    const CorrectionReport rb = cor.add_station(B, pb, leg);
    const CorrectionReport rb2 = cor.add_station(B2, pb2, leg);
    int to_a_b = 0, to_a_b2 = 0;
    for (const PairLog& pl : rb.pairs) to_a_b += pl.i == 0 && pl.ok ? 1 : 0;
    for (const PairLog& pl : rb2.pairs) to_a_b2 += pl.i == 0 && pl.ok ? 1 : 0;
    std::printf("  corrector: B %d candidates, %d matched; B2 %d candidates, %d matched, %d edges\n", rb.candidates, rb.matched, rb2.candidates, rb2.matched,
                rb2.edges_added);
    check(to_a_b == 0, "corrector: B (facing apart) gets no match to A");
    check(to_a_b2 == 1 && rb2.edges_added >= 1, "corrector: the look's station B2 is matched to A and the graph gets the edge", to_a_b2, 1);
  }
  {  // wrong matches are still refused by the gates that were there: the look changes which pairs are tried, not how they are judged
    // (1) the estimate's heading for B2 is 12 degrees from what the pictures say (the leg certain): refused for the heading
    Pose2 est = between(pa, pb2);
    est.h += rad(12);
    const PairMatch m1 = pair_at(A, B2, mp, est);
    check(!m1.ok && std::strcmp(m1.why, "heading disagrees with the estimate's") == 0, "a look whose heading disagrees with the estimate's is refused");
    std::printf("  wrong heading: %s\n", m1.why);
    // (2) repeated texture: B3's pictures look as if taken at F (0.4 m north of where the rover is), the estimate (right) has it at T. The match
    // claims F's direction from A, which misses T by over the 0.4 m floor: refused for the place.
    const Pose2 pf{1.4, 1.6, 0.0}, pt{1.5, 1.0, 0.0};
    const StationRec B3 = sweep_at(world, pf, 3, mp, pans);
    const PairMatch m2 = pair_at(A, B3, mp, between(pa, pt));
    const PairMatch m2_at_f = pair_at(A, B3, mp, between(pa, pf));
    std::printf("  repeated texture: at the estimate's place %s; had the estimate been where the pictures say: %s\n", m2.ok ? "ACCEPTED" : m2.why,
                m2_at_f.ok ? "accepted" : m2_at_f.why);
    check(m2_at_f.ok, "the same pictures are accepted where the estimate agrees with them (the pair itself is good geometry)");
    check(!m2.ok && std::strcmp(m2.why, "direction misses the estimate's place") == 0, "a look matched to repeated texture elsewhere is refused for the place");
  }
  {  // two candidates of one look that disagree (a repeated poster on two walls) refuse each other in the corrector
    CorrectorConfig c2 = cfg;
    c2.screen = false;  // (records with no pictures: every station in reach is a candidate)
    Corrector cor(c2);
    cor.set_matcher([&](const StationRec& a, const StationRec& b, bool, double, double, double) {
      PairMatch pm;
      pm.ok = b.id == 12;
      pm.tv.ok = pm.ok;
      pm.tv.sd_delta = rad(1);
      pm.tv.delta = a.id == 10 ? 0.0 : rad(40);  // the second claims a heading 40 degrees from the first's
      return pm;
    });
    const double zero[9] = {0, 0, 0, 0, 0, 0, 0, 0, 0};
    const double leg[9] = {0.0004, 0, 0, 0, 0.0004, 0, 0, 0, 0.0003};
    StationRec s10, s11, s12;
    s10.id = 10;
    s11.id = 11;
    s12.id = 12;
    cor.add_station(s10, {0, 0, 0}, zero);
    cor.add_station(s11, {0.3, 0, 0}, leg);
    const CorrectionReport r = cor.add_station(s12, {0.5, 0.1, 0}, leg);
    check(r.matched == 2 && r.agree_refused == 2 && r.edges_added == 0, "two matches of one look that disagree refuse each other", r.agree_refused, 2);
  }
  return failures - before;
}
}  // namespace

int main() {
  match_look_tests();
  double ce;
  const Run off = run(false, false, &ce);
  check(ce < 1e-9, "no corrections: C is the identity, map = odom", ce, 0);
  check(off.edges == 0 && !off.c_changed, "no corrections: no edges, C unchanged");
  const Run on = run(true, false, &ce);
  check(ce < 1e-9, "with corrections: C o odom is the last station's map pose", ce, 0);
  const Run bad = run(true, true, &ce);
  std::printf("tour of 10 stations, 3 %% scale error and 2 degrees a leg: without corrections end error %.2f m, mean %.2f m;\n"
              "  with loop closures (%d match edges) end error %.2f m, mean %.2f m, %d stations moved by the last one;\n"
              "  with one wrong match as well (%d edges, %d rejected): end error %.2f m, mean %.2f m\n",
              off.end_err, off.mean_err, on.edges, on.end_err, on.mean_err, on.moved_last, bad.edges, bad.rejected, bad.end_err, bad.mean_err);
  check(off.end_err > 0.3, "the drifting odometry does miss the loop", off.end_err, 0.3);
  check(on.end_err < 0.35 * off.end_err, "loop closures bring the end error down by two thirds", on.end_err, 0.35 * off.end_err);
  check(on.mean_err < 0.5 * off.mean_err, "and the mean station error by half", on.mean_err, 0.5 * off.mean_err);
  check(on.c_changed && on.moved_last >= 3, "the closing station moves several stations and changes C", on.moved_last, 3);
  check(bad.rejected >= 1, "the wrong match is rejected by the kernel", bad.rejected, 1);
  check(bad.mean_err < 0.7 * off.mean_err, "a wrong match does not undo the corrections", bad.mean_err, 0.7 * off.mean_err);
  if (failures == 0) std::puts("test_corrector: all passed");
  return failures == 0 ? 0 : 1;
}
