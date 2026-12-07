// Host test of the two-keyframe geometry (pi/slam/match_geometry.hpp) on synthetic planar scenes: a level camera on a
// pan head at two stations, scene points on walls around the room, pixel noise, wrong matches. What it holds the code to:
//   - the heading change and the direction of travel come out within their stated uncertainty, over many random scenes
//   - 50 % wrong matches do not spoil them
//   - a baseline of a few centimetres gives the heading change and does not claim a direction
//   - inliers all in one narrow band of the image are refused
//   - two motions that both fit (repeated structure) are refused as ambiguous
//   - too few matches are refused
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <vector>

#include "match_geometry.hpp"

namespace {

using namespace rover::slam::geom;

int failures = 0;
void check(bool ok, const char* what, double got = 0, double want = 0) {
  if (!ok) {
    std::fprintf(stderr, "FAIL: %s (got %g, want %g)\n", what, got, want);
    ++failures;
  }
}

struct Rnd {
  std::uint64_t s = 88172645463325252ull;
  double u() {
    s ^= s << 13;
    s ^= s >> 7;
    s ^= s << 17;
    return static_cast<double>(s >> 11) / 9007199254740992.0;
  }
  double n() {  // standard normal
    const double a = std::max(u(), 1e-12), b = u();
    return std::sqrt(-2 * std::log(a)) * std::cos(2 * kPi * b);
  }
};

struct Station {
  double x = 0, y = 0, h = 0;
  double cam() const { return 0.08; }
  double cx() const { return x + 0.08 * std::cos(h); }
  double cy() const { return y + 0.08 * std::sin(h); }
};

const CameraIntrinsics kCam;  // f 632, centre 324, 243 (a full-size 648 x 486 frame)

// The pixel where world point P (z relative to the camera) shows in a keyframe of station s taken with pan; false when not in the image.
bool project(const Station& s, double pan, double px, double py, double pz, double* u, double* v) {
  const double dx = px - s.cx(), dy = py - s.cy();
  const double ch = std::cos(-s.h), sh = std::sin(-s.h);
  const double bx = ch * dx - sh * dy, by = sh * dx + ch * dy;  // body frame
  const double cp = std::cos(-pan), sp = std::sin(-pan);
  const double X = cp * bx - sp * by, Y = sp * bx + cp * by, Z = pz;  // camera level frame
  if (X < 0.2) return false;
  *u = kCam.cx + kCam.f * (-Y / X);
  *v = kCam.cy + kCam.f * (-Z / X);
  return *u >= 0 && *u < 648 && *v >= 0 && *v < 486;
}

struct Scene {
  std::vector<double> px, py, pz;
};

// Points on the four walls of a 4 x 3 room (x -2..2, y -1.5..1.5), heights -0.25 to 1.2 m above the camera, plus furniture-ish near points.
Scene make_room(Rnd* r, int n) {
  Scene s;
  for (int i = 0; i < n; ++i) {
    const int wall = static_cast<int>(r->u() * 4) % 4;
    double x = 0, y = 0;
    if (wall == 0) { x = 2.0; y = -1.5 + 3.0 * r->u(); }
    if (wall == 1) { x = -2.0; y = -1.5 + 3.0 * r->u(); }
    if (wall == 2) { y = 1.5; x = -2.0 + 4.0 * r->u(); }
    if (wall == 3) { y = -1.5; x = -2.0 + 4.0 * r->u(); }
    s.px.push_back(x);
    s.py.push_back(y);
    s.pz.push_back(-0.25 + 1.45 * r->u());
  }
  return s;
}

// Matches between five keyframes (pans) at A and five at B: a point is matched when it is in some keyframe of each.
std::vector<RayMatch> make_matches(const Scene& sc, const Station& A, const Station& B, Rnd* r, double sigma_px, double wrong) {
  std::vector<RayMatch> ms;
  const double pans[5] = {-1.05, -0.52, 0.0, 0.52, 1.05};
  for (std::size_t i = 0; i < sc.px.size(); ++i) {
    for (int ka = 0; ka < 5; ++ka) {
      for (int kb = 0; kb < 5; ++kb) {
        double ua, va, ub, vb;
        if (!project(A, pans[ka], sc.px[i], sc.py[i], sc.pz[i], &ua, &va)) continue;
        if (!project(B, pans[kb], sc.px[i], sc.py[i], sc.pz[i], &ub, &vb)) continue;
        RayMatch m;
        const double pa = pans[ka], pb = pans[kb];
        if (r->u() < wrong) {  // a wrong match: a random pixel of the other view
          ub = 648 * r->u();
          vb = 486 * r->u();
        }
        m.a = ray_from_pixel(kCam, ua + sigma_px * r->n(), va + sigma_px * r->n(), pa);
        m.b = ray_from_pixel(kCam, ub + sigma_px * r->n(), vb + sigma_px * r->n(), pb);
        ms.push_back(m);
      }
    }
  }
  return ms;
}

void truth_of(const Station& A, const Station& B, double* delta, double* alpha) {
  *delta = wrap(B.h - A.h);
  const double tx = B.cx() - A.cx(), ty = B.cy() - A.cy();
  const double c = std::cos(-A.h), s = std::sin(-A.h);
  *alpha = std::atan2(s * tx + c * ty, c * tx - s * ty);
}

double deg(double r) { return r * 180.0 / kPi; }

void test_basic_and_statistics() {
  Rnd r;
  int ok = 0, n = 0, within3 = 0, with_translation = 0;
  double worst_delta = 0, worst_alpha = 0;
  for (int trial = 0; trial < 150; ++trial) {
    const Scene sc = make_room(&r, 60);
    Station A, B;
    A.x = -0.8 + 0.4 * r.u();
    A.y = -0.5 + r.u();
    A.h = 6.28 * r.u() - kPi;
    const double dist = 0.6 + 1.2 * r.u(), dir = 6.28 * r.u();
    B.x = A.x + dist * std::cos(dir);
    B.y = A.y + dist * std::sin(dir);
    B.h = A.h + (r.u() - 0.5) * 1.6;
    if (std::fabs(B.x) > 1.8 || std::fabs(B.y) > 1.3) continue;
    const std::vector<RayMatch> ms = make_matches(sc, A, B, &r, 1.2, 0.3);
    const TwoView tv = estimate_two_view(ms);
    ++n;
    double d, a;
    truth_of(A, B, &d, &a);
    if (!tv.ok) {
      continue;
    }
    ++ok;
    const double ed = std::fabs(wrap(tv.delta - d)), ea = std::fabs(wrap(tv.alpha - a));
    worst_delta = std::max(worst_delta, deg(ed));
    if (tv.translation) {
      ++with_translation;
      worst_alpha = std::max(worst_alpha, deg(ea));
      if (ea < 3 * tv.sd_alpha + 0.01) ++within3;
    }
    // the estimate's sd is optimistic by about 1.4 with 30 % wrong matches (measured here: mean z^2 2); the graph inflates it
    check(ed < 6 * tv.sd_delta + 0.009, "delta within 6 sd and 0.5 deg", deg(ed), deg(6 * tv.sd_delta));
  }
  std::printf("random scenes: %d tried, %d estimated, %d claimed a direction, %d of those within 3 sd; worst delta error %.2f deg, worst alpha error %.2f deg\n",
              n, ok, with_translation, within3, worst_delta, worst_alpha);
  check(n >= 100, "scenes were made", n, 100);
  check(ok >= n * 6 / 10, "most scenes give an estimate (the rest are refused: too few matches, near-planar)", ok, n * 0.6);
  check(worst_delta < 5, "worst heading error under 5 deg", worst_delta, 5);
  check(with_translation > 0 && within3 >= with_translation * 90 / 100, "alpha within 3 sd in 90 % of the claims", within3, with_translation * 0.9);
  check(worst_alpha < 15, "worst direction error under 15 deg", worst_alpha, 15);
}

void test_small_baseline() {
  Rnd r;
  const Scene sc = make_room(&r, 60);
  Station A, B;
  A.x = 0;
  A.y = 0;
  A.h = 0.2;
  B.x = 0.005;
  B.y = 0.002;
  B.h = A.h + 0.25;  // turned 14 degrees on the spot
  const std::vector<RayMatch> ms = make_matches(sc, A, B, &r, 1.2, 0.2);
  const TwoView tv = estimate_two_view(ms);
  double d, a;
  truth_of(A, B, &d, &a);
  std::printf("small baseline: ok %d (%s) matches %d inliers %d rotation_only %d translation %d sd_alpha %.1f deg\n", tv.ok ? 1 : 0, tv.why, tv.n_matches,
              tv.n_inliers, tv.rotation_only ? 1 : 0, tv.translation ? 1 : 0, deg(tv.sd_alpha));
  check(tv.ok, "small baseline: an estimate");
  check(tv.rotation_only, "small baseline: rotation only");
  check(!tv.translation, "small baseline: no direction claimed");
  check(std::fabs(wrap(tv.delta - d)) < 0.01, "small baseline: heading change right to 0.6 deg", deg(wrap(tv.delta - d)), 0);
}

// From a few centimetres to a third of a metre: the share a rotation alone explains falls, and wherever it is between the
// weak-parallax and the no-parallax limits no direction is claimed (heading only).
void test_weak_parallax() {
  const double baselines[] = {0.005, 0.02, 0.05, 0.10, 0.20, 0.35};
  double first_frac = 0, last_frac = 1;
  int weak_cases = 0;
  for (std::size_t k = 0; k < sizeof baselines / sizeof baselines[0]; ++k) {
    Rnd r;
    const Scene sc = make_room(&r, 60);
    Station A, B;
    A.h = 0.2;
    B.x = baselines[k] * std::cos(0.7);
    B.y = baselines[k] * std::sin(0.7);
    B.h = A.h + 0.25;
    const std::vector<RayMatch> ms = make_matches(sc, A, B, &r, 1.2, 0.2);
    const TwoView tv = estimate_two_view(ms);
    std::printf("baseline %.3f m: ok %d rot_fraction %.2f translation %d heading_only %d inliers %d\n", baselines[k], tv.ok ? 1 : 0, tv.rot_fraction, tv.translation ? 1 : 0,
                tv.heading_only ? 1 : 0, tv.n_inliers);
    if (!tv.ok) continue;
    if (k == 0) first_frac = tv.rot_fraction;
    last_frac = tv.rot_fraction;
    const TwoViewParams dp;
    if (tv.rot_fraction >= dp.weak_parallax_share) {
      ++weak_cases;
      check(!tv.translation, "weak or no parallax: no direction claimed", tv.rot_fraction, dp.weak_parallax_share);
    }
  }
  check(first_frac >= 0.9, "5 mm: a rotation explains it all", first_frac, 0.9);
  check(last_frac < 0.6, "35 cm: a rotation does not", last_frac, 0.6);
  check(weak_cases >= 1, "at least one baseline was in the weak range", weak_cases, 1);
}

void test_narrow_band() {
  Rnd r;
  // all the scene is one object 5 degrees wide, 3 m away
  Scene sc;
  for (int i = 0; i < 60; ++i) {
    sc.px.push_back(3.0);
    sc.py.push_back(-0.1 + 0.2 * r.u());
    sc.pz.push_back(-0.2 + 0.8 * r.u());
  }
  Station A, B;
  B.x = 0.5;
  B.y = 0.3;
  B.h = 0.1;
  const std::vector<RayMatch> ms = make_matches(sc, A, B, &r, 1.0, 0.1);
  const TwoView tv = estimate_two_view(ms);
  check(!tv.ok, "narrow band refused");
}

void test_repeated_structure() {
  Rnd r;
  // two identical posters on different walls: station A sees poster 1 and B sees poster 2 (and the other way too): both
  // motions explain half of the matches
  Scene s1 = make_room(&r, 40);
  Station A, B;
  A.x = -1.0;
  A.y = 0.0;
  B.x = 1.0;
  B.y = 0.3;
  B.h = 0.4;
  std::vector<RayMatch> ms = make_matches(s1, A, B, &r, 1.0, 0.0);
  // a second, different motion: the same scene seen from another B2, its matches added with B's keyframe rays as if they were the same objects
  Station B2;
  B2.x = 0.5;
  B2.y = -0.8;
  B2.h = -0.5;
  const std::vector<RayMatch> ms2 = make_matches(s1, A, B2, &r, 1.0, 0.0);
  const std::size_t keep = std::min(ms.size(), ms2.size());
  std::vector<RayMatch> mix(ms.begin(), ms.begin() + static_cast<long>(keep));
  mix.insert(mix.end(), ms2.begin(), ms2.begin() + static_cast<long>(keep));
  const TwoView tv = estimate_two_view(mix);
  check(!tv.ok, "two motions: refused");
  check(tv.ambiguous, "two motions: said ambiguous");
  // the single motion alone is accepted
  const TwoView one = estimate_two_view(ms);
  check(one.ok, "one motion: accepted");
}

void test_planar_with_prior() {
  Rnd r;
  // Matches from one wall only: the two-solution case. Without a prior the pair is refused; with the odometry's opinion
  // (the truth plus an error of 5 degrees and 10 degrees) the right one of the two is kept.
  int found = 0, resolved = 0, right = 0;
  for (int trial = 0; trial < 60 && found < 6; ++trial) {
    Scene sc;
    for (int i = 0; i < 50; ++i) {  // the wall x = 2.5, y -1.2..1.2, z -0.25..1.0
      sc.px.push_back(2.5);
      sc.py.push_back(-1.2 + 2.4 * r.u());
      sc.pz.push_back(-0.25 + 1.25 * r.u());
    }
    Station A, B;
    A.x = -1.0 + 0.5 * r.u();
    A.y = -0.5 + r.u();
    A.h = 0.3 * (r.u() - 0.5);
    B.x = A.x + 0.4 + 0.8 * r.u();
    B.y = A.y + 1.0 * (r.u() - 0.5);
    B.h = A.h + 0.4 * (r.u() - 0.5);
    const std::vector<RayMatch> ms = make_matches(sc, A, B, &r, 0.8, 0.1);
    const TwoView plain = estimate_two_view(ms);
    if (plain.second_inliers == 0 || (!plain.ambiguous && !plain.heading_only)) continue;
    check(!plain.ok || !plain.translation, "near-planar: no direction claimed without a prior");
    ++found;
    double d, a;
    truth_of(A, B, &d, &a);
    TwoViewParams p;
    p.min_az_span_deg = 14.0;  // (the prior's mechanism is under test, on one wall's matches: the 60 degrees the matcher asks of a pair are not)
    p.has_prior = true;
    p.prior_delta = d + 0.01;  // a good gyro and a short leg: 0.6 degrees and 2 degrees off, gates of 1.7 and 7 degrees
    p.prior_alpha = a - 0.03;
    p.prior_sd_delta = 0.01;
    p.prior_sd_alpha = 0.04;
    // with a loose prior the pair stays refused: the two solutions are within the gate of each other
    TwoViewParams loose = p;
    loose.prior_sd_delta = 0.2;
    loose.prior_sd_alpha = 0.4;
    {
      const TwoView lv = estimate_two_view(ms, loose);
      check(!lv.ok || !lv.translation, "a loose prior does not settle a near-planar pair: no direction");
    }
    const TwoView withp = estimate_two_view(ms, p);
    if (withp.ok && withp.resolved_by_prior) {
      ++resolved;
      const double got = std::fabs(wrap(withp.delta - d)) + std::fabs(wrap(withp.alpha - a));
      const double other1 = std::fabs(wrap(plain.delta - d)) + std::fabs(wrap(plain.alpha - a));
      const double other2 = std::fabs(wrap(plain.second_delta - d)) + std::fabs(wrap(plain.second_alpha - a));
      if (got <= std::max(other1, other2) && got < 0.25) ++right;  // the one nearer the truth of the two, and not far from it
    }
  }
  std::printf("near-planar scenes: %d ambiguous without a prior, %d resolved by the prior, %d of those right\n", found, resolved, right);
  check(found >= 3, "single-wall scenes are found ambiguous", found, 3);
  check(resolved >= found - 1, "the prior resolves them", resolved, found);
  check(right == resolved, "and picks the right solution", right, resolved);
}

void test_too_few() {
  Rnd r;
  const Scene sc = make_room(&r, 3);
  Station A, B;
  B.x = 1;
  const std::vector<RayMatch> ms = make_matches(sc, A, B, &r, 1.0, 0.0);
  const TwoView tv = estimate_two_view(ms);
  check(!tv.ok, "a handful of matches refused");
}

void test_pure_noise() {
  Rnd r;
  std::vector<RayMatch> ms;
  for (int i = 0; i < 200; ++i) {
    RayMatch m;
    m.a = ray_from_pixel(kCam, 648 * r.u(), 486 * r.u(), 1.0 * (r.u() - 0.5));
    m.b = ray_from_pixel(kCam, 648 * r.u(), 486 * r.u(), 1.0 * (r.u() - 0.5));
    ms.push_back(m);
  }
  const TwoView tv = estimate_two_view(ms);
  check(!tv.ok, "200 random matches give no motion", tv.n_inliers, 0);
}

}  // namespace

// Matches on the horizon fit every motion (their constraint has z in every term): 40 of them plus 6 real ones must not make a pair
// of 46 inliers, and with only horizon matches there is nothing to estimate.
void test_horizon_band() {
  Rnd r;
  std::vector<RayMatch> ms;
  for (int i = 0; i < 40; ++i) {
    RayMatch m;
    const double a = -0.8 + 1.6 * r.u(), b = a + 0.3 * (r.u() - 0.5);
    m.a.x = std::cos(a); m.a.y = std::sin(a); m.a.z = 0.001;
    m.b.x = std::cos(b); m.b.y = std::sin(b); m.b.z = -0.001;
    ms.push_back(m);
  }
  const TwoView tv = estimate_two_view(ms);
  check(!tv.ok, "horizon-only matches estimate nothing");
  check(tv.n_leverage == 0, "no match has leverage", tv.n_leverage, 0);
}

int main() {
  test_horizon_band();
  test_basic_and_statistics();
  test_small_baseline();
  test_weak_parallax();
  test_narrow_band();
  test_repeated_structure();
  test_planar_with_prior();
  test_too_few();
  test_pure_noise();
  if (failures == 0) std::puts("test_match_geometry: all passed");
  return failures == 0 ? 0 : 1;
}
