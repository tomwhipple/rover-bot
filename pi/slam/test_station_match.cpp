// Host test of the station matcher's pieces that need no OpenCV (pi/slam/station_match.hpp, sweep_check.hpp):
//   - hamming256 (the build's version: NEON on the Pi, POPCNT or the portable one here) against the byte-wise reference
//   - match_descriptors recovers a shuffled, bit-flipped copy and refuses a random set
//   - the sonar sweep check: the true placement of a second station is not vetoed, wrong placements are, a rotated copy of a
//     symmetric room (the repeated-structure case) is vetoed only when the room is not symmetric
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <memory>
#include <vector>

#include "match_truth.hpp"
#include "station.hpp"
#include "station_match.hpp"
#include "sweep_check.hpp"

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
  std::uint64_t s = 0x2545F4914F6CDD1Dull;
  std::uint64_t next() {
    s ^= s << 13;
    s ^= s >> 7;
    s ^= s << 17;
    return s;
  }
  double u() { return static_cast<double>(next() >> 11) / 9007199254740992.0; }
};

void test_hamming() {
  Rnd r;
  unsigned char a[32], b[32];
  for (int k = 0; k < 2000; ++k) {
    for (int i = 0; i < 32; ++i) {
      a[i] = static_cast<unsigned char>(r.next());
      b[i] = static_cast<unsigned char>(r.next());
    }
    if (hamming256(a, b) != hamming256_reference(a, b)) {
      check(false, "hamming256 equals the reference");
      return;
    }
  }
  std::memset(a, 0, 32);
  std::memset(b, 0xFF, 32);
  check(hamming256(a, b) == 256, "all bits differ", hamming256(a, b), 256);
  check(hamming256(a, a) == 0, "equal is 0");
}

void test_descriptor_matching() {
  Rnd r;
  const int n = 300;
  std::vector<unsigned char> q(static_cast<std::size_t>(n) * 32), t(static_cast<std::size_t>(n) * 32);
  for (auto& v : q) v = static_cast<unsigned char>(r.next());
  // t = q reversed in order, each descriptor with 12 bits flipped
  for (int i = 0; i < n; ++i) {
    std::memcpy(&t[static_cast<std::size_t>(n - 1 - i) * 32], &q[static_cast<std::size_t>(i) * 32], 32);
    for (int f = 0; f < 12; ++f) t[static_cast<std::size_t>(n - 1 - i) * 32 + (r.next() % 32)] ^= static_cast<unsigned char>(1u << (r.next() % 8));
  }
  std::vector<DescMatch> m;
  MatchScratch sc;
  DescMatchParams p;
  match_descriptors(q.data(), n, t.data(), n, p, &sc, &m);
  int right = 0;
  for (const DescMatch& d : m)
    if (d.t == n - 1 - d.q) ++right;
  check(static_cast<int>(m.size()) > n * 9 / 10, "most of a noisy copy matches", static_cast<double>(m.size()), n * 0.9);
  check(right == static_cast<int>(m.size()), "and every match is right", right, static_cast<double>(m.size()));
  std::vector<unsigned char> u(static_cast<std::size_t>(n) * 32);
  for (auto& v : u) v = static_cast<unsigned char>(r.next());
  match_descriptors(q.data(), n, u.data(), n, p, &sc, &m);
  check(m.size() < 3, "a random set matches almost nothing", static_cast<double>(m.size()), 3);
}

// ---- sonar sweeps in a polygonal room ----
struct Seg {
  double x0, y0, x1, y1;
};

double cast(const std::vector<Seg>& walls, double ox, double oy, double dx, double dy) {
  double best = 1e9;
  for (const Seg& w : walls) {
    const double ex = w.x1 - w.x0, ey = w.y1 - w.y0;
    const double den = dx * ey - dy * ex;
    if (std::fabs(den) < 1e-12) continue;
    const double s = ((w.x0 - ox) * ey - (w.y0 - oy) * ex) / den;
    const double u = ((w.x0 - ox) * dy - (w.y0 - oy) * dx) / den;
    if (s > 0 && u >= 0 && u <= 1 && s < best) best = s;
  }
  return best;
}

std::vector<Seg> box(double x0, double y0, double x1, double y1) {
  return {{x0, y0, x1, y0}, {x1, y0, x1, y1}, {x1, y1, x0, y1}, {x0, y1, x0, y0}};
}

// A sweep taken by a body at (x, y, h) in the world: pan from -90 to +90 degrees.
std::unique_ptr<Station> sweep_at(const std::vector<Seg>& walls, double x, double y, double h) {
  auto st = std::make_unique<Station>();
  const SweepCheckParams p;
  int n = 0;
  for (double pan = -90; pan <= 90.01 && static_cast<std::size_t>(n) < kMaxSweep; pan += 3.0, ++n) {
    const double pr = pan * 3.14159265358979323846 / 180.0;
    const double ax = h + pr + p.axis_offset_deg * 3.14159265358979323846 / 180.0;
    const double bx = x + std::cos(h) * p.head_ahead_m, by = y + std::sin(h) * p.head_ahead_m;
    const double sx = bx + p.sonar_ahead_m * std::cos(h + pr), sy = by + p.sonar_ahead_m * std::sin(h + pr);
    // a sonar's echo is the nearest thing anywhere in its cone (+-30 degrees here)
    double d = 1e9;
    for (int k = -10; k <= 10; ++k) {
      const double a2 = ax + k * 3.0 * 3.14159265358979323846 / 180.0;
      d = std::min(d, cast(walls, sx, sy, std::cos(a2), std::sin(a2)));
    }
    st->sweep[n].t_ns = n * 50000000LL;
    st->sweep[n].pan_deg = static_cast<float>(pan);
    st->sweep[n].range_cm = d < 3.0 ? static_cast<float>(d * 100.0) : 300.0f;
  }
  st->n_sweep = static_cast<std::uint32_t>(n);
  return st;
}

void relative(double ax, double ay, double ah, double bx, double by, double bh, double* dx, double* dy, double* dh) {
  const double c = std::cos(ah), s = std::sin(ah);
  *dx = c * (bx - ax) + s * (by - ay);
  *dy = -s * (bx - ax) + c * (by - ay);
  *dh = bh - ah;
}

void test_sweep_check() {
  // an asymmetric room: 5 x 3.4 m with a 0.8 x 0.5 m cabinet in one corner and a 0.4 m pillar
  std::vector<Seg> room = box(0, 0, 5.0, 3.4);
  for (const Seg& s : box(3.9, 0, 4.7, 0.5)) room.push_back(s);
  for (const Seg& s : box(1.8, 2.2, 2.2, 2.6)) room.push_back(s);
  const SweepCheckParams p;
  const double ax = 1.0, ay = 1.2, ah = 0.3, bx = 2.6, by = 1.4, bh = 1.3;
  auto A = sweep_at(room, ax, ay, ah);
  auto B = sweep_at(room, bx, by, bh);
  const SweepSet SA(*A, p), SB(*B, p);
  double dx, dy, dh;
  relative(ax, ay, ah, bx, by, bh, &dx, &dy, &dh);
  const SweepVerdict good = check_pose(SA, SB, dh, dx, dy, p);
  std::printf("true placement: conclusive %d supported %d violated %d violation %.2f\n", good.conclusive, good.supported, good.violated, good.violation);
  check(good.conclusive && !good.veto, "the true placement is conclusive and not vetoed");
  // wrong placements: B moved by 0.6 m, and turned by 60 degrees
  int vetoed = 0, tried = 0;
  for (int k = 0; k < 8; ++k) {
    const double a = k * 3.14159265358979323846 / 4;
    const SweepVerdict w = check_pose(SA, SB, dh, dx + 0.6 * std::cos(a), dy + 0.6 * std::sin(a), p);
    ++tried;
    std::printf("  off %d: conclusive %d supported %d violated %d\n", k, w.conclusive, w.supported, w.violated);
    if (w.veto) ++vetoed;
  }
  std::printf("B moved 0.6 m in 8 directions: vetoed %d of %d\n", vetoed, tried);
  check(vetoed >= 6, "most placements 0.6 m off are vetoed", vetoed, 6);
  const SweepVerdict turned = check_pose(SA, SB, dh + 1.05, dx, dy, p);
  check(!turned.conclusive || turned.veto, "a placement turned by 60 degrees is vetoed or inconclusive");
  // the length scan: given the true direction, the best length is near the truth, and the match is not vetoed
  const double alpha = std::atan2(dy + (std::cos(dh) - 1) * 0 , dx);
  const SweepVerdict scan = check_match(SA, SB, dh, alpha, 0.2, 3.0, p);
  std::printf("length scan: conclusive %d veto %d lambda %.2f (true %.2f)\n", scan.conclusive, scan.veto, scan.lambda, std::hypot(dx, dy));
  check(scan.conclusive && !scan.veto, "the length scan at the true direction does not veto");
  // a wrong direction is vetoed at every length
  const SweepVerdict wrongdir = check_match(SA, SB, dh, alpha + 1.6, 0.2, 3.0, p);
  check(!wrongdir.conclusive || wrongdir.veto, "the length scan at a direction 90 degrees off vetoes or abstains");
}

void test_repeated_structure() {
  // a symmetric room (4 x 4): two stations that look alike by symmetry: B at the 180-degree image of A's place
  std::vector<Seg> sq = box(0, 0, 4, 4);
  const SweepCheckParams p;
  auto A = sweep_at(sq, 1.0, 1.5, 0.2);
  auto B = sweep_at(sq, 3.0, 2.5, 0.2 + 3.14159265358979323846);  // the point-reflected view
  const SweepSet SA(*A, p), SB(*B, p);
  // The wrong claim "B is at A's place, turned 180": B's sweep is the same as A's rotated by 180, so a claim that the two
  // stations stand in the same spot (distance 0.1 m) turned 180 degrees fits the walls and is the repeated-structure hazard.
  const SweepVerdict same_spot = check_pose(SA, SB, 3.14159265358979323846, 0.1, 0.0, p);
  std::printf("symmetric room, same-spot-turned-180 claim: conclusive %d violation %.2f\n", same_spot.conclusive, same_spot.violation);
  // the truth is 2.0 m, 1.0 m away: the true placement passes
  double dx, dy, dh;
  relative(1.0, 1.5, 0.2, 3.0, 2.5, 0.2 + 3.14159265358979323846, &dx, &dy, &dh);
  const SweepVerdict truth = check_pose(SA, SB, dh, dx, dy, p);
  check(truth.conclusive && !truth.veto, "the true placement in the symmetric room passes");
  // an off-centre placement claim 1 m wrong in a symmetric room is vetoed
  const SweepVerdict off = check_pose(SA, SB, dh, dx + 1.0, dy, p);
  std::printf("symmetric room: truth violation %.2f, 1 m off %.2f (conclusive %d)\n", truth.violation, off.violation, off.conclusive);
  check(!off.conclusive || off.violation > truth.violation, "a placement 1 m off fits worse than the truth in a symmetric room");
}

// The truth table's own arithmetic (match_truth.hpp): the twin's truth log read, interpolated, and the true relative pose of two
// stations with the camera's move (the head's pan axis 8 cm ahead of the origin).
void test_truth_pair() {
  std::FILE* f = std::tmpfile();
  check(f != nullptr, "a temporary file");
  if (f == nullptr) return;
  std::fputs("boot_ns,sim_t,x,y,yaw,pan_deg,left_pwm,right_pwm\n1000000000,1.0,0.0,0.0,0.0,0.0,0,0\n3000000000,3.0,2.0,0.0,0.0,20.0,0,0\n", f);
  std::rewind(f);
  twin::TruthLog log;
  check(log.load_file(f) && !log.empty(), "the truth log loads");
  std::fclose(f);
  const twin::TruthRow mid = log.at(2000000000LL);
  check(std::fabs(mid.x - 1.0) < 1e-9 && std::fabs(mid.pan_deg - 10.0) < 1e-9, "the pose and the pan are interpolated", mid.x, 1.0);
  // B is 1 m ahead of A and turned 90 degrees to the left: the camera moved by 1 m + (R - I) h = (1 - 0.08, 0.08)
  twin::TruthRow a, b;
  b.x = 1.0;
  b.yaw = 3.14159265358979323846 / 2;
  const twin::TruePair tp = twin::true_pair(a, b, 0.08);
  check(std::fabs(tp.delta - 3.14159265358979323846 / 2) < 1e-9, "the true heading change", tp.delta, 1.5708);
  check(std::fabs(tp.cam_len - std::hypot(0.92, 0.08)) < 1e-9 && std::fabs(tp.cam_alpha - std::atan2(0.08, 0.92)) < 1e-9, "the camera's move is the origin's plus (R - I) h",
        tp.cam_len, std::hypot(0.92, 0.08));
  // A turned 90 degrees too: the same placement seen from A's own frame
  a.yaw = 3.14159265358979323846 / 2;
  b.x = 0.0;
  b.y = 1.0;
  b.yaw = 3.14159265358979323846;
  const twin::TruePair tq = twin::true_pair(a, b, 0.08);
  check(std::fabs(tq.dx - 1.0) < 1e-9 && std::fabs(tq.dy) < 1e-9 && std::fabs(tq.delta - 3.14159265358979323846 / 2) < 1e-9, "the placement is in A's frame", tq.dx, 1.0);
}

// The head's pan model (one place for the keyframes and the sonar): a first-order head trails a step in the command, and a pure delay
// does not; with no time constant the pan is State's, delayed.
void test_head_pan_model() {
  auto st = std::make_unique<Station>();
  st->n_sweep = 100;  // the command steps from 0 to 40 degrees at t = 0.5 s, readings every 10 ms
  for (int i = 0; i < 100; ++i) {
    st->sweep[i].t_ns = static_cast<std::int64_t>(i) * 10000000LL;
    st->sweep[i].pan_deg = i < 50 ? 0.0f : 40.0f;
  }
  double p = 0;
  check(head_pan_at(*st, 600000000LL, 0, 0, &p) && std::fabs(p - 40.0) < 1e-6, "no time constant: State's pan", p, 40.0);
  check(head_pan_at(*st, 600000000LL, 0, 190000000LL, &p), "inside the sweep");
  check(p > 40.0 * (1 - std::exp(-0.1 / 0.19)) - 1.0 && p < 40.0 * (1 - std::exp(-0.1 / 0.19)) + 1.0, "100 ms after the step a 190 ms servo is 47 % there", p, 18.9);
  check(!head_pan_at(*st, 5000000000LL, 0, 190000000LL, &p), "far outside the sweep: none");
}

// A station that carries its own camera (StationRec own_camera: a saved map of another mount, map_join.hpp) is matched through it, the
// other through the matcher's settings (rover-bot#164).
void test_station_camera() {
  StationMatchParams p;
  p.mounted = true;
  p.mount.pivot_height_m = 0.119;
  p.mount.mount_pitch = 0.0;
  StationRec own, plain;
  own.own_camera = true;
  own.camera.mounted = true;
  own.camera.mount.pivot_height_m = 0.165;
  own.camera.mount.mount_pitch = -0.047;
  own.camera.tilt_rad = -0.08;
  StationMatchParams tmp;
  const StationMatchParams& po = station_params(p, own, &tmp);
  check(&po == &tmp && po.mount.mount_pitch == -0.047 && po.mount.pivot_height_m == 0.165 && po.cam.tilt_rad == -0.08, "its own camera");
  check(&station_params(p, plain, &tmp) == &p, "the matcher's for a station with none");
  KeyframeFeat k;
  const geom::Ray ro = keyframe_ray(po, keyframe_cam(po, k), k, 324.0, 100.0), rp = keyframe_ray(p, keyframe_cam(p, k), k, 324.0, 100.0);
  check(std::fabs(std::atan2(ro.z, std::hypot(ro.x, ro.y)) - std::atan2(rp.z, std::hypot(rp.x, rp.y))) > 0.02, "the ray's elevation follows the camera's pitch");
}

// The sonar's preferred length is believed only with a margin: a wall's sweep fits at every shift along it (the real 0.09 m pair that
// preferred 1.45 m by 30 points), so a flat score profile decides nothing.
void test_length_needs_margin() {
  SweepCheckParams sp;
  check(sp.min_peak_margin > 30.0 && sp.min_peak_margin < 130.0, "the margin sits between the real false peak (30) and the twin's true ones (130 to 200)", sp.min_peak_margin, 60.0);
  SweepVerdict v;
  v.peak_margin = 30.0;
  v.length_decided = v.peak_margin >= sp.min_peak_margin;
  check(!v.length_decided, "a margin of 30 decides no length");
}


// The odometry gate (station_match.hpp odometry_disagrees): a pair's heading change and direction against the estimate's own placement of b,
// with the floors and the leg's uncertainty. On the twin's truth table its wrong accepts disagreed with the estimate by 9 to 32 degrees of
// heading or put b's place 0.5 to 2.9 m off the claimed direction (docs/2026-12-14-wrong-accepts.md).
void test_odometry_gate() {
  const double r = 3.14159265358979323846 / 180.0;
  StationMatchParams p;
  geom::TwoView tv;
  tv.delta = 30.0 * r;
  tv.sd_delta = 2.0 * r;
  tv.translation = true;
  tv.alpha = 0.0;
  // the estimate agrees: b 1 m straight ahead, turned 33 degrees (within the 4.5 degree floor)
  check(odometry_disagrees(tv, p, 33.0 * r, 1.0, 0.0, 0.0, 0.0)[0] == '\0', "an estimate 3 degrees and 0 m off agrees");
  check(odometry_disagrees(tv, p, 34.4 * r, 1.0, 0.0, 0.0, 0.0)[0] == '\0', "4.4 degrees off, the leg certain: within the 4.5 degree floor");
  check(std::strcmp(odometry_disagrees(tv, p, 42.0 * r, 1.0, 0.0, 0.0, 0.0), "heading disagrees with the estimate's") == 0, "12 degrees off, a short leg: the heading disagrees");
  // a leg whose heading sd is 5 degrees allows 2 x hypot(2, 2.5 x 5) = 25 degrees
  check(odometry_disagrees(tv, p, 42.0 * r, 1.0, 0.0, (5.0 * r) * (5.0 * r), 0.0)[0] == '\0', "12 degrees off, a leg of 5 degrees sd: agrees");
  // The wrong accepts the first form left (docs/2026-12-15-remaining-accepts.md): 5 to 8 degrees off on legs of 0.2 to 0.6 degrees sd, where the
  // estimate is right to 4 degrees. 6 degrees off on a leg of 0.2 degrees sd: 2 x hypot(2, 0.5) = 4.1, the floor 4.5: refused.
  check(std::strcmp(odometry_disagrees(tv, p, 36.0 * r, 1.0, 0.0, (0.2 * r) * (0.2 * r), 0.0), "heading disagrees with the estimate's") == 0,
        "6 degrees off, a leg of 0.2 degrees sd: the heading disagrees");
  // a spin's leg (the filter's sd grew 1.7 degrees, the estimate 6 degrees out, the match right): 2 x hypot(2, 4.25) = 9.4 degrees
  check(odometry_disagrees(tv, p, 36.0 * r, 1.0, 0.0, (1.7 * r) * (1.7 * r), 0.0)[0] == '\0', "6 degrees off, a leg of 1.7 degrees sd: agrees");
  {  // the gate's first form (floor 8, 3 sd, the leg's sd as claimed) let the same 6 degrees through
    StationMatchParams first = p;
    first.odo_head_floor_deg = 8.0;
    first.odo_head_k = 3.0;
    first.odo_head_leg_gain = 1.0;
    check(odometry_disagrees(tv, first, 36.0 * r, 1.0, 0.0, (0.2 * r) * (0.2 * r), 0.0)[0] == '\0', "the first form: 6 degrees off on a 0.2 degree leg agreed");
    check(odometry_disagrees(tv, first, 39.0 * r, 1.0, 0.0, 0.0, 0.0)[0] != '\0', "the first form: 9 degrees off disagreed");
  }
  // the heading's k does not move the place's tolerance
  {
    StationMatchParams q = p;
    q.odo_head_k = 10.0;
    check(odometry_disagrees(tv, q, 30.0 * r, 1.0, 0.8, 0.0, 0.0)[0] != '\0', "odo_head_k leaves the place's tolerance alone");
  }
  // the place: 0.8 m off the claimed direction (its ray along +x)
  check(std::strcmp(odometry_disagrees(tv, p, 30.0 * r, 1.0, 0.8, 0.0, 0.0), "direction misses the estimate's place") == 0, "b 0.8 m off the claimed ray: disagrees");
  check(odometry_disagrees(tv, p, 30.0 * r, 1.0, 0.19, 0.0, 0.0)[0] == '\0', "0.19 m off the ray: within the 0.2 m floor");
  check(odometry_disagrees(tv, p, 30.0 * r, 1.0, 0.21, 0.0, 0.0)[0] != '\0', "0.21 m off the ray, the leg certain: disagrees");
  check(odometry_disagrees(tv, p, 30.0 * r, 1.0, 0.8, 0.3 * 0.3, 0.0)[0] != '\0', "the heading's leg variance does not widen the place");
  check(odometry_disagrees(tv, p, 30.0 * r, 1.0, 0.8, 0.0, 0.3 * 0.3)[0] == '\0', "a leg of 0.3 m sd allows 0.9 m");
  // behind a: the distance from a itself, however close to the ray's line
  check(odometry_disagrees(tv, p, 30.0 * r, -0.5, 0.0, 0.0, 0.0)[0] != '\0', "b 0.5 m behind a, the claimed direction ahead: disagrees");
  check(odometry_disagrees(tv, p, 30.0 * r, -0.15, 0.0, 0.0, 0.0)[0] == '\0', "0.15 m behind: within the floor");
  // The wrong accepts the 0.4 m floor let through (docs/2026-12-23-place-floor.md), by the twin's own numbers: stations 0.21 m apart, the claimed
  // direction 127 degrees from the estimate's (acc-doorway_home-5 19-20), and 0.38 m apart, 97 degrees (acc-doorway_home-2 10-11).
  check(odometry_disagrees(tv, p, 30.0 * r, 0.208 * std::cos(127.0 * r), 0.208 * std::sin(127.0 * r), 0.0, 0.049 * 0.049)[0] != '\0', "0.21 m apart, the direction 127 degrees off: disagrees");
  check(odometry_disagrees(tv, p, 30.0 * r, 0.376 * std::cos(97.0 * r), 0.376 * std::sin(97.0 * r), 0.0, 0.056 * 0.056)[0] != '\0', "0.38 m apart, the direction 97 degrees off: disagrees");
  // a right pair the leg's sd keeps (acc-lab_home-1 5-15: the estimate 0.36 m off the true ray, the leg's sd 0.22 m)
  check(odometry_disagrees(tv, p, 30.0 * r, 0.388 * std::cos(68.0 * r), 0.388 * std::sin(68.0 * r), 0.0, 0.224 * 0.224)[0] == '\0', "0.36 m off the ray on a leg of 0.22 m sd: agrees");
  {
    StationMatchParams old = p;
    old.odo_place_floor_m = 0.4;
    check(odometry_disagrees(tv, old, 30.0 * r, 0.376 * std::cos(97.0 * r), 0.376 * std::sin(97.0 * r), 0.0, 0.056 * 0.056)[0] == '\0', "the 0.4 m floor let 97 degrees through");
  }
  // a heading-only claim: no place to check
  tv.translation = false;
  check(odometry_disagrees(tv, p, 30.0 * r, -2.0, 2.0, 0.0, 0.0)[0] == '\0', "no direction claimed: only the heading is checked");
  // the leg's variance: the growth of the stations' covariances, none where it shrank
  StationRec a, b;
  a.cov[0] = 0.01;
  a.cov[4] = 0.04;
  a.cov[8] = 0.001;
  b.cov[0] = 0.13;
  b.cov[4] = 0.05;
  b.cov[8] = 0.0005;
  double vh = -1, vp = -1;
  leg_variance(a, b, &vh, &vp);
  check(std::fabs(vp - 0.09) < 1e-12, "the position's variance: the larger axis's growth", vp, 0.09);
  check(vh == 0.0, "a heading variance that shrank (a fix in between): none", vh, 0.0);
}

}  // namespace

int main() {
  test_head_pan_model();
  test_length_needs_margin();
  test_station_camera();
  test_truth_pair();
  test_hamming();
  test_descriptor_matching();
  test_sweep_check();
  test_repeated_structure();
  test_odometry_gate();
  if (failures == 0) std::puts("test_station_match: all passed");
  return failures == 0 ? 0 : 1;
}
