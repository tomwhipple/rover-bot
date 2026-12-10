// Host test of the view-gain estimator (pi/slam/view_gain.hpp): the rule on hand-made maps with known
// answers — an empty grid, floor all seen, a half-seen map, a wall that blocks and a wall that is too
// weak to — and 300 random maps against a slow reference written here with std::set, every field
// compared, plus the refusals and the marks being cleared between calls. Built with the repo's flags
// under ASan and UBSan.
#include <cmath>
#include <cstddef>
#include <cstdio>
#include <cstdlib>
#include <limits>
#include <set>
#include <utility>

#include "view_gain.hpp"

namespace {

using rover::slam::ViewGain;
using rover::slam::ViewGainEstimator;
using rover::slam::ViewGainParams;

constexpr double kPi = 3.14159265358979323846;

int failures = 0;

void check(bool ok, const char* what, long long got = 0, long long want = 0) {
  if (!ok) {
    std::fprintf(stderr, "FAIL: %s (got %lld, want %lld)\n", what, got, want);
    ++failures;
  }
}
void check_eq(long long got, long long want, const char* what) { check(got == want, what, got, want); }

void near(double got, double want, double tol, const char* what) {
  check(std::fabs(got - want) <= tol, what, static_cast<long long>(got * 1e6), static_cast<long long>(want * 1e6));
}

// Sets every cell of [x0, x1] x [y0, y1] to v. The grid's add() accumulates, so a cell that is painted
// twice holds v and not v twice.
void paint(rover::TileGrid& g, int x0, int x1, int y0, int y1, int v) {
  for (int cy = y0; cy <= y1; ++cy)
    for (int cx = x0; cx <= x1; ++cx) g.add(cx, cy, v - g.get(cx, cy));
}

// ---- the slow reference, typed out from the definitions with a std::set, and never calling the header ----

struct RefGain {
  std::set<std::pair<int, int>> cells;  // the counted cells
  int rays_blocked = 0;
};

// Every sample of every ray, in the order the rule reads them: a while loop over the distances, the
// counted cells in a set, nothing of the estimator's marks.
RefGain reference(const rover::TileGrid& g, float x_m, float y_m, float heading_rad, float half_angle_rad,
                  float range_m, ViewGainParams p) {
  RefGain out;
  const double half = half_angle_rad >= kPi ? kPi : static_cast<double>(half_angle_rad);
  const double cell_m = static_cast<double>(g.cell_m());
  const double step = static_cast<double>(p.step_cells) * cell_m;
  const double limit = static_cast<double>(range_m) + 1e-6;
  const int scx = g.cell_of(x_m), scy = g.cell_of(y_m);

  for (int k = 0; k < p.n_rays; ++k) {
    const double a = static_cast<double>(heading_rad) - half +
                     (static_cast<double>(k) + 0.5) * (2.0 * half / static_cast<double>(p.n_rays));
    double s = 0.0;
    bool ended = false;
    while (!ended) {
      s += step;
      if (s > limit) break;
      const double px = static_cast<double>(x_m) + s * std::cos(a);
      const double py = static_cast<double>(y_m) + s * std::sin(a);
      const int cx = g.cell_of(static_cast<float>(px));
      const int cy = g.cell_of(static_cast<float>(py));
      if (cx == scx && cy == scy) continue;
      const int v = g.get(cx, cy);
      if (v >= p.occ_min) {
        ++out.rays_blocked;
        break;
      }
      if (v > -p.known_min && v < p.known_min) out.cells.insert(std::make_pair(cx, cy));
    }
  }
  return out;
}

// Compares every field of an estimate against the reference.
void against_reference(const RefGain& ref, const ViewGain& got, ViewGainParams p, double cell_m,
                       const char* what) {
  const long long want = static_cast<long long>(ref.cells.size());
  check_eq(got.unknown_cells, want, what);
  check_eq(got.rays, p.n_rays, what);
  check_eq(got.rays_blocked, ref.rays_blocked, what);
  near(got.unknown_m2, static_cast<double>(want) * cell_m * cell_m, 1e-6, what);
}

// ---- the hand-made maps ----

// An empty grid: every cell reads 0, so every cell is unknown and nothing blocks a ray.
void empty_test() {
  rover::TileGrid g(0.05f);
  ViewGainEstimator e(0.05f, 0.5f);
  ViewGain got;
  const bool ok = e.estimate(g, 0.025f, 0.025f, 0.f, kPi, 0.5f, &got);
  check(ok, "an empty grid's full-circle view is estimated", ok, 1);
  const RefGain ref = reference(g, 0.025f, 0.025f, 0.f, kPi, 0.5f, e.params());
  against_reference(ref, got, e.params(), 0.05, "the empty grid agrees with the reference");
  check(got.unknown_cells > 150, "a full turn from the origin sees a good many cells", got.unknown_cells, 150);
  check(got.unknown_cells < 21 * 21, "and fewer than the cells of the bounding square", got.unknown_cells,
        21 * 21);
  check_eq(got.rays, 72, "every ray is sent");
  check_eq(got.rays_blocked, 0, "and nothing blocks one");
  near(got.unknown_m2, static_cast<double>(got.unknown_cells) * 0.0025, 1e-6, "the area is the count of cells");
}

// Floor all seen: a disc of free cells a little over a metre wide, so a view of a metre inside it finds
// nothing unknown (the disc has to reach past the range by a cell, or the samples at its edge land on
// untouched cells).
void all_seen_test() {
  rover::TileGrid g(0.05f);
  const int r = 24;  // 1.2 m, past a 1 m range
  for (int dy = -r; dy <= r; ++dy)
    for (int dx = -r; dx <= r; ++dx)
      if (dx * dx + dy * dy <= r * r) g.add(dx, dy, -40);
  ViewGainEstimator e(0.05f, 1.0f);
  ViewGain got;
  check(e.estimate(g, 0.025f, 0.025f, 0.f, kPi, 1.0f, &got), "a view in seen floor is estimated", 1, 0);
  check_eq(got.unknown_cells, 0, "seen floor holds no unknown cells");
  check_eq(got.rays_blocked, 0, "and blocks no ray either");
  near(got.unknown_m2, 0.0, 1e-6, "so its area is nothing");
}

// Half seen: the cells at cx >= 0 are free floor and the cells at cx < 0 are untouched. A look along +x
// finds nothing; a look along -x finds the untouched half.
void half_seen_test() {
  rover::TileGrid g(0.05f);
  paint(g, 0, 40, -40, 40, -40);  // free floor east of the origin
  ViewGainEstimator e(0.05f, 1.0f);

  ViewGain east, west;
  const bool ok_e = e.estimate(g, 0.025f, 0.025f, 0.f, 0.5f, 1.0f, &east);
  const bool ok_w = e.estimate(g, 0.025f, 0.025f, kPi, 0.5f, 1.0f, &west);
  check(ok_e && ok_w, "both views of the half-seen map are estimated", (ok_e ? 1 : 0) + (ok_w ? 2 : 0), 3);
  check_eq(east.unknown_cells, 0, "a wedge along +x sees only free floor");
  check(west.unknown_cells > 20, "a wedge along -x sees the untouched half", west.unknown_cells, 20);

  const RefGain re = reference(g, 0.025f, 0.025f, 0.f, 0.5f, 1.0f, e.params());
  const RefGain rw = reference(g, 0.025f, 0.025f, kPi, 0.5f, 1.0f, e.params());
  against_reference(re, east, e.params(), 0.05, "the wedge along +x agrees with the reference");
  against_reference(rw, west, e.params(), 0.05, "the wedge along -x agrees with the reference");
}

// A wall blocks the rays that reach it; the same wall under occ_min does not, and the cells behind it
// are then counted.
void wall_test() {
  rover::TileGrid g(0.05f);
  paint(g, 4, 4, -20, 20, 60);  // a wall of occupied cells
  ViewGainEstimator e(0.05f, 1.0f);
  ViewGain got;
  check(e.estimate(g, 0.025f, 0.025f, 0.f, 0.3f, 1.0f, &got), "a view at the wall is estimated", 1, 0);

  const RefGain ref = reference(g, 0.025f, 0.025f, 0.f, 0.3f, 1.0f, e.params());
  against_reference(ref, got, e.params(), 0.05, "the wall agrees with the reference");
  bool behind = false;
  for (const std::pair<int, int>& c : ref.cells)
    if (c.first >= 4) behind = true;
  check(!behind, "no counted cell is at or behind the wall", behind ? 1 : 0, 0);
  check_eq(got.rays_blocked, got.rays, "every ray runs into the wall");

  // The same wall, weakly seen: under occ_min it neither blocks nor counts, and the rays go on past it.
  rover::TileGrid w(0.05f);
  paint(w, 4, 4, -20, 20, 10);
  ViewGain weak;
  check(e.estimate(w, 0.025f, 0.025f, 0.f, 0.3f, 1.0f, &weak), "a view at a weak wall is estimated", 1, 0);
  const RefGain rweak = reference(w, 0.025f, 0.025f, 0.f, 0.3f, 1.0f, e.params());
  against_reference(rweak, weak, e.params(), 0.05, "the weak wall agrees with the reference");
  check_eq(weak.rays_blocked, 0, "a weak wall blocks nothing");
  check(weak.unknown_cells > got.unknown_cells, "and the look reaches further past it", weak.unknown_cells,
        got.unknown_cells);
}

// A cell is counted once, however many rays reach it: 720 rays on a fine step, over an empty grid.
void once_test() {
  rover::TileGrid g(0.05f);
  ViewGainParams p;
  p.n_rays = 720;
  p.step_cells = 0.25f;
  ViewGainEstimator e(0.05f, 1.0f, p);
  ViewGain got;
  const float x = 0.025f, y = 0.025f;
  check(e.estimate(g, x, y, 0.7f, kPi, 1.0f, &got), "a fine, many-ray view is estimated", 1, 0);
  const RefGain ref = reference(g, x, y, 0.7f, kPi, 1.0f, p);
  against_reference(ref, got, p, 0.05, "the fine view agrees with the reference");

  // No cell can be counted that is further from the view point than the range by a cell's width.
  long long reach = 0;
  for (int cy = -30; cy <= 30; ++cy)
    for (int cx = -30; cx <= 30; ++cx) {
      const double px = (static_cast<double>(cx) + 0.5) * 0.05, py = (static_cast<double>(cy) + 0.5) * 0.05;
      const double dx = px - 0.025, dy = py - 0.025;
      if (std::sqrt(dx * dx + dy * dy) <= 1.0 + 0.05) ++reach;
    }
  check(got.unknown_cells <= reach, "no cell further than the range is counted", got.unknown_cells, reach);
}

// The view point's own cell is never counted, and a view of under half a cell has no sample at all.
void own_cell_test() {
  rover::TileGrid g(0.05f);
  ViewGainEstimator e(0.05f, 1.5f);
  const float x = 1.325f, y = -0.875f;  // a view point that is not at the origin
  ViewGain got;
  check(e.estimate(g, x, y, 2.1f, 0.9f, 0.6f, &got), "a view from off the origin is estimated", 1, 0);
  const RefGain ref = reference(g, x, y, 2.1f, 0.9f, 0.6f, e.params());
  against_reference(ref, got, e.params(), 0.05, "the off-origin view agrees with the reference");
  const int scx = g.cell_of(x), scy = g.cell_of(y);
  bool own = false;
  for (const std::pair<int, int>& c : ref.cells)
    if (c.first == scx && c.second == scy) own = true;
  check(!own, "the view point's own cell is not counted", own ? 1 : 0, 0);

  ViewGain tiny;
  check(e.estimate(g, x, y, 0.f, 0.4f, 0.02f, &tiny), "a view under half a cell is estimated", 1, 0);
  check_eq(tiny.unknown_cells, 0, "and has no sample to count");
  check_eq(tiny.rays, 72, "but still sends its rays");
}

// ---- the random maps against the reference ----

struct Rng {
  unsigned s = 20261209u;
  unsigned next() {
    s = s * 1664525u + 1013904223u;
    return s;
  }
  int below(int n) { return static_cast<int>(next() % static_cast<unsigned>(n)); }
  double unit() { return static_cast<double>(next()) / 4294967296.0; }
};

void random_test() {
  Rng rng;
  long long counted = 0, blocked = 0;
  for (int t = 0; t < 300; ++t) {
    rover::TileGrid g(0.05f);
    // Free, occupied and untouched blocks within 2 m of the origin, over an unknown field.
    const int patches = 2 + rng.below(10);
    for (int q = 0; q < patches; ++q) {
      const int pw = 1 + rng.below(8), ph = 1 + rng.below(8);
      const int px = -40 + rng.below(81), py = -40 + rng.below(81);
      const int kind = rng.below(4);  // free, occupied, weakly seen, left unknown
      const int v = kind == 0 ? -30 : kind == 1 ? 50 : kind == 2 ? 10 : 0;
      paint(g, px, px + pw - 1, py, py + ph - 1, v);
    }

    // A view point within a metre of the origin, a random heading, a half angle from 0.1 to 3.2 and a
    // range from 0.1 to 1.5 m; the estimator is built for 1.5 m.
    const float x = static_cast<float>(rng.unit() * 2.0 - 1.0);
    const float y = static_cast<float>(rng.unit() * 2.0 - 1.0);
    const float heading = static_cast<float>(rng.unit() * 6.0 * kPi - 3.0 * kPi);
    const float half_angle = static_cast<float>(0.1 + rng.unit() * 3.1);
    const float range = static_cast<float>(0.1 + rng.unit() * 1.4);
    ViewGainEstimator e(0.05f, 1.5f);
    ViewGain got;
    const bool ok = e.estimate(g, x, y, heading, half_angle, range, &got);
    char what[128];
    std::snprintf(what, sizeof what, "map %d: the view is estimated", t);
    check(ok, what, ok ? 1 : 0, 1);
    if (!ok) continue;
    const RefGain ref = reference(g, x, y, heading, half_angle, range, e.params());
    std::snprintf(what, sizeof what, "map %d: every field matches the reference", t);
    against_reference(ref, got, e.params(), 0.05, what);
    counted += got.unknown_cells;
    blocked += got.rays_blocked;
  }
  check(counted > 100, "the random maps have unknown floor to count", counted, 100);
  check(blocked > 0, "and some rays run into occupied cells", blocked, 0);
}

// ---- the refusals ----

// Every refusal leaves *out untouched. The sentinel is a ViewGain no estimate could produce at these
// sizes (a negative count), so a write of anything shows.
ViewGain sentinel() {
  ViewGain v;
  v.unknown_cells = -1;
  v.unknown_m2 = -1.f;
  v.rays = -1;
  v.rays_blocked = -1;
  return v;
}

void refusal_test() {
  rover::TileGrid g(0.05f);
  paint(g, 0, 20, 0, 20, -40);
  ViewGainEstimator e(0.05f, 1.5f);

  check(!e.estimate(g, 0.f, 0.f, 0.f, 0.5f, 0.5f, nullptr), "a null output is refused", 1, 0);

  const float bad = std::numeric_limits<float>::quiet_NaN();
  const float inf = std::numeric_limits<float>::infinity();
  ViewGain out;
  out = sentinel();
  check(!e.estimate(g, bad, 0.f, 0.f, 0.5f, 0.5f, &out), "a non-finite x_m is refused", 1, 0);
  check(out.unknown_cells == -1 && out.rays == -1, "and leaves the output alone");
  out = sentinel();
  check(!e.estimate(g, 0.f, inf, 0.f, 0.5f, 0.5f, &out), "an infinite y_m is refused", 1, 0);
  out = sentinel();
  check(!e.estimate(g, 0.f, 0.f, inf, 0.5f, 0.5f, &out), "an infinite heading is refused", 1, 0);
  out = sentinel();
  check(!e.estimate(g, 0.f, 0.f, 0.f, bad, 0.5f, &out), "a non-finite half angle is refused", 1, 0);
  out = sentinel();
  check(!e.estimate(g, 0.f, 0.f, 0.f, 0.5f, bad, &out), "a non-finite range is refused", 1, 0);
  out = sentinel();
  check(!e.estimate(g, 0.f, 0.f, 0.f, 0.5f, 0.f, &out), "a range of zero is refused", 1, 0);
  out = sentinel();
  check(!e.estimate(g, 0.f, 0.f, 0.f, 0.5f, -0.3f, &out), "a negative range is refused", 1, 0);
  out = sentinel();
  check(!e.estimate(g, 0.f, 0.f, 0.f, 0.5f, 1.6f, &out), "a range over the maximum is refused", 1, 0);
  out = sentinel();
  check(!e.estimate(g, 0.f, 0.f, 0.f, 0.f, 0.5f, &out), "a half angle of zero is refused", 1, 0);
  out = sentinel();
  check(!e.estimate(g, 0.f, 0.f, 0.f, -0.2f, 0.5f, &out), "a negative half angle is refused", 1, 0);

  rover::TileGrid other(0.1f);
  out = sentinel();
  check(!e.estimate(other, 0.f, 0.f, 0.f, 0.5f, 0.5f, &out), "a grid of another cell size is refused", 1, 0);
  out = sentinel();
  rover::TileGrid near_size(0.05f + 1e-7f);  // within 1e-6: not refused
  check(e.estimate(near_size, 0.f, 0.f, 0.f, 0.5f, 0.5f, &out), "a cell size within 1e-6 is the same one", 1, 0);
  check(out.unknown_cells != -1, "and is answered");

  ViewGainParams no_rays;
  no_rays.n_rays = 0;
  ViewGainEstimator a(0.05f, 1.5f, no_rays);
  out = sentinel();
  check(!a.estimate(g, 0.f, 0.f, 0.f, 0.5f, 0.5f, &out), "no rays is refused", 1, 0);
  check(out.unknown_cells == -1, "and leaves the output alone");

  ViewGainParams no_step;
  no_step.step_cells = 0.f;
  ViewGainEstimator b(0.05f, 1.5f, no_step);
  out = sentinel();
  check(!b.estimate(g, 0.f, 0.f, 0.f, 0.5f, 0.5f, &out), "a step of zero is refused", 1, 0);

  ViewGainParams neg_step;
  neg_step.step_cells = -0.5f;
  ViewGainEstimator c(0.05f, 1.5f, neg_step);
  out = sentinel();
  check(!c.estimate(g, 0.f, 0.f, 0.f, 0.5f, 0.5f, &out), "a negative step is refused", 1, 0);

  ViewGainParams no_known;
  no_known.known_min = 0;
  ViewGainEstimator d(0.05f, 1.5f, no_known);
  out = sentinel();
  check(!d.estimate(g, 0.f, 0.f, 0.f, 0.5f, 0.5f, &out), "a known_min under 1 is refused", 1, 0);

  ViewGainParams same;  // occ_min 5 with known_min 5: nothing can be both unknown and occupied
  same.occ_min = 5;
  ViewGainEstimator f(0.05f, 1.5f, same);
  out = sentinel();
  check(!f.estimate(g, 0.f, 0.f, 0.f, 0.5f, 0.5f, &out), "an occ_min over known_min is refused", 1, 0);

  check_eq(e.params().n_rays, 72, "the parameters are the ones the estimator was built with");
  check_eq(e.params().known_min, 5, "known_min as built");
  check_eq(e.params().occ_min, 20, "occ_min as built");
  near(e.params().step_cells, 0.5, 1e-6, "the step as built");
}

// Two calls in a row on one estimator: the marks of the first are gone, so the second answers as a fresh
// estimator would.
void reuse_test() {
  rover::TileGrid g(0.05f);
  paint(g, 0, 30, -30, 30, -40);  // free floor east of the origin
  ViewGainEstimator one(0.05f, 1.5f);
  ViewGainEstimator fresh(0.05f, 1.5f);

  // The second view is a narrower wedge inside the first, so every cell it counts was already marked by
  // the first: a mark left over from it would leave the second view with nothing to count.
  ViewGain a1, a2, b1, b2;
  check(one.estimate(g, 0.025f, 0.025f, kPi, 3.2f, 1.2f, &a1), "the first view is estimated", 1, 0);
  check(one.estimate(g, 0.025f, 0.025f, kPi, 0.4f, 1.0f, &a2), "the second view is estimated", 1, 0);
  check(fresh.estimate(g, 0.025f, 0.025f, kPi, 3.2f, 1.2f, &b1), "a fresh estimator answers the first", 1, 0);
  check(fresh.estimate(g, 0.025f, 0.025f, kPi, 0.4f, 1.0f, &b2), "and the second", 1, 0);
  check_eq(a1.unknown_cells, b1.unknown_cells, "the first view is answered the same twice");
  check_eq(a2.unknown_cells, b2.unknown_cells, "the second view is answered the same twice");
  check_eq(a2.rays_blocked, b2.rays_blocked, "with the same rays blocked");
  check(a2.unknown_cells > 0, "the second view counts something, so a stale mark would show", a2.unknown_cells,
        0);
}

}  // namespace

int main() {
  empty_test();
  all_seen_test();
  half_seen_test();
  wall_test();
  once_test();
  own_cell_test();
  random_test();
  refusal_test();
  reuse_test();
  if (failures != 0) {
    std::fprintf(stderr, "pi/slam/view_gain: %d failed\n", failures);
    return 1;
  }
  std::printf("pi/slam/view_gain: ok\n");
  return 0;
}