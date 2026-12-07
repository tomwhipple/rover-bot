// Host test of the surface layer (pi/slam/surface_layer.hpp): quantise_gain's ends and its bad inputs,
// the geometry of stamp_surface and stamp_stuck against a brute-force reference written here over 2000
// random poses (negative cells, several tiles, any heading), the hand-worked headings, the blend rule's
// whole sequence, stamp_stuck's saturation, a full grid, and the bad inputs that write nothing. Built
// with the repo's flags under ASan and UBSan.
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <limits>
#include <set>
#include <utility>

#include "surface_layer.hpp"

namespace {

using rover::slam::BodyBox;
using rover::slam::quantise_gain;
using rover::slam::stamp_stuck;
using rover::slam::stamp_surface;
using rover::TileGrid;

constexpr double kPi = 3.14159265358979323846;

int failures = 0;

void check(bool ok, const char* what, long long got = 0, long long want = 0) {
  if (!ok) {
    std::fprintf(stderr, "FAIL: %s (got %lld, want %lld)\n", what, got, want);
    ++failures;
  }
}
void check_eq(long long got, long long want, const char* what) { check(got == want, what, got, want); }

using Cells = std::set<std::pair<int, int>>;

// The square around the pose the reference loops over and the grid is scanned over: at least 1 m each
// way, so it covers the body and the strip of every box used here (at most 0.30 m of body plus 0.10 m
// of strip), and both stamps visit only a bounding box of the turned rectangle inside it.
constexpr double kReachM = 1.0;

struct RefCells {
  Cells body;
  Cells strip;
};

// ---- the brute-force reference, written straight from the geometry in the header ----

RefCells reference(const TileGrid& g, double x_m, double y_m, double h, const BodyBox& box,
                   double depth_m) {
  RefCells r;
  const double cell = static_cast<double>(g.cell_m());
  const double ch = std::cos(h), sh = std::sin(h);
  const double front = static_cast<double>(box.front_m);
  const double back = static_cast<double>(box.back_m);
  const double half = static_cast<double>(box.half_width_m);
  const int cx0 = static_cast<int>(std::floor((x_m - kReachM) / cell)) - 1;
  const int cx1 = static_cast<int>(std::floor((x_m + kReachM) / cell)) + 1;
  const int cy0 = static_cast<int>(std::floor((y_m - kReachM) / cell)) - 1;
  const int cy1 = static_cast<int>(std::floor((y_m + kReachM) / cell)) + 1;
  for (int cy = cy0; cy <= cy1; ++cy) {
    for (int cx = cx0; cx <= cx1; ++cx) {
      const double dx = (static_cast<double>(cx) + 0.5) * cell - x_m;
      const double dy = (static_cast<double>(cy) + 0.5) * cell - y_m;
      const double bx = dx * ch + dy * sh;
      const double by = -dx * sh + dy * ch;
      if (by < -half || by > half) continue;
      if (bx >= -back && bx <= front) r.body.insert(std::make_pair(cx, cy));
      if (bx > front && bx <= front + depth_m) r.strip.insert(std::make_pair(cx, cy));
    }
  }
  return r;
}

// Every non-zero cell of the grid inside the square around the pose.
Cells nonzero(const TileGrid& g, double x_m, double y_m) {
  Cells out;
  const double cell = static_cast<double>(g.cell_m());
  const int cx0 = static_cast<int>(std::floor((x_m - kReachM) / cell)) - 1;
  const int cx1 = static_cast<int>(std::floor((x_m + kReachM) / cell)) + 1;
  const int cy0 = static_cast<int>(std::floor((y_m - kReachM) / cell)) - 1;
  const int cy1 = static_cast<int>(std::floor((y_m + kReachM) / cell)) + 1;
  for (int cy = cy0; cy <= cy1; ++cy)
    for (int cx = cx0; cx <= cx1; ++cx)
      if (g.get(cx, cy) != 0) out.insert(std::make_pair(cx, cy));
  return out;
}

void check_cells(const Cells& got, const Cells& want, const char* what) {
  if (got == want) {
    check(true, what);
    return;
  }
  std::pair<int, int> bad = {0, 0};
  bool found = false;
  for (const std::pair<int, int>& c : got)
    if (want.count(c) == 0) {
      bad = c;
      found = true;
      break;
    }
  if (!found)
    for (const std::pair<int, int>& c : want)
      if (got.count(c) == 0) {
        bad = c;
        found = true;
        break;
      }
  std::fprintf(stderr, "  %s: the first cell that differs is (%d, %d)\n", what, bad.first, bad.second);
  check(false, what, static_cast<long long>(got.size()), static_cast<long long>(want.size()));
}

// ---- quantise_gain ----

void quantise_test() {
  check_eq(quantise_gain(0.f, 0.f, 1.f), 1, "lo maps to 1");
  check_eq(quantise_gain(1.f, 0.f, 1.f), 127, "hi maps to 127");
  check_eq(quantise_gain(0.5f, 0.f, 1.f), 64, "the middle maps to 64");
  check_eq(quantise_gain(-1.f, 0.f, 1.f), 1, "below lo is clamped to 1");
  check_eq(quantise_gain(2.f, 0.f, 1.f), 127, "above hi is clamped to 127");
  const float nan = std::nanf(""), inf = std::numeric_limits<float>::infinity();
  check_eq(quantise_gain(nan, 0.f, 1.f), 0, "a NaN gain is no data");
  check_eq(quantise_gain(inf, 0.f, 1.f), 0, "an infinite gain is no data");
  check_eq(quantise_gain(-inf, 0.f, 1.f), 0, "and a negative infinite one");
  check_eq(quantise_gain(0.5f, nan, 1.f), 0, "a NaN lo is no data");
  check_eq(quantise_gain(0.5f, inf, 1.f), 0, "an infinite lo is no data");
  check_eq(quantise_gain(0.5f, 0.f, nan), 0, "a NaN hi is no data");
  check_eq(quantise_gain(0.5f, 0.f, inf), 0, "an infinite hi is no data");
  check_eq(quantise_gain(0.5f, 1.f, 1.f), 0, "hi == lo is no data");
  check_eq(quantise_gain(0.5f, 2.f, 1.f), 0, "hi below lo is no data");
}

// ---- the hand-worked geometry ----

void hand_worked_test() {
  // heading 0 at the pose (0.025, 0.025) with a box of front 0.05, back 0.05 and half-width 0.05.
  // With heading 0 the body frame is the map's frame, so the body spans x from 0.025 - 0.05 = -0.025 to
  // 0.025 + 0.05 = 0.075, and y the same. The cell centres in that span are -0.025, 0.025 and 0.075,
  // which are cells -1, 0 and 1: on paper a 3 x 3 block of nine cells.
  // The grid's cell_m is a float, though. 0.05f is 0.0500000007450580596923828125, so cell 1's centre is
  // 1.5 * 0.05f = 0.07500000111758708953857421875 and its dx is
  // 0.05000000111758708815079543796855, which is 3.7e-10 past front_m
  // (0.0500000007450580596923828125). Cell 1 and row 1 fall outside, and the body is the 2 x 2 block of
  // cells around the pose's own cell.
  BodyBox box;
  box.front_m = 0.05f;
  box.back_m = 0.05f;
  box.half_width_m = 0.05f;
  TileGrid g;
  const RefCells ref = reference(g, 0.025, 0.025, 0.0, box, 0.05);
  Cells want;
  want.insert(std::make_pair(-1, -1));
  want.insert(std::make_pair(-1, 0));
  want.insert(std::make_pair(0, -1));
  want.insert(std::make_pair(0, 0));
  check_cells(want, ref.body, "heading 0 at (0.025, 0.025): the hand-worked cells");
  const int n = stamp_surface(g, 0.025, 0.025, 0.0, box, 50, 0);
  check_eq(n, 4, "heading 0 at (0.025, 0.025): four cells are counted");
  check_cells(nonzero(g, 0.025, 0.025), want, "heading 0 at (0.025, 0.025): the grid holds them");

  // heading pi/2 of an asymmetric box (front 0.20, back 0.05, half-width 0.05) at the origin: the body
  // lies along +y. With heading pi/2, bx is dy and by is -dx, so the body's long axis (front 0.20,
  // back 0.05) runs up y and its width (0.05 each way) runs along x. The cell centres along y are
  // -0.025, 0.025, 0.075, 0.125 and 0.175 (cells -1 to 3, all inside [-0.05, 0.20]) and along x
  // -0.025 and 0.025 (cells -1 and 0, inside [-0.05, 0.05]); 0.225 and -0.075 are outside.
  BodyBox wide;
  wide.front_m = 0.20f;
  wide.back_m = 0.05f;
  wide.half_width_m = 0.05f;
  TileGrid h;
  const RefCells ref2 = reference(h, 0.0, 0.0, kPi * 0.5, wide, 0.05);
  Cells want2;
  for (int cy = -1; cy <= 3; ++cy) {
    want2.insert(std::make_pair(-1, cy));
    want2.insert(std::make_pair(0, cy));
  }
  check_cells(want2, ref2.body, "heading pi/2: the hand-worked cells");
  check_eq(static_cast<long long>(ref2.body.size()), 10, "heading pi/2: ten cells");
  // The reference only agrees with the paper; the stamp itself must produce those cells too.
  check_eq(stamp_surface(h, 0.0, 0.0, kPi * 0.5, wide, 50, 0), 10, "heading pi/2: ten cells are counted");
  check_cells(nonzero(h, 0.0, 0.0), want2, "heading pi/2: the grid holds the hand-worked cells");
  // It lies along +y: the cells reach 3 cells up and 1 down, and none to the side.
  check(ref2.body.count(std::make_pair(0, 3)) != 0, "heading pi/2: the front reaches up +y");
  check(ref2.body.count(std::make_pair(0, -2)) == 0, "heading pi/2: the back stops below");
  check(ref2.body.count(std::make_pair(1, 0)) == 0, "heading pi/2: nothing to the +x side");
}

// ---- the blend rule ----

void blend_test() {
  BodyBox box;
  box.front_m = 0.2f;
  box.back_m = 0.2f;
  box.half_width_m = 0.2f;

  // Up: a cell at 10 stamped with 100 and shift 2. d = 90, step = 90 / 4 = 22 gives 32; then
  // 68/4 = 17 gives 49; 51/4 = 12 gives 61; 39/4 = 9 gives 70; 30/4 = 7 gives 77; 23/4 = 5 gives 82;
  // 18/4 = 4 gives 86; 14/4 = 3 gives 89; 11/4 = 2 gives 91; 9/4 = 2 gives 93; 7/4 = 1 gives 94;
  // 6/4 = 1 gives 95; 5/4 = 1 gives 96; 4/4 = 1 gives 97. For d = 3, 2 and 1 the step is 0, and d is
  // not 0, so the step is 1 toward the value: 98, 99, 100.
  static const int kUp[] = {32, 49, 61, 70, 77, 82, 86, 89, 91, 93, 94, 95, 96, 97, 98, 99, 100};
  TileGrid g;
  g.add(0, 0, 10);
  check_eq(static_cast<int>(g.get(0, 0)), 10, "the cell starts at 10");
  for (int i = 0; i < 17; ++i) {
    stamp_surface(g, 0.0, 0.0, 0.0, box, 100, 2);
    char what[64];
    std::snprintf(what, sizeof what, "stamp %d of 100 at shift 2", i + 1);
    check_eq(static_cast<int>(g.get(0, 0)), kUp[i], what);
  }
  stamp_surface(g, 0.0, 0.0, 0.0, box, 100, 2);
  check_eq(static_cast<int>(g.get(0, 0)), 100, "and it stays at 100");

  // Down: a cell at 100 stamped with 10 and shift 2. The steps are the negatives of the above
  // (integer division truncates toward zero), so it comes down to 10 and stays.
  static const int kDown[] = {78, 61, 49, 40, 33, 28, 24, 21, 19, 17, 16, 15, 14, 13, 12, 11, 10};
  TileGrid h;
  h.add(0, 0, 100);
  for (int i = 0; i < 17; ++i) {
    stamp_surface(h, 0.0, 0.0, 0.0, box, 10, 2);
    char what[64];
    std::snprintf(what, sizeof what, "stamp %d of 10 at shift 2", i + 1);
    check_eq(static_cast<int>(h.get(0, 0)), kDown[i], what);
  }
  stamp_surface(h, 0.0, 0.0, 0.0, box, 10, 2);
  check_eq(static_cast<int>(h.get(0, 0)), 10, "and it stays at 10");

  // Shift 0 sets at once.
  TileGrid z;
  z.add(0, 0, 10);
  stamp_surface(z, 0.0, 0.0, 0.0, box, 100, 0);
  check_eq(static_cast<int>(z.get(0, 0)), 100, "shift 0 sets at once");

  // A cell at 0 takes the value at once, whatever the shift.
  static const int kShifts[] = {-3, 0, 2, 6, 40};
  for (int s : kShifts) {
    TileGrid t;
    stamp_surface(t, 0.0, 0.0, 0.0, box, 37, s);
    char what[64];
    std::snprintf(what, sizeof what, "a cell at 0 takes 37 at once, shift %d", s);
    check_eq(static_cast<int>(t.get(0, 0)), 37, what);
  }

  // Value 0 writes nothing.
  TileGrid v;
  check_eq(stamp_surface(v, 0.0, 0.0, 0.0, box, 0, 2), 0, "value 0 writes nothing");
  check_eq(static_cast<long long>(v.tiles()), 0, "and leaves the grid without tiles");

  // shift -3 behaves as 0 and shift 40 as 6.
  TileGrid a, b, c, d;
  a.add(0, 0, 10);
  b.add(0, 0, 10);
  c.add(0, 0, 10);
  d.add(0, 0, 10);
  stamp_surface(a, 0.0, 0.0, 0.0, box, 100, -3);
  stamp_surface(b, 0.0, 0.0, 0.0, box, 100, 0);
  stamp_surface(c, 0.0, 0.0, 0.0, box, 100, 6);
  stamp_surface(d, 0.0, 0.0, 0.0, box, 100, 40);
  check_eq(static_cast<int>(a.get(0, 0)), static_cast<int>(b.get(0, 0)), "shift -3 behaves as 0");
  check_eq(static_cast<int>(c.get(0, 0)), static_cast<int>(d.get(0, 0)), "shift 40 behaves as 6");
  check_eq(static_cast<int>(c.get(0, 0)), 11, "and shift 6 moves a cell at 10 toward 100 by 90/64 = 1");
}

// ---- stamp_stuck's saturation ----

void stuck_saturate_test() {
  BodyBox box;
  box.front_m = 0.2f;
  box.back_m = 0.2f;
  box.half_width_m = 0.2f;
  // What the top of the range is: a cell saturated with add() directly.
  TileGrid a;
  for (int i = 0; i < 30; ++i) a.add(0, 0, 10);
  const int top = static_cast<int>(a.get(0, 0));
  check_eq(top, 127, "add() saturates a cell at 127");
  // The same through stamp_stuck: the strip lies ahead of the body, at cells 4 to 7 in x here.
  TileGrid g;
  for (int i = 0; i < 30; ++i) stamp_stuck(g, 0.0, 0.0, 0.0, box, 0.2f, 10);
  const int got = static_cast<int>(g.get(5, 0));
  check_eq(got, top, "30 stamps of delta 10 leave the cell at the top of add()'s range");
  check(got >= 0, "and never wraps negative", got, 0);
}

// ---- a full grid ----

void full_grid_test() {
  // One tile only, and a body lying across the tile border at cells 63/64: the pose is at x = 3.2 m
  // (cell 64) with a box of 0.2 m fore and aft and 0.06 m half-width, so the body covers cells 60 to 67
  // in x (tiles 0 and 1) and cells -1 to 1 in y, with no cell centre on an edge of the box.
  BodyBox box;
  box.front_m = 0.2f;
  box.back_m = 0.2f;
  box.half_width_m = 0.06f;
  TileGrid g(0.05f, 1);
  const RefCells ref = reference(g, 3.2, 0.025, 0.0, box, 0.05);
  const int n = stamp_surface(g, 3.2, 0.025, 0.0, box, 50, 0);
  check_eq(static_cast<long long>(g.tiles()), 1, "a full grid takes one tile");
  check(n > 0, "and the stamp counts the cells it took", n, 0);
  check(n <= static_cast<long long>(ref.body.size()), "which are no more than the body's cells", n,
        static_cast<long long>(ref.body.size()));
  // Every cell that was written is in the one tile and holds the value.
  const Cells written = nonzero(g, 3.2, 0.025);
  int tx = 0, ty = 0, bad = 0;
  bool first = true;
  for (const std::pair<int, int>& c : written) {
    if (first) {
      tx = TileGrid::tile_of(c.first);
      ty = TileGrid::tile_of(c.second);
      first = false;
    } else if (TileGrid::tile_of(c.first) != tx || TileGrid::tile_of(c.second) != ty) {
      ++bad;
    }
    if (static_cast<int>(g.get(c.first, c.second)) != 50) ++bad;
  }
  check_eq(bad, 0, "the cells in the one tile are right");
  check_eq(static_cast<long long>(written.size()), static_cast<long long>(n),
          "and every cell counted was written");
  check(g.refused() > 0, "the cells in the other tile were refused");
}

// ---- the bad inputs ----

void bad_input_test() {
  BodyBox box;
  const float nan = std::nanf(""), inf = std::numeric_limits<float>::infinity();
  {
    TileGrid g;
    check_eq(stamp_surface(g, nan, 0.0, 0.0, box, 50, 0), 0, "a NaN x writes nothing");
    check_eq(static_cast<long long>(g.tiles()), 0, "and leaves no tiles");
  }
  {
    TileGrid g;
    check_eq(stamp_surface(g, 0.0, 0.0, inf, box, 50, 0), 0, "an infinite heading writes nothing");
    check_eq(static_cast<long long>(g.tiles()), 0, "and leaves no tiles");
  }
  {
    TileGrid g;
    BodyBox neg = box;
    neg.back_m = -0.01f;
    check_eq(stamp_surface(g, 0.0, 0.0, 0.0, neg, 50, 0), 0, "a negative back_m writes nothing");
    check_eq(static_cast<long long>(g.tiles()), 0, "and leaves no tiles");
  }
  {
    TileGrid g;
    check_eq(stamp_stuck(g, 0.0, 0.0, 0.0, box, 0.f, 5), 0, "depth_m 0 writes nothing");
    check_eq(static_cast<long long>(g.tiles()), 0, "and leaves no tiles");
  }
  {
    TileGrid g;
    check_eq(stamp_stuck(g, 0.0, 0.0, 0.0, box, 0.2f, 0), 0, "delta 0 writes nothing");
    check_eq(static_cast<long long>(g.tiles()), 0, "and leaves no tiles");
  }
  {
    TileGrid g;
    check_eq(stamp_stuck(g, 0.0, 0.0, nan, box, 0.2f, 5), 0, "a NaN heading writes nothing");
    check_eq(static_cast<long long>(g.tiles()), 0, "and leaves no tiles");
  }
}

// ---- the random poses against the reference ----

struct Rng {
  unsigned s = 20261206u;
  unsigned next() {
    s = s * 1664525u + 1013904223u;
    return s;
  }
  double unit() { return static_cast<double>(next()) * (1.0 / 4294967296.0); }
};

void random_test() {
  Rng rng;
  long long bad_values = 0, overlap = 0, body_cells = 0, strip_cells = 0;
  for (int t = 0; t < 2000; ++t) {
    // x and y in -3..3 m, so that negative cells and several tiles are covered; any heading; box sizes
    // 0.02..0.30 m; a strip of 0.02..0.10 m.
    const double x = -3.0 + 6.0 * rng.unit();
    const double y = -3.0 + 6.0 * rng.unit();
    const double h = kPi * (rng.unit() * 8.0 - 4.0);
    BodyBox box;
    box.front_m = static_cast<float>(0.02 + 0.28 * rng.unit());
    box.back_m = static_cast<float>(0.02 + 0.28 * rng.unit());
    box.half_width_m = static_cast<float>(0.02 + 0.28 * rng.unit());
    const float depth = static_cast<float>(0.02 + 0.08 * rng.unit());

    {
      TileGrid g(0.05f, 64);
      const RefCells ref = reference(g, x, y, h, box, static_cast<double>(depth));
      const int n = stamp_surface(g, x, y, h, box, 50, 0);
      char what[96];
      std::snprintf(what, sizeof what, "pose %d: the cells under the body are exactly the reference's", t);
      check_cells(nonzero(g, x, y), ref.body, what);
      std::snprintf(what, sizeof what, "pose %d: the return counts the cells under the body", t);
      check_eq(n, static_cast<long long>(ref.body.size()), what);
      for (const std::pair<int, int>& c : ref.body)
        if (static_cast<int>(g.get(c.first, c.second)) != 50) ++bad_values;
      for (const std::pair<int, int>& c : ref.body)
        if (ref.strip.count(c) != 0) ++overlap;
      body_cells += static_cast<long long>(ref.body.size());
    }
    {
      TileGrid g(0.05f, 64);
      const RefCells ref = reference(g, x, y, h, box, static_cast<double>(depth));
      const int n = stamp_stuck(g, x, y, h, box, depth, 5);
      char what[96];
      std::snprintf(what, sizeof what, "pose %d: the cells in the front strip are exactly the reference's", t);
      check_cells(nonzero(g, x, y), ref.strip, what);
      std::snprintf(what, sizeof what, "pose %d: the return counts the cells in the strip", t);
      check_eq(n, static_cast<long long>(ref.strip.size()), what);
      for (const std::pair<int, int>& c : ref.strip)
        if (static_cast<int>(g.get(c.first, c.second)) != 5) ++bad_values;
      strip_cells += static_cast<long long>(ref.strip.size());
    }
  }
  check_eq(bad_values, 0, "every written cell holds the value stamped into it");
  check_eq(overlap, 0, "the body's cells and the strip's cells never overlap");
  check(body_cells > 1000, "the random bodies have cells", body_cells, 1000);
  check(strip_cells > 200, "and the random strips have cells", strip_cells, 200);
}

}  // namespace

int main() {
  quantise_test();
  hand_worked_test();
  blend_test();
  stuck_saturate_test();
  full_grid_test();
  bad_input_test();
  random_test();
  if (failures != 0) {
    std::fprintf(stderr, "pi/slam/surface_layer: %d failed\n", failures);
    return 1;
  }
  std::printf("pi/slam/surface_layer: ok\n");
  return 0;
}