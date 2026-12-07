// Host test of the occupancy grid (pi/vision/grid.hpp): the coordinate helpers, the sparse tiles, the
// revision bookkeeping, and the sonar cone, with the grid's own allocation counted.
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <initializer_list>
#include <new>

#include "grid.hpp"

namespace {

std::size_t g_allocations = 0;
}  // namespace

// Counting replacements for the global allocation functions: the grid must not allocate after its
// constructor.
void* operator new(std::size_t n) {
  ++g_allocations;
  if (void* p = std::malloc(n ? n : 1)) return p;
  throw std::bad_alloc();
}

void* operator new[](std::size_t n) {
  ++g_allocations;
  if (void* p = std::malloc(n ? n : 1)) return p;
  throw std::bad_alloc();
}

void operator delete(void* p) noexcept { std::free(p); }
void operator delete[](void* p) noexcept { std::free(p); }
void operator delete(void* p, std::size_t) noexcept { std::free(p); }
void operator delete[](void* p, std::size_t) noexcept { std::free(p); }

namespace {

int failures = 0;

void check(bool ok, const char* what, long long got = 0, long long want = 0) {
  if (!ok) {
    fprintf(stderr, "FAIL: %s (got %lld, want %lld)\n", what, got, want);
    failures++;
  }
}

void check_eq(long long got, long long want, const char* what) { check(got == want, what, got, want); }

const float kPi = 3.14159265358979323846f;

float deg(float d) { return d * kPi / 180.f; }

// A cell's centre, in metres.
float centre_x(int cx) { return (static_cast<float>(cx) + 0.5f) * 0.05f; }
float centre_y(int cy) { return (static_cast<float>(cy) + 0.5f) * 0.05f; }

// The coordinate helpers: positive, zero and negative values, and exact multiples of the cell size and
// of 64.
void coordinate_test() {
  check_eq(rover::TileGrid::cell_of(0.f, 0.05f), 0, "cell_of: zero");
  check_eq(rover::TileGrid::cell_of(0.05f, 0.05f), 1, "cell_of: one cell");
  check_eq(rover::TileGrid::cell_of(-0.05f, 0.05f), -1, "cell_of: minus one cell");
  check_eq(rover::TileGrid::cell_of(0.025f, 0.05f), 0, "cell_of: the centre of cell 0");
  check_eq(rover::TileGrid::cell_of(-0.025f, 0.05f), -1, "cell_of: the centre of cell -1");
  check_eq(rover::TileGrid::cell_of(1.f, 0.05f), 20, "cell_of: an exact multiple");
  check_eq(rover::TileGrid::cell_of(-1.f, 0.05f), -20, "cell_of: an exact negative multiple");
  check_eq(rover::TileGrid::cell_of(0.0499f, 0.05f), 0, "cell_of: just under a boundary");
  check_eq(rover::TileGrid::cell_of(-0.0499f, 0.05f), -1, "cell_of: just over a negative boundary");

  check_eq(rover::TileGrid::tile_of(0), 0, "tile_of: 0");
  check_eq(rover::TileGrid::tile_of(63), 0, "tile_of: the last cell of tile 0");
  check_eq(rover::TileGrid::tile_of(64), 1, "tile_of: the first cell of tile 1");
  check_eq(rover::TileGrid::tile_of(-1), -1, "tile_of: -1");
  check_eq(rover::TileGrid::tile_of(-64), -1, "tile_of: -64");
  check_eq(rover::TileGrid::tile_of(-65), -2, "tile_of: -65");
  check_eq(rover::TileGrid::tile_of(127), 1, "tile_of: 127");
  check_eq(rover::TileGrid::tile_of(128), 2, "tile_of: 128");
}

// get() on a missing tile, add() then get(), saturation at both ends, and values in the two tiles
// either side of the origin.
void basic_test() {
  rover::TileGrid g;
  check_eq(g.get(0, 0), 0, "get: a missing tile reads 0");
  check_eq(g.get(1000, 1000), 0, "get: far away reads 0");
  check(g.add(0, 0, 5), "add: succeeds");
  check_eq(g.get(0, 0), 5, "add then get");
  check_eq(g.get(1, 1), 0, "a neighbour cell is still 0");
  check_eq(g.tiles(), 1, "one tile allocated");

  // Cell -1 sits in tile -1 at index 63.
  check(g.add(-1, -1, 4), "add: cell -1");
  check_eq(g.get(-1, -1), 4, "cell -1 round-trips");

  g.add(0, 0, 200);
  check_eq(g.get(0, 0), 127, "saturates at +127");
  g.add(0, 0, 200);
  check_eq(g.get(0, 0), 127, "stays at +127");
  g.add(0, 0, -300);
  check_eq(g.get(0, 0), -127, "saturates at -127");
  g.add(0, 0, -300);
  check_eq(g.get(0, 0), -127, "stays at -127");

  check(g.add(-65, 0, 7), "add: into tile -1");
  check_eq(g.get(-65, 0), 7, "tile -1 holds the value");
  check(g.add(64, 0, 9), "add: into tile 1");
  check_eq(g.get(64, 0), 9, "tile 1 holds the value");
  check_eq(g.get(-64, 0), 0, "cell -64 is untouched");
  check_eq(g.tiles(), 4, "four tiles");
}

// max_tiles exhausted: add() returns false, refused() counts, and the tiles already there still work.
void full_test() {
  rover::TileGrid g(0.05f, 4);
  for (int k = 0; k < 4; ++k) check(g.add(k * 64, 0, 1), "add: a tile");
  check_eq(g.tiles(), 4, "all four tiles used");
  check(!g.add(4 * 64, 0, 1), "add: refused when full");
  check_eq(g.refused(), 1, "refused counts it");
  check(!g.add(0, 64, 1), "add: refused again");
  check_eq(g.refused(), 2, "refused counts it again");
  check_eq(g.get(0, 0), 1, "existing tiles still work");
  check_eq(g.get(64, 0), 1, "the existing tile is intact");
}

// Tiles changed before and after a begin_revision() are reported by for_each_changed_since().
void revision_test() {
  rover::TileGrid g;
  check_eq(g.revision(), 0, "revision starts at 0");
  g.add(0, 0, 1);  // tile (0,0), at revision 0

  const std::uint64_t r1 = g.begin_revision();
  check_eq(r1, 1, "begin_revision returns 1");
  check_eq(g.revision(), 1, "revision is 1");
  g.add(64, 0, 1);  // tile (1,0), at revision 1
  g.add(0, 0, 1);   // tile (0,0) again, at revision 1

  std::size_t n0 = 0;
  g.for_each_changed_since(0, [&](int, int, const std::int8_t*) { ++n0; });
  check_eq(n0, 2, "changed since 0: both tiles");
  std::size_t n1 = 0;
  g.for_each_changed_since(1, [&](int, int, const std::int8_t*) { ++n1; });
  check_eq(n1, 0, "changed since 1: none");

  const std::uint64_t r2 = g.begin_revision();
  check_eq(r2, 2, "begin_revision returns 2");
  g.add(128, 0, 1);  // tile (2,0), at revision 2
  std::size_t n2 = 0;
  g.for_each_changed_since(1, [&](int, int, const std::int8_t*) { ++n2; });
  check_eq(n2, 1, "changed since 1: the new tile");
  std::size_t n3 = 0;
  g.for_each_changed_since(2, [&](int, int, const std::int8_t*) { ++n3; });
  check_eq(n3, 0, "changed since 2: none");

  // The callback's cells are the tile's 4096 bytes, row-major with x fastest.
  bool cells_ok = true;
  g.for_each_changed_since(0, [&](int tx, int ty, const std::int8_t* cells) {
    for (int cy = 0; cy < 64 && cells_ok; ++cy)
      for (int cx = 0; cx < 64; ++cx)
        if (cells[cy * 64 + cx] != g.get(tx * 64 + cx, ty * 64 + cy)) cells_ok = false;
  });
  check(cells_ok, "the callback's cells are row-major with x fastest");
}

// The cone against a brute-force reference, cell for cell. The reference is written from the documented
// rule in double precision and scans the whole square of side 2 * (range + 3 cells) around the sensor:
// a cell is inside when the wrapped difference of its bearing from the reading's is within the
// half-width; it is freed when its distance is under range - cell, and hit when |distance - range| is
// at most half a cell and the range is under max_range. The sensor's own cell is always freed, once.
// Cells within 1e-4 rad or 1e-5 m of a boundary of the rule are "don't care", so float rounding cannot
// make the comparison flaky.
struct ConeCase {
  float x, y, bearing, half_width, range, max_range, cell;
};

constexpr int kFreeDelta = -2;
constexpr int kHitDelta = 3;

// Returns the number of cells that differ from the reference; reports the first one.
int cone_mismatches(const ConeCase& c, const char* label) {
  rover::TileGrid g(c.cell, 16);
  g.cone(c.x, c.y, c.bearing, c.half_width, c.range, c.max_range, kFreeDelta, kHitDelta);

  const double pi = 3.14159265358979323846;
  const double cell = c.cell, half = 0.5 * cell;
  double range = c.range;
  if (range > c.max_range) range = c.max_range;
  if (!(range > 0.)) range = 0.;
  const bool mark = range < static_cast<double>(c.max_range);
  const int scx = rover::TileGrid::cell_of(c.x, c.cell);
  const int scy = rover::TileGrid::cell_of(c.y, c.cell);
  const int n = static_cast<int>(std::ceil(range / cell)) + 3;

  int bad = 0, shown = 0;
  for (int cy = scy - n; cy <= scy + n; ++cy) {
    for (int cx = scx - n; cx <= scx + n; ++cx) {
      int want = 0;
      bool skip = false;
      if (cx == scx && cy == scy) {
        want = kFreeDelta;
      } else {
        const double dx = (cx + 0.5) * cell - static_cast<double>(c.x);
        const double dy = (cy + 0.5) * cell - static_cast<double>(c.y);
        const double d = std::sqrt(dx * dx + dy * dy);
        const bool radial_dc = std::fabs(d - (range - cell)) < 1e-5 ||
                               std::fabs(d - (range - half)) < 1e-5 ||
                               std::fabs(d - (range + half)) < 1e-5;
        const bool free_cell = d < range - cell;
        const bool hit_cell = mark && std::fabs(d - range) <= half;
        if (radial_dc) {
          skip = true;
        } else if (free_cell || hit_cell) {
          const double diff = std::remainder(std::atan2(dy, dx) - static_cast<double>(c.bearing), 2 * pi);
          const double margin = std::fabs(diff) - static_cast<double>(c.half_width);
          if (std::fabs(margin) < 1e-4) skip = true;
          else if (margin < 0) want = free_cell ? kFreeDelta : kHitDelta;
        }
      }
      if (skip) continue;
      const int got = g.get(cx, cy);
      if (got != want) {
        ++bad;
        if (shown++ == 0)
          fprintf(stderr,
                  "FAIL: cone vs reference, %s: bearing %.1f deg, half-width %.1f deg, range %.2f, max %.2f, "
                  "sensor (%.3f, %.3f), cell %.3f: cell (%d, %d) holds %d, want %d\n",
                  label, static_cast<double>(c.bearing) * 180. / pi,
                  static_cast<double>(c.half_width) * 180. / pi, static_cast<double>(c.range),
                  static_cast<double>(c.max_range), static_cast<double>(c.x), static_cast<double>(c.y),
                  static_cast<double>(c.cell), cx, cy, got, want);
      }
    }
  }
  return bad;
}

void cone_reference_test() {
  const float bearings[] = {0.f, 45.f, 90.f, 180.f, -135.f, 17.f, -100.f, 270.f, 359.f};
  const float widths[] = {0.f, 5.f, 30.f, 60.f, 120.f, 200.f};
  const float ranges[] = {0.3f, 1.0f, 2.5f};
  const float xs[][2] = {{0.f, 0.f},          {0.025f, 0.025f},     {-1.37f, 2.91f},
                         {-0.013f, -0.777f},  {123.456f, -87.65f},  {3.0f, 0.f}};
  int bad = 0, cases = 0;
  for (const auto& pos : xs)
    for (float b : bearings)
      for (float w : widths)
        for (float r : ranges) {
          ++cases;
          bad += cone_mismatches({pos[0], pos[1], deg(b), deg(w), r, 100.f, 0.05f}, "grid");
        }
  check_eq(bad, 0, "cone: matches the brute-force reference cell for cell");
  check_eq(cases, 6 * 9 * 6 * 3, "cone: every reference case ran");

  // The reading at, and beyond, the sensor's limit; a zero range; other cell sizes.
  bad = 0;
  for (float b : {0.f, 17.f, -135.f})
    for (float w : {0.f, 30.f, 120.f}) {
      bad += cone_mismatches({0.f, 0.f, deg(b), deg(w), 1.f, 1.f, 0.05f}, "at max range");
      bad += cone_mismatches({-1.37f, 2.91f, deg(b), deg(w), 2.5f, 1.5f, 0.05f}, "beyond max range");
      bad += cone_mismatches({0.3f, -0.2f, deg(b), deg(w), 0.f, 100.f, 0.05f}, "zero range");
      bad += cone_mismatches({0.3f, -0.2f, deg(b), deg(w), 1.f, 100.f, 0.1f}, "cell 0.1");
      bad += cone_mismatches({0.3f, -0.2f, deg(b), deg(w), 1.f, 100.f, 0.02f}, "cell 0.02");
    }
  check_eq(bad, 0, "cone: matches the reference at the limit, at zero range and at other cell sizes");
}

// A cone at range 1.0 m, half-width 30 degrees, bearing 0, from the origin, with free_delta -2 and
// hit_delta +3.
void cone_test() {
  rover::TileGrid g;
  g.cone(0.f, 0.f, 0.f, deg(30.f), 1.f, 100.f, -2, 3);

  // Every changed cell holds exactly -2 or +3, and every +3 cell is at the reading's range, in the
  // cone.
  int bad = 0;
  int hits = 0;
  for (int cy = -40; cy <= 40; ++cy) {
    for (int cx = -40; cx <= 40; ++cx) {
      const int v = g.get(cx, cy);
      if (v != 0 && v != -2 && v != 3) ++bad;
      if (v == 3) {
        ++hits;
        const float px = centre_x(cx), py = centre_y(cy);
        const float d = std::sqrt(px * px + py * py);
        const float a = std::atan2(py, px);
        if (std::fabs(d - 1.f) > 0.05f) ++bad;  // within 0.05 m of 1.0 m
        if (std::fabs(a) > deg(30.f) + deg(1.f)) ++bad;  // within 30 degrees, plus one cell of slack
      }
    }
  }
  check_eq(bad, 0, "cone: every changed cell is -2 or +3, at range and in the cone");
  check(hits > 0, "cone: some cells are marked");

  // Clearly inside the wedge.
  check_eq(g.get(10, 0), -2, "cone: 0.5 m on the axis is free");
  check_eq(g.get(15, 0), -2, "cone: 0.75 m on the axis is free");
  // Clearly outside: behind the sensor, and outside the half-width.
  check_eq(g.get(-2, 0), 0, "cone: behind the sensor is untouched");
  check_eq(g.get(5, 8), 0, "cone: outside the half-width is untouched");

  // Mirror-symmetric about the x axis. The sensor's own cell is exempt: it is always freed, and its
  // mirror image is a different cell.
  bool sym = true;
  for (int cy = -40; cy <= 40 && sym; ++cy)
    for (int cx = -40; cx <= 40; ++cx) {
      if ((cx == 0 && (cy == 0 || cy == -1))) continue;
      if (g.get(cx, cy) != g.get(cx, -cy - 1)) sym = false;
    }
  check(sym, "cone: mirror-symmetric about the x axis");
}

// The same cone at bearings 90, 180 and -135 degrees marks the rotated cells.
void cone_bearings_test() {
  rover::TileGrid g;
  g.cone(0.f, 0.f, deg(90.f), deg(30.f), 1.f, 100.f, -2, 3);
  check_eq(g.get(0, 10), -2, "bearing 90: 0.5 m on the +y axis is free");

  rover::TileGrid h;
  h.cone(0.f, 0.f, deg(180.f), deg(30.f), 1.f, 100.f, -2, 3);
  check_eq(h.get(-10, 0), -2, "bearing 180: 0.5 m on the -x axis is free");

  rover::TileGrid k;
  k.cone(0.f, 0.f, deg(-135.f), deg(30.f), 1.f, 100.f, -2, 3);
  check_eq(k.get(-8, -8), -2, "bearing -135: 0.5 m on the axis is free");
}

// A cone with half-width 0 changes only cells along the ray.
void cone_ray_test() {
  rover::TileGrid g;
  // The sensor sits in the centre of cell (0,0), so the ray runs along a row of cell centres.
  g.cone(0.025f, 0.025f, 0.f, 0.f, 1.f, 100.f, -2, 3);
  check_eq(g.get(10, 0), -2, "half-width 0: along the ray is free");
  check_eq(g.get(19, 0), 0, "half-width 0: just short of the reading's range");
  check_eq(g.get(20, 0), 3, "half-width 0: the reading's range is marked");
  check_eq(g.get(0, 1), 0, "half-width 0: off the ray is untouched");
  check_eq(g.get(0, -1), 0, "half-width 0: off the ray is untouched");

  int off = 0;
  for (int cy = -20; cy <= 20; ++cy)
    for (int cx = -20; cx <= 20; ++cx)
      if (cy != 0 && g.get(cx, cy) != 0) ++off;
  check_eq(off, 0, "half-width 0: only the ray's row changes");
}

// A reading at max_range_m frees the wedge and marks no cell positive.
void cone_max_range_test() {
  rover::TileGrid g;
  g.cone(0.f, 0.f, 0.f, deg(30.f), 1.f, 1.f, -2, 3);
  int pos = 0;
  for (int cy = -20; cy <= 20; ++cy)
    for (int cx = -20; cx <= 20; ++cx)
      if (g.get(cx, cy) > 0) ++pos;
  check_eq(pos, 0, "at max range nothing is marked positive");
  check_eq(g.get(10, 0), -2, "at max range the wedge is still freed");
}

// Two identical calls give exactly double the first call's values.
void cone_twice_test() {
  rover::TileGrid a, b;
  a.cone(0.f, 0.f, 0.f, deg(30.f), 1.f, 100.f, -2, 3);
  b.cone(0.f, 0.f, 0.f, deg(30.f), 1.f, 100.f, -2, 3);
  b.cone(0.f, 0.f, 0.f, deg(30.f), 1.f, 100.f, -2, 3);
  int bad = 0;
  for (int cy = -20; cy <= 20; ++cy)
    for (int cx = -20; cx <= 20; ++cx)
      if (b.get(cx, cy) != 2 * a.get(cx, cy)) ++bad;
  check_eq(bad, 0, "two identical readings double the values");
}

// A cone that straddles a tile boundary and the origin changes cells in all the tiles it should.
void cone_tiles_test() {
  rover::TileGrid g;
  const std::uint64_t r = g.begin_revision();
  // Rays along the x axis, so each one stays in a single row of cells: the first crosses the tile
  // boundary at cell 64, the second ends in the tile below zero, and the third covers the origin. The
  // sensors sit in cell centres, so a zero half-width still selects the row the ray runs along.
  g.cone(3.025f, 0.025f, 0.f, 0.f, 0.5f, 100.f, -2, 3);
  g.cone(-3.025f, 0.025f, deg(180.f), 0.f, 0.5f, 100.f, -2, 3);
  g.cone(0.025f, 0.025f, 0.f, 0.f, 0.2f, 100.f, -2, 3);

  bool want[5][5] = {{}};
  g.for_each_changed_since(r - 1, [&](int tx, int ty, const std::int8_t*) { want[tx + 2][ty + 2] = true; });
  check(want[2][2], "tiles: the origin's tile changed");
  check(want[3][2], "tiles: the tile past cell 64 changed");
  check(want[1][2], "tiles: the tile before the origin changed");
  check(want[0][2], "tiles: the tile before that changed");
  check_eq(g.tiles(), 4, "tiles: four tiles in use");
}

// No allocation in add() and cone(): the count is taken after construction and must not move over 1000
// calls.
void allocation_test() {
  rover::TileGrid g;
  const std::size_t before = g_allocations;
  for (int k = 0; k < 1000; ++k) {
    g.add(k % 100, k % 100, 1);
    g.cone(0.1f * (k % 7), 0.1f * (k % 5), 0.3f * k, 0.5f, 1.f, 2.f, -1, 1);
  }
  check_eq(g_allocations, before, "no allocation in add or cone");
}

// for_each_tile, load_tile and restore_revision (the map store's way in and out of a grid).
void tile_put_back_test() {
  using rover::TileGrid;
  TileGrid g(0.05f, 2);
  g.add(0, 0, 3);   // tile (0, 0) at revision 0: for_each_changed_since(0) does not list it
  g.begin_revision();
  g.add(64, 0, 4);  // tile (1, 0) at revision 1
  int seen = 0;
  g.for_each_tile([&](int, int, const std::int8_t*) { ++seen; });
  check_eq(seen, 2, "for_each_tile: visits every tile, whatever its revision");
  seen = 0;
  g.for_each_changed_since(0, [&](int, int, const std::int8_t*) { ++seen; });
  check_eq(seen, 1, "for_each_changed_since(0) skips the tile of revision 0");

  std::int8_t cells[TileGrid::kTileCells];
  std::memset(cells, 0, sizeof cells);
  cells[5] = 42;
  TileGrid h(0.05f, 2);
  check(h.load_tile(-3, 7, cells, 9), "load_tile: puts a tile in");
  check_eq(h.tile_revision(-3, 7), 9, "load_tile: the tile has the revision it was given");
  check_eq(h.get(-3 * 64 + 5, 7 * 64), 42, "load_tile: the cells are as given");
  check(!h.load_tile(-3, 7, cells, 1), "load_tile: refuses a tile already in place");
  check_eq(h.tile_revision(-3, 7), 9, "load_tile: and leaves it as it was");
  check(h.load_tile(0, 0, cells, 2), "load_tile: a second tile");
  check(!h.load_tile(1, 1, cells, 2), "load_tile: refuses when the grid is full");
  check_eq(static_cast<long long>(h.refused()), 1, "load_tile: counts the refusal");
  check_eq(h.revision(), 0, "load_tile: does not move the grid's revision");
  h.restore_revision(9);
  check_eq(h.revision(), 9, "restore_revision: raises the counter");
  h.restore_revision(3);
  check_eq(h.revision(), 9, "restore_revision: never lowers it");
}

}  // namespace

int main() {
  tile_put_back_test();
  coordinate_test();
  basic_test();
  full_test();
  revision_test();
  cone_reference_test();
  cone_test();
  cone_bearings_test();
  cone_ray_test();
  cone_max_range_test();
  cone_twice_test();
  cone_tiles_test();
  allocation_test();
  if (failures) {
    fprintf(stderr, "pi/vision/grid: %d failed\n", failures);
    return 1;
  }
  printf("pi/vision/grid: ok\n");
  return 0;
}