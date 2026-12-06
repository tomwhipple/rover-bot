// Host test of the frontier finder (pi/slam/frontier.hpp): the definitions on hand-made maps with
// known answers — an empty grid, a walled room, a disc in unknown space, two rooms joined only at a
// corner, a frontier across a tile boundary, the min_cells and max_frontiers drops, the rectangle
// limits, the order frontiers come in and the cell nearest the centroid — and 320 random maps against
// a slow reference written here with std::set and std::vector, every field compared. Built with the
// repo's flags under ASan and UBSan.
#include <algorithm>
#include <climits>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <new>
#include <set>
#include <utility>
#include <vector>

#include "frontier.hpp"

namespace {
std::size_t g_allocations = 0;
}  // namespace

// Counting replacements for the global allocation functions: the finder must not allocate after its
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

using rover::slam::CellRect;
using rover::slam::Frontier;
using rover::slam::FrontierFinder;
using rover::slam::FrontierParams;

int failures = 0;

void check(bool ok, const char* what, long long got = 0, long long want = 0) {
  if (!ok) {
    std::fprintf(stderr, "FAIL: %s (got %lld, want %lld)\n", what, got, want);
    ++failures;
  }
}
void check_eq(long long got, long long want, const char* what) { check(got == want, what, got, want); }

// An insertion sort over the frontiers of one result: at most a handful of them, and no temporary
// buffer for std::stable_sort to allocate (the test counts every allocation).
template <class Comp>
void sort_frontiers(std::vector<Frontier>& v, Comp comp) {
  for (std::size_t i = 1; i < v.size(); ++i) {
    const Frontier key = v[i];
    std::size_t j = i;
    while (j > 0 && comp(key, v[j - 1])) {
      v[j] = v[j - 1];
      --j;
    }
    v[j] = key;
  }
}

void near(double got, double want, double tol, const char* what) {
  check(std::fabs(got - want) <= tol, what, static_cast<long long>(got * 1e6), static_cast<long long>(want * 1e6));
}

// Sets every cell of [x0, x1] x [y0, y1] to v. The grid's add() accumulates, so a cell that is painted
// twice holds v and not v twice.
void paint(rover::TileGrid& g, int x0, int x1, int y0, int y1, int v) {
  for (int cy = y0; cy <= y1; ++cy)
    for (int cx = x0; cx <= x1; ++cx) g.add(cx, cy, v - g.get(cx, cy));
}

// ---- the slow reference, written straight from the definitions ----

// Whether a cell is free floor with an unknown edge neighbour, read from the grid wherever its
// neighbours are.
bool ref_is_frontier(const rover::TileGrid& g, int cx, int cy, const FrontierParams& p) {
  if (g.get(cx, cy) > p.free_max) return false;
  return std::abs(g.get(cx - 1, cy)) < p.known_min || std::abs(g.get(cx + 1, cy)) < p.known_min ||
         std::abs(g.get(cx, cy - 1)) < p.known_min || std::abs(g.get(cx, cy + 1)) < p.known_min;
}

struct RefResult {
  std::vector<Frontier> frontiers;
  long long dropped_small = 0;
  long long dropped_overflow = 0;
};

// Every frontier cell in a std::set, the connectivity by a stack, the statistics kept per frontier: the
// straightforward implementation, with none of the finder's labels or queue.
RefResult reference(const rover::TileGrid& g, CellRect rect, FrontierParams p, std::size_t max_frontiers) {
  RefResult out;
  if (rect.empty()) return out;
  std::set<std::pair<int, int>> frontier;
  for (int cy = rect.min_cy; cy <= rect.max_cy; ++cy)
    for (int cx = rect.min_cx; cx <= rect.max_cx; ++cx)
      if (ref_is_frontier(g, cx, cy, p)) frontier.insert(std::make_pair(cx, cy));

  std::set<std::pair<int, int>> seen;
  std::vector<std::pair<int, int>> stack;
  for (const std::pair<int, int>& seed : frontier) {
    if (seen.count(seed) != 0) continue;
    seen.insert(seed);
    stack.push_back(seed);
    std::vector<std::pair<int, int>> cells;
    while (!stack.empty()) {
      const std::pair<int, int> c = stack.back();
      stack.pop_back();
      cells.push_back(c);
      for (int dy = -1; dy <= 1; ++dy) {
        for (int dx = -1; dx <= 1; ++dx) {
          if (dx == 0 && dy == 0) continue;
          const int nx = c.first + dx, ny = c.second + dy;
          if (nx < rect.min_cx || nx > rect.max_cx || ny < rect.min_cy || ny > rect.max_cy) continue;
          if (seen.count(std::make_pair(nx, ny)) != 0) continue;
          if (!ref_is_frontier(g, nx, ny, p)) continue;
          seen.insert(std::make_pair(nx, ny));
          stack.push_back(std::make_pair(nx, ny));
        }
      }
    }

    Frontier f;
    const long long n = static_cast<long long>(cells.size());
    f.cells = static_cast<std::int32_t>(n);
    long long sum_x = 0, sum_y = 0;
    f.min_cx = f.max_cx = cells.front().first;
    f.min_cy = f.max_cy = cells.front().second;
    for (const std::pair<int, int>& c : cells) {
      sum_x += c.first;
      sum_y += c.second;
      f.min_cx = std::min(f.min_cx, c.first);
      f.max_cx = std::max(f.max_cx, c.first);
      f.min_cy = std::min(f.min_cy, c.second);
      f.max_cy = std::max(f.max_cy, c.second);
    }
    const double mx = static_cast<double>(sum_x) / static_cast<double>(n);
    const double my = static_cast<double>(sum_y) / static_cast<double>(n);
    const double cell_m = g.cell_m();
    f.x_m = static_cast<float>((mx + 0.5) * cell_m);
    f.y_m = static_cast<float>((my + 0.5) * cell_m);
    // Exact, in integers: n * (squared distance to the centroid), n squared times it, is
    // (n x - sum_x)^2 + (n y - sum_y)^2. In doubles, cells that tie on paper can differ in the last bit.
    long long best2 = -1;
    for (const std::pair<int, int>& c : cells) {
      const long long dx = n * c.first - sum_x, dy = n * c.second - sum_y;
      const long long d2 = dx * dx + dy * dy;
      if (best2 < 0 || d2 < best2 ||
          (d2 == best2 && (c.second < f.near_cy || (c.second == f.near_cy && c.first < f.near_cx)))) {
        best2 = d2;
        f.near_cx = c.first;
        f.near_cy = c.second;
      }
    }
    if (n < p.min_cells) {
      ++out.dropped_small;
      continue;
    }
    out.frontiers.push_back(f);
  }

  sort_frontiers(out.frontiers, [](const Frontier& a, const Frontier& b) {
    if (a.cells != b.cells) return a.cells > b.cells;
    if (a.min_cy != b.min_cy) return a.min_cy < b.min_cy;
    return a.min_cx < b.min_cx;
  });
  if (out.frontiers.size() > max_frontiers) {
    out.dropped_overflow = static_cast<long long>(out.frontiers.size() - max_frontiers);
    out.frontiers.resize(max_frontiers);
  }
  return out;
}

// A total order over every reported field, so that two frontiers the rules rank alike (the same count
// and the same bounding-box minimum) are compared in the same order whichever implementation found them
// first.
bool canonical_before(const Frontier& a, const Frontier& b) {
  if (a.cells != b.cells) return a.cells > b.cells;
  if (a.min_cy != b.min_cy) return a.min_cy < b.min_cy;
  if (a.min_cx != b.min_cx) return a.min_cx < b.min_cx;
  if (a.max_cx != b.max_cx) return a.max_cx < b.max_cx;
  if (a.max_cy != b.max_cy) return a.max_cy < b.max_cy;
  if (a.near_cy != b.near_cy) return a.near_cy < b.near_cy;
  if (a.near_cx != b.near_cx) return a.near_cx < b.near_cx;
  if (a.x_m != b.x_m) return a.x_m < b.x_m;
  return a.y_m < b.y_m;
}

// ---- the hand-made maps ----

// An empty grid: every cell reads 0, so every cell is unknown and nothing is free.
void empty_test() {
  rover::TileGrid g;
  FrontierFinder f(32, 32, 16);
  check_eq(f.find(g, {0, 31, 0, 31}), 0, "an empty grid has no frontiers");
  check_eq(static_cast<long long>(f.found()), 0, "and reports none");
  check_eq(static_cast<long long>(f.dropped_small()), 0, "none is dropped for size");
  check_eq(static_cast<long long>(f.dropped_overflow()), 0, "none overflows");
  check_eq(f.find(g, {-30, -1, -30, -1}), 0, "nor below zero");
  check_eq(f.find(g, {64, 95, 64, 95}), 0, "nor past the first tile");
}

// A free room inside occupied walls: every cell is free or occupied, so no cell has an unknown
// neighbour and there is no frontier. Open one wall and the row behind it becomes one.
void room_test() {
  rover::TileGrid g;
  paint(g, 0, 9, 0, 9, 40);   // occupied
  paint(g, 1, 8, 1, 8, -30);  // free inside
  FrontierFinder f(16, 16, 8);
  check_eq(f.find(g, {0, 9, 0, 9}), 0, "a walled room with no unknown inside has no frontier");
  check_eq(static_cast<long long>(f.dropped_small()), 0, "and nothing is dropped for size");

  // The wall above the free floor is gone (it reads 0 again): the free row under it is a frontier.
  for (int cx = 1; cx <= 8; ++cx) g.add(cx, 0, -g.get(cx, 0));
  const int n = f.find(g, {0, 9, 0, 9});
  check_eq(n, 1, "with the wall opened, the free row under it is one frontier");
  check_eq(f.at(0).cells, 8, "of the eight cells of that row");
  check_eq(f.at(0).min_cx, 1, "from cell 1");
  check_eq(f.at(0).max_cx, 8, "to cell 8");
  check_eq(f.at(0).min_cy, 1, "in the row under the wall");
  check_eq(f.at(0).max_cy, 1, "and no further");
}

// A free disc in unknown space: its ring is the frontier, counted here by brute force over the same
// cells, and one frontier by the 8-connectivity.
void disc_test() {
  const int c = 20, r = 6;
  rover::TileGrid g;
  for (int dy = -r; dy <= r; ++dy)
    for (int dx = -r; dx <= r; ++dx)
      if (dx * dx + dy * dy <= r * r) g.add(c + dx, c + dy, -30);

  // The brute force: the free cells of the map that have an unknown edge neighbour.
  int want = 0;
  for (int cy = c - r - 1; cy <= c + r + 1; ++cy)
    for (int cx = c - r - 1; cx <= c + r + 1; ++cx) {
      if (g.get(cx, cy) > -20) continue;
      const bool edge = std::abs(g.get(cx - 1, cy)) < 5 || std::abs(g.get(cx + 1, cy)) < 5 ||
                        std::abs(g.get(cx, cy - 1)) < 5 || std::abs(g.get(cx, cy + 1)) < 5;
      if (edge) ++want;
    }

  FrontierFinder f(24, 24, 8);
  const CellRect rect{c - r - 2, c + r + 2, c - r - 2, c + r + 2};
  const int n = f.find(g, rect);
  check_eq(n, 1, "a disc in unknown space is one frontier");
  check_eq(f.at(0).cells, want, "with as many cells as the brute force counts");
  check_eq(f.at(0).min_cx, c - r, "the bounding box reaches the disc's left edge");
  check_eq(f.at(0).max_cx, c + r, "and its right edge");
  check_eq(f.at(0).min_cy, c - r, "and its bottom edge");
  check_eq(f.at(0).max_cy, c + r, "and its top edge");
  // The ring is symmetric about the disc's centre, so the centroid is the centre of the centre cell.
  near(f.at(0).x_m, (static_cast<double>(c) + 0.5) * 0.05, 1e-6, "the centroid is at the disc's centre, x");
  near(f.at(0).y_m, (static_cast<double>(c) + 0.5) * 0.05, 1e-6, "and y");
  check(want > 20, "the ring is a real ring, not a handful of cells", want, 20);
}

// Two free rooms that meet at one corner of cells are one frontier by the 8-connectivity, and two when
// a cell of unknown floor is left between them.
void corner_test() {
  rover::TileGrid g;
  paint(g, 0, 4, 0, 4, -30);
  paint(g, 5, 9, 5, 9, -30);
  FrontierFinder f(16, 16, 8);
  const int n = f.find(g, {0, 9, 0, 9});
  check_eq(n, 1, "two rooms joined at a corner are one frontier");
  check_eq(f.at(0).cells, 32, "of both rooms' borders");
  check_eq(f.at(0).min_cx, 0, "spanning from");
  check_eq(f.at(0).max_cx, 9, "to");
  check_eq(f.at(0).min_cy, 0, "and from");
  check_eq(f.at(0).max_cy, 9, "to, in y");

  rover::TileGrid h;
  paint(h, 0, 4, 0, 4, -30);
  paint(h, 6, 10, 6, 10, -30);  // one cell of unknown floor between them, in both directions
  FrontierFinder g2(16, 16, 8);
  check_eq(g2.find(h, {0, 10, 0, 10}), 2, "two rooms a cell apart are two frontiers");
  check_eq(g2.at(0).cells, 16, "each of the border of its room");
  check_eq(g2.at(1).cells, 16, "and the other");
}

// A free strip that runs from cell -2 to cell 66: it crosses the tile boundary at -1/0 and at 63/64,
// and the rectangle itself starts below zero.
void tile_test() {
  rover::TileGrid g;
  paint(g, -2, 66, 0, 1, -30);
  check_eq(g.get(-1, 0), -30, "cell -1 holds its value");
  check_eq(g.get(0, 0), -30, "and cell 0");
  check_eq(g.get(63, 0), -30, "cell 63 holds its value");
  check_eq(g.get(64, 0), -30, "and cell 64, in the next tile");

  FrontierFinder f(128, 8, 8);
  const int n = f.find(g, {-2, 66, 0, 1});
  check_eq(n, 1, "one frontier across two tile boundaries");
  check_eq(f.at(0).cells, 138, "of every cell of the two rows");
  check_eq(f.at(0).min_cx, -2, "from cell -2");
  check_eq(f.at(0).max_cx, 66, "to cell 66");
  check_eq(f.at(0).min_cy, 0, "in the two rows");
  check_eq(f.at(0).max_cy, 1, "and no further");
  near(f.at(0).x_m, 32.5 * 0.05, 1e-6, "the centroid is between cells 31 and 32");
  near(f.at(0).y_m, 1.0 * 0.05, 1e-6, "and between the two rows");
  check_eq(f.at(0).near_cx, 32, "the cell nearest the centroid is at x 32");
  check_eq(f.at(0).near_cy, 0, "and the smaller y of the tie");
}

// A frontier of fewer than min_cells cells is dropped and counted; with min_cells 1 it is reported.
void min_cells_test() {
  rover::TileGrid g;
  paint(g, 0, 1, 0, 0, -30);      // a pair: a frontier of two cells
  paint(g, 10, 14, 10, 10, -30);  // a run of five
  FrontierFinder f(32, 32, 8);
  check_eq(f.find(g, {0, 14, 0, 14}), 1, "the frontier of two cells is dropped");
  check_eq(static_cast<long long>(f.dropped_small()), 1, "and counted");
  check_eq(f.at(0).cells, 5, "the run of five is reported");

  FrontierParams p;
  p.min_cells = 1;
  check_eq(f.find(g, {0, 14, 0, 14}, p), 2, "with min_cells 1 both are reported");
  check_eq(static_cast<long long>(f.dropped_small()), 0, "and nothing is dropped");
  check_eq(f.at(0).cells, 5, "the larger first");
  check_eq(f.at(1).cells, 2, "then the pair");
}

// More frontiers than max_frontiers: the largest are kept and the rest are counted.
void overflow_test() {
  rover::TileGrid g;
  paint(g, 0, 2, 0, 0, -30);      // three cells
  paint(g, 10, 16, 10, 10, -30);  // seven
  paint(g, 20, 24, 20, 20, -30);  // five
  FrontierFinder f(40, 40, 2);
  check_eq(f.find(g, {0, 24, 0, 24}), 2, "only two frontiers are reported");
  check_eq(static_cast<long long>(f.dropped_overflow()), 1, "the third is counted");
  check_eq(f.at(0).cells, 7, "the largest is first");
  check_eq(f.at(1).cells, 5, "then the next largest");

  FrontierFinder h(40, 40, 3);
  check_eq(h.find(g, {0, 24, 0, 24}), 3, "with room for three, all are reported");
  check_eq(static_cast<long long>(h.dropped_overflow()), 0, "and none is dropped");
  check_eq(h.at(0).cells, 7, "the largest first");
  check_eq(h.at(1).cells, 5, "then the next");
  check_eq(h.at(2).cells, 3, "and the smallest last");

  // A frontier too small to report never takes a slot: the one that fits is the largest of the ones
  // worth reporting.
  rover::TileGrid k;
  paint(k, 0, 1, 0, 0, -30);      // two cells, under min_cells
  paint(k, 10, 12, 10, 10, -30);  // three
  FrontierFinder m(40, 40, 1);
  check_eq(m.find(k, {0, 12, 0, 12}), 1, "a frontier of two cells takes no slot");
  check_eq(static_cast<long long>(m.dropped_overflow()), 0, "and nothing overflows");
  check_eq(m.at(0).cells, 3, "the run of three is the one reported");

  // With no room at all, every frontier is an overflow.
  FrontierFinder z(40, 40, 0);
  check_eq(z.find(g, {0, 24, 0, 24}), 0, "with no room, nothing is reported");
  check_eq(static_cast<long long>(z.dropped_overflow()), 3, "and every frontier is counted");
}

// The rectangle the finder was built for: a rectangle one cell wider or taller is refused, and the
// previous results are left alone.
void rect_limit_test() {
  rover::TileGrid g;
  paint(g, 0, 7, 0, 7, -30);  // a free block exactly the size of the rectangle
  FrontierFinder f(8, 8, 4);
  check_eq(f.find(g, {0, 7, 0, 7}), 1, "a rectangle of the maximum size is searched");
  check_eq(f.at(0).cells, 28, "the ring of an 8 x 8 block is 28 cells");
  check_eq(f.find(g, {0, 8, 0, 7}), -1, "a rectangle one cell wider is refused");
  check_eq(f.find(g, {0, 7, 0, 8}), -1, "and one taller");
  check_eq(f.find(g, {-1, 8, -1, 8}), -1, "and one that is not inside the built rectangle");
  check_eq(static_cast<long long>(f.found()), 1, "a refusal leaves the last results alone");
  check_eq(f.find(g, {5, 4, 0, 7}), 0, "an empty rectangle is not an error");
  check_eq(static_cast<long long>(f.found()), 0, "and writes nothing");
}

// The order frontiers come in: the most cells first, then the smallest bounding-box min_cy, then the
// smallest min_cx.
void order_test() {
  rover::TileGrid g;
  paint(g, 0, 4, 20, 20, -30);  // five cells, min_cy 20
  paint(g, 0, 4, 0, 0, -30);    // five cells, min_cy 0
  paint(g, 0, 8, 40, 40, -30);  // nine cells
  FrontierFinder f(64, 64, 8);
  check_eq(f.find(g, {0, 8, 0, 40}), 3, "three frontiers");
  check_eq(f.at(0).cells, 9, "the largest is first");
  check_eq(f.at(0).min_cy, 40, "wherever it is");
  check_eq(f.at(1).cells, 5, "of the two fives");
  check_eq(f.at(1).min_cy, 0, "the smaller min_cy comes first");
  check_eq(f.at(2).min_cy, 20, "and the larger last");

  rover::TileGrid h;
  paint(h, 7, 11, 0, 0, -30);  // five cells at min_cx 7
  paint(h, 0, 4, 0, 0, -30);   // five cells at min_cx 0
  FrontierFinder g2(32, 8, 8);
  check_eq(g2.find(h, {0, 11, 0, 0}), 2, "two fives in one row");
  check_eq(g2.at(0).min_cx, 0, "of equal size and min_cy, the smaller min_cx comes first");
  check_eq(g2.at(1).min_cx, 7, "and the larger last");
}

// The cell nearest the centroid: the middle of a run, and the smaller cy and then the smaller cx of a
// tie.
void nearest_test() {
  rover::TileGrid g;
  paint(g, 0, 6, 0, 0, -30);  // a run of seven
  FrontierFinder f(16, 8, 4);
  check_eq(f.find(g, {0, 6, 0, 0}), 1, "a run of seven is one frontier");
  check_eq(f.at(0).near_cx, 3, "the cell nearest its centroid is its middle");
  check_eq(f.at(0).near_cy, 0, "in the row");
  near(f.at(0).x_m, 3.5 * 0.05, 1e-6, "the centroid is the mean of the cell centres, x");
  near(f.at(0).y_m, 0.5 * 0.05, 1e-6, "and y");

  rover::TileGrid v;
  paint(v, 4, 4, 7, 8, -30);  // a vertical pair: equidistant from the centroid
  FrontierParams p;
  p.min_cells = 1;
  FrontierFinder g2(16, 16, 4);
  check_eq(g2.find(v, {0, 8, 0, 8}, p), 1, "a vertical pair is one frontier");
  check_eq(g2.at(0).near_cx, 4, "a tie in distance goes to the smaller cy");
  check_eq(g2.at(0).near_cy, 7, "of the pair");

  rover::TileGrid ho;
  paint(ho, 7, 8, 4, 4, -30);  // a horizontal pair: equidistant, in one row
  FrontierFinder g3(16, 16, 4);
  check_eq(g3.find(ho, {0, 8, 0, 8}, p), 1, "a horizontal pair is one frontier");
  check_eq(g3.at(0).near_cx, 7, "a tie in distance and cy goes to the smaller cx");
  check_eq(g3.at(0).near_cy, 4, "of the pair");

  // A tie that is exact on paper but not in floating point: the centroid is (1.2, 3.2), and (1,4) and
  // (2,3) are both 0.68 from it, so the smaller cy, (2,3), is nearest. Compared in doubles the finder
  // picked (1,4).
  rover::TileGrid t;
  const int tie[5][2] = {{1, 4}, {1, 2}, {0, 5}, {2, 2}, {2, 3}};
  for (const auto& c : tie) paint(t, c[0], c[0], c[1], c[1], -30);
  FrontierFinder g4(16, 16, 4);
  check_eq(g4.find(t, {0, 5, 0, 5}), 1, "the five cells are one frontier");
  check_eq(g4.at(0).near_cx, 2, "a tie that floating point splits still goes to the smaller cy: x");
  check_eq(g4.at(0).near_cy, 3, "and y");
}

// A rectangle spanning the range of int has a width that does not fit in an int: it must be refused,
// not wrapped to a small number (which read and wrote far outside the finder's arrays).
void huge_rect_test() {
  rover::TileGrid g;
  FrontierFinder f(16, 16, 4);
  check_eq(f.find(g, {INT_MIN, INT_MAX, 0, 3}), -1, "a rectangle as wide as int is refused");
  check_eq(f.find(g, {0, 3, INT_MIN, INT_MAX}), -1, "and as tall");
  check_eq(f.find(g, {INT_MIN, INT_MAX, INT_MIN, INT_MAX}), -1, "and both");
  check_eq(f.find(g, {-2000000000, 2000000000, 0, 3}), -1, "and a width over 2^31");
  check_eq(f.find(g, {INT_MAX, INT_MIN, 0, 3}), 0, "an inverted rectangle is empty, not huge");
}

// find() allocates nothing: the count is taken after the finder is built and must not move over 200
// searches.
void allocation_test() {
  rover::TileGrid g;
  paint(g, 0, 30, 0, 30, -30);
  FrontierFinder f(40, 40, 8);
  const std::size_t before = g_allocations;
  for (int k = 0; k < 200; ++k) f.find(g, {0, 30, 0, 30});
  check_eq(static_cast<long long>(g_allocations), static_cast<long long>(before), "find allocates nothing");
  check_eq(f.find(g, {0, 40, 0, 30}), -1, "a refused search allocates nothing either");
  check_eq(static_cast<long long>(g_allocations), static_cast<long long>(before), "still nothing");
}

// ---- the random maps against the reference ----

struct Rng {
  unsigned s = 20261206u;
  unsigned next() {
    s = s * 1664525u + 1013904223u;
    return s;
  }
  int below(int n) { return static_cast<int>(next() % static_cast<unsigned>(n)); }
};

void random_test() {
  Rng rng;
  const float cells_m[] = {0.02f, 0.05f, 0.1f};
  long long maps = 0, frontiers = 0, reported_cells = 0, small = 0, overflow = 0;
  for (int t = 0; t < 320; ++t) {
    // A random rectangle of cells, up to 40 x 40, anywhere: below zero, past the first tile, or both.
    const int w = 1 + rng.below(40), h = 1 + rng.below(40);
    const int x0 = -70 + rng.below(141), y0 = -70 + rng.below(141);
    const CellRect rect{x0, x0 + w - 1, y0, y0 + h - 1};

    rover::TileGrid g(cells_m[t % 3], 64);
    // Patches of free, occupied and weakly seen floor over an unknown field, laid inside the rectangle;
    // a patch may overlap another, and both implementations read the same values from the grid.
    const int patches = 2 + rng.below(8);
    for (int p = 0; p < patches; ++p) {
      const int pw = 1 + rng.below(6), ph = 1 + rng.below(6);
      const int px = x0 + rng.below(w), py = y0 + rng.below(h);
      const int kind = rng.below(4);  // free, occupied, weakly seen, left unknown
      const int v = kind == 0 ? -30 : kind == 1 ? 40 : kind == 2 ? -10 : 0;
      paint(g, px, px + pw - 1, py, py + ph - 1, v);
    }

    FrontierParams p;
    p.min_cells = 1 + rng.below(3);
    const std::size_t max_frontiers = static_cast<std::size_t>(1 + rng.below(4));
    FrontierFinder f(static_cast<std::size_t>(w), static_cast<std::size_t>(h), max_frontiers);
    const int n = f.find(g, rect, p);
    check(n >= 0, "a rectangle of the built size is searched", n, 0);
    if (n < 0) continue;

    RefResult ref = reference(g, rect, p, max_frontiers);
    std::vector<Frontier> got(f.begin(), f.end());
    sort_frontiers(got, canonical_before);
    sort_frontiers(ref.frontiers, canonical_before);

    char what[128];
    if (static_cast<long long>(got.size()) != static_cast<long long>(ref.frontiers.size())) {
      std::fprintf(stderr, "FAIL: map %d: the reference found %zu frontiers, the finder %d\n", t,
                   ref.frontiers.size(), n);
      ++failures;
      continue;
    }
    std::snprintf(what, sizeof what, "map %d: the small ones are counted alike", t);
    check_eq(static_cast<long long>(f.dropped_small()), ref.dropped_small, what);
    std::snprintf(what, sizeof what, "map %d: the overflow is counted alike", t);
    check_eq(static_cast<long long>(f.dropped_overflow()), ref.dropped_overflow, what);
    for (std::size_t k = 0; k < got.size(); ++k) {
      const Frontier& a = got[k];
      const Frontier& b = ref.frontiers[k];
      std::snprintf(what, sizeof what, "map %d, frontier %zu: the same number of cells", t, k);
      check_eq(a.cells, b.cells, what);
      std::snprintf(what, sizeof what, "map %d, frontier %zu: the same bounding box", t, k);
      check(a.min_cx == b.min_cx && a.max_cx == b.max_cx && a.min_cy == b.min_cy && a.max_cy == b.max_cy, what,
            a.min_cx * 100000 + a.max_cx * 1000 + a.min_cy * 100 + a.max_cy,
            b.min_cx * 100000 + b.max_cx * 1000 + b.min_cy * 100 + b.max_cy);
      std::snprintf(what, sizeof what, "map %d, frontier %zu: the same nearest cell", t, k);
      check(a.near_cx == b.near_cx && a.near_cy == b.near_cy, what, a.near_cx * 1000 + a.near_cy,
            b.near_cx * 1000 + b.near_cy);
      std::snprintf(what, sizeof what, "map %d, frontier %zu: the same centroid", t, k);
      check(std::fabs(static_cast<double>(a.x_m) - static_cast<double>(b.x_m)) <= 1e-4 &&
                std::fabs(static_cast<double>(a.y_m) - static_cast<double>(b.y_m)) <= 1e-4,
            what, static_cast<long long>(a.x_m * 1e4 + a.y_m * 1e4),
            static_cast<long long>(b.x_m * 1e4 + b.y_m * 1e4));
    }
    ++maps;
    frontiers += static_cast<long long>(got.size());
    small += ref.dropped_small;
    overflow += ref.dropped_overflow;
    for (const Frontier& x : got) reported_cells += x.cells;
  }
  check_eq(maps, 320, "every random map ran");
  check(frontiers > 100, "the random maps have frontiers to find", frontiers, 100);
  check(reported_cells > 500, "and they are not all one or two cells", reported_cells, 500);
  check(small > 0, "some frontiers were dropped for size", small, 0);
  check(overflow > 0, "some frontiers overflowed the output", overflow, 0);
}

}  // namespace

int main() {
  empty_test();
  room_test();
  disc_test();
  corner_test();
  tile_test();
  min_cells_test();
  overflow_test();
  rect_limit_test();
  order_test();
  nearest_test();
  huge_rect_test();
  allocation_test();
  random_test();
  if (failures != 0) {
    std::fprintf(stderr, "pi/slam/frontier: %d failed\n", failures);
    return 1;
  }
  std::printf("pi/slam/frontier: ok\n");
  return 0;
}