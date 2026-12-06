// Acceptance test of the frontier finder (pi/slam/frontier.hpp), written from the definitions alone and
// sharing nothing with test_frontier.cpp: a brute-force reference (dense array, flood fill with a
// std::set, exact integer arithmetic for the nearest cell) against the finder on edge cases made by
// hand and on thousands of random grids, over rectangles that straddle tile edges and the edge of the
// mapped area. Built with the repo's flags under ASan and UBSan.
#include <algorithm>
#include <climits>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <map>
#include <random>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include "frontier.hpp"

namespace {

using rover::TileGrid;
using rover::slam::CellRect;
using rover::slam::Frontier;
using rover::slam::FrontierFinder;
using rover::slam::FrontierParams;

int failures = 0;
int checks = 0;
bool g_extremes = true;  // the rectangles of the whole int range (argv[2] == "-x" leaves them out)

void check(bool ok, const char* what, long long a = 0, long long b = 0) {
  ++checks;
  if (!ok) {
    if (failures < 40) std::fprintf(stderr, "FAIL: %s (%lld vs %lld)\n", what, a, b);
    ++failures;
  }
}

// The reference's whole world: a map from cell to value, 0 for a cell never set.
struct World {
  std::map<std::pair<int, int>, int> v;
  int get(int x, int y) const {
    auto it = v.find({x, y});
    return it == v.end() ? 0 : it->second;
  }
};

void put(TileGrid& g, World& w, int x, int y, int val) {
  g.add(x, y, val - w.get(x, y));  // sets the cell exactly; a zero value still creates the tile
  if (val == 0) w.v.erase({x, y}); else w.v[{x, y}] = val;
}

bool before(const Frontier& a, const Frontier& b) {
  if (a.cells != b.cells) return a.cells > b.cells;
  if (a.min_cy != b.min_cy) return a.min_cy < b.min_cy;
  return a.min_cx < b.min_cx;
}

// Straight from the brief.
std::vector<Frontier> reference(const World& w, double cell_m, CellRect r, FrontierParams p,
                                long long* small_dropped) {
  auto is_free = [&](int x, int y) { return w.get(x, y) <= p.free_max; };
  auto is_unknown = [&](int x, int y) { return std::abs(w.get(x, y)) < p.known_min; };
  std::set<std::pair<int, int>> fc;
  for (int y = r.min_cy; y <= r.max_cy; ++y)
    for (int x = r.min_cx; x <= r.max_cx; ++x)
      if (is_free(x, y) && (is_unknown(x - 1, y) || is_unknown(x + 1, y) || is_unknown(x, y - 1) ||
                            is_unknown(x, y + 1)))
        fc.insert({x, y});
  std::set<std::pair<int, int>> seen;
  std::vector<Frontier> out;
  *small_dropped = 0;
  for (const auto& start : fc) {
    if (seen.count(start)) continue;
    std::vector<std::pair<int, int>> comp, stack{start};
    seen.insert(start);
    while (!stack.empty()) {
      auto c = stack.back();
      stack.pop_back();
      comp.push_back(c);
      for (int dy = -1; dy <= 1; ++dy)
        for (int dx = -1; dx <= 1; ++dx) {
          std::pair<int, int> n{c.first + dx, c.second + dy};
          if ((dx || dy) && fc.count(n) && !seen.count(n)) {
            seen.insert(n);
            stack.push_back(n);
          }
        }
    }
    if (static_cast<int>(comp.size()) < p.min_cells) {
      ++*small_dropped;
      continue;
    }
    Frontier f;
    f.cells = static_cast<int>(comp.size());
    f.min_cx = f.min_cy = INT_MAX;
    f.max_cx = f.max_cy = INT_MIN;
    long long sx = 0, sy = 0;
    double cx = 0, cy = 0;
    for (auto& c : comp) {
      sx += c.first;
      sy += c.second;
      cx += (c.first + 0.5) * cell_m;
      cy += (c.second + 0.5) * cell_m;
      f.min_cx = std::min(f.min_cx, c.first);
      f.max_cx = std::max(f.max_cx, c.first);
      f.min_cy = std::min(f.min_cy, c.second);
      f.max_cy = std::max(f.max_cy, c.second);
    }
    f.x_m = static_cast<float>(cx / comp.size());
    f.y_m = static_cast<float>(cy / comp.size());
    // nearest to the centroid, exactly: n*c - sum compared as integers
    const long long n = static_cast<long long>(comp.size());
    bool have = false;
    long long best = 0;
    for (auto& c : comp) {
      const long long dx = n * c.first - sx, dy = n * c.second - sy;
      const long long d2 = dx * dx + dy * dy;
      if (!have || d2 < best || (d2 == best && (c.second < f.near_cy ||
                                                (c.second == f.near_cy && c.first < f.near_cx)))) {
        have = true;
        best = d2;
        f.near_cx = c.first;
        f.near_cy = c.second;
      }
    }
    out.push_back(f);
  }
  std::stable_sort(out.begin(), out.end(), before);
  return out;
}

bool same(const Frontier& a, const Frontier& b) {
  return a.cells == b.cells && std::fabs(a.x_m - b.x_m) < 1e-4 && std::fabs(a.y_m - b.y_m) < 1e-4 &&
         a.min_cx == b.min_cx && a.max_cx == b.max_cx && a.min_cy == b.min_cy && a.max_cy == b.max_cy &&
         a.near_cx == b.near_cx && a.near_cy == b.near_cy;
}

// Frontiers with the same (cells, min_cy, min_cx) may come in either order, and when the output
// overflows either may be the one kept; so compare keys in order and fields as sets within a key.
void compare(const FrontierFinder& ff, int got_n, const std::vector<Frontier>& want, long long small,
             std::size_t max_frontiers, const char* what) {
  const std::size_t keep = std::min(want.size(), max_frontiers);
  check(got_n == static_cast<int>(keep), what, got_n, static_cast<long long>(keep));
  if (got_n != static_cast<int>(keep)) return;
  check(ff.found() == keep, "found()", ff.found(), keep);
  check(static_cast<long long>(ff.dropped_small()) == small, "dropped_small", ff.dropped_small(), small);
  check(ff.dropped_overflow() == want.size() - keep, "dropped_overflow", ff.dropped_overflow(),
        want.size() - keep);
  for (std::size_t i = 0; i < keep; ++i) {
    const Frontier& g = ff.at(i);
    const Frontier& e = want[i];
    const bool tie_a = (i > 0 && !before(want[i - 1], e) && !before(e, want[i - 1])) ||
                       (i + 1 < want.size() && !before(e, want[i + 1]) && !before(want[i + 1], e));
    if (!tie_a) {
      check(same(g, e), what);
      if (!same(g, e) && failures <= 6)
        std::fprintf(stderr,
                     "  got  cells %d (%.4f,%.4f) box %d..%d x %d..%d near %d,%d\n"
                     "  want cells %d (%.4f,%.4f) box %d..%d x %d..%d near %d,%d\n",
                     g.cells, g.x_m, g.y_m, g.min_cx, g.max_cx, g.min_cy, g.max_cy, g.near_cx, g.near_cy,
                     e.cells, e.x_m, e.y_m, e.min_cx, e.max_cx, e.min_cy, e.max_cy, e.near_cx, e.near_cy);
    } else {
      // same key; the field set must be one of the reference's frontiers with that key
      bool found = false;
      for (const auto& c : want)
        if (!before(c, e) && !before(e, c) && same(g, c)) found = true;
      check(found, "tied frontier not in reference");
    }
  }
}

struct Case {
  TileGrid g;
  World w;
  Case() : g(0.05f, 64) {}
};

void run(const Case& c, CellRect r, FrontierParams p, std::size_t maxf, FrontierFinder& ff,
         const char* what) {
  long long small = 0;
  auto want = reference(c.w, c.g.cell_m(), r, p, &small);
  const int n = ff.find(c.g, r, p);
  compare(ff, n, want, small, maxf, what);
}

void edge_cases() {
  const FrontierParams P;
  {  // empty grid
    Case c;
    FrontierFinder ff(80, 80, 16);
    check(ff.find(c.g, {-10, 10, -10, 10}, P) == 0, "empty grid");
    run(c, {-10, 10, -10, 10}, P, 16, ff, "empty");
  }
  {  // all unknown tile (tile exists, all zeros except far away)
    Case c;
    put(c.g, c.w, 500, 500, 50);
    FrontierFinder ff(80, 80, 16);
    check(ff.find(c.g, {0, 40, 0, 40}, P) == 0, "all unknown");
  }
  {  // all free, in existing tiles: only the cells next to unknown are frontier; everything free
    Case c;
    for (int y = -70; y < 70; ++y)
      for (int x = -70; x < 70; ++x) put(c.g, c.w, x, y, -50);
    FrontierFinder ff(80, 80, 16);
    // rect fully inside the free area: no unknown neighbours
    check(ff.find(c.g, {-30, 30, -30, 30}, P) == 0, "all free, interior");
    run(c, {-30, 30, -30, 30}, P, 16, ff, "all free");
    // rect reaching the edge of the free area: the ring outside it is unknown (tiles exist, zeros) or missing
    run(c, {-70, 9, -70, 9}, P, 16, ff, "all free edge");
    run(c, {-1, 69, -1, 69}, P, 16, ff, "all free edge 2");
  }
  {  // frontier at a tile edge: free cells at x = 63, 64, unknown at 65
    Case c;
    for (int y = 10; y < 16; ++y) {
      put(c.g, c.w, 62, y, -60);
      put(c.g, c.w, 63, y, -60);
      put(c.g, c.w, 64, y, -60);
      put(c.g, c.w, 61, y, 100);
      put(c.g, c.w, 61, y, 0);
    }
    for (int x = 61; x <= 64; ++x) {
      put(c.g, c.w, x, 9, 100);
      put(c.g, c.w, x, 16, 100);
    }
    put(c.g, c.w, 61, 10, 100);
    FrontierFinder ff(80, 80, 16);
    run(c, {50, 80, 0, 30}, P, 16, ff, "tile edge");
    run(c, {64, 64, 10, 15}, P, 16, ff, "one column");
    run(c, {63, 63, 10, 15}, P, 16, ff, "one column 63");
    run(c, {-1, 0, -1, 0}, P, 16, ff, "origin");
  }
  {  // diagonal-only connection and single cell
    Case c;
    // two free cells touching at a corner, all else unknown but existing
    put(c.g, c.w, 5, 5, -40);
    put(c.g, c.w, 6, 6, -40);
    put(c.g, c.w, 20, 20, -40);
    FrontierParams q;
    q.min_cells = 1;
    FrontierFinder ff(80, 80, 16);
    run(c, {0, 30, 0, 30}, q, 16, ff, "diag + single");
    check(ff.find(c.g, {0, 30, 0, 30}, q) == 2, "diag joined: 2 frontiers");
    q.min_cells = 2;
    check(ff.find(c.g, {0, 30, 0, 30}, q) == 1, "min_cells 2 drops the single");
    q.min_cells = 3;
    check(ff.find(c.g, {0, 30, 0, 30}, q) == 0, "min_cells 3 drops all");
    check(ff.dropped_small() == 2, "dropped_small 2", ff.dropped_small(), 2);
  }
  {  // cluster at exactly min_cells, and one fewer
    Case c;
    for (int i = 0; i < 3; ++i) put(c.g, c.w, 3 + i, 3, -40);
    for (int i = 0; i < 2; ++i) put(c.g, c.w, 3 + i, 30, -40);
    FrontierFinder ff(80, 80, 16);
    check(ff.find(c.g, {0, 40, 0, 40}, P) == 1, "exactly min_cells kept");
    check(ff.dropped_small() == 1, "one short dropped", ff.dropped_small(), 1);
  }
  {  // unreachable frontier: free cell inside an occupied box with an unknown pocket
    Case c;
    for (int y = 0; y < 9; ++y)
      for (int x = 0; x < 9; ++x) put(c.g, c.w, x, y, (x == 0 || y == 0 || x == 8 || y == 8) ? 100 : -40);
    put(c.g, c.w, 4, 4, 0);
    put(c.g, c.w, 4, 4, 0);
    FrontierFinder ff(80, 80, 16);
    run(c, {0, 8, 0, 8}, P, 16, ff, "pocket");
    check(ff.find(c.g, {0, 8, 0, 8}, P) == 1, "pocket ring is one frontier");
  }
  {  // thresholds: -20 free, -19 not; 4 unknown, 5 known; -5 known; -4 unknown
    Case c;
    for (int y = 0; y < 12; ++y)
      for (int x = 0; x < 12; ++x) put(c.g, c.w, x, y, -20);
    put(c.g, c.w, 5, 5, 4);  // unknown
    put(c.g, c.w, 8, 8, -4);  // unknown (also free? -4 > -20 no)
    put(c.g, c.w, 2, 8, 5);
    put(c.g, c.w, 9, 2, -5);
    put(c.g, c.w, 10, 10, -19);
    FrontierParams q;
    q.min_cells = 1;
    FrontierFinder ff(80, 80, 16);
    run(c, {0, 11, 0, 11}, q, 16, ff, "thresholds");
  }
  {  // a tie that is exact on paper but not in floating point: the centroid is (1.2, 3.2), and (1,4)
     // and (2,3) are both 0.68 from it; the smaller cy, (2,3), is the nearest cell
    Case c;
    const int cells[5][2] = {{1, 4}, {1, 2}, {0, 5}, {2, 2}, {2, 3}};
    for (auto& p : cells) put(c.g, c.w, p[0], p[1], -40);
    FrontierFinder ff(80, 80, 16);
    check(ff.find(c.g, {0, 5, 0, 5}, P) == 1, "tie map: one frontier");
    check(ff.at(0).near_cx == 2 && ff.at(0).near_cy == 3, "tie map: nearest is (2,3)", ff.at(0).near_cx * 10 + ff.at(0).near_cy, 23);
  }
  {  // rectangle limits and refusal
    Case c;
    FrontierFinder ff(10, 10, 4);
    check(ff.find(c.g, {0, 10, 0, 9}, P) == -1, "11 wide refused");
    check(ff.find(c.g, {0, 9, 0, 10}, P) == -1, "11 tall refused");
    check(ff.find(c.g, {0, 9, 0, 9}, P) == 0, "10x10 accepted");
    check(ff.find(c.g, {5, 4, 0, 3}, P) == 0, "empty rect");
    check(ff.find(c.g, {INT_MAX, INT_MIN, 0, 3}, P) == 0, "inverted extremes empty");
    if (g_extremes) {
      check(ff.find(c.g, {INT_MIN, INT_MAX, INT_MIN, INT_MAX}, P) == -1, "whole int range refused");
      check(ff.find(c.g, {-2000000000, 2000000000, 0, 3}, P) == -1, "huge width refused");
      check(ff.find(c.g, {0, 3, INT_MIN, INT_MAX}, P) == -1, "huge height refused");
      // a width that wraps to exactly the finder's maximum
      check(ff.find(c.g, {0, 9 + 65536, 0, 3}, P) == -1, "wide not wrapped (65546)");
    }
  }
  {  // overflow bookkeeping
    Case c;
    for (int k = 0; k < 6; ++k)
      for (int i = 0; i < 3 + k; ++i) put(c.g, c.w, 3 + i, 4 * k + 3, -40);
    FrontierFinder ff(80, 80, 4);
    run(c, {0, 20, 0, 30}, P, 4, ff, "overflow 4 of 6");
    check(ff.dropped_overflow() == 2, "overflow count", ff.dropped_overflow(), 2);
    FrontierFinder zero(80, 80, 0);
    check(zero.find(c.g, {0, 20, 0, 30}, P) == 0, "max_frontiers 0");
    check(zero.dropped_overflow() == 6, "max_frontiers 0 counts", zero.dropped_overflow(), 6);
  }
  {  // a find after a find must not carry results
    Case c;
    for (int i = 0; i < 5; ++i) put(c.g, c.w, i, 0, -40);
    FrontierFinder ff(80, 80, 4);
    check(ff.find(c.g, {-5, 10, -5, 5}, P) == 1, "first");
    check(ff.find(c.g, {20, 30, 20, 30}, P) == 0, "second is empty");
    check(ff.dropped_small() == 0 && ff.dropped_overflow() == 0, "counters reset");
    check(ff.find(c.g, {-5, 10, -5, 5}, P) == 1, "third");
  }
}

// A random world: patches of free, occupied, weak and unknown over a region, plus noise on the
// threshold values.
void random_case(std::mt19937& rng, Case& c, int ox, int oy, int size) {
  auto rnd = [&](int n) { return static_cast<int>(rng() % static_cast<unsigned>(n)); };
  static const int vals[] = {-127, -60, -21, -20, -19, -5, -4, 0, 4, 5, 6, 40, 127};
  const int patches = 1 + rnd(8);
  for (int p = 0; p < patches; ++p) {
    const int x0 = ox + rnd(size), y0 = oy + rnd(size), w = 1 + rnd(size / 2 + 1), h = 1 + rnd(size / 2 + 1);
    int v = vals[rnd(13)];
    if (rnd(3)) v = rnd(2) ? -40 : (rnd(2) ? 0 : 90);
    const int shape = rnd(3);
    for (int y = y0; y < y0 + h; ++y)
      for (int x = x0; x < x0 + w; ++x) {
        if (shape == 1 && ((x - x0) * (x - x0) * h * h + (y - y0) * (y - y0) * w * w) > w * w * h * h / 2) continue;
        if (shape == 2 && rnd(4) == 0) continue;
        c.g.add(x, y, 0);  // make sure the tile exists even for a zero patch
        // set exactly: add the difference to the current value
        const int cur = c.w.get(x, y);
        c.g.add(x, y, v - cur);
        if (v == 0) c.w.v.erase({x, y}); else c.w.v[{x, y}] = v;
      }
  }
  const int noise = rnd(40);
  for (int i = 0; i < noise; ++i) {
    const int x = ox + rnd(size), y = oy + rnd(size), v = vals[rnd(13)];
    const int cur = c.w.get(x, y);
    c.g.add(x, y, v - cur);
    if (v == 0) c.w.v.erase({x, y}); else c.w.v[{x, y}] = v;
  }
}

void random_tests(int n) {
  std::mt19937 rng(12345);
  FrontierFinder big(90, 90, 100000);
  FrontierFinder small_out(90, 90, 3);
  for (int i = 0; i < n; ++i) {
    Case c;
    const int size = 10 + static_cast<int>(rng() % 70);
    // origins that put the area across the tile seams at -64, 0, 64
    static const int origins[] = {-100, -64, -50, -33, -1, 0, 20, 40, 60, 100};
    const int ox = origins[rng() % 10], oy = origins[rng() % 10];
    random_case(rng, c, ox, oy, size);
    FrontierParams p;
    switch (rng() % 5) {
      case 0: p.min_cells = 1; break;
      case 1: p.min_cells = 2; break;
      case 2: p.min_cells = 5; break;
      case 3: p.free_max = -5; p.known_min = 10; break;
      default: break;
    }
    // the rectangle: around the area, sometimes tight, sometimes with margin or cutting through it
    const int mx = static_cast<int>(rng() % 6), my = static_cast<int>(rng() % 6);
    CellRect r{ox + static_cast<int>(rng() % 8) - mx, ox + size - static_cast<int>(rng() % 8) + mx,
               oy + static_cast<int>(rng() % 8) - my, oy + size - static_cast<int>(rng() % 8) + my};
    if (r.width() > 90 || r.height() > 90 || r.empty()) continue;
    long long sm = 0;
    auto want = reference(c.w, c.g.cell_m(), r, p, &sm);
    const int got = big.find(c.g, r, p);
    compare(big, got, want, sm, 100000, "random");
    const int got2 = small_out.find(c.g, r, p);
    compare(small_out, got2, want, sm, 3, "random top-3");
  }
}

}  // namespace

int main(int argc, char** argv) {
  g_extremes = !(argc > 2 && std::string(argv[2]) == "-x");
  edge_cases();
  const int n = argc > 1 ? std::atoi(argv[1]) : 600;
  random_tests(n);
  std::printf("test_frontier_accept: %d checks, %d failed\n", checks, failures);
  return failures ? 1 : 0;
}
