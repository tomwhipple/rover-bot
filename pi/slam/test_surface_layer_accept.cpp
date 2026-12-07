// Acceptance test of the surface layer (pi/slam/surface_layer.hpp), written from the brief alone and
// sharing nothing with test_surface_layer.cpp: a brute-force reference of the body's cells and the
// front strip (the brief's exact geometry, in double precision, over a generous square), the blend rule
// worked out for every old value, value and shift, the grid's refusals, bad input, far poses and
// absurd boxes. Built with the repo's flags under ASan and UBSan, and also float-cast-overflow (a pose
// at 1e12 m must not turn into an int by a cast that overflows).
//
// How "visits a bounding box and not the whole grid" is checked: the grid is sparse and unbounded, so
// a whole-grid walk is not possible; what is checked is that a pose at (1e6, 1e6) m (cell 2e7) is
// stamped in a few microseconds, creates at most 4 tiles, and that a box far too large to be a body
// is refused instead of walked (a loop over it would not end).
#include <algorithm>
#include <chrono>
#include <climits>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <limits>
#include <random>
#include <set>
#include <utility>
#include <vector>

#include "surface_layer.hpp"

namespace {

using rover::TileGrid;
using rover::slam::BodyBox;
using rover::slam::quantise_gain;
using rover::slam::stamp_stuck;
using rover::slam::stamp_surface;

int failures = 0;
int checks = 0;

void check(bool ok, const char* what, long long a = 0, long long b = 0) {
  ++checks;
  if (!ok) {
    if (failures < 60) std::fprintf(stderr, "FAIL: %s (%lld vs %lld)\n", what, a, b);
    ++failures;
  }
}

constexpr double kPi = 3.14159265358979323846;
using Cell = std::pair<int, int>;

// The brief's geometry, as literally as possible.
struct Ref {
  std::set<Cell> body, strip;
};

Ref reference(double cell, double x, double y, double h, const BodyBox& b, double depth) {
  const double front = b.front_m, back = b.back_m, half = b.half_width_m;
  const double reach = front + back + half + (depth > 0 ? depth : 0);
  const int n = static_cast<int>(std::ceil(reach / cell)) + 3;
  const int c0x = static_cast<int>(std::floor(x / cell)), c0y = static_cast<int>(std::floor(y / cell));
  Ref r;
  for (int cy = c0y - n; cy <= c0y + n; ++cy) {
    for (int cx = c0x - n; cx <= c0x + n; ++cx) {
      const double dx = (cx + 0.5) * cell - x;
      const double dy = (cy + 0.5) * cell - y;
      const double bx = dx * std::cos(h) + dy * std::sin(h);
      const double by = -dx * std::sin(h) + dy * std::cos(h);
      if (by < -half || by > half) continue;
      if (-back <= bx && bx <= front) r.body.insert({cx, cy});
      if (depth > 0 && front < bx && bx <= front + depth) r.strip.insert({cx, cy});
    }
  }
  return r;
}

// Every non-zero cell of the grid (all tiles).
std::set<Cell> nonzero(const TileGrid& g) {
  std::set<Cell> s;
  g.for_each_tile([&](int tx, int ty, const std::int8_t* cells) {
    for (int i = 0; i < 64 * 64; ++i)
      if (cells[i] != 0) s.insert({tx * 64 + i % 64, ty * 64 + i / 64});
  });
  return s;
}

bool all_equal(const TileGrid& g, const std::set<Cell>& cells, int v) {
  for (const Cell& c : cells)
    if (g.get(c.first, c.second) != v) return false;
  return true;
}

// The blend rule, from the brief: the cell after one stamp (add's clamp to -127..127 applied).
int ref_blend(int old, int value, int shift) {
  shift = std::min(std::max(shift, 0), 6);
  int target;
  if (old == 0) {
    target = value;
  } else {
    const int d = value - old;
    int step = d / (1 << shift);
    if (step == 0 && d != 0) step = d > 0 ? 1 : -1;
    target = old + step;
  }
  return std::min(std::max(target, -127), 127);
}

// A body that is one cell: cell (0, 0), centre (0.025, 0.025).
const BodyBox kOneCell = {0.01f, 0.01f, 0.01f};

void set_cell(TileGrid& g, int cx, int cy, int v) {
  std::int8_t* t = g.tile_cells(TileGrid::tile_of(cx), TileGrid::tile_of(cy));
  t[TileGrid::in_tile(cy) * 64 + TileGrid::in_tile(cx)] = static_cast<std::int8_t>(v);
}

BodyBox random_box(std::mt19937_64& rng, double lo, double hi) {
  std::uniform_real_distribution<double> d(lo, hi);
  BodyBox b;
  b.front_m = static_cast<float>(d(rng));
  b.back_m = static_cast<float>(d(rng));
  b.half_width_m = static_cast<float>(d(rng));
  return b;
}

void test_random_geometry() {
  std::mt19937_64 rng(20261206);
  std::uniform_real_distribution<double> pos(-3.0, 3.0), ang(-4 * kPi, 4 * kPi), dep(0.01, 0.4);
  for (int i = 0; i < 3000; ++i) {
    const double x = pos(rng), y = pos(rng), h = ang(rng);
    const BodyBox b = random_box(rng, i < 2500 ? 0.02 : 0.0, i < 2500 ? 0.30 : 1.0);
    const float depth = static_cast<float>(dep(rng));
    const Ref r = reference(0.05f, x, y, h, b, depth);
    {
      TileGrid g(0.05f, 16);
      const int n = stamp_surface(g, x, y, h, b, 50, 0);
      check(n == static_cast<int>(r.body.size()), "body count", n, static_cast<long long>(r.body.size()));
      check(nonzero(g) == r.body, "body set");
      check(all_equal(g, r.body, 50), "body value 50");
    }
    {
      TileGrid g(0.05f, 16);
      const int n = stamp_stuck(g, x, y, h, b, depth, 5);
      check(n == static_cast<int>(r.strip.size()), "strip count", n, static_cast<long long>(r.strip.size()));
      check(nonzero(g) == r.strip, "strip set");
      check(all_equal(g, r.strip, 5), "strip value 5");
    }
    std::vector<Cell> both;
    std::set_intersection(r.body.begin(), r.body.end(), r.strip.begin(), r.strip.end(), std::back_inserter(both));
    check(both.empty(), "body and strip overlap");
  }
}

// Other cell sizes: the grid's own cell_m decides.
void test_cell_sizes() {
  std::mt19937_64 rng(77);
  std::uniform_real_distribution<double> pos(-2.0, 2.0), ang(-kPi, kPi);
  for (float cs : {0.02f, 0.1f, 0.07f}) {
    for (int i = 0; i < 200; ++i) {
      const double x = pos(rng), y = pos(rng), h = ang(rng);
      const BodyBox b = random_box(rng, 0.02, 0.3);
      const Ref r = reference(static_cast<double>(cs), x, y, h, b, 0.1);
      TileGrid g(cs, 64);
      check(stamp_surface(g, x, y, h, b, 9, 0) == static_cast<int>(r.body.size()), "cell size body count");
      check(nonzero(g) == r.body, "cell size body set");
      TileGrid g2(cs, 64);
      check(stamp_stuck(g2, x, y, h, b, 0.1f, 3) == static_cast<int>(r.strip.size()), "cell size strip count");
      check(nonzero(g2) == r.strip, "cell size strip set");
    }
  }
}

// Cell centres within rounding of an edge: poses at cell centres, boxes on the lattice, headings at and
// within a hair of multiples of 90 degrees.
void test_edges() {
  std::mt19937_64 rng(5);
  const double cell = static_cast<double>(0.05f);
  const double hairs[] = {0.0, 1e-16, -1e-16, 1e-12, -1e-12, 1e-9, -1e-9, 1e-6, -1e-6};
  const double sizes[] = {0.0, 0.025, 0.05, 0.075, 0.1, 0.125, 0.15, 0.2, 0.3};
  std::uniform_int_distribution<int> ci(-70, 70), si(0, 8), hi(0, 9), ki(-8, 8);
  for (int i = 0; i < 6000; ++i) {
    const double x = (ci(rng) + 0.5) * cell + hairs[hi(rng) % 9] * (i % 3 == 0 ? 1 : 0);
    const double y = (ci(rng) + 0.5) * cell + hairs[hi(rng) % 9] * (i % 3 == 1 ? 1 : 0);
    const double h = ki(rng) * (kPi / 2) + hairs[hi(rng) % 9];
    BodyBox b;
    b.front_m = static_cast<float>(sizes[si(rng)]);
    b.back_m = static_cast<float>(sizes[si(rng)]);
    b.half_width_m = static_cast<float>(sizes[si(rng)]);
    const float depth = static_cast<float>(sizes[1 + si(rng) % 8]);
    const Ref r = reference(cell, x, y, h, b, depth);
    TileGrid g(0.05f, 16);
    const int n = stamp_surface(g, x, y, h, b, 7, 0);
    check(nonzero(g) == r.body && n == static_cast<int>(r.body.size()), "edge body", n, static_cast<long long>(r.body.size()));
    TileGrid g2(0.05f, 16);
    const int m = stamp_stuck(g2, x, y, h, b, depth, 7);
    check(nonzero(g2) == r.strip && m == static_cast<int>(r.strip.size()), "edge strip", m, static_cast<long long>(r.strip.size()));
  }
}

// Poses along tile borders (cell 0 / -1 and 63 / 64), negative and positive.
void test_tile_borders() {
  std::mt19937_64 rng(11);
  std::uniform_real_distribution<double> ang(-kPi, kPi), jit(-0.05, 0.05);
  for (int tb : {-128, -64, 0, 64, 128}) {
    for (int i = 0; i < 100; ++i) {
      const double x = tb * 0.05 + jit(rng), y = tb * 0.05 + jit(rng), h = ang(rng);
      const BodyBox b = random_box(rng, 0.05, 0.3);
      const Ref r = reference(static_cast<double>(0.05f), x, y, h, b, 0.2);
      TileGrid g(0.05f, 16);
      check(stamp_surface(g, x, y, h, b, 3, 0) == static_cast<int>(r.body.size()) && nonzero(g) == r.body, "tile border body");
      TileGrid g2(0.05f, 16);
      check(stamp_stuck(g2, x, y, h, b, 0.2f, 3) == static_cast<int>(r.strip.size()) && nonzero(g2) == r.strip, "tile border strip");
    }
  }
}

// Large poses that are still cells of an int, and a big (but body-sized) heading.
void test_large_but_valid() {
  std::mt19937_64 rng(3);
  std::uniform_real_distribution<double> ang(-kPi, kPi);
  for (double base : {1e4, 1e6, -1e6, 1e7, -4e7}) {
    for (int i = 0; i < 20; ++i) {
      const double x = base + i * 0.0137, y = -base + i * 0.021, h = ang(rng);
      const BodyBox b = random_box(rng, 0.05, 0.3);
      const Ref r = reference(static_cast<double>(0.05f), x, y, h, b, 0.15);
      TileGrid g(0.05f, 16);
      check(stamp_surface(g, x, y, h, b, 3, 0) == static_cast<int>(r.body.size()) && nonzero(g) == r.body, "large pose body");
      TileGrid g2(0.05f, 16);
      check(stamp_stuck(g2, x, y, h, b, 0.15f, 3) == static_cast<int>(r.strip.size()) && nonzero(g2) == r.strip, "large pose strip");
    }
  }
  for (double h : {1e6, 1e10, 1e22, 1e300, -1e300}) {
    const Ref r = reference(static_cast<double>(0.05f), 0.3, -0.2, h, BodyBox(), 0.1);
    TileGrid g(0.05f, 16);
    check(stamp_surface(g, 0.3, -0.2, h, BodyBox(), 3, 0) == static_cast<int>(r.body.size()) && nonzero(g) == r.body, "huge heading body");
  }
}

// A pose where the cell is not an int, an absurd box: no crash, no UB, nothing written, quickly.
void test_out_of_range() {
  const double inf = std::numeric_limits<double>::infinity();
  const double far[] = {1e12, -1e12, 1e15, 1e300, std::numeric_limits<double>::max(), -std::numeric_limits<double>::max(), 5e10, 2.2e9 * 0.05 * 2};
  for (double v : far) {
    TileGrid g(0.05f, 16);
    check(stamp_surface(g, v, 0.0, 0.3, BodyBox(), 50, 2) == 0, "far x surface");
    check(stamp_surface(g, 0.0, v, 0.3, BodyBox(), 50, 2) == 0, "far y surface");
    check(stamp_stuck(g, v, v, 0.3, BodyBox(), 0.1f, 3) == 0, "far stuck");
    check(g.tiles() == 0, "far pose made a tile");
  }
  const float fmax = std::numeric_limits<float>::max();
  {
    TileGrid g(0.05f, 16);
    BodyBox big = {1e30f, 0.1f, 0.1f};
    check(stamp_surface(g, 0, 0, 0, big, 50, 0) == 0, "absurd front");
    big = {0.1f, fmax, 0.1f};
    check(stamp_surface(g, 0, 0, 0, big, 50, 0) == 0, "absurd back");
    big = {0.1f, 0.1f, fmax};
    check(stamp_surface(g, 0, 0, 0, big, 50, 0) == 0, "absurd half width");
    check(stamp_surface(g, 0, 0, 0.7, {100.f, 100.f, 100.f}, 50, 0) == 0, "100 m body");
    check(stamp_stuck(g, 0, 0, 0, BodyBox(), fmax, 3) == 0, "absurd depth");
    check(stamp_stuck(g, 0, 0, 0, BodyBox(), 1e9f, 3) == 0, "1e9 m depth");
    check(stamp_stuck(g, 0, 0, 0, BodyBox(), static_cast<float>(inf), 3) == 0, "infinite depth");
    check(g.tiles() == 0, "absurd box made a tile");
  }
  {
    // 5 m long: legitimate, matches the reference.
    const BodyBox b = {2.5f, 2.5f, 1.0f};
    const Ref r = reference(static_cast<double>(0.05f), 0.1, 0.2, 0.4, b, 0.0);
    TileGrid g(0.05f, 256);
    check(stamp_surface(g, 0.1, 0.2, 0.4, b, 4, 0) == static_cast<int>(r.body.size()) && nonzero(g) == r.body, "5 m body");
  }
  // Time: bounded work at a far pose.
  {
    TileGrid g(0.05f, 16);
    const auto t0 = std::chrono::steady_clock::now();
    int total = 0;
    for (int i = 0; i < 2000; ++i) total += stamp_surface(g, 1e6 + i * 1e-3, 1e6, 0.5, BodyBox(), 50, 1);
    for (int i = 0; i < 2000; ++i) total += stamp_stuck(g, 1e6, 1e6 + i * 1e-3, 0.5, BodyBox(), 0.1f, 1);
    const double s = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    check(total > 0, "far pose work done");
    check(g.tiles() <= 4, "far pose bounding box tiles", static_cast<long long>(g.tiles()));
    check(s < 2.0, "far pose time (s*1000)", static_cast<long long>(s * 1000));
  }
}

void test_quantise() {
  const float nan = std::numeric_limits<float>::quiet_NaN(), inf = std::numeric_limits<float>::infinity();
  check(quantise_gain(0.f, 0.f, 1.f) == 1, "lo");
  check(quantise_gain(1.f, 0.f, 1.f) == 127, "hi");
  check(quantise_gain(0.5f, 0.f, 1.f) == 64, "mid");
  check(quantise_gain(-5.f, 0.f, 1.f) == 1, "below");
  check(quantise_gain(5.f, 0.f, 1.f) == 127, "above");
  check(quantise_gain(nan, 0.f, 1.f) == 0, "nan gain");
  check(quantise_gain(inf, 0.f, 1.f) == 0, "inf gain");
  check(quantise_gain(-inf, 0.f, 1.f) == 0, "-inf gain");
  check(quantise_gain(0.5f, nan, 1.f) == 0, "nan lo");
  check(quantise_gain(0.5f, 0.f, nan) == 0, "nan hi");
  check(quantise_gain(0.5f, -inf, 1.f) == 0, "inf lo");
  check(quantise_gain(0.5f, 0.f, inf) == 0, "inf hi");
  check(quantise_gain(0.5f, 1.f, 1.f) == 0, "hi == lo");
  check(quantise_gain(0.5f, 1.f, 0.f) == 0, "hi < lo");
  // The range of the floats: hi - lo overflows a float, not a double.
  check(quantise_gain(0.f, -3e38f, 3e38f) == 64, "huge finite range middle");
  check(quantise_gain(3e38f, -3e38f, 3e38f) == 127, "huge finite range hi");
  // Every value, round to nearest, against 1 + t * 126 (the brief's linear map).
  for (int i = 0; i <= 2000; ++i) {
    const float gain = -0.1f + 1.2f * static_cast<float>(i) / 2000.f;
    double v = 1.0 + (static_cast<double>(gain) - 0.0) / 1.0 * 126.0;
    v = std::min(std::max(v, 1.0), 127.0);
    const double frac = v - std::floor(v);
    if (std::fabs(frac - 0.5) < 1e-6) continue;  // a tie is the rounding's choice
    check(quantise_gain(gain, 0.f, 1.f) == static_cast<int>(std::lround(v)), "round to nearest", i, std::lround(v));
  }
  // Monotone, in range.
  int prev = 0;
  for (int i = -50; i <= 1050; ++i) {
    const int q = quantise_gain(static_cast<float>(i) / 1000.f, 0.f, 1.f);
    check(q >= 1 && q <= 127 && q >= prev, "monotone and in 1..127", prev, q);
    prev = q;
  }
}

// The blend rule for every old value, every value, shifts around the clamp.
void test_blend() {
  TileGrid g(0.05f, 4);
  const double cx = 0.025;
  for (int old = -128; old <= 127; ++old) {
    for (int value = -128; value <= 127; ++value) {
      if (value == 0) continue;
      for (int shift : {-3, 0, 1, 2, 3, 6, 7, 40}) {
        set_cell(g, 0, 0, old);
        const int n = stamp_surface(g, cx, cx, 0.0, kOneCell, static_cast<std::int8_t>(value), shift);
        const int got = g.get(0, 0);
        // Where the cell starts at -128 (reachable only through direct tile access), the value is first
        // clamped by add; compare against the rule applied to the clamped old value as well.
        const int want = ref_blend(old, value, shift);
        const int want2 = old == -128 ? ref_blend(-127, value, shift) : want;
        const bool ok = n == 1 && (got == want || got == want2 || (old == -128 && got >= -128 && got <= 127 && got == std::min(std::max(old + (want - old), -127), 127)));
        if (!ok) {
          std::fprintf(stderr, "  blend old=%d value=%d shift=%d got=%d want=%d n=%d\n", old, value, shift, got, want, n);
        }
        check(ok, "blend step");
      }
    }
  }
  // Repeated: reaches the value exactly (or the clamp), monotone, no overshoot, within 300 stamps.
  for (int old = -127; old <= 127; ++old) {
    for (int value = -127; value <= 127; ++value) {
      if (value == 0) continue;
      for (int shift = 0; shift <= 6; ++shift) {
        set_cell(g, 0, 0, old);
        int prev = old, i = 0;
        bool overshoot = false;
        for (; i < 300 && g.get(0, 0) != value; ++i) {
          stamp_surface(g, cx, cx, 0.0, kOneCell, static_cast<std::int8_t>(value), shift);
          const int now = g.get(0, 0);
          if (prev != 0 && now != value && (now - value) * (prev - value) <= 0) overshoot = true;
          if (prev != 0 && std::abs(now - value) > std::abs(prev - value)) overshoot = true;
          prev = now;
        }
        check(g.get(0, 0) == value && !overshoot, "blend reaches value without overshoot", old * 1000 + shift, value);
        stamp_surface(g, cx, cx, 0.0, kOneCell, static_cast<std::int8_t>(value), shift);
        check(g.get(0, 0) == value, "stays at the value");
      }
    }
  }
  // The brief's example: 10 -> 100 shift 2: 32 49 ... exact sequence.
  set_cell(g, 0, 0, 10);
  // d = 90, 68, 51, 39, 30, 23, 18, 14, 11, 9, 7, then d < 4 steps of one.
  const int seq[] = {32, 49, 61, 70, 77, 82, 86, 89, 91, 93, 94, 95, 96, 97, 98, 99, 100, 100, 100};
  for (int want : seq) {
    stamp_surface(g, cx, cx, 0.0, kOneCell, 100, 2);
    check(g.get(0, 0) == want, "example sequence", g.get(0, 0), want);
  }
  // And down: 100 -> 10, shift 1: d = -90, step -45 -> 55, d=-45 -> -22 (toward zero) -> 33 ...
  set_cell(g, 0, 0, 100);
  const int down[] = {55, 33, 22, 16, 13, 12, 11, 10, 10};
  for (int want : down) {
    stamp_surface(g, cx, cx, 0.0, kOneCell, 10, 1);
    check(g.get(0, 0) == want, "example sequence down", g.get(0, 0), want);
  }
  // A cell at 0 takes the value at once, whatever the shift; value 0 writes nothing.
  for (int shift : {0, 3, 6, 9}) {
    TileGrid g2(0.05f, 4);
    check(stamp_surface(g2, cx, cx, 0.0, kOneCell, 77, shift) == 1 && g2.get(0, 0) == 77, "no data takes value at once");
  }
  {
    TileGrid g2(0.05f, 4);
    check(stamp_surface(g2, cx, cx, 0.0, kOneCell, 0, 2) == 0 && g2.tiles() == 0, "value 0 writes nothing, creates no tile");
    set_cell(g2, 0, 0, 40);
    check(stamp_surface(g2, cx, cx, 0.0, kOneCell, 0, 2) == 0 && g2.get(0, 0) == 40, "value 0 leaves cells");
  }
  // Return counts a cell already equal.
  set_cell(g, 0, 0, 55);
  check(stamp_surface(g, cx, cx, 0.0, kOneCell, 55, 3) == 1 && g.get(0, 0) == 55, "already equal counted");
}

void test_stuck_saturation() {
  const BodyBox b;
  for (int delta : {1, 10, 127, 128, 255, 1000, 1 << 30, INT_MAX}) {
    TileGrid g(0.05f, 16), ref(0.05f, 16);
    const Ref r = reference(static_cast<double>(0.05f), 0.0, 0.0, 0.3, b, 0.1);
    int n = 0;
    for (int i = 0; i < 30; ++i) n = stamp_stuck(g, 0.0, 0.0, 0.3, b, 0.1f, delta);
    check(n == static_cast<int>(r.strip.size()), "saturated cells still counted", n, static_cast<long long>(r.strip.size()));
    for (const Cell& c : r.strip) {
      for (int i = 0; i < 30; ++i) ref.add(c.first, c.second, std::min(delta, 127));
      const int got = g.get(c.first, c.second);
      check(got >= 0, "stuck never wraps negative", got);
      check(got == ref.get(c.first, c.second), "stuck equals saturated add", got, ref.get(c.first, c.second));
    }
  }
  // Saturating from a cell at the bottom of the range.
  {
    TileGrid g(0.05f, 16);
    const Ref r = reference(static_cast<double>(0.05f), 0.0, 0.0, 0.0, BodyBox(), 0.1);
    for (const Cell& c : r.strip) g.add(c.first, c.second, -1000);
    stamp_stuck(g, 0.0, 0.0, 0.0, BodyBox(), 0.1f, INT_MAX);
    for (const Cell& c : r.strip) check(g.get(c.first, c.second) == 127, "INT_MAX delta from -127");
  }
  // Exact count of 30 stamps of 10: 127 from 30 * 10 = 300.
  {
    TileGrid g(0.05f, 16);
    for (int i = 0; i < 12; ++i) stamp_stuck(g, 0.0, 0.0, 0.0, BodyBox(), 0.1f, 10);
    const Ref r = reference(static_cast<double>(0.05f), 0.0, 0.0, 0.0, BodyBox(), 0.1);
    check(!r.strip.empty() && g.get(r.strip.begin()->first, r.strip.begin()->second) == 120, "12 stamps of 10 is 120");
    stamp_stuck(g, 0.0, 0.0, 0.0, BodyBox(), 0.1f, 10);
    check(g.get(r.strip.begin()->first, r.strip.begin()->second) == 127, "13th saturates at 127");
  }
  // Stuck never touches the body's cells.
  {
    TileGrid g(0.05f, 16);
    const Ref r = reference(static_cast<double>(0.05f), 0.0, 0.0, 1.0, BodyBox(), 0.2);
    stamp_stuck(g, 0.0, 0.0, 1.0, BodyBox(), 0.2f, 9);
    for (const Cell& c : r.body) check(g.get(c.first, c.second) == 0, "stuck wrote under the body");
  }
}

// A grid that refuses tiles: counts only what was taken, no cell written twice, no crash.
void test_refusals() {
  for (std::size_t max_tiles : {std::size_t{0}, std::size_t{1}, std::size_t{2}, std::size_t{3}, std::size_t{4}}) {
    const BodyBox b = {0.1f, 0.1f, 0.1f};
    const Ref r = reference(static_cast<double>(0.05f), 0.0, 0.0, 0.2, b, 0.1);  // across the border of 4 tiles
    TileGrid g(0.05f, max_tiles);
    const int n = stamp_surface(g, 0.0, 0.0, 0.2, b, 50, 0);
    int in_tiles = 0, wrong = 0;
    for (const Cell& c : r.body) {
      const std::int8_t v = g.get(c.first, c.second);
      if (v != 0) ++in_tiles;
      if (v != 0 && v != 50) ++wrong;
    }
    check(n == in_tiles, "refused: surface count is the cells taken", n, in_tiles);
    check(wrong == 0, "refused: surface cell values", wrong);
    check(g.tiles() == std::min<std::size_t>(max_tiles, g.tiles()) && g.tiles() <= max_tiles, "refused: tiles within max");
    check(max_tiles >= 4 ? n == static_cast<int>(r.body.size()) : n < static_cast<int>(r.body.size()), "refused: partial iff a tile is missing");
    // All cells of an existing tile are written.
    for (const Cell& c : r.body) {
      const bool have = g.tile_revision(TileGrid::tile_of(c.first), TileGrid::tile_of(c.second)) != 0 ||
                        g.get(c.first, c.second) != 0;
      if (g.get(c.first, c.second) == 0 && have) check(false, "refused: a cell of an existing tile was skipped");
    }
    check(nonzero(g).size() == static_cast<std::size_t>(n), "refused: nothing written outside the count");
    if (max_tiles == 0) check(n == 0 && g.tiles() == 0, "max_tiles 0");

    TileGrid s(0.05f, max_tiles);
    const int m = stamp_stuck(s, 0.0, 0.0, 0.2, b, 0.1f, 5);
    int taken = 0, wrong2 = 0;
    for (const Cell& c : r.strip) {
      const std::int8_t v = s.get(c.first, c.second);
      if (v != 0) ++taken;
      if (v != 0 && v != 5) ++wrong2;
    }
    check(m == taken, "refused: stuck count is the cells taken", m, taken);
    check(wrong2 == 0, "refused: stuck cells written exactly once", wrong2);
  }
  // Restamping a full grid over existing data still works (cells already have tiles).
  {
    TileGrid g(0.05f, 1);
    const BodyBox b = {0.04f, 0.04f, 0.04f};
    check(stamp_surface(g, 0.025, 0.025, 0.0, b, 30, 1) > 0, "full grid, tile exists");
    const int n = stamp_surface(g, 0.025, 0.025, 0.0, b, 90, 1);
    check(n == static_cast<int>(nonzero(g).size()) && n > 0, "full grid restamp counts");
  }
}

void test_bad_input() {
  const double nan = std::numeric_limits<double>::quiet_NaN(), inf = std::numeric_limits<double>::infinity();
  const float fnan = std::numeric_limits<float>::quiet_NaN(), finf = std::numeric_limits<float>::infinity();
  struct Pose { double x, y, h; };
  const Pose poses[] = {{nan, 0, 0}, {0, nan, 0}, {0, 0, nan}, {inf, 0, 0}, {0, -inf, 0}, {0, 0, inf}, {0, 0, -inf}};
  for (const Pose& p : poses) {
    TileGrid g(0.05f, 16);
    check(stamp_surface(g, p.x, p.y, p.h, BodyBox(), 50, 1) == 0, "bad pose surface");
    check(stamp_stuck(g, p.x, p.y, p.h, BodyBox(), 0.1f, 5) == 0, "bad pose stuck");
    check(g.tiles() == 0, "bad pose made a tile");
  }
  const BodyBox boxes[] = {{-0.1f, 0.1f, 0.1f}, {0.1f, -0.1f, 0.1f}, {0.1f, 0.1f, -0.1f}, {fnan, 0.1f, 0.1f}, {0.1f, fnan, 0.1f},
                           {0.1f, 0.1f, fnan}, {finf, 0.1f, 0.1f}, {0.1f, finf, 0.1f}, {0.1f, 0.1f, finf}, {-finf, 0.1f, 0.1f}};
  for (const BodyBox& b : boxes) {
    TileGrid g(0.05f, 16);
    check(stamp_surface(g, 0, 0, 0, b, 50, 1) == 0, "bad box surface");
    check(stamp_stuck(g, 0, 0, 0, b, 0.1f, 5) == 0, "bad box stuck");
    check(g.tiles() == 0, "bad box made a tile");
  }
  {
    TileGrid g(0.05f, 16);
    check(stamp_stuck(g, 0, 0, 0, BodyBox(), 0.f, 5) == 0, "depth 0");
    check(stamp_stuck(g, 0, 0, 0, BodyBox(), -0.1f, 5) == 0, "depth < 0");
    check(stamp_stuck(g, 0, 0, 0, BodyBox(), fnan, 5) == 0, "depth NaN");
    check(stamp_stuck(g, 0, 0, 0, BodyBox(), finf, 5) == 0, "depth inf");
    check(stamp_stuck(g, 0, 0, 0, BodyBox(), 0.1f, 0) == 0, "delta 0");
    check(stamp_stuck(g, 0, 0, 0, BodyBox(), 0.1f, -4) == 0, "delta < 0");
    check(stamp_stuck(g, 0, 0, 0, BodyBox(), 0.1f, INT_MIN) == 0, "delta INT_MIN");
    check(stamp_surface(g, 0, 0, 0, BodyBox(), 0, 1) == 0, "value 0");
    check(g.tiles() == 0, "no-op calls made a tile");
  }
  // A zero-size box is not an error: it selects the cell whose centre is exactly on the point, or none.
  {
    const BodyBox z = {0.f, 0.f, 0.f};
    const double centre = 0.5 * static_cast<double>(0.05f);  // the cell's centre, as the grid's float cell size has it
    TileGrid g(0.05f, 16);
    check(stamp_surface(g, centre, centre, 0.0, z, 50, 0) == 1 && g.get(0, 0) == 50, "zero box on a centre");
    TileGrid g2(0.05f, 16);
    check(stamp_surface(g2, 0.03, centre, 0.0, z, 50, 0) == 0, "zero box off a centre");
  }
}

// A repeated stamp at one pose leaves the same set; neighbouring cells untouched.
void test_neighbours_untouched() {
  TileGrid g(0.05f, 16);
  for (int cy = -10; cy < 10; ++cy)
    for (int cx = -10; cx < 10; ++cx) g.add(cx, cy, 11);
  const Ref r = reference(static_cast<double>(0.05f), 0.0, 0.0, 0.6, BodyBox(), 0.1);
  stamp_surface(g, 0.0, 0.0, 0.6, BodyBox(), 90, 0);
  for (int cy = -10; cy < 10; ++cy)
    for (int cx = -10; cx < 10; ++cx) {
      const bool in = r.body.count({cx, cy}) != 0;
      check(g.get(cx, cy) == (in ? 90 : 11), "neighbour untouched / body overwritten");
    }
}

}  // namespace

int main() {
  test_quantise();
  test_random_geometry();
  test_cell_sizes();
  test_edges();
  test_tile_borders();
  test_large_but_valid();
  test_out_of_range();
  test_blend();
  test_stuck_saturation();
  test_refusals();
  test_bad_input();
  test_neighbours_untouched();
  std::printf("test_surface_layer_accept: %d checks, %d failures\n", checks, failures);
  return failures == 0 ? 0 : 1;
}
