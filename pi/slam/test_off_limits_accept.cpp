// Acceptance test of pi/slam/off_limits.hpp, written from the specification alone (the brief of the unit) before the
// unit's own test or header was read: its own point / segment / rectangle distances from first principles (long
// double; a segment-to-rectangle distance by a convex search along the segment and by dense sampling; an exact integer
// test for "does the segment touch the rectangle" on a half-metre grid), its own text parser, its own cell scan,
// the hand-worked cases, random cases with fixed seeds, and extreme and non-finite input under the sanitizers.
// Plain main, no framework.
//
// Where the brief is silent or contradicts itself, this test pins the safe reading (the same ones the header's
// comment lists):
//   * The text keeps four decimals, so add() stores each coordinate rounded to 0.0001 m (a list must survive
//     to_text / from_text unchanged); the side is compared in units of 0.0001 m.
//   * add() returns 0 and changes nothing when the next id would not fit in 32 bits.
//   * An id with a leading zero is refused by from_text. A number that strtod reads with ERANGE, that starts with
//     white space, or that contains a NUL is refused; "+1", "1e3", ".5", "5." and hex floats are accepted.
//   * for_each_cell on a rectangle with a non-finite coordinate or one beyond kMaxCoord_m calls nothing.
#include <algorithm>
#include <cerrno>
#include <cfloat>
#include <clocale>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <limits>
#include <new>
#include <string>
#include <vector>

#include "off_limits.hpp"

// Counts every allocation, so the test can prove that add / near / ... do not allocate.
static std::size_t g_allocs = 0;
void* operator new(std::size_t n) {
  ++g_allocs;
  void* p = std::malloc(n ? n : 1);
  if (!p) std::abort();
  return p;
}
void operator delete(void* p) noexcept { std::free(p); }
void operator delete(void* p, std::size_t) noexcept { std::free(p); }

namespace {

using rover::slam::OffLimits;
using rover::slam::OffRect;
using LD = long double;

int failures = 0;
int checks = 0;
void check(bool ok, const char* what, double got = 0, double want = 0) {
  ++checks;
  if (!ok) {
    if (failures < 60) std::fprintf(stderr, "FAIL: %s (got %.12g, want %.12g)\n", what, got, want);
    ++failures;
  }
}

const double kNaN = std::numeric_limits<double>::quiet_NaN();
const double kInf = std::numeric_limits<double>::infinity();

// ---- a small deterministic random source (not std::*_distribution: those differ between libraries) ------------
struct Rng {
  std::uint64_t s;
  explicit Rng(std::uint64_t seed) : s(seed) {}
  std::uint64_t next() {  // splitmix64
    std::uint64_t z = (s += 0x9E3779B97F4A7C15ull);
    z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ull;
    z = (z ^ (z >> 27)) * 0x94D049BB133111EBull;
    return z ^ (z >> 31);
  }
  double u() { return static_cast<double>(next() >> 11) * (1.0 / 9007199254740992.0); }  // [0, 1)
  double range(double lo, double hi) { return lo + (hi - lo) * u(); }
  int below(int n) { return static_cast<int>(next() % static_cast<std::uint64_t>(n)); }
};

// ---- the reference geometry, from first principles (long double) -----------------------------------------------
struct R {
  double x0, y0, x1, y1;
};
LD ref_pt_seg(LD px, LD py, LD ax, LD ay, LD bx, LD by) {
  const LD dx = bx - ax, dy = by - ay;
  const LD len2 = dx * dx + dy * dy;
  LD t = 0;
  if (len2 > 0) {
    t = ((px - ax) * dx + (py - ay) * dy) / len2;
    if (t < 0) t = 0;
    if (t > 1) t = 1;
  }
  const LD ex = ax + t * dx - px, ey = ay + t * dy - py;
  return std::sqrt(ex * ex + ey * ey);
}
// Inside or on the border: 0. Outside: the nearest of the four edges (so no max() formula, unlike the unit).
LD ref_pt_rect(LD x, LD y, const R& r) {
  if (x >= r.x0 && x <= r.x1 && y >= r.y0 && y <= r.y1) return 0;
  LD d = ref_pt_seg(x, y, r.x0, r.y0, r.x1, r.y0);
  d = std::min(d, ref_pt_seg(x, y, r.x1, r.y0, r.x1, r.y1));
  d = std::min(d, ref_pt_seg(x, y, r.x1, r.y1, r.x0, r.y1));
  d = std::min(d, ref_pt_seg(x, y, r.x0, r.y1, r.x0, r.y0));
  return d;
}
// The distance to a convex set along a straight line is a convex function of the position: a ternary search finds
// its minimum without the corner / clipping method of the unit.
LD ref_seg_rect(double ax, double ay, double bx, double by, const R& r) {
  auto f = [&](LD t) { return ref_pt_rect(ax + t * (static_cast<LD>(bx) - ax), ay + t * (static_cast<LD>(by) - ay), r); };
  LD lo = 0, hi = 1;
  for (int i = 0; i < 110; ++i) {
    const LD m1 = lo + (hi - lo) / 3, m2 = hi - (hi - lo) / 3;
    if (f(m1) < f(m2)) hi = m2; else lo = m1;
  }
  return std::min(std::min(f(0), f(1)), f((lo + hi) / 2));
}
// The brief's own check: 4001 points along the segment, the nearest point-to-rectangle distance (typed from the
// definition: max(x0 - x, 0, x - x1) and so on).
double ref_seg_rect_sampled(double ax, double ay, double bx, double by, const R& r) {
  double best = 1e300;
  for (int i = 0; i <= 4000; ++i) {
    const double t = i / 4000.0;
    const double x = ax + t * (bx - ax), y = ay + t * (by - ay);
    const double dx = std::max(std::max(r.x0 - x, 0.0), x - r.x1);
    const double dy = std::max(std::max(r.y0 - y, 0.0), y - r.y1);
    best = std::min(best, std::sqrt(dx * dx + dy * dy));
  }
  return best;
}

// Exact "does the closed segment touch the closed rectangle", all numbers integers (half metres * 2): an endpoint is
// inside, or the segment meets one of the four edges (orientation tests, collinear overlap included).
long long orient(long long ax, long long ay, long long bx, long long by, long long cx, long long cy) {
  const long long v = (bx - ax) * (cy - ay) - (by - ay) * (cx - ax);
  return (v > 0) - (v < 0);
}
bool on_seg(long long ax, long long ay, long long bx, long long by, long long px, long long py) {
  return std::min(ax, bx) <= px && px <= std::max(ax, bx) && std::min(ay, by) <= py && py <= std::max(ay, by);
}
bool segs_meet(long long ax, long long ay, long long bx, long long by, long long cx, long long cy, long long dx,
               long long dy) {
  const long long o1 = orient(ax, ay, bx, by, cx, cy), o2 = orient(ax, ay, bx, by, dx, dy);
  const long long o3 = orient(cx, cy, dx, dy, ax, ay), o4 = orient(cx, cy, dx, dy, bx, by);
  if (o1 != o2 && o3 != o4) return true;
  if (o1 == 0 && on_seg(ax, ay, bx, by, cx, cy)) return true;
  if (o2 == 0 && on_seg(ax, ay, bx, by, dx, dy)) return true;
  if (o3 == 0 && on_seg(cx, cy, dx, dy, ax, ay)) return true;
  if (o4 == 0 && on_seg(cx, cy, dx, dy, bx, by)) return true;
  return false;
}
bool int_touch(long long ax, long long ay, long long bx, long long by, long long x0, long long y0, long long x1,
               long long y1) {
  auto inside = [&](long long x, long long y) { return x >= x0 && x <= x1 && y >= y0 && y <= y1; };
  if (inside(ax, ay) || inside(bx, by)) return true;
  return segs_meet(ax, ay, bx, by, x0, y0, x1, y0) || segs_meet(ax, ay, bx, by, x1, y0, x1, y1) ||
         segs_meet(ax, ay, bx, by, x1, y1, x0, y1) || segs_meet(ax, ay, bx, by, x0, y1, x0, y0);
}

// ---- the reference for the storage rule ---------------------------------------------------------------------------
double q4(double v) {  // the 0.0001 grid, +0 for -0
  const double r = static_cast<double>(std::llround(v * 10000.0)) / 10000.0;
  return r == 0 ? 0.0 : r;
}
long long u4(double v) { return std::llround(v * 10000.0); }

// ---- the reference text parser (its own, typed from the brief's list of faults) ---------------------------------
struct PR {
  std::uint32_t id;
  double x0, y0, x1, y1;
};
bool ref_number(const std::string& f, double& out) {
  if (f.empty()) return false;
  if (f.find('\0') != std::string::npos) return false;
  const unsigned char c0 = static_cast<unsigned char>(f[0]);
  if (c0 == ' ' || (c0 >= 9 && c0 <= 13)) return false;
  errno = 0;
  char* end = nullptr;
  const double v = std::strtod(f.c_str(), &end);
  if (end != f.c_str() + f.size()) return false;
  if (errno == ERANGE) return false;
  if (!std::isfinite(v)) return false;
  out = v;
  return true;
}
bool ref_id(const std::string& f, std::uint32_t& out) {
  if (f.empty() || f.size() > 10) return false;
  if (f[0] == '0') return false;  // leading zero: refused (settled reading), and 0 itself
  unsigned long long v = 0;
  for (char c : f) {
    if (c < '0' || c > '9') return false;
    v = v * 10 + static_cast<unsigned>(c - '0');
  }
  if (v < 1 || v > 4294967295ull) return false;
  out = static_cast<std::uint32_t>(v);
  return true;
}
bool ref_parse(const std::string& t, std::vector<PR>& out) {
  out.clear();
  if (t.empty() || t.back() != '\n') return false;
  std::vector<std::string> lines;
  std::size_t p = 0;
  while (p < t.size()) {
    const std::size_t e = t.find('\n', p);
    lines.push_back(t.substr(p, e - p));
    p = e + 1;
  }
  if (lines.empty() || lines[0] != "offlimits 1") return false;
  std::uint64_t last = 0;
  for (std::size_t i = 1; i < lines.size(); ++i) {
    const std::string& l = lines[i];
    std::vector<std::string> f;
    std::size_t s = 0;
    for (;;) {
      const std::size_t sp = l.find(' ', s);
      if (sp == std::string::npos) {
        f.push_back(l.substr(s));
        break;
      }
      f.push_back(l.substr(s, sp - s));
      s = sp + 1;
    }
    if (f.size() != 5) return false;
    PR r{};
    if (!ref_id(f[0], r.id)) return false;
    if (r.id <= last) return false;
    last = r.id;
    double v[4];
    for (int k = 0; k < 4; ++k)
      if (!ref_number(f[1 + k], v[k])) return false;
    for (double c : v)
      if (std::fabs(c) > 1000.0) return false;
    if (v[0] > v[2] || v[1] > v[3]) return false;
    if (u4(v[2]) - u4(v[0]) < 200 || u4(v[3]) - u4(v[1]) < 200) return false;
    r.x0 = q4(v[0]);
    r.y0 = q4(v[1]);
    r.x1 = q4(v[2]);
    r.y1 = q4(v[3]);
    out.push_back(r);
    if (out.size() > 64) return false;
  }
  return true;
}

// ---- state snapshots: the object, field by field, plus the id the next add would return ------------------------
struct Snap {
  std::size_t n;
  std::vector<OffRect> r;
  std::uint64_t rev;
  std::string text;
  std::uint32_t probe;
};
Snap snap(const OffLimits& o) {
  Snap s;
  s.n = o.size();
  for (std::size_t i = 0; i < s.n; ++i) s.r.push_back(o.at(i));
  s.rev = o.revision();
  s.text = o.to_text();
  OffLimits c = o;
  c.clear();
  s.probe = c.add(0, 0, 1, 1);
  return s;
}
bool same(const Snap& a, const Snap& b) {
  if (a.n != b.n || a.rev != b.rev || a.text != b.text || a.probe != b.probe || a.r.size() != b.r.size()) return false;
  for (std::size_t i = 0; i < a.r.size(); ++i)
    if (a.r[i].id != b.r[i].id || a.r[i].x0 != b.r[i].x0 || a.r[i].y0 != b.r[i].y0 || a.r[i].x1 != b.r[i].x1 ||
        a.r[i].y1 != b.r[i].y1)
      return false;
  return true;
}

// A list with ids 1 and 2 held and 9 handed out (so the next id is 10), revision known.
OffLimits base_list() {
  OffLimits o;
  for (int i = 1; i <= 9; ++i) o.add(i * 10, 0, i * 10 + 1, 1);
  for (std::uint32_t id = 3; id <= 9; ++id) o.remove(id);
  return o;
}

// ---- tests -------------------------------------------------------------------------------------------------------
void test_add_remove() {
  OffLimits o;
  check(o.size() == 0 && o.revision() == 0, "fresh list is empty, revision 0");
  // the four corner orders give the same rectangle, and the ids count 1, 2, 3
  const double c[4][4] = {{1, 1, 3, 2}, {3, 2, 1, 1}, {1, 2, 3, 1}, {3, 1, 1, 2}};
  for (int i = 0; i < 4; ++i) {
    OffLimits p;
    check(p.add(c[i][0], c[i][1], c[i][2], c[i][3]) == 1, "corner order add returns 1");
    const OffRect& r = p.at(0);
    check(r.id == 1 && r.x0 == 1 && r.y0 == 1 && r.x1 == 3 && r.y1 == 2, "corner order normalised");
  }
  check(o.add(1, 1, 3, 2) == 1 && o.add(5, 5, 6, 6) == 2 && o.add(7, 7, 8, 8) == 3, "ids 1 2 3");
  check(o.size() == 3 && o.revision() == 3, "size and revision after 3 adds");
  for (std::size_t i = 0; i < 3; ++i) check(o.at(i).id == i + 1, "at() in id order");

  // every refusal changes nothing (size, rectangles, revision, next id)
  const Snap before = snap(o);
  const double bad[][4] = {
      {kNaN, 0, 1, 1},        {0, kNaN, 1, 1},       {0, 0, kNaN, 1},      {0, 0, 1, kNaN},
      {kInf, 0, 1, 1},        {0, 0, 1, -kInf},      {-kInf, 0, 1, 1},     {0, 0, kInf, 1},
      {1000.0001, 0, 1, 1},   {0, 1000.0001, 1, 1},  {0, 0, 1000.0001, 1}, {0, 0, 1, 1000.0001},
      {-1000.0001, 0, 1, 1},  {0, -1000.0001, 1, 1}, {0, 0, -1000.0001, 1}, {0, 0, 1, -1000.0001},
      {0, 0, 1e308, 1},       {0, 0, DBL_MAX, 1},    {-DBL_MAX, 0, 1, 1},  {0, 0, 0.0199, 1},
      {0, 0, 1, 0.0199},      {0, 0, 0, 1},          {0, 0, 1, 0},         {0, 0, 0, 0},
      {1, 1, 1.0199, 3},      {0.5, 0.5, 0.5, 0.5},  {0, 0, 1e-300, 1},    {0, 0, 1, 1e-300},
      {1000, 1000, 1000, 1000}, {-1000, -1000, -1000.0001, -999},
  };
  for (const auto& b : bad) {
    const std::size_t a0 = g_allocs;
    check(o.add(b[0], b[1], b[2], b[3]) == 0, "bad add refused");
    check(g_allocs == a0, "a refused add does not allocate");
    check(same(snap(o), before), "bad add changed nothing");
  }
  // limits that are accepted
  OffLimits e;
  check(e.add(0, 0, 0.02, 1) == 1, "side exactly 0.02 (x) accepted");
  check(e.add(0, 2, 1, 2.02) == 2, "side exactly 0.02 (y) accepted");
  check(e.add(-1000, -1000, 1000, 1000) == 3, "full-range rectangle accepted");
  check(e.add(1000, 1000, 999, 999) == 4, "rectangle at +1000 accepted");
  check(e.add(-1000, -999, -999.5, -1000) == 5, "rectangle at -1000 accepted");
  check(e.add(0, 0, 0.0200, 0.0200) == 6, "0.02 x 0.02 accepted");
  check(e.add(0.1, 0.1, 0.12, 0.12) == 7, "0.10..0.12 (a decimal 0.02 whose double difference is 0.01999..) accepted");
  check(e.add(0, 0, 0.0199, 1) == 0, "0.0199 refused");

  // 64 rectangles, then more (overlapping ones too)
  OffLimits f;
  for (int i = 0; i < 64; ++i) check(f.add(0, 0, 1 + i * 0.01, 1) == static_cast<std::uint32_t>(i + 1), "fill 1..64");
  const Snap full = snap(f);
  check(f.size() == 64, "64 held");
  for (int i = 0; i < 3; ++i) check(f.add(100, 100, 101, 101) == 0, "65th add refused");
  check(same(snap(f), full), "full list unchanged by refused add");
  check(f.remove(10) && f.size() == 63, "remove from a full list");
  check(f.add(100, 100, 101, 101) == 65, "a free slot gives the next id (65), not 10");
  check(f.add(100, 100, 101, 101) == 0, "full again");

  // remove / undo / clear and the revision, by hand
  OffLimits g;
  g.add(0, 0, 1, 1);
  g.add(2, 0, 3, 1);
  g.add(4, 0, 5, 1);  // 1 2 3, revision 3
  check(!g.remove(0) && !g.remove(4) && !g.remove(4294967295u), "remove(0) / unknown id false");
  check(g.revision() == 3, "failed removes do not count");
  check(g.remove(2) && g.size() == 2 && g.at(0).id == 1 && g.at(1).id == 3 && g.revision() == 4, "remove in the middle");
  check(!g.remove(2), "remove twice false");
  OffLimits h;
  h.add(0, 0, 1, 1);
  h.add(2, 0, 3, 1);
  h.add(4, 0, 5, 1);
  check(h.remove(3) && h.undo() && h.size() == 1 && h.at(0).id == 1, "add 1 2 3; remove 3; undo removes 2");
  check(h.revision() == 5, "revision 3 + remove + undo");
  check(h.add(9, 9, 10, 10) == 4, "after undo the id is not reused (3 and 2 are gone, next is 4)");
  check(h.undo() && h.size() == 1 && h.at(0).id == 1, "undo takes the highest id (4)");
  check(h.undo() && h.size() == 0, "undo the last one");
  check(!h.undo(), "undo on empty false");
  const std::uint64_t rv = h.revision();
  h.clear();
  check(h.revision() == rv, "clear of an empty list does not count");
  check(h.add(0, 0, 1, 1) == 5, "next id after emptying is 5");
  h.add(0, 0, 1, 1);
  const std::uint64_t rv2 = h.revision();
  h.clear();
  check(h.size() == 0 && h.revision() == rv2 + 1, "clear of a filled list counts once");
  check(h.add(0, 0, 1, 1) == 7, "after clear the next unused id (7), not 1");
  // undo takes the highest id, not the last added when ids are not in add order (after from_text)
  OffLimits k;
  check(k.from_text("offlimits 1\n5 0.0000 0.0000 1.0000 1.0000\n9 2.0000 2.0000 3.0000 3.0000\n"), "k loads");
  check(k.undo() && k.size() == 1 && k.at(0).id == 5, "undo removes id 9");
  check(k.add(7, 7, 8, 8) == 10, "next id after undoing 9 is 10 (never reused)");

  // quantisation to the grid of the text (settled reading) and no "-0.0000"
  OffLimits m;
  check(m.add(0.123449, -0.000012, 1.000049, 0.5) == 1, "off-grid corners accepted");
  check(m.at(0).x0 == 0.1234 && m.at(0).y0 == 0.0 && !std::signbit(m.at(0).y0) && m.at(0).x1 == 1.0 &&
            m.at(0).y1 == 0.5,
        "coordinates stored on the 0.0001 grid, -0 as +0");
  check(m.to_text().find("-0") == std::string::npos, "no -0.0000 in the text");
  // a rectangle whose raw side is 0.02 but whose rounded corners are 0.0199 apart cannot be told to the text: refused
  OffLimits n;
  check(n.add(0.12345001, 0, 0.14344999, 1) == 0, "raw side 0.0199999 refused");
  check(n.add(0.123451, 0, 0.143449, 1) == 0, "side that rounds to 0.0199 refused");
  check(n.add(0.123449, 0, 0.143451, 1) == 1, "side that rounds to 0.0201 accepted");
  OffLimits n2;
  check(n2.add(0.123451, 0, 0.14355, 1) == 1, "side 0.020099 accepted");
  // a list made by add must always survive its own text
  Rng rng(1234);
  for (int round = 0; round < 300; ++round) {
    OffLimits a;
    const int cnt = 1 + rng.below(8);
    for (int i = 0; i < cnt; ++i) {
      const double x = rng.range(-1000, 1000), y = rng.range(-1000, 1000);
      const double w = rng.u() < 0.3 ? rng.range(0.0199, 0.0202) : rng.range(0.02, 5), hh = rng.range(0.0199, 0.05);
      a.add(x, y, std::min(1000.0, x + w), std::min(1000.0, y + hh));
    }
    OffLimits b;
    check(b.from_text(a.to_text()), "any list made by add loads from its own text");
    check(b.size() == a.size(), "round trip size");
    for (std::size_t i = 0; i < std::min(a.size(), b.size()); ++i)
      check(a.at(i).id == b.at(i).id && a.at(i).x0 == b.at(i).x0 && a.at(i).y0 == b.at(i).y0 &&
                a.at(i).x1 == b.at(i).x1 && a.at(i).y1 == b.at(i).y1,
            "round trip rectangles bit for bit");
  }
}

void test_ids_at_the_top() {
  OffLimits o;
  check(o.from_text("offlimits 1\n4294967295 0.0000 0.0000 1.0000 1.0000\n"), "id 4294967295 loads");
  const Snap s = snap(o);
  check(s.probe == 0, "next id is exhausted, not wrapped");
  check(o.add(5, 5, 6, 6) == 0, "add with no id left returns 0");
  check(same(snap(o), s), "and changes nothing");
  check(o.size() == 1 && o.at(0).id == 4294967295u, "the loaded rectangle stays");
  check(o.remove(4294967295u) && o.add(5, 5, 6, 6) == 0, "even when empty, ids are never reused");
  o.clear();
  check(o.add(5, 5, 6, 6) == 0, "after clear too");
  check(o.from_text("offlimits 1\n1 0.0000 0.0000 1.0000 1.0000\n"), "a later load of small ids");
  check(o.add(5, 5, 6, 6) == 0, "keeps the exhausted state (highest ever handed out)");

  OffLimits p;
  check(p.from_text("offlimits 1\n4294967294 0.0000 0.0000 1.0000 1.0000\n"), "id 4294967294 loads");
  check(p.add(5, 5, 6, 6) == 4294967295u, "next id 4294967295");
  check(p.size() == 2, "both held");
  const Snap t = snap(p);
  check(p.add(8, 8, 9, 9) == 0, "then none");
  check(same(snap(p), t), "unchanged");
  check(p.from_text("offlimits 1\n"), "load of an empty list");
  check(p.size() == 0 && p.add(1, 1, 2, 2) == 0, "empty load keeps the exhausted state");
  check(!OffLimits().from_text("offlimits 1\n4294967296 0.0000 0.0000 1.0000 1.0000\n"), "id 4294967296 refused");
}

void test_near() {
  OffLimits o;
  check(!o.near(0, 0, 1e9), "empty list false");
  check(o.add(1, 1, 3, 2) == 1, "add");
  check(o.near(2, 1.5, 0), "inside, margin 0");
  check(o.near(1, 1, 0) && o.near(3, 2, 0) && o.near(3, 1.5, 0), "border counts, margin 0");
  check(o.near(3.1, 2, 0.1000001) && !o.near(3.1, 2, 0.09), "edge distance 0.1");
  check(o.near(3.3, 2.4, 0.5001) && !o.near(3.3, 2.4, 0.4999), "corner distance 0.5");
  check(o.near(6, 6, 5) && !o.near(6, 6, 4.9999999), "3-4-5 exactly: margin 5 true");
  check(o.near(3.5, 1.5, 0.5) && !o.near(3.5, 1.5, 0.4999999), "exact edge distance 0.5");
  check(!o.near(3.1, 2, -1) && !o.near(3.1, 2, kNaN) && !o.near(3.1, 2, -kInf) && !o.near(3.1, 2, kInf),
        "negative, NaN and infinite margin act as 0");
  check(o.near(2, 1.5, -1) && o.near(2, 1.5, kNaN) && o.near(2, 1.5, kInf) && o.near(2, 1.5, -kInf),
        "...so a point inside is still near");
  check(!o.near(kNaN, 1.5, 100) && !o.near(2, kNaN, 100) && !o.near(kInf, 1.5, 1e308) && !o.near(2, -kInf, 100),
        "non-finite point false");
  check(!o.near(1e200, 0, 1e-3), "far point false");
  check(o.near(1e200, 0, 1e308), "a point 1e200 away is within a margin of 1e308 (no overflow to infinity)");
  check(o.near(1e300, 1e300, 1e308), "1e300 / 1e300 away, margin 1e308");
  check(!o.near(1e300, 1e300, 1e299), "...not within 1e299");
  check(o.near(-1e300, 7, 1e308) && !o.near(-1e300, 7, 1e300 * 0.5), "one axis huge");
  check(o.near(DBL_MAX, 1, DBL_MAX), "a point at DBL_MAX, margin DBL_MAX: 1.8e308 of distance does not fit a double, still near");
  check(o.near(1.5, 1.5, DBL_MAX), "DBL_MAX margin");
  check(!o.near(0.0, 1.5, 0.99999) && o.near(0.0, 1.5, 1.0), "left of the rectangle, exactly 1");
  // two rectangles: the nearer counts; overlapping ones
  OffLimits two;
  two.add(0, 0, 1, 1);
  two.add(10, 10, 11, 11);
  two.add(0.5, 0.5, 5, 5);  // overlaps the first
  check(two.near(10.5, 9.5, 0.5) && !two.near(10.5, 9.4, 0.5), "second rectangle");
  check(two.near(5.2, 5, 0.2000001) && !two.near(5.2, 5, 0.19), "third rectangle");
  check(two.near(0.7, 0.7, 0), "inside both");
  // no allocation
  const std::size_t a0 = g_allocs;
  for (int i = 0; i < 100; ++i) {
    two.near(i, i, 1);
    two.segment_near(0, 0, i, 1, 1);
    (void)two.size();
    (void)two.at(0);
    (void)two.revision();
  }
  check(g_allocs == a0, "near / segment_near / size / at / revision do not allocate");
}

void test_segment_hand() {
  OffLimits o;
  o.add(1, 1, 3, 2);
  check(o.segment_near(0, 1.5, 4, 1.5, 0), "crossing, no endpoint inside");
  check(o.segment_near(4, 1.5, 0, 1.5, 0), "reversed");
  check(o.segment_near(1.5, 1.2, 2.5, 1.8, 0), "both endpoints inside");
  check(o.segment_near(2, 1.5, 6, 6, 0), "one endpoint inside");
  // (0,0)-(4,0.5) passes under the bottom edge: at x = 3 it is at y = 0.375, 0.625 below the corner (3, 1)
  check(o.segment_near(0, 0, 4, 0.5, 0.65) && !o.segment_near(0, 0, 4, 0.5, 0.6), "segment under the rectangle");
  check(!o.segment_near(0, 2.2, 4, 2.2, 0.19) && o.segment_near(0, 2.2, 4, 2.2, 0.21), "parallel to the top edge at 2.2");
  check(!o.segment_near(0, 2.2, 4, 2.2, 0), "...and 0 does not reach it");
  // a diagonal passing the corner (3, 2) at distance 0.1: the line x + y = 5 + 0.1 * sqrt(2) = 5.141421356; the
  // corner's foot on it is (3.0707, 2.0707), inside the segment from (1.5, 3.641421356) to (4.5, 0.641421356)
  check(!o.segment_near(1.5, 3.641421356, 4.5, 0.641421356, 0.0999) && o.segment_near(1.5, 3.641421356, 4.5, 0.641421356, 0.1001),
        "diagonal 0.1 from the corner");
  check(!o.segment_near(1.5, 3.641421356, 4.5, 0.641421356, 0), "...margin 0 false");
  // clipping a corner region without an endpoint inside: from (2.5, 0.5) to (3.5, 1.7) enters at the bottom edge
  // and leaves through the right edge
  check(o.segment_near(2.5, 0.5, 3.5, 1.7, 0), "clips the rectangle, endpoints outside");
  // the line x + y = 5 touches only the corner (3, 2)
  check(o.segment_near(2, 3, 4, 1, 0), "touches the corner exactly");
  check(!o.segment_near(2, 3.001, 4, 1.001, 0), "just misses the corner");
  check(o.segment_near(2, 3.001, 4, 1.001, 0.001), "...within 0.001");
  // along an edge, and ending exactly on a corner / an edge
  check(o.segment_near(0, 2, 4, 2, 0) && o.segment_near(3, 0, 3, 4, 0) && o.segment_near(0, 1, 4, 1, 0), "along an edge");
  check(o.segment_near(3, 2, 5, 5, 0) && o.segment_near(0, 0, 1, 1, 0) && o.segment_near(0, 0, 1, 1.0, 0), "ends on a corner");
  check(!o.segment_near(0, 0, 0.9, 0.9, 0) && o.segment_near(0, 0, 0.9, 0.9, 0.2), "stops short of a corner");
  check(!o.segment_near(3.5, 0, 3.5, 4, 0.49) && o.segment_near(3.5, 0, 3.5, 4, 0.5), "vertical segment beside the right edge");
  // zero length equals near
  for (double x : {0.0, 1.0, 2.0, 3.1, 3.3, 7.0})
    for (double y : {0.0, 1.5, 2.0, 2.4, 9.0})
      for (double m : {0.0, 0.09, 0.1000001, 0.4999, 0.5001, 5.0}) {
        check(o.segment_near(x, y, x, y, m) == o.near(x, y, m), "zero-length segment is the point");
        check(o.segment_near(x, y, x + 1, y, m) == o.segment_near(x + 1, y, x, y, m), "reversal changes nothing");
      }
  // non-finite input anywhere is false (even when a finite part is inside)
  const double v[4] = {2, 1.5, 2.5, 1.7};
  for (int i = 0; i < 4; ++i)
    for (double bad : {kNaN, kInf, -kInf}) {
      double w[4] = {v[0], v[1], v[2], v[3]};
      w[i] = bad;
      check(!o.segment_near(w[0], w[1], w[2], w[3], 1.0), "non-finite coordinate false");
    }
  check(o.segment_near(2, 1.5, 2.5, 1.7, kNaN) && o.segment_near(2, 1.5, 2.5, 1.7, kInf), "bad margin is 0, inside still true");
  check(!o.segment_near(0, 2.2, 4, 2.2, kNaN) && !o.segment_near(0, 2.2, 4, 2.2, -1) && !o.segment_near(0, 2.2, 4, 2.2, kInf), "bad margin is 0, outside false");
  check(!OffLimits().segment_near(0, 0, 1, 1, 10), "empty list false");
  // huge coordinates
  check(o.segment_near(-1e300, 1.5, 1e300, 1.5, 0), "1e300 long segment through the rectangle");
  check(o.segment_near(-1e308, 1.5, 1e308, 1.5, 0), "1.8e308 span: the direction overflows");
  check(o.segment_near(-1e308, -1e308, 1e308, 1e308, 0), "diagonal across everything");
  check(!o.segment_near(-1e308, 5, 1e308, 5, 1), "far above");
  check(o.segment_near(-1e308, 5, 1e308, 5, 4), "above by 3, margin 4");
  check(!o.segment_near(-1e308, 5, 1e308, 5, 2.9), "above by 3, margin 2.9");
  check(!o.segment_near(1e200, 1e200, 1e200, 2e200, 1e10), "far away segment");
  check(o.segment_near(1e200, 1e200, 1e200, 2e200, 1e308), "far away segment, huge margin");
  check(!o.segment_near(1e300, 5, 1e300, 1e300, 1), "far away, vertical");
  check(o.segment_near(1e300, 1.5, 1e300, -1e300, 1e308), "far away, huge margin");
  check(!o.segment_near(5e-324, 5, 1e-323, 6, 1), "denormal segment above");
  check(o.segment_near(5e-324, 1.5, 1.5, 1.5, 0), "denormal start");
  check(o.segment_near(2.0, 1.5, 2.0 + 1e-300, 1.5, 0), "tiny segment inside");
  check(!o.segment_near(0.0, 0.0, 1e-300, 1e-300, 0.5) && o.segment_near(0.0, 0.0, 1e-300, 1e-300, 1.5), "tiny segment away (distance 1.414)");
  check(o.segment_near(0.0, 1.5, 1e-300, 1.5, 1.0), "tiny segment: 1 from the left edge");
  check(!o.segment_near(0.0, 1.5, 1e-300, 1.5, 0.99), "...not 0.99");
}

// 20000 random cases, the brief's version: sampling reference, +-3 m, margins 0..0.5, band 0.001.
void test_segment_sampled() {
  Rng rng(20261207);
  int compared = 0, truths = 0;
  for (int i = 0; i < 20000; ++i) {
    const double xa = std::round(rng.range(-3, 3) * 10000) / 10000, ya = std::round(rng.range(-3, 3) * 10000) / 10000;
    const double xb = std::round(rng.range(-3, 3) * 10000) / 10000, yb = std::round(rng.range(-3, 3) * 10000) / 10000;
    R r{std::min(xa, xb), std::min(ya, yb), std::max(xa, xb), std::max(ya, yb)};
    if (r.x1 - r.x0 < 0.03 || r.y1 - r.y0 < 0.03) continue;
    OffLimits o;
    if (o.add(xa, ya, xb, yb) != 1) {
      check(false, "sampled case: rectangle refused");
      continue;
    }
    const double sx = rng.range(-3, 3), sy = rng.range(-3, 3);
    const double ang = rng.range(0, 6.283185307179586), len = rng.u() < 0.05 ? 0 : rng.range(0, 4);
    const double ex = sx + len * std::cos(ang), ey = sy + len * std::sin(ang);
    const double margin = rng.u() < 0.2 ? 0.0 : rng.range(0, 0.5);
    const double dref = ref_seg_rect_sampled(sx, sy, ex, ey, r);
    if (std::fabs(dref - margin) < 0.001) continue;
    ++compared;
    const bool want = dref < margin;
    truths += want;
    check(o.segment_near(sx, sy, ex, ey, margin) == want, "segment_near vs the sampled reference");
  }
  std::printf("segment_near sampled: %d compared, %d true\n", compared, truths);
  check(compared > 15000 && truths > 1000 && truths < 19000, "sampled counts in range", compared, truths);
}

// Random cases at several scales, with several overlapping rectangles, against the convex-search reference.
void test_segment_precise() {
  Rng rng(777);
  int compared = 0, truths = 0, nearcmp = 0;
  const double scales[] = {3, 50, 1000, 5000};
  for (int i = 0; i < 20000; ++i) {
    const double sc = scales[rng.below(4)];
    OffLimits o;
    std::vector<R> rs;
    const int cnt = 1 + rng.below(4);
    for (int k = 0; k < cnt; ++k) {
      const double rc = std::min(sc, 1000.0);
      const double x = q4(rng.range(-rc, rc)), y = q4(rng.range(-rc, rc));
      const double w = rng.range(0.03, 0.4 * rc), h = rng.range(0.03, 0.4 * rc);
      R r{x, y, q4(std::min(1000.0, x + w)), q4(std::min(1000.0, y + h))};
      if (o.add(r.x0, r.y0, r.x1, r.y1) != 0) rs.push_back(r);
    }
    if (rs.empty()) continue;
    double ax = rng.range(-sc, sc), ay = rng.range(-sc, sc);
    double bx = rng.u() < 0.1 ? ax : rng.range(-sc, sc), by = rng.u() < 0.1 ? ay : rng.range(-sc, sc);
    if (rng.u() < 0.05) bx = ax;
    if (rng.u() < 0.05) by = ay;
    const double margin = rng.u() < 0.25 ? 0.0 : rng.range(0, 0.1 * sc);
    LD best = 1e30L, bestp = 1e30L;
    for (const R& r : rs) {
      best = std::min(best, ref_seg_rect(ax, ay, bx, by, r));
      bestp = std::min(bestp, ref_pt_rect(ax, ay, r));
    }
    const LD band = 1e-9L * (1 + sc);
    if (std::fabs(best - margin) > band) {
      ++compared;
      truths += best < margin;
      check(o.segment_near(ax, ay, bx, by, margin) == (best < margin), "segment_near vs the convex-search reference",
            static_cast<double>(best), margin);
      check(o.segment_near(bx, by, ax, ay, margin) == (best < margin), "reversed segment");
    }
    if (std::fabs(bestp - margin) > band) {
      ++nearcmp;
      check(o.near(ax, ay, margin) == (bestp < margin), "near vs the reference", static_cast<double>(bestp), margin);
    }
  }
  std::printf("segment_near precise: %d compared (%d true), near %d compared\n", compared, truths, nearcmp);
  check(compared > 15000 && truths > 2000, "precise counts in range", compared, truths);
}

// Margin 0 on a half-metre grid: touching, grazing, through a corner, along an edge, exactly (integers).
void test_segment_grid() {
  Rng rng(99);
  int touching = 0, n = 0;
  for (int i = 0; i < 60000; ++i) {
    long long v[8];
    for (int k = 0; k < 8; ++k) v[k] = rng.below(9) - 4;  // -4..4, in half metres
    long long x0 = std::min(v[0], v[2]), x1 = std::max(v[0], v[2]), y0 = std::min(v[1], v[3]), y1 = std::max(v[1], v[3]);
    if (x1 == x0 || y1 == y0) continue;
    OffLimits o;
    o.add(x0 * 0.5, y0 * 0.5, x1 * 0.5, y1 * 0.5);
    const bool want = int_touch(v[4], v[5], v[6], v[7], x0, y0, x1, y1);
    ++n;
    touching += want;
    check(o.segment_near(v[4] * 0.5, v[5] * 0.5, v[6] * 0.5, v[7] * 0.5, 0) == want, "grid: touch vs the exact integer test");
  }
  std::printf("segment grid: %d cases, %d touching\n", n, touching);
  check(n > 40000 && touching > 5000 && touching < n - 5000, "grid mix", n, touching);
}

void test_for_each_cell() {
  auto cells = [](const OffRect& r, double cell, std::vector<std::pair<long long, long long>>& out) {
    out.clear();
    const std::size_t n = OffLimits::for_each_cell(r, cell, [&](auto cx, auto cy) {
      out.emplace_back(static_cast<long long>(cx), static_cast<long long>(cy));
    });
    return n;
  };
  std::vector<std::pair<long long, long long>> c;
  typedef std::vector<std::pair<long long, long long>> V;
  {
    const OffRect r{1, 0.10, 0.10, 0.20, 0.15};
    check(cells(r, 0.05, c) == 2 && c == V({{2, 2}, {3, 2}}), "brief case 1: (2,2) (3,2)");
  }
  {
    const OffRect r{1, 0.03, 0.03, 0.07, 0.07};
    check(cells(r, 0.05, c) == 0 && c.empty(), "between centres: 0");
  }
  {
    const OffRect r{1, -0.12, -0.12, -0.01, -0.01};
    check(cells(r, 0.05, c) == 4 && c == V({{-2, -2}, {-1, -2}, {-2, -1}, {-1, -1}}), "negative coordinates");
  }
  const OffRect u{1, 0, 0, 1, 1};
  for (double bad : {0.0, kNaN, 0.0005, 0.000999, -1.0, -0.05, kInf, -kInf, 1e-300})
    check(cells(u, bad, c) == 0 && c.empty(), "bad cell size: 0 calls");
  {
    long long cnt = 0;
    check(OffLimits::for_each_cell(u, 0.001, [&](auto, auto) { ++cnt; }) == 1000000u && cnt == 1000000, "cell 0.001 (the limit) accepted: 1000 x 1000");
  }
  {
    const OffRect r{1, 0, 0, 0.01, 0.002};
    const std::size_t n = cells(r, 0.001, c);  // centres 0.0005 .. 0.0095 (x: 10 of them), y 0.0005, 0.0015 (2)
    check(n == 20 && c.front() == std::make_pair(0LL, 0LL) && c.back() == std::make_pair(9LL, 1LL), "cell 0.001: 10 x 2", n);
  }
  // exact edges (binary fractions, no rounding): centres at 0.125, 0.375, ... for cell 0.25
  {
    const OffRect r{1, 0.125, 0.125, 0.375, 0.375};
    check(cells(r, 0.25, c) == 4 && c == V({{0, 0}, {1, 0}, {0, 1}, {1, 1}}), "edges on centres count (closed)");
    const OffRect r2{1, 0.1250001, 0.125, 0.3749999, 0.375};
    check(cells(r2, 0.25, c) == 0, "just inside the centres: none");
    const OffRect r3{1, -0.375, -0.375, -0.125, -0.125};
    check(cells(r3, 0.25, c) == 4 && c == V({{-2, -2}, {-1, -2}, {-2, -1}, {-1, -1}}), "negative, edges on centres");
    const OffRect r4{1, 0.125, 0.0, 0.125, 5.0};
    check(cells(r4, 0.25, c) == 20 && c.front() == std::make_pair(0LL, 0LL), "zero-width rectangle on a centre column: 20 rows");
  }
  // huge rectangles, count only
  {
    const OffRect r{1, -1000, -1000, 1000, 1000};
    long long cnt = 0, minx = 1 << 30, maxx = -(1 << 30);
    const std::size_t n = OffLimits::for_each_cell(r, 0.5, [&](auto cx, auto cy) {
      ++cnt;
      (void)cy;
      minx = std::min<long long>(minx, cx);
      maxx = std::max<long long>(maxx, cx);
    });
    check(n == 16000000u && static_cast<std::size_t>(cnt) == n && minx == -2000 && maxx == 1999, "2000 x 2000 m at 0.5 m", n);
    long long cnt2 = 0;
    const std::size_t n2 = OffLimits::for_each_cell(r, 2000.0, [&](auto, auto) { ++cnt2; });
    check(n2 == 4 && cnt2 == 4, "a cell of 2000 m: the four centres on the edges", n2);
    check(OffLimits::for_each_cell(r, 1e300, [&](auto, auto) { ++cnt2; }) == 0, "cell 1e300: nothing");
    check(OffLimits::for_each_cell(OffRect{1, 0, 0, 1, 1}, 1e300, [&](auto, auto) { ++cnt2; }) == 0, "cell 1e300, small rectangle");
  }
  // the largest indices: |coordinate| 1000 with cell 0.001 gives 1e6, far inside int
  {
    const OffRect r{1, 999.98, 999.98, 1000, 1000};
    long long mx = 0, my = 0;
    const std::size_t n = OffLimits::for_each_cell(r, 0.001, [&](auto cx, auto cy) {
      mx = std::max<long long>(mx, cx);
      my = std::max<long long>(my, cy);
    });
    check(n >= 361 && n <= 441 && mx == 999999 && my == 999999, "cell 0.001 at +1000", n);
    const OffRect q{1, -1000, -1000, -999.98, -999.98};
    long long lx = 0;
    const std::size_t m = OffLimits::for_each_cell(q, 0.001, [&](auto cx, auto) { lx = std::min<long long>(lx, cx); });
    check(m >= 361 && m <= 441 && lx == -1000000, "cell 0.001 at -1000", m);
  }
  // a rectangle the list could not hold: nothing, and no overflow of the int cell index
  for (const OffRect& bad : {OffRect{1, kNaN, 0, 1, 1}, OffRect{1, 0, 0, kNaN, 1}, OffRect{1, 0, kInf, 1, kInf},
                             OffRect{1, 0, -kInf, 1, 1}, OffRect{1, 0, 0, 1e300, 1}, OffRect{1, -1e300, 0, 1, 1},
                             OffRect{1, 0, 0, 1, 1e12}, OffRect{1, 0, 0, 1000.0001, 1}, OffRect{1, -1000.0001, 0, 1, 1},
                             OffRect{1, 0, 0, DBL_MAX, DBL_MAX}})
    check(cells(bad, 0.001, c) == 0 && c.empty(), "rectangle out of range or non-finite: 0 calls");
  {
    const OffRect inv{1, 1, 0, 0, 1};  // x0 > x1
    check(cells(inv, 0.05, c) == 0, "inverted rectangle: 0");
    const OffRect tiny{1, 0.0, 0.0, 1e-300, 1e-300};
    check(cells(tiny, 0.05, c) == 0, "tiny rectangle at the origin: 0");
  }
  // a callback that takes const references, and an lvalue functor
  {
    int n = 0;
    auto f = [&n](long long, long long) { ++n; };
    OffLimits::for_each_cell(OffRect{1, 0.10, 0.10, 0.20, 0.15}, 0.05, f);
    check(n == 2, "lvalue functor, converting arguments");
  }
  // 200 random rectangles against a brute-force scan of all cells -70..70, same set, same order
  Rng rng(555);
  int nonempty = 0;
  for (int i = 0; i < 200; ++i) {
    const double a = rng.range(-3, 3), b = rng.range(-3, 3), d = rng.range(-3, 3), e = rng.range(-3, 3);
    const OffRect r{1, std::min(a, b), std::min(d, e), std::max(a, b), std::max(d, e)};
    V want;
    for (int cy = -70; cy <= 70; ++cy)
      for (int cx = -70; cx <= 70; ++cx) {
        const double mx = (cx + 0.5) * 0.05, my = (cy + 0.5) * 0.05;
        if (mx >= r.x0 && mx <= r.x1 && my >= r.y0 && my <= r.y1) want.emplace_back(cx, cy);
      }
    const std::size_t n = cells(r, 0.05, c);
    nonempty += !want.empty();
    check(n == want.size() && c == want, "random rectangle against the cell scan", static_cast<double>(n), static_cast<double>(want.size()));
  }
  check(nonempty > 150, "most random rectangles cover a cell", nonempty);
  // other cell sizes against the scan (rectangle within +-3 m)
  for (double cell : {0.01, 0.0625, 0.1, 0.3, 1.0, 2.5}) {
    for (int i = 0; i < 40; ++i) {
      const double a = rng.range(-3, 3), b = rng.range(-3, 3), d = rng.range(-3, 3), e = rng.range(-3, 3);
      const OffRect r{1, std::min(a, b), std::min(d, e), std::max(a, b), std::max(d, e)};
      V want;
      const int lim = static_cast<int>(std::ceil(4 / cell)) + 2;
      for (int cy = -lim; cy <= lim; ++cy)
        for (int cx = -lim; cx <= lim; ++cx) {
          const double mx = (cx + 0.5) * cell, my = (cy + 0.5) * cell;
          if (mx >= r.x0 && mx <= r.x1 && my >= r.y0 && my <= r.y1) want.emplace_back(cx, cy);
        }
      const std::size_t n = cells(r, cell, c);
      check(n == want.size() && c == want, "random rectangle, other cell size");
    }
  }
  // no allocation
  const std::size_t a0 = g_allocs;
  long long cnt = 0;
  OffLimits::for_each_cell(OffRect{1, -2, -2, 2, 2}, 0.05, [&](auto, auto) { ++cnt; });
  check(g_allocs == a0 && cnt > 0, "for_each_cell does not allocate");
}

void test_text_basic() {
  OffLimits e;
  check(e.to_text() == "offlimits 1\n", "empty list text");
  OffLimits o;
  o.add(1, 1, 3, 2);
  o.add(-2.5, 0.25, -1, 4.125);
  check(o.to_text() == "offlimits 1\n1 1.0000 1.0000 3.0000 2.0000\n2 -2.5000 0.2500 -1.0000 4.1250\n", "exact text of two rectangles");
  OffLimits b;
  check(b.from_text(o.to_text()), "round trip loads");
  check(b.size() == 2 && b.at(0).id == 1 && b.at(1).id == 2 && b.at(1).x0 == -2.5 && b.at(1).y1 == 4.125, "round trip same rectangles and ids");
  check(b.revision() == 1, "a successful load counts once");
  check(b.add(7, 7, 8, 8) == 3, "next add returns highest id + 1");
  check(b.to_text() == o.to_text() + "3 7.0000 7.0000 8.0000 8.0000\n", "...and joins the text");
  // ids from the text are kept, even with gaps
  OffLimits g;
  check(g.from_text("offlimits 1\n4 0.0000 0.0000 1.0000 1.0000\n10 2.0000 2.0000 3.0000 3.0000\n") && g.at(0).id == 4 && g.at(1).id == 10 && g.add(5, 5, 6, 6) == 11, "gaps in ids kept");
  // the highest id handed out before beats a smaller one in the text
  OffLimits h;
  for (int i = 1; i <= 9; ++i) h.add(i * 10, 0, i * 10 + 1, 1);
  for (std::uint32_t id = 1; id <= 9; ++id) h.remove(id);
  check(h.size() == 0, "emptied");
  const std::uint64_t rv = h.revision();
  check(h.from_text("offlimits 1\n1 0.0000 0.0000 1.0000 1.0000\n2 2.0000 2.0000 3.0000 3.0000\n"), "loads ids 1 2");
  check(h.revision() == rv + 1, "revision +1 (not reset)");
  check(h.add(5, 5, 6, 6) == 10, "next add returns 10 (9 was handed out)");
  // and a larger one in the text beats the history
  check(h.from_text("offlimits 1\n20 0.0000 0.0000 1.0000 1.0000\n"), "loads id 20");
  check(h.add(5, 5, 6, 6) == 21, "next add returns 21");
  // an empty list replaces the list, counts once, keeps the id history
  const std::uint64_t rv3 = h.revision();
  check(h.from_text("offlimits 1\n") && h.size() == 0 && h.revision() == rv3 + 1, "empty text replaces, counts once");
  OffLimits z;
  check(z.from_text("offlimits 1\n") && z.size() == 0 && z.revision() == 1 && z.add(0, 0, 1, 1) == 1, "empty text into a fresh object");
  // loading replaces
  OffLimits r;
  r.add(0, 0, 1, 1);
  r.add(2, 2, 3, 3);
  check(r.from_text("offlimits 1\n7 5.0000 5.0000 6.0000 6.0000\n") && r.size() == 1 && r.at(0).id == 7, "load replaces the list");
  // the same text twice
  check(r.from_text("offlimits 1\n7 5.0000 5.0000 6.0000 6.0000\n") && r.revision() == 4, "loading the same text counts again");
  // 64 accepted, 65 refused
  std::string t64 = "offlimits 1\n";
  for (int i = 1; i <= 64; ++i) t64 += std::to_string(i) + " " + std::to_string(i) + ".0000 0.0000 " + std::to_string(i) + ".5000 1.0000\n";
  OffLimits s;
  check(s.from_text(t64) && s.size() == 64, "64 rectangles load");
  std::string t65 = t64 + "65 70.0000 0.0000 70.5000 1.0000\n";
  const Snap before = snap(s);
  check(!s.from_text(t65), "65 rectangles refused");
  check(same(snap(s), before), "...nothing changed");
  // no allocation outside to_text / from_text
  OffLimits a;
  const std::size_t a0 = g_allocs;
  a.add(0, 0, 1, 1);
  a.remove(1);
  a.add(0, 0, 1, 1);
  a.undo();
  a.clear();
  check(g_allocs == a0, "add / remove / undo / clear do not allocate");
}

// Accepted spellings, each checked by value.
void test_text_accepted() {
  struct Case {
    const char* text;
    double x0, y0, x1, y1;
    std::uint32_t id;
  };
  const Case cases[] = {
      {"offlimits 1\n1 +1 +2 +3 +4\n", 1, 2, 3, 4, 1},
      {"offlimits 1\n2 1e0 2E0 3e+0 4e-0\n", 1, 2, 3, 4, 2},
      {"offlimits 1\n3 999 0 1e3 1\n", 999, 0, 1000, 1, 3},
      {"offlimits 1\n4 -1e3 -1000 -999 -999\n", -1000, -1000, -999, -999, 4},
      {"offlimits 1\n5 .5 .5 1. 1.\n", 0.5, 0.5, 1, 1, 5},
      {"offlimits 1\n6 0x1p3 0x1.8p0 0x1p4 0x1p2\n", 8, 1.5, 16, 4, 6},
      {"offlimits 1\n7 00.5000 0.5 01.5 1.5\n", 0.5, 0.5, 1.5, 1.5, 7},
      {"offlimits 1\n8 -0.0000 -0 1 1\n", 0, 0, 1, 1, 8},
      {"offlimits 1\n9 1.00004 0 2.00004 1\n", 1, 0, 2, 1, 9},
      {"offlimits 1\n4294967295 0 0 1 1\n", 0, 0, 1, 1, 4294967295u},
      {"offlimits 1\n1 0 0 0.02 0.02\n", 0, 0, 0.02, 0.02, 1},
      {"offlimits 1\n1 0.1 0.1 0.12 0.12\n", 0.1, 0.1, 0.12, 0.12, 1},
  };
  for (const Case& cs : cases) {
    OffLimits o;
    const bool ok = o.from_text(cs.text);
    check(ok && o.size() == 1, cs.text);
    if (ok && o.size() == 1) {
      const OffRect& r = o.at(0);
      check(r.id == cs.id && r.x0 == q4(cs.x0) && r.y0 == q4(cs.y0) && r.x1 == q4(cs.x1) && r.y1 == q4(cs.y1), "accepted spelling: value", r.x0, cs.x0);
    }
  }
}

// Each fault, one by one: false, and the object exactly as before.
void test_text_faults() {
  const std::string H = "offlimits 1\n";
  const std::string A = "1 0.0000 0.0000 1.0000 1.0000\n";
  const std::string B = "2 2.0000 2.0000 3.0000 3.0000\n";
  std::vector<std::string> bad = {
      "",
      "\n",
      "offlimits 1",
      "offlimits 1\r\n",
      "offlimits 1 \n",
      " offlimits 1\n",
      "offlimits  1\n",
      "offlimits 2\n",
      "offlimits 0\n",
      "offlimits 01\n",
      "Offlimits 1\n",
      "offlimits\n",
      "offlimits 1\t\n",
      std::string("offlimits 1\0\n", 13),
      std::string("offlimits 1\n\0", 13),
      H + "\n",
      H + A + "\n",
      H + "\n" + A,
      H + A.substr(0, A.size() - 1),
      H + A + B.substr(0, B.size() - 1),
      H + "1 0.0000 0.0000 1.0000\n",
      H + "1 0.0000 0.0000 1.0000 1.0000 1.0000\n",
      H + "1\n",
      H + " 1 0.0000 0.0000 1.0000 1.0000\n",
      H + "1 0.0000 0.0000 1.0000 1.0000 \n",
      H + "1  0.0000 0.0000 1.0000 1.0000\n",
      H + "1 0.0000 0.0000 1.0000  1.0000\n",
      H + "1\t0.0000 0.0000 1.0000 1.0000\n",
      H + "1 0.0000\t0.0000 1.0000 1.0000\n",
      H + "1 0.0000 0.0000 1.0000 1.0000\r\n",
      H + A.substr(0, A.size() - 1) + "\r\n",
      H + "1 0.0000 0.0000 1.0000 \n",
      H + "1 0.0000 0.0000 1.0000 1.0000\t\n",
      H + "0 0.0000 0.0000 1.0000 1.0000\n",
      H + "-1 0.0000 0.0000 1.0000 1.0000\n",
      H + "+1 0.0000 0.0000 1.0000 1.0000\n",
      H + "01 0.0000 0.0000 1.0000 1.0000\n",
      H + "001 0.0000 0.0000 1.0000 1.0000\n",
      H + "0000000001 0.0000 0.0000 1.0000 1.0000\n",
      H + "4294967296 0.0000 0.0000 1.0000 1.0000\n",
      H + "99999999999999999999 0.0000 0.0000 1.0000 1.0000\n",
      H + "18446744073709551617 0.0000 0.0000 1.0000 1.0000\n",
      H + "1.0 0.0000 0.0000 1.0000 1.0000\n",
      H + "0x1 0.0000 0.0000 1.0000 1.0000\n",
      H + "1e0 0.0000 0.0000 1.0000 1.0000\n",
      H + "a 0.0000 0.0000 1.0000 1.0000\n",
      H + "1a 0.0000 0.0000 1.0000 1.0000\n",
      H + " 0.0000 0.0000 1.0000 1.0000\n",
      H + A + A,
      H + B + A,
      H + "5 0.0000 0.0000 1.0000 1.0000\n5 2.0000 2.0000 3.0000 3.0000\n",
      H + "5 0.0000 0.0000 1.0000 1.0000\n4 2.0000 2.0000 3.0000 3.0000\n",
      H + A + B + "2 5.0000 5.0000 6.0000 6.0000\n",
      H + A + B + "1 5.0000 5.0000 6.0000 6.0000\n",
      H + "2 0.0000 0.0000 1.0000 1.0000\n1 2.0000 2.0000 3.0000 3.0000\n",
      H + "1 nan 0.0000 1.0000 1.0000\n",
      H + "1 0.0000 NaN 1.0000 1.0000\n",
      H + "1 0.0000 0.0000 inf 1.0000\n",
      H + "1 0.0000 0.0000 1.0000 -inf\n",
      H + "1 0.0000 0.0000 infinity 1.0000\n",
      H + "1 -nan 0.0000 1.0000 1.0000\n",
      H + "1 nan(0x1) 0.0000 1.0000 1.0000\n",
      H + "1 1e999 0.0000 1.0000 1.0000\n",
      H + "1 0.0000 0.0000 -1e999 1.0000\n",
      H + "1 1e-999 0.0000 1.0000 1.0000\n",
      H + "1 0.0000 4.9e-324 1.0000 1.0000\n",
      H + "1 0x 0.0000 1.0000 1.0000\n",
      H + "1 0.0000 0.0000 1.0000x 1.0000\n",
      H + "1 0.0000 0.0000 1.0000 1.0000x\n",
      H + "1 0,5 0.0000 1.0000 1.0000\n",
      H + "1 --1 0.0000 1.0000 1.0000\n",
      H + "1 + 0.0000 1.0000 1.0000\n",
      H + "1 . 0.0000 1.0000 1.0000\n",
      H + "1 1e 0.0000 1.0000 1.0000\n",
      H + "1 1e+ 0.0000 1.0000 1.0000\n",
      H + "1 0x1p 0.0000 1.0000 1.0000\n",
      H + "1 \t1 0.0000 1.0000 2.0000\n",
      H + "1 \v1 0.0000 1.0000 2.0000\n",
      H + "1 \f1 0.0000 1.0000 2.0000\n",
      H + "1 \r1 0.0000 1.0000 2.0000\n",
      H + "1 0.0000 0.0000 1.0000 1.0000\r\n2 2.0000 2.0000 3.0000 3.0000\r\n",
      H + std::string("1 0.0000 0.0\0" "000 1.0000 1.0000\n", 31),
      H + std::string("1\0 0.0000 0.0000 1.0000 1.0000\n", 31),
      H + std::string("1 0.0000 0.0000 1.0000 1.0000\0\n", 31),
      H + std::string("1 0.0000 0.0000 1.0000 1.0\0" "000\n", 31),
      H + "1 2.0000 0.0000 1.0000 1.0000\n",
      H + "1 0.0000 2.0000 1.0000 1.0000\n",
      H + "1 1.0000 1.0000 0.0000 0.0000\n",
      H + "1 0.0000 0.0000 0.0000 1.0000\n",
      H + "1 0.0000 0.0000 1.0000 0.0000\n",
      H + "1 0.0000 0.0000 0.0199 1.0000\n",
      H + "1 0.0000 0.0000 1.0000 0.0199\n",
      H + "1 0.0000 0.0000 0.0100 0.0100\n",
      H + "1 0.1 0.1 0.1198 0.12\n",
      H + "1 0.0000 0.0000 1000.0001 1.0000\n",
      H + "1 0.0000 0.0000 1.0000 1000.0001\n",
      H + "1 -1000.0001 0.0000 1.0000 1.0000\n",
      H + "1 0.0000 -1000.0001 1.0000 1.0000\n",
      H + "1 0.0000 0.0000 1e4 1.0000\n",
      H + "1 -1e30 0.0000 1.0000 1.0000\n",
      H + "1 0.0000 0.0000 1.7e308 1.0000\n",
      H + "1 999.9999 0.0000 1000.0001 1.0000\n",
      H + "1 -1000 0 1000 1\n2 -1000 5 1001 6\n",
      "1 0.0000 0.0000 1.0000 1.0000\n",
      "offlimits 1\n" + A + "offlimits 1\n",
  };
  // 65 rectangles
  std::string t65 = H;
  for (int i = 1; i <= 65; ++i) t65 += std::to_string(i) + " " + std::to_string(i) + ".0000 0.0000 " + std::to_string(i) + ".5000 1.0000\n";
  bad.push_back(t65);
  std::string t1000 = H;
  for (int i = 1; i <= 1000; ++i) t1000 += std::to_string(i) + " 0.0000 0.0000 1.0000 1.0000\n";
  bad.push_back(t1000);
  // a valid text with one fault at the very end (the first rectangles must not leak in)
  bad.push_back(H + A + B + "3 4.0000 4.0000 5.0000 5.0000\n4 6.0000 6.0000 7.0000 nan\n");
  bad.push_back(H + A + B + "3 4.0000 4.0000 5.0000 5.0000\n4 6.0000 6.0000 7.0000 7.0000");

  OffLimits o = base_list();
  const Snap before = snap(o);
  check(before.n == 2 && before.probe == 10 && before.rev == 9 + 7, "base list state");
  int i = 0;
  for (const std::string& t : bad) {
    OffLimits copy = o;
    const bool ok = copy.from_text(t);
    check(!ok, "fault refused");
    if (ok) std::fprintf(stderr, "  accepted fault #%d: <%s>\n", i, t.c_str());
    check(same(snap(copy), before), "fault left the object exactly as before");
    if (!same(snap(copy), before)) std::fprintf(stderr, "  changed by fault #%d\n", i);
    ++i;
  }
  // the same on a fresh, a full and an exhausted object
  OffLimits fresh;
  OffLimits full;
  for (int k = 0; k < 64; ++k) full.add(k, 0, k + 0.5, 1);
  OffLimits top;
  top.from_text("offlimits 1\n4294967295 0 0 1 1\n");
  for (OffLimits* p : {&fresh, &full, &top}) {
    const Snap s = snap(*p);
    for (const std::string& t : bad) {
      check(!p->from_text(t), "fault refused (other object)");
      check(same(snap(*p), s), "unchanged (other object)");
    }
  }
}

// Mutations of valid texts against the reference parser: same verdict, same rectangles, same next id and revision.
void test_text_fuzz() {
  Rng rng(31337);
  const std::string alphabet = std::string(" \t\r\n0123456789+-.eExXpPnaif") + std::string(1, '\0') + "Ab,";
  const std::string seeds[] = {
      "offlimits 1\n1 1.0000 1.0000 3.0000 2.0000\n2 -2.5000 0.2500 -1.0000 4.1250\n3 10.0000 10.0000 20.0000 20.5000\n",
      "offlimits 1\n7 0.0000 0.0000 0.0200 0.0200\n",
      "offlimits 1\n",
      "offlimits 1\n4294967294 -1000.0000 -1000.0000 1000.0000 1000.0000\n",
  };
  OffLimits o;
  std::uint64_t ever = 0;
  int accepted = 0, refused = 0;
  for (int it = 0; it < 40000; ++it) {
    if (it % 40 == 0) {
      o = OffLimits();
      ever = 0;
      const int pre = rng.below(4);
      for (int k = 0; k < pre; ++k) {
        o.add(100 + k * 3, 0, 101 + k * 3, 1);
        ++ever;
      }
    }
    std::string t = seeds[rng.below(4)];
    const int muts = rng.below(4);
    for (int m = 0; m < muts && !t.empty(); ++m) {
      const std::size_t pos = static_cast<std::size_t>(rng.below(static_cast<int>(t.size())));
      switch (rng.below(5)) {
        case 0: t[pos] = alphabet[static_cast<std::size_t>(rng.below(static_cast<int>(alphabet.size())))]; break;
        case 1: t.erase(pos, 1); break;
        case 2: t.insert(pos, 1, alphabet[static_cast<std::size_t>(rng.below(static_cast<int>(alphabet.size())))]); break;
        case 3: {  // duplicate the line around pos
          const std::size_t b = t.rfind('\n', pos);
          const std::size_t start = b == std::string::npos ? 0 : b + 1;
          const std::size_t e = t.find('\n', start);
          if (e != std::string::npos) t.insert(e + 1, t.substr(start, e - start + 1));
          break;
        }
        default: t.resize(pos); break;  // cut
      }
    }
    std::vector<PR> want;
    const bool wok = ref_parse(t, want);
    const Snap before = snap(o);
    const bool got = o.from_text(t);
    if (got != wok) {
      std::string esc;
      for (char ch : t) {
        char b[8];
        std::snprintf(b, sizeof b, (ch >= 32 && ch < 127) ? "%c" : "\\x%02x", static_cast<unsigned char>(ch));
        esc += b;
      }
      check(false, "fuzz: verdict differs from the reference parser", got, wok);
      if (failures < 30) std::fprintf(stderr, "  text: <%s>\n", esc.c_str());
      o = OffLimits();
      ever = 0;
      continue;
    }
    check(true, "fuzz verdict");
    const Snap after = snap(o);
    if (!got) {
      ++refused;
      check(same(before, after), "fuzz: refused text changed the object");
    } else {
      ++accepted;
      check(after.n == want.size(), "fuzz: size");
      for (std::size_t k = 0; k < std::min<std::size_t>(after.n, want.size()); ++k)
        check(after.r[k].id == want[k].id && after.r[k].x0 == want[k].x0 && after.r[k].y0 == want[k].y0 &&
                  after.r[k].x1 == want[k].x1 && after.r[k].y1 == want[k].y1,
              "fuzz: rectangle");
      check(after.rev == before.rev + 1, "fuzz: revision +1");
      if (!want.empty()) ever = std::max<std::uint64_t>(ever, want.back().id);
      const std::uint32_t expect = ever + 1 > 4294967295ull ? 0u : static_cast<std::uint32_t>(ever + 1);
      check(after.probe == expect, "fuzz: next id", after.probe, expect);
    }
  }
  std::printf("text fuzz: %d accepted, %d refused\n", accepted, refused);
  check(accepted > 2000 && refused > 2000, "fuzz mix", accepted, refused);
}

// Locale: a decimal comma must not change what the text means (to_text writes points, from_text reads points).
void test_locale_independent() {
  const char* loc = nullptr;
  for (const char* name : {"de_DE.utf8", "de_DE.UTF-8", "fr_FR.utf8", "fr_FR.UTF-8"})
    if (std::setlocale(LC_NUMERIC, name)) {
      loc = name;
      break;
    }
  std::printf("locale test with %s\n", loc ? loc : "the C locale (no comma locale installed)");
  OffLimits o;
  o.add(1.25, 0.5, 3.75, 2.5);
  const std::string t = o.to_text();
  check(t == "offlimits 1\n1 1.2500 0.5000 3.7500 2.5000\n", "text has decimal points under a comma locale");
  OffLimits b;
  check(b.from_text(t) && b.at(0).x0 == 1.25 && b.at(0).y1 == 2.5, "reads decimal points under a comma locale");
  check(b.from_text("offlimits 1\n1 0.5 0.5 1,5 1.5\n") == false, "a comma is not a decimal point");
  std::setlocale(LC_NUMERIC, "C");
}

}  // namespace

int main() {
  test_add_remove();
  std::printf("ok add / remove / undo / clear / revision / quantising\n");
  test_ids_at_the_top();
  std::printf("ok ids at the top of the range\n");
  test_near();
  std::printf("ok near\n");
  test_segment_hand();
  std::printf("ok segment_near, hand cases and extremes\n");
  test_segment_sampled();
  std::printf("ok segment_near against the sampled reference\n");
  test_segment_precise();
  std::printf("ok segment_near against the convex-search reference\n");
  test_segment_grid();
  std::printf("ok segment_near on the half-metre grid\n");
  test_for_each_cell();
  std::printf("ok for_each_cell\n");
  test_text_basic();
  std::printf("ok text, basic\n");
  test_text_accepted();
  std::printf("ok text, accepted spellings\n");
  test_text_faults();
  std::printf("ok text, faults\n");
  test_text_fuzz();
  std::printf("ok text, fuzz against the reference parser\n");
  test_locale_independent();
  std::printf("ok locale\n");
  if (failures) {
    std::fprintf(stderr, "test_off_limits_accept: %d of %d checks FAILED\n", failures, checks);
    return 1;
  }
  std::printf("test_off_limits_accept: all %d checks passed\n", checks);
  return 0;
}
