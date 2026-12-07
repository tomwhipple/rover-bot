// Acceptance test of pi/slam/places.hpp, written from the specification alone (the brief of the unit) before the
// unit's own test or header was read: its own name rules, its own text parser, a std::vector model of the list, the
// brief's hand cases, random operation sequences and mutated texts with fixed seeds, extreme and non-finite input
// under the sanitizers, an allocation counter, and a run under a comma locale when one is installed.
// Plain main, no framework.
//
// Where the brief is silent or its literal reading would lose data, this test pins the safe reading (the same ones
// the header's comment lists):
//   * at(i) with i >= size() returns an entry with id 0 (it never reads outside the list).
//   * x and y are stored as given or rounded to the printed 0.0001 m: the test allows 5e-5 m. A saved list must
//     load again whatever was stored.
//   * from_text accepts what strtod reads entirely and finitely ("1e3", ".5", "5.", hex floats), refuses "+1", a
//     number led by white space, "inf" / "nan" and any NUL inside a field.
//   * add() returns 0 and changes nothing when the next id would not fit in 32 bits.
//   * from_text on a number strtod reads with ERANGE (underflow) is not pinned: the test never feeds one.
#include <algorithm>
#include <cerrno>
#include <cfloat>
#include <clocale>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <limits>
#include <new>
#include <string>
#include <vector>

#include "places.hpp"

// Counts every allocation, so the test can prove that the calls that must not allocate do not.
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

using rover::slam::Place;
using rover::slam::Places;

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
const double kPi = 3.14159265358979323846;
const std::uint32_t kMaxId = 4294967295u;

struct Rng {
  std::uint64_t s;
  explicit Rng(std::uint64_t seed) : s(seed) {}
  std::uint64_t next() {  // splitmix64
    std::uint64_t z = (s += 0x9E3779B97F4A7C15ull);
    z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ull;
    z = (z ^ (z >> 27)) * 0x94D049BB133111EBull;
    return z ^ (z >> 31);
  }
  double u() { return static_cast<double>(next() >> 11) * (1.0 / 9007199254740992.0); }
  int below(int n) { return static_cast<int>(next() % static_cast<std::uint64_t>(n)); }
};

// A name in a buffer of exactly its length: no 0 after it, so a read past the end is caught by the sanitizer.
struct Buf {
  std::vector<char> v;
  explicit Buf(const std::string& s) : v(s.begin(), s.end()) {}
  const char* p() const { return v.empty() ? "" : v.data(); }
  std::size_t n() const { return v.size(); }
};
std::uint32_t padd(Places& p, const std::string& s, double x, double y, bool hh, double h) {
  Buf b(s);
  return p.add(b.p(), b.n(), x, y, hh, h);
}
bool prename(Places& p, std::uint32_t id, const std::string& s) {
  Buf b(s);
  return p.rename(id, b.p(), b.n());
}
const Place* pfind(const Places& p, const std::string& s) {
  Buf b(s);
  return p.find(b.p(), b.n());
}

// ---- the reference: name rules, wrap, the list, the text parser, all typed from the brief ----------------------
bool ref_valid(const std::string& s) {
  if (s.empty() || s.size() > 32) return false;
  for (std::size_t i = 0; i < s.size(); ++i) {
    const unsigned c = static_cast<unsigned char>(s[i]);
    if (c < 0x20 || c > 0x7E) return false;
    if (c == 0x20 && (i == 0 || i + 1 == s.size() || s[i - 1] == ' ')) return false;
  }
  return true;
}
std::string fold(std::string s) {
  for (char& c : s)
    if (c >= 'A' && c <= 'Z') c = static_cast<char>(c + 32);
  return s;
}
bool ref_same(const std::string& a, const std::string& b) { return fold(a) == fold(b); }
double ref_wrap(double h) {
  double w = std::remainder(h, 2 * kPi);
  if (w <= -kPi) w = kPi;
  return w;
}

struct RP {
  std::uint32_t id;
  double x, y, h;
  bool hh;
  std::string name;
};

struct Ref {
  std::vector<RP> v;
  std::uint64_t hi = 0;   // the highest id ever handed out or loaded
  std::uint64_t rev = 0;
  static bool coord_ok(double c) { return std::isfinite(c) && std::fabs(c) <= 1000.0; }
  static bool head_ok(bool hh, double h) { return !hh || (std::isfinite(h) && std::fabs(h) <= 1000.0); }
  int idx(std::uint32_t id) const {
    for (std::size_t i = 0; i < v.size(); ++i)
      if (v[i].id == id) return static_cast<int>(i);
    return -1;
  }
  int by_name(const std::string& n) const {
    for (std::size_t i = 0; i < v.size(); ++i)
      if (ref_same(v[i].name, n)) return static_cast<int>(i);
    return -1;
  }
  std::uint32_t add(const std::string& n, double x, double y, bool hh, double h) {
    if (v.size() >= 64 || !ref_valid(n) || by_name(n) >= 0 || !coord_ok(x) || !coord_ok(y) || !head_ok(hh, h)) return 0;
    if (hi + 1 > kMaxId) return 0;
    ++hi;
    ++rev;
    v.push_back({static_cast<std::uint32_t>(hi), x, y, hh ? ref_wrap(h) : 0.0, hh, n});
    return static_cast<std::uint32_t>(hi);
  }
  bool rename(std::uint32_t id, const std::string& n) {
    const int i = idx(id);
    if (i < 0 || !ref_valid(n)) return false;
    const int o = by_name(n);
    if (o >= 0 && o != i) return false;
    v[static_cast<std::size_t>(i)].name = n;
    ++rev;
    return true;
  }
  bool move(std::uint32_t id, double x, double y, bool hh, double h) {
    const int i = idx(id);
    if (i < 0 || !coord_ok(x) || !coord_ok(y) || !head_ok(hh, h)) return false;
    RP& r = v[static_cast<std::size_t>(i)];
    r.x = x;
    r.y = y;
    r.hh = hh;
    r.h = hh ? ref_wrap(h) : 0.0;
    ++rev;
    return true;
  }
  bool remove(std::uint32_t id) {
    const int i = idx(id);
    if (i < 0) return false;
    v.erase(v.begin() + i);
    ++rev;
    return true;
  }
  void clear() {
    if (!v.empty()) ++rev;
    v.clear();
  }
  std::uint32_t probe_id() const {  // what the next add of a fresh name returns
    if (v.size() >= 64 || hi + 1 > kMaxId) return 0;
    return static_cast<std::uint32_t>(hi + 1);
  }
  int nearest(double x, double y, double max_m) const {  // index, -1 none
    if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(max_m) || max_m < 0) return -1;
    int best = -1;
    long double bd = 0;
    for (std::size_t i = 0; i < v.size(); ++i) {
      const long double dx = static_cast<long double>(x) - v[i].x, dy = static_cast<long double>(y) - v[i].y;
      const long double d = std::sqrt(dx * dx + dy * dy);
      if (d <= static_cast<long double>(max_m) && (best < 0 || d < bd)) {
        best = static_cast<int>(i);
        bd = d;
      }
    }
    return best;
  }
  std::string text() const {
    std::string t = "places 1\n";
    char b[64];
    for (const RP& r : v) {
      std::snprintf(b, sizeof b, "%u %.4f %.4f ", static_cast<unsigned>(r.id), r.x, r.y);
      t += b;
      if (r.hh) {
        std::snprintf(b, sizeof b, "%.5f", r.h);
        t += b;
      } else {
        t += "-";
      }
      t += " " + r.name + "\n";
    }
    return t;
  }
};

bool ref_num(const std::string& f, double& out, bool& amb) {
  if (f.empty()) return false;
  const char c = f[0];
  if (!((c >= '0' && c <= '9') || c == '-' || c == '.')) return false;
  errno = 0;
  char* end = nullptr;
  const double d = std::strtod(f.c_str(), &end);
  if (end != f.c_str() + f.size()) return false;
  if (errno == ERANGE) amb = true;
  if (!std::isfinite(d)) return false;
  out = d;
  return true;
}

// The brief's from_text, as a pure function: false on any fault. `amb`: the text holds a number the brief's
// "strtod consumes entirely" leaves open (ERANGE): the caller skips the case.
bool ref_parse(const std::string& t, std::vector<RP>& out, bool& amb) {
  out.clear();
  if (t.compare(0, 9, "places 1\n") != 0) return false;
  std::size_t pos = 9;
  std::uint64_t last = 0;
  while (pos < t.size()) {
    const std::size_t nl = t.find('\n', pos);
    if (nl == std::string::npos) return false;
    const std::string line = t.substr(pos, nl - pos);
    pos = nl + 1;
    if (line.empty() || line.find('\r') != std::string::npos) return false;
    if (out.size() >= 64) return false;
    std::string f[4];
    std::size_t p = 0;
    for (int k = 0; k < 4; ++k) {
      const std::size_t sp = line.find(' ', p);
      if (sp == std::string::npos) return false;
      f[k] = line.substr(p, sp - p);
      if (f[k].empty()) return false;
      p = sp + 1;
    }
    const std::string name = line.substr(p);
    if (f[0].size() > 10 || f[0][0] == '0') return false;
    std::uint64_t id = 0;
    for (char c : f[0]) {
      if (c < '0' || c > '9') return false;
      id = id * 10 + static_cast<unsigned>(c - '0');
    }
    if (id < 1 || id > kMaxId || id <= last) return false;
    double x = 0, y = 0, h = 0;
    bool hh = false;
    if (!ref_num(f[1], x, amb) || !ref_num(f[2], y, amb)) return false;
    if (f[3] != "-") {
      if (!ref_num(f[3], h, amb)) return false;
      hh = true;
    }
    if (!Ref::coord_ok(x) || !Ref::coord_ok(y) || !Ref::head_ok(hh, h)) return false;
    if (!ref_valid(name)) return false;
    for (const RP& o : out)
      if (ref_same(o.name, name)) return false;
    last = id;
    out.push_back({static_cast<std::uint32_t>(id), x, y, hh ? ref_wrap(h) : 0.0, hh, name});
  }
  return true;
}

// ---- comparing the object with the reference ------------------------------------------------------------------
bool same_list(const Places& p, const Ref& r, const char* what) {
  const int f0 = failures;
  check(p.size() == r.v.size(), what, static_cast<double>(p.size()), static_cast<double>(r.v.size()));
  check(p.revision() == r.rev, "revision", static_cast<double>(p.revision()), static_cast<double>(r.rev));
  if (p.size() == r.v.size()) {
    for (std::size_t i = 0; i < r.v.size(); ++i) {
      const Place& a = p.at(i);
      const RP& b = r.v[i];
      const bool ok = a.id == b.id && std::fabs(a.x - b.x) <= 5e-5 && std::fabs(a.y - b.y) <= 5e-5 &&
                      a.has_heading == b.hh && std::fabs(a.heading - b.h) <= 1e-12 && a.name == b.name &&
                      std::strlen(a.name) == b.name.size() && a.name[32] == 0;
      check(ok, "place fields", a.id, b.id);
      const Place* q = p.by_id(b.id);
      check(q == &a, "by_id is at()");
      const Place* g = pfind(p, b.name);
      check(g == &a, "find by name");
      std::string sw = b.name;
      for (char& c : sw) c = (c >= 'a' && c <= 'z') ? static_cast<char>(c - 32) : (c >= 'A' && c <= 'Z') ? static_cast<char>(c + 32) : c;
      check(pfind(p, sw) == &a, "find in the other case");
      if (i > 0) check(p.at(i - 1).id < a.id, "increasing ids");
    }
  }
  Places q = p;  // the id the next add would take
  const std::uint32_t got = padd(q, "~probe~", 0, 0, false, 0);
  check(got == r.probe_id(), "next id", got, r.probe_id());
  return failures == f0;
}

std::string two_text() { return "places 1\n1 1.5000 -2.2500 0.50000 dock\n2 0.0000 3.0000 - kitchen door\n"; }

// ---- hand cases from the brief ---------------------------------------------------------------------------------
void test_names() {
  auto vn = [](const std::string& s) { Buf b(s); return Places::valid_name(b.p(), b.n()); };
  check(vn("dock") && vn("kitchen door") && vn(std::string(32, 'x')), "valid names");
  check(!vn("") && !vn(std::string(33, 'x')) && !vn(" dock") && !vn("dock ") && !vn("a  b") && !vn("a\tb") &&
            !vn("a\x7F" "b") && !vn("a\x80" "b"),
        "invalid names");
  check(!Places::valid_name(nullptr, 0) && !Places::valid_name(nullptr, 4), "null name invalid");
  const char little[3] = {'a', 'b', 'c'};
  check(!Places::valid_name(little, static_cast<std::size_t>(-1)) && !Places::valid_name(little, 33) &&
            !Places::valid_name(little, 1u << 31),
        "huge length refused without reading");
  check(Places::valid_name(little, 3), "not 0-terminated name valid");
  for (int c = 0; c < 256; ++c) {  // every byte, alone and between letters
    const char ch = static_cast<char>(c);
    const char a[3] = {'a', ch, 'b'};
    const bool pr = c >= 0x21 && c <= 0x7E;
    check(Places::valid_name(&ch, 1) == pr, "single byte validity", c, pr);
    check(Places::valid_name(a, 3) == (pr || c == 0x20), "byte between letters", c, pr);
  }
  auto sn = [](const std::string& a, const std::string& b) {
    Buf x(a), y(b);
    return Places::same_name(x.p(), x.n(), y.p(), y.n());
  };
  check(sn("Dock", "dOCK") && !sn("dock", "dock ") && !sn("a-b", "a_b") && !sn("ab", "abc"), "same_name hand");
  for (int a = 0; a < 256; ++a)
    for (int b = 0; b < 256; ++b) {
      const char ca = static_cast<char>(a), cb = static_cast<char>(b);
      auto f = [](int c) { return (c >= 'A' && c <= 'Z') ? c + 32 : c; };
      if (Places::same_name(&ca, 1, &cb, 1) != (f(a) == f(b))) check(false, "same_name per byte pair", a, b);
    }
  check(sn(std::string("a\0b", 3), std::string("A\0B", 3)) && !sn(std::string("a\0b", 3), std::string("a\0c", 3)),
        "same_name with an embedded 0");
  check(!sn("\xC1", "\xE1") && sn("\xE1", "\xE1") && !sn("[", "{") && !sn("@", "`"), "no folding beyond A-Z");
}

void test_add_hand() {
  Places p;
  check(p.size() == 0 && p.revision() == 0, "starts empty");
  check(padd(p, "dock", 0, 0, false, 0) == 1, "first id 1");
  check(padd(p, "Kitchen Door", 1, 2, true, 0) == 2, "second id 2");
  check(padd(p, "a", -1, -2, false, 0) == 3, "third id 3");
  check(p.revision() == 3, "revision 3");
  check(padd(p, "DOCK", 5, 5, false, 0) == 0 && p.size() == 3 && p.revision() == 3, "duplicate in another case refused");
  check(padd(p, "q", 1000, -1000, false, 0) == 4, "x = 1000 accepted");
  check(padd(p, "r", 1000.0001, 0, false, 0) == 0 && padd(p, "r", 0, -1000.0001, false, 0) == 0, "1000.0001 refused");
  check(padd(p, "r", kNaN, 0, false, 0) == 0 && padd(p, "r", 0, kNaN, false, 0) == 0 && padd(p, "r", kInf, 0, false, 0) == 0 &&
            padd(p, "r", 0, -kInf, false, 0) == 0 && padd(p, "r", 1e308, 0, false, 0) == 0,
        "non-finite and huge coordinates refused");
  check(p.size() == 4 && p.revision() == 4, "failed adds change nothing");
  check(padd(p, "n1", 0, 0, false, kNaN) == 5 && p.by_id(5)->heading == 0 && !p.by_id(5)->has_heading, "no heading: NaN accepted, 0 stored");
  check(padd(p, "n2", 0, 0, false, 7.0) == 6 && p.by_id(6)->heading == 0, "no heading: 7 stored as 0");
  struct H { double in, want; } hs[] = {{0, 0}, {kPi, kPi}, {-kPi, kPi}, {3 * kPi, kPi}, {4, 4 - 2 * kPi}, {-4, 2 * kPi - 4},
                                        {1000, ref_wrap(1000)}, {-1000, ref_wrap(-1000)}, {2 * kPi, 0}, {-2 * kPi, 0}};
  int n = 0;
  for (const H& h : hs) {
    const std::uint32_t id = padd(p, "h" + std::to_string(n++), 0, 0, true, h.in);
    check(id != 0 && p.by_id(id)->has_heading && std::fabs(p.by_id(id)->heading - h.want) <= 1e-12 &&
              p.by_id(id)->heading > -kPi && p.by_id(id)->heading <= kPi,
          "heading wrap", id ? p.by_id(id)->heading : 99, h.want);
  }
  check(padd(p, "bad", 0, 0, true, kNaN) == 0 && padd(p, "bad", 0, 0, true, kInf) == 0 && padd(p, "bad", 0, 0, true, 1000.0001) == 0 &&
            padd(p, "bad", 0, 0, true, -1e308) == 0,
        "bad headings refused when used");
  check(p.add(nullptr, 3, 0, 0, false, 0) == 0 && p.add(nullptr, 0, 0, 0, false, 0) == 0, "null name refused");
  check(padd(p, "", 0, 0, false, 0) == 0 && padd(p, "caf\xC3\xA9", 0, 0, false, 0) == 0 && padd(p, "a\x80", 0, 0, false, 0) == 0 &&
            padd(p, "a b ", 0, 0, false, 0) == 0 && padd(p, std::string("a\0b", 3), 0, 0, false, 0) == 0 &&
            padd(p, std::string(33, 'z'), 0, 0, false, 0) == 0,
        "invalid names refused by add");
  const std::string n32(32, 'z');
  const std::uint32_t id32 = padd(p, n32, 0, 0, false, 0);
  check(id32 != 0 && std::strlen(p.by_id(id32)->name) == 32 && p.by_id(id32)->name[32] == 0, "32-byte name stored with its 0");
  // the 65th
  Places f;
  for (int i = 0; i < 64; ++i) check(padd(f, "p" + std::to_string(i), i, 0, false, 0) == static_cast<std::uint32_t>(i + 1), "fill");
  check(padd(f, "one more", 0, 0, false, 0) == 0 && f.size() == 64 && f.revision() == 64, "65th refused, nothing changed");
  check(!prename(f, 65, "x") && f.remove(64) && padd(f, "one more", 0, 0, false, 0) == 65, "id 65 after removing 64");
}

void test_rename_move_remove() {
  Places p;
  padd(p, "dock", 1, 1, false, 0);       // 1
  padd(p, "kitchen", 2, 2, true, 1);     // 2
  padd(p, "garage", 3, 3, false, 0);     // 3
  padd(p, "hall", 4, 4, false, 0);       // 4
  std::uint64_t rv = p.revision();
  check(prename(p, 1, "DOCK") && std::strcmp(p.by_id(1)->name, "DOCK") == 0 && p.revision() == ++rv, "rename to own name, other case");
  check(prename(p, 1, "DOCK") && p.revision() == ++rv, "rename to identical bytes counts");
  check(!prename(p, 1, "Garage") && !prename(p, 1, "hALL") && p.revision() == rv && std::strcmp(p.by_id(1)->name, "DOCK") == 0, "rename to another's name refused");
  check(!prename(p, 9, "zzz") && !prename(p, 0, "zzz") && !prename(p, 1, "") && !prename(p, 1, " x") && !prename(p, 1, "a\x80") && p.revision() == rv, "rename refusals");
  check(!p.rename(1, nullptr, 2) && p.revision() == rv, "rename with null refused");
  check(prename(p, 3, "carport") && pfind(p, "garage") == nullptr && pfind(p, "CARPORT") == p.by_id(3) && p.revision() == ++rv, "rename to a new name");
  check(p.move(2, -5, 6, false, 99) && p.by_id(2)->x == -5 && p.by_id(2)->y == 6 && !p.by_id(2)->has_heading && p.by_id(2)->heading == 0 && p.revision() == ++rv, "move drops the heading");
  check(p.move(2, -5, 6, false, kNaN) && p.revision() == ++rv, "move to identical values counts, NaN heading unused");
  check(p.move(2, 1, 1, true, 3 * kPi) && p.by_id(2)->has_heading && std::fabs(p.by_id(2)->heading - kPi) <= 1e-12 && p.revision() == ++rv, "move with heading wraps");
  check(!p.move(2, kNaN, 0, false, 0) && !p.move(2, 0, 1001, false, 0) && !p.move(2, 0, 0, true, kInf) && !p.move(2, 0, 0, true, 1001) && !p.move(77, 0, 0, false, 0) &&
            p.by_id(2)->x == 1 && p.revision() == rv,
        "move refusals");
  check(p.remove(2) && p.size() == 3 && p.at(0).id == 1 && p.at(1).id == 3 && p.at(2).id == 4 && p.revision() == ++rv, "remove in the middle keeps the order");
  check(!p.remove(2) && !p.remove(0) && p.revision() == rv, "remove refusals");
  check(padd(p, "again", 0, 0, false, 0) == 5, "ids not reused after remove");
  ++rv;
  check(p.size() == 4 && p.at(2).id == 4 && p.at(3).id == 5, "order after add");
  p.clear();
  check(p.size() == 0 && p.revision() == ++rv, "clear counts when it changed the list");
  p.clear();
  check(p.revision() == rv, "clear of an empty list does not count");
  check(padd(p, "dock", 0, 0, false, 0) == 6, "ids not reused after clear");
  check(p.by_id(0) == nullptr && p.by_id(1) == nullptr && p.by_id(6) != nullptr, "by_id");
  check(pfind(p, "DoCk") == p.by_id(6) && pfind(p, "") == nullptr && pfind(p, " dock") == nullptr && p.find(nullptr, 4) == nullptr &&
            pfind(p, std::string(40, 'a')) == nullptr,
        "find");
  const char* big = "dock";
  check(p.find(big, static_cast<std::size_t>(-1)) == nullptr, "find with a huge length");
  check(p.at(1).id == 0 && p.at(100).id == 0 && p.at(static_cast<std::size_t>(-1)).id == 0, "at out of range: id 0");
}

void test_nearest_hand() {
  Places p;
  padd(p, "a", 0, 0, false, 0);   // 1
  padd(p, "b", 4, 0, false, 0);   // 2
  padd(p, "c", 2, 3, false, 0);   // 3
  check(p.nearest(2, 0, 10)->id == 1, "exact tie: the lower id");
  check(p.nearest(3, 0, 10)->id == 2, "nearer one");
  check(p.nearest(2, 0, 2) != nullptr && p.nearest(2, 0, 2)->id == 1, "max_m equal to the distance: inside");
  check(p.nearest(2, 0, 1.9999999) == nullptr, "max_m just under: none");
  check(p.nearest(2, 0, 2.0000001) != nullptr, "max_m just over: found");
  check(p.nearest(0, 0, 0)->id == 1 && p.nearest(0.5, 0, 0) == nullptr, "max_m = 0");
  check(p.nearest(0, 0, kNaN) == nullptr && p.nearest(0, 0, -0.5) == nullptr && p.nearest(kNaN, 0, 5) == nullptr &&
            p.nearest(0, kInf, 5) == nullptr && p.nearest(0, 0, kInf) == nullptr,
        "NaN, negative, infinite refused");
  check(p.nearest(0, 0, -0.0) != nullptr, "max_m = -0 is not negative");
  Places e;
  check(e.nearest(0, 0, 100) == nullptr, "empty list");
  // distances that overflow when squared
  check(p.nearest(1e200, 0, 1e199) == nullptr, "far query, max_m under the distance: none");
  check(p.nearest(1e200, 0, 1e201) != nullptr, "far query, max_m over: found");
  check(p.nearest(1e308, 0, DBL_MAX) != nullptr && p.nearest(DBL_MAX, -DBL_MAX, DBL_MAX) == nullptr, "DBL_MAX distances");
  check(p.nearest(1e160, 1e160, 1e100) == nullptr, "squares overflow, not within");
}

void test_text_hand() {
  Places p;
  check(p.to_text() == "places 1\n", "empty text");
  padd(p, "dock", 1.5, -2.25, true, 0.5);
  padd(p, "kitchen door", 0, 3, false, 0);
  check(p.to_text() == two_text(), "text of two places");
  Places q;
  check(q.from_text(p.to_text()) && q.size() == 2 && q.revision() == 1, "round trip loads, revision 1");
  check(std::fabs(q.at(0).x - 1.5) <= 1e-4 && std::fabs(q.at(0).heading - 0.5) <= 1e-5 && !q.at(1).has_heading && std::strcmp(q.at(1).name, "kitchen door") == 0, "round trip fields");
  check(q.to_text() == two_text(), "text of the loaded list");
  // the next-id rule: highest id 2 loaded into an object that handed out 9
  Places r;
  for (int i = 0; i < 9; ++i) padd(r, "n" + std::to_string(i), 0, 0, false, 0);
  r.clear();
  check(r.from_text(two_text()) && padd(r, "new", 0, 0, false, 0) == 10, "next id 10");
  Places s;
  check(s.from_text(two_text()) && padd(s, "new", 0, 0, false, 0) == 3, "next id 3 for a fresh object");
  Places t;  // a text with a gap: highest id counts
  check(t.from_text("places 1\n5 1.0000 1.0000 - a\n9 2.0000 2.0000 - b\n") && padd(t, "c", 0, 0, false, 0) == 10, "next after the highest id in the text");
  Places u;  // an empty text still counts as one change
  padd(u, "x", 0, 0, false, 0);
  check(u.from_text("places 1\n") && u.size() == 0 && u.revision() == 2 && padd(u, "y", 0, 0, false, 0) == 2, "empty text loads, ids go on");
  // the top of the id range
  Places w;
  check(w.from_text("places 1\n4294967294 0.0000 0.0000 - a\n") && padd(w, "b", 0, 0, false, 0) == kMaxId, "id 4294967295 handed out");
  check(padd(w, "c", 0, 0, false, 0) == 0 && w.size() == 2 && w.revision() == 2, "then add returns 0 and changes nothing");
  Places z;
  check(z.from_text("places 1\n4294967295 0.0000 0.0000 - a\n") && z.at(0).id == kMaxId, "id 4294967295 loads");
  check(padd(z, "b", 0, 0, false, 0) == 0 && z.size() == 1 && z.revision() == 1, "next id would overflow: add returns 0");
  check(z.remove(kMaxId) && padd(z, "b", 0, 0, false, 0) == 0, "still 0 after removing it");
  check(!z.from_text("places 1\n4294967296 0.0000 0.0000 - a\n") && !z.from_text("places 1\n99999999999 0.0000 0.0000 - a\n") &&
            !z.from_text("places 1\n18446744073709551617 0.0000 0.0000 - a\n"),
        "ids above 32 bits refused");
}

// One refused text: the object must be exactly as it was.
void refused(const std::string& text, const char* what) {
  Places p;
  Ref r;
  r.add("alpha", 1, 2, true, 1);
  r.add("beta", 3, 4, false, 0);
  r.add("gamma", -5, 6, true, -2);
  r.hi = 9;
  padd(p, "alpha", 1, 2, true, 1);
  padd(p, "beta", 3, 4, false, 0);
  padd(p, "gamma", -5, 6, true, -2);
  for (int i = 0; i < 6; ++i) {  // hand out ids up to 9 and remove them again
    padd(p, "t" + std::to_string(i), 0, 0, false, 0);
  }
  for (std::uint32_t id = 4; id <= 9; ++id) p.remove(id);
  r.rev = p.revision();
  const bool ok = p.from_text(text);
  check(!ok, what);
  same_list(p, r, what);
}

void test_text_faults() {
  refused("", "empty text");
  refused("place 1\n", "wrong word");
  refused("places 2\n", "wrong version");
  refused("places 1", "header without newline");
  refused("places 1\r\n", "CR in the header");
  refused("places  1\n", "two spaces in the header");
  refused("Places 1\n", "case in the header");
  refused("places 1 \n", "trailing space in the header");
  refused("places 1\n1 1.0000 1.0000 -\n", "four fields");
  refused("places 1\n1 1.0000 1.0000 - \n", "empty name");
  refused("places 1\n1 1.0000 1.0000\n", "three fields");
  refused("places 1\n1  1.0000 1.0000 - a\n", "double space between fields");
  refused("places 1\n 1 1.0000 1.0000 - a\n", "leading space");
  refused("places 1\n1 1.0000 1.0000 - a", "last line without newline");
  refused("places 1\n1 1.0000 1.0000 - a\n\n", "empty line at the end");
  refused("places 1\n\n1 1.0000 1.0000 - a\n", "empty line in the front");
  refused("places 1\n1 1.0000 1.0000 - a\r\n", "CR at the end");
  refused("places 1\n1 1.0000 1.0000 - a\rb\n", "CR in the name");
  refused("places 1\n0 1.0000 1.0000 - a\n", "id 0");
  refused("places 1\n01 1.0000 1.0000 - a\n", "id with a leading zero");
  refused("places 1\n+1 1.0000 1.0000 - a\n", "id with a sign");
  refused("places 1\n-1 1.0000 1.0000 - a\n", "negative id");
  refused("places 1\n1a 1.0000 1.0000 - a\n", "id with a letter");
  refused("places 1\n0x1 1.0000 1.0000 - a\n", "hex id");
  refused("places 1\n1.0 1.0000 1.0000 - a\n", "id with a point");
  refused("places 1\n4294967296 1.0000 1.0000 - a\n", "id 2^32");
  refused("places 1\n2 1.0000 1.0000 - a\n2 1.0000 1.0000 - b\n", "equal ids");
  refused("places 1\n3 1.0000 1.0000 - a\n2 1.0000 1.0000 - b\n", "decreasing ids");
  refused("places 1\n1 abc 1.0000 - a\n", "x not a number");
  refused("places 1\n1 1.0000 1.0000x - a\n", "y with a tail");
  refused("places 1\n1 1.0000e 1.0000 - a\n", "x with a bare exponent");
  refused("places 1\n1 +1.0000 1.0000 - a\n", "x with a plus");
  refused("places 1\n1 inf 1.0000 - a\n", "x inf");
  refused("places 1\n1 nan 1.0000 - a\n", "x nan");
  refused("places 1\n1 -inf 1.0000 - a\n", "x -inf");
  refused("places 1\n1 -nan 1.0000 - a\n", "x -nan");
  refused("places 1\n1 1e999 1.0000 - a\n", "x overflows");
  refused("places 1\n1 -1e999 1.0000 - a\n", "x overflows negative");
  refused("places 1\n1 1000.0001 1.0000 - a\n", "x beyond the limit");
  refused("places 1\n1 1.0000 -1000.0001 - a\n", "y beyond the limit");
  refused("places 1\n1 1.0000 1e308 - a\n", "y huge");
  refused("places 1\n1 1.0000 1.0000 x a\n", "heading not a number");
  refused("places 1\n1 1.0000 1.0000 -- a\n", "heading --");
  refused("places 1\n1 1.0000 1.0000 -x a\n", "heading -x");
  refused("places 1\n1 1.0000 1.0000 nan a\n", "heading nan");
  refused("places 1\n1 1.0000 1.0000 inf a\n", "heading inf");
  refused("places 1\n1 1.0000 1.0000 -inf a\n", "heading -inf");
  refused("places 1\n1 1.0000 1.0000 1000.0001 a\n", "heading beyond 1000");
  refused("places 1\n1 1.0000 1.0000 -1e30 a\n", "heading huge");
  refused("places 1\n1 1.0000 1.0000 - a\n2 2.0000 2.0000 - A\n", "repeated name in another case");
  refused("places 1\n1 1.0000 1.0000 - a\n2 2.0000 2.0000 - b \n", "name with a trailing space");
  refused("places 1\n1 1.0000 1.0000 -  b\n", "name with a leading space");
  refused("places 1\n1 1.0000 1.0000 - a  b\n", "name with two spaces");
  refused("places 1\n1 1.0000 1.0000 - a\tb\n", "name with a tab");
  refused("places 1\n1 1.0000 1.0000 - a\x80\n", "name with a high byte");
  refused("places 1\n1 1.0000 1.0000 - a\x7F\n", "name with DEL");
  refused(std::string("places 1\n1 1.0000 1.0000 - a\0b\n", 31), "name with a NUL");
  refused(std::string("places 1\n1 1.0000\0 1.0000 - a\n", 31), "x with a NUL");
  refused(std::string("places 1\n1\0 1.0000 1.0000 - a\n", 31), "id with a NUL");
  refused(std::string("places 1\0\n", 10), "NUL in the header");
  refused("places 1\n1 1.0000 1.0000 - " + std::string(33, 'n') + "\n", "name of 33 bytes");
  refused("places 1\n1 \t1.0000 1.0000 - a\n", "x led by a tab");
  refused("places 1\n1 1.0000 1.0000 \x0B" "1 a\n", "heading led by VT");
  refused("places 1\n1 1.0000 1.0000\n2 1.0000 1.0000 - a\n", "short line then a good one");
  std::string many = "places 1\n";  // 65 lines
  for (int i = 1; i <= 65; ++i) many += std::to_string(i) + " 0.0000 0.0000 - n" + std::to_string(i) + "\n";
  refused(many, "65 places");
  refused("places 1\n1 1.0000 1.0000 - a\n2 1.0000 1.0000 - b\n3 1.0000 1.0000 - a\n", "a fault on the last line");
  // acceptable: exactly 64, odd but legal numbers
  Places p;
  std::string sixty = "places 1\n";
  for (int i = 1; i <= 64; ++i) sixty += std::to_string(i) + " 0.0000 0.0000 - n" + std::to_string(i) + "\n";
  check(p.from_text(sixty) && p.size() == 64, "64 places load");
  Places q;
  check(q.from_text("places 1\n1 1e2 .5 -.25 a\n2 5. -0 0 b\n3 -1000 1000 1000 c\n") && q.size() == 3 &&
            q.at(0).x == 100 && q.at(0).y == 0.5 && q.at(0).heading == -0.25 && q.at(1).x == 5 && q.at(1).has_heading && q.at(2).x == -1000 &&
            std::fabs(q.at(2).heading - ref_wrap(1000)) <= 1e-12,
        "legal odd numbers");
}

void test_heading_text() {
  // every heading near the wrap point: stored, printed with five decimals, read back
  const double hs[] = {kPi, -kPi, kPi - 1e-9, -kPi + 1e-9, 3.14159, -3.14159, 3.1415926, -3.1415926, 3.141593, -3.141593, 3.14160, -3.14160,
                       3.1415926535897931, -3.1415926535897931, 3.14159265358979, -3.14159265358979, 2 * kPi - 1e-7, 1e-9, -1e-9, 0, -0.0,
                       3.141592, 6.283185, 9.424777, -9.424777, 1000, -1000};
  for (double h : hs) {
    Places a;
    const std::uint32_t id = padd(a, "h", 1, 1, true, h);
    check(id == 1 && a.at(0).heading > -kPi && a.at(0).heading <= kPi, "stored heading in (-pi, pi]", a.at(0).heading, h);
    Places b;
    check(b.from_text(a.to_text()), "the heading prints and loads", h);
    const double d = std::fabs(a.at(0).heading - b.at(0).heading);
    check(b.at(0).heading > -kPi && b.at(0).heading <= kPi, "loaded heading in (-pi, pi]", b.at(0).heading, h);
    check(d <= 1e-5 + 1e-12 || std::fabs(d - 2 * kPi) <= 1e-5, "heading survives the text", b.at(0).heading, a.at(0).heading);
    check(d <= 1e-5 + 1e-12, "heading survives the text without wrapping to the far side", b.at(0).heading, a.at(0).heading);
    check(b.to_text() == a.to_text(), "text of the loaded list is the same text");
    Places c;
    check(c.from_text(b.to_text()) && c.to_text() == b.to_text(), "and again");
  }
  Places p;
  check(p.from_text("places 1\n1 0.0000 0.0000 3.14159265358979323846 a\n2 0.0000 0.0000 -3.14159265358979323846 b\n3 0.0000 0.0000 3.14160 c\n4 0.0000 0.0000 -3.14160 d\n") &&
            p.at(0).heading == kPi && p.at(1).heading == kPi && std::fabs(p.at(2).heading - (3.1416 - 2 * kPi)) <= 1e-12 &&
            std::fabs(p.at(3).heading - (2 * kPi - 3.1416)) <= 1e-12,
        "headings of exactly pi and -pi and just beyond, from the text");
  check(p.to_text() == "places 1\n1 0.0000 0.0000 3.14159 a\n2 0.0000 0.0000 3.14159 b\n3 0.0000 0.0000 -3.14159 c\n4 0.0000 0.0000 3.14159 d\n", "their text");
  // a list saved is a list loaded, for every stored position near the limits
  const double cs[] = {1000, -1000, 999.99996, -999.99996, 999.99995, 999.99994, 0.00004, -0.00004, 0.00005, -0.00005, 1e-9, -1e-300, 123.45675, 0.1 + 0.2};
  for (double c : cs) {
    Places a;
    const std::uint32_t id = padd(a, "c", c, -c, false, 0);
    check(id == 1, "coordinate accepted", c);
    Places b;
    check(b.from_text(a.to_text()), "coordinate prints and loads", c);
    check(b.size() == 1 && std::fabs(b.at(0).x - a.at(0).x) <= 1e-4 && std::fabs(b.at(0).y - a.at(0).y) <= 1e-4, "coordinate survives", c);
    check(b.to_text() == a.to_text(), "coordinate text stable", c);
  }
}

// ---- allocation -------------------------------------------------------------------------------------------------
void test_no_alloc() {
  Places p;
  Buf d("dock"), D("DOCK"), k("kitchen door"), bad(" bad"), nm("not terminated");
  padd(p, "dock", 1, 1, false, 0);
  padd(p, "x", 2, 2, true, 1);
  const std::size_t a0 = g_allocs;
  std::uint32_t acc = 0;
  acc += p.add(k.p(), k.n(), 3, 3, true, 2);
  acc += p.add(D.p(), D.n(), 3, 3, true, 2);     // refused: duplicate
  acc += p.add(bad.p(), bad.n(), 3, 3, true, 2);  // refused: invalid
  acc += p.rename(1, d.p(), d.n()) ? 1 : 0;
  acc += p.rename(1, D.p(), D.n()) ? 1 : 0;
  acc += p.rename(1, nm.p(), nm.n()) ? 1 : 0;
  acc += p.move(1, 5, 5, true, 1) ? 1 : 0;
  acc += p.move(1, kNaN, 5, true, 1) ? 1 : 0;
  acc += p.find(d.p(), d.n()) ? 1 : 0;
  acc += p.find(bad.p(), bad.n()) ? 1 : 0;
  acc += p.by_id(1) ? 1 : 0;
  acc += p.nearest(0, 0, 100) ? 1 : 0;
  acc += p.nearest(0, 0, kNaN) ? 1 : 0;
  acc += static_cast<std::uint32_t>(p.at(0).id + p.at(99).id + p.size() + p.revision());
  acc += Places::valid_name(d.p(), d.n()) ? 1 : 0;
  acc += Places::same_name(d.p(), d.n(), D.p(), D.n()) ? 1 : 0;
  acc += p.remove(2) ? 1 : 0;
  acc += p.remove(2) ? 1 : 0;
  p.clear();
  check(g_allocs == a0 && acc != 12345, "no allocation outside to_text / from_text");
  Places q;
  check(q.from_text(q.to_text()), "empty text loads");
}

// ---- random operations against the reference -------------------------------------------------------------------
std::string rname(Rng& g) {
  static const char alpha[] = "aAbB -x~";
  if (g.below(40) == 0) return std::string(static_cast<std::size_t>(g.below(2) ? 33 : 32), 'q');
  if (g.below(60) == 0) return std::string("a\x80", 2);
  if (g.below(60) == 0) return std::string("\x7F", 1);
  if (g.below(60) == 0) return std::string("");
  std::string s;
  const int n = 1 + g.below(4);
  for (int i = 0; i < n; ++i) s += alpha[g.below(8)];
  return s;
}
double rcoord(Rng& g) {
  switch (g.below(12)) {
    case 0: return 1000;
    case 1: return -1000;
    case 2: return 1000.0001;
    case 3: return kNaN;
    case 4: return g.below(2) ? kInf : -kInf;
    case 5: return (g.u() - 0.5) * 2000;
    case 6: return 1e308;
    default: return (g.below(41) - 20) * 0.25;
  }
}
double rhead(Rng& g) {
  switch (g.below(12)) {
    case 0: return kPi;
    case 1: return -kPi;
    case 2: return 3 * kPi;
    case 3: return kNaN;
    case 4: return 1000;
    case 5: return -1000.5;
    case 6: return kInf;
    case 7: return 3.14159;
    default: return (g.u() - 0.5) * 20;
  }
}

void run_random(std::uint64_t seed, int ops) {
  Rng g(seed);
  Places p;
  Ref r;
  std::vector<std::string> pool;
  for (int i = 0; i < ops; ++i) {
    const int op = g.below(100);
    if (op < 28) {
      const std::string n = rname(g);
      const double x = rcoord(g), y = rcoord(g), h = rhead(g);
      const bool hh = g.below(2);
      if (padd(p, n, x, y, hh, h) != r.add(n, x, y, hh, h)) check(false, "add result", i);
      if (!n.empty()) pool.push_back(n);
    } else if (op < 40 && !r.v.empty()) {
      const std::uint32_t id = r.v[static_cast<std::size_t>(g.below(static_cast<int>(r.v.size())))].id;
      const std::string n = g.below(3) ? rname(g) : pool.empty() ? "a" : pool[static_cast<std::size_t>(g.below(static_cast<int>(pool.size())))];
      if (prename(p, id, n) != r.rename(id, n)) check(false, "rename result", i);
    } else if (op < 52) {
      const std::uint32_t id = (!r.v.empty() && g.below(8)) ? r.v[static_cast<std::size_t>(g.below(static_cast<int>(r.v.size())))].id : static_cast<std::uint32_t>(g.below(80));
      const double x = rcoord(g), y = rcoord(g), h = rhead(g);
      const bool hh = g.below(2);
      if (p.move(id, x, y, hh, h) != r.move(id, x, y, hh, h)) check(false, "move result", i);
    } else if (op < 62) {
      const std::uint32_t id = (!r.v.empty() && g.below(4)) ? r.v[static_cast<std::size_t>(g.below(static_cast<int>(r.v.size())))].id : static_cast<std::uint32_t>(g.below(80));
      if (p.remove(id) != r.remove(id)) check(false, "remove result", i);
    } else if (op < 64) {
      p.clear();
      r.clear();
    } else if (op < 80) {
      const double x = rcoord(g), y = rcoord(g);
      const double m = g.below(6) == 0 ? rcoord(g) : g.below(30) * 0.25;
      const Place* a = p.nearest(x, y, m);
      const int b = r.nearest(x, y, m);
      if ((a == nullptr) != (b < 0) || (a && a->id != r.v[static_cast<std::size_t>(b)].id)) check(false, "nearest", i);
    } else if (op < 92) {
      const std::string n = pool.empty() ? "a" : pool[static_cast<std::size_t>(g.below(static_cast<int>(pool.size())))];
      const Place* a = pfind(p, n);
      const int b = ref_valid(n) ? r.by_name(n) : -1;
      if ((a == nullptr) != (b < 0) || (a && a->id != r.v[static_cast<std::size_t>(b)].id)) check(false, "find", i);
    } else if (op < 96) {  // save and load into a second object
      const std::string t = p.to_text();
      if (t != r.text()) check(false, "to_text", i);
      Places q;
      const bool ok = q.from_text(t);
      check(ok, "own text loads", i);
      if (ok) {
        Ref rq;
        std::vector<RP> parsed;
        bool amb = false;
        check(ref_parse(t, parsed, amb), "reference parses the text", i);
        rq.v = parsed;
        rq.hi = parsed.empty() ? 0 : parsed.back().id;
        rq.rev = 1;
        same_list(q, rq, "loaded copy");
      }
    } else {  // load a text with the next id rule
      std::vector<RP> parsed;
      bool amb = false;
      std::string t = "places 1\n";
      const int n = g.below(5);
      std::uint32_t id = static_cast<std::uint32_t>(g.below(30));
      for (int k = 0; k < n; ++k) {
        id += 1 + static_cast<std::uint32_t>(g.below(5));
        t += std::to_string(id) + " " + std::to_string(g.below(100)) + ".5000 -1.2500 " + (g.below(2) ? "-" : "2.50000") + " " + rname(g) + "\n";
      }
      const bool want = ref_parse(t, parsed, amb);
      if (!amb) {
        const bool got = p.from_text(t);
        if (got != want) check(false, "from_text result", i);
        if (want) {
          r.v = parsed;
          r.hi = std::max<std::uint64_t>(r.hi, parsed.empty() ? 0 : parsed.back().id);
          ++r.rev;
        }
      }
    }
    if (!same_list(p, r, "random sequence")) {
      std::fprintf(stderr, "  seed %llu op %d (%d)\n", static_cast<unsigned long long>(seed), i, op);
      return;
    }
  }
}

// ---- mutated texts against the reference parser -------------------------------------------------------------
void run_mutations(std::uint64_t seed, int rounds) {
  Rng g(seed);
  static const char interesting[] = {' ', '\n', '\r', '-', '.', '+', 'e', '0', '1', '9', 'x', 'A', 'a', '\0', '\x80', '\t', 'n', 'i'};
  int skipped = 0, accepted = 0;
  for (int round = 0; round < rounds; ++round) {
    Ref base;  // a random valid list, in the reference's own text
    const int n = g.below(7);
    for (int k = 0; k < n; ++k) base.add(rname(g), (g.below(2001) - 1000) * 0.5, (g.below(41) - 20) * 0.25, g.below(2), (g.u() - 0.5) * 8);
    std::string t = base.text();
    const int muts = 1 + g.below(3);
    for (int m = 0; m < muts && !t.empty(); ++m) {
      const std::size_t at = static_cast<std::size_t>(g.below(static_cast<int>(t.size())));
      switch (g.below(7)) {
        case 0: t[at] = interesting[g.below(static_cast<int>(sizeof interesting))]; break;
        case 1: t.erase(at, 1); break;
        case 2: t.insert(at, 1, interesting[g.below(static_cast<int>(sizeof interesting))]); break;
        case 3: t.resize(at); break;
        case 4: {  // duplicate a line
          const std::size_t b = t.rfind('\n', at), e = t.find('\n', at);
          if (b != std::string::npos && e != std::string::npos) t.insert(b + 1, t.substr(b + 1, e - b));
          break;
        }
        case 5: {  // delete a line
          const std::size_t b = t.rfind('\n', at), e = t.find('\n', at);
          if (b != std::string::npos && e != std::string::npos) t.erase(b + 1, e - b);
          break;
        }
        default: t.insert(at, interesting[g.below(static_cast<int>(sizeof interesting))] == '\0' ? "  " : "9"); break;
      }
    }
    std::vector<RP> parsed;
    bool amb = false;
    const bool want = ref_parse(t, parsed, amb);
    if (amb) {
      ++skipped;
      continue;
    }
    Places p;
    Ref r;
    padd(p, "old one", 7, 7, true, 1);
    padd(p, "old two", -7, 7, false, 0);
    r.add("old one", 7, 7, true, 1);
    r.add("old two", -7, 7, false, 0);
    for (int k = 0; k < 3; ++k) {
      padd(p, "tmp" + std::to_string(k), 0, 0, false, 0);
      r.add("tmp" + std::to_string(k), 0, 0, false, 0);
    }
    for (std::uint32_t id = 3; id <= 5; ++id) {
      p.remove(id);
      r.remove(id);
    }
    const bool got = p.from_text(t);
    if (got != want) {
      check(false, "mutated text: accept / refuse differ", got, want);
      if (failures < 60) std::fprintf(stderr, "  text: %s\n", t.c_str());
      continue;
    }
    if (want) {
      ++accepted;
      r.v = parsed;
      r.hi = std::max<std::uint64_t>(r.hi, parsed.empty() ? 0 : parsed.back().id);
      ++r.rev;
    }
    same_list(p, r, "after a mutated text");
  }
  std::printf("  mutations: %d rounds, %d accepted, %d skipped (ERANGE)\n", rounds, accepted, skipped);
}

void test_locale() {
  const char* loc = nullptr;
  for (const char* name : {"de_DE.UTF-8", "de_DE.utf8", "fr_FR.UTF-8", "fr_FR.utf8", "de_DE", "fr_FR"})
    if (std::setlocale(LC_ALL, name)) {
      loc = name;
      break;
    }
  std::printf("locale test with %s\n", loc ? loc : "the C locale (no comma locale installed)");
  Places a;
  padd(a, "dock", 1.25, -0.5, true, 0.75);
  const std::string t = a.to_text();
  check(t == "places 1\n1 1.2500 -0.5000 0.75000 dock\n", "text has decimal points under a comma locale");
  Places b;
  check(b.from_text(t) && b.at(0).x == 1.25 && b.at(0).y == -0.5 && b.at(0).heading == 0.75, "reads decimal points under a comma locale");
  Places c;
  check(!c.from_text("places 1\n1 1,2500 0.0000 - a\n"), "a comma is not a decimal point");
  Places d;
  check(d.from_text(two_text()) && d.at(1).y == 3 && d.to_text() == two_text(), "two places under the locale");
  std::setlocale(LC_ALL, "C");
}

void test_adversarial() {
  // a full list: every operation on it
  Places p;
  Ref r;
  for (int i = 0; i < 64; ++i) {
    padd(p, "n" + std::to_string(i), i - 30, 30 - i, i % 2, i * 0.1);
    r.add("n" + std::to_string(i), i - 30, 30 - i, i % 2, i * 0.1);
  }
  same_list(p, r, "full list");
  const std::string t = p.to_text();
  Places q;
  check(q.from_text(t) && q.size() == 64 && q.to_text() == t, "full list round trip");
  // a name that is not 0-terminated and sits at the very end of its heap block: placed in the middle of the name
  const char raw[6] = {'a', ' ', 'b', 'c', 'd', 'e'};
  Places s;
  check(s.add(raw, 3, 0, 0, false, 0) == 1 && std::strcmp(s.at(0).name, "a b") == 0, "name taken by length");
  check(s.add(raw + 3, 3, 0, 0, false, 0) == 2 && std::strcmp(s.at(1).name, "cde") == 0, "name by length, second");
  check(s.find(raw, 3) == &s.at(0) && s.find(raw, 4) == nullptr, "find by length");
  // ids near the top through the text, then operations
  Places w;
  check(w.from_text("places 1\n4294967293 1.0000 1.0000 - a\n4294967294 2.0000 2.0000 - b\n") && w.size() == 2, "ids near the top load");
  check(padd(w, "c", 0, 0, false, 0) == kMaxId && padd(w, "d", 0, 0, false, 0) == 0 && w.size() == 3, "last id then none");
  check(w.remove(kMaxId) && padd(w, "d", 0, 0, false, 0) == 0, "no id after the last");
  w.clear();
  check(padd(w, "d", 0, 0, false, 0) == 0 && w.size() == 0, "no id after clear either");
  check(w.from_text("places 1\n1 0.0000 0.0000 - a\n") && padd(w, "b", 0, 0, false, 0) == 0, "loading small ids does not lower the next id");
  // revision across from_text
  Places v;
  const std::uint64_t r0 = v.revision();
  check(v.from_text("places 1\n") && v.revision() == r0 + 1, "from_text counts once");
  check(!v.from_text("places 2\n") && v.revision() == r0 + 1, "failed from_text does not count");
}

}  // namespace

int main() {
  test_names();
  std::printf("ok names\n");
  test_add_hand();
  std::printf("ok add\n");
  test_rename_move_remove();
  std::printf("ok rename move remove\n");
  test_nearest_hand();
  std::printf("ok nearest\n");
  test_text_hand();
  std::printf("ok text\n");
  test_text_faults();
  std::printf("ok text faults\n");
  test_heading_text();
  std::printf("ok headings and coordinates through the text\n");
  test_no_alloc();
  std::printf("ok allocation\n");
  test_adversarial();
  std::printf("ok adversarial\n");
  for (std::uint64_t seed : {1ull, 2ull, 3ull, 20261207ull}) run_random(seed, 2500);
  std::printf("ok random operations\n");
  run_mutations(11, 20000);
  std::printf("ok mutated texts\n");
  test_locale();
  std::printf("ok locale\n");
  std::printf("%d checks, %d failures\n", checks, failures);
  return failures == 0 ? 0 : 1;
}
