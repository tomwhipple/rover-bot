// Acceptance test of the breakaway controller (pi/slam/breakaway.hpp), written from the brief's rules alone and sharing
// nothing with test_breakaway.cpp: a straightforward transcription of the rules (in double, with the readings settled
// in the header's comment) is driven side by side with the header over thousands of random scenarios with a fixed
// seed, and the brief's hand-worked examples, its invariants and the float edge cases of the 0.05 steps are checked
// on their own. Built with the repo's flags under ASan and UBSan.
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <limits>
#include <random>
#include <vector>

#include "breakaway.hpp"

namespace {

using rover::slam::Breakaway;
using rover::slam::BreakawayParams;
using rover::slam::kMoveKinds;
using rover::slam::MoveKind;

int failures = 0;
long checks = 0;

void check(bool ok, const char* what, double a = 0, double b = 0) {
  ++checks;
  if (!ok) {
    if (failures < 40) std::fprintf(stderr, "FAIL: %s (%g vs %g)\n", what, a, b);
    ++failures;
  }
}

bool near(double a, double b, double tol = 1e-4) { return std::fabs(a - b) <= tol * std::max(1.0, std::fabs(b)); }

// A MoveKind of any value, the four and the ones that are none of them (a byte copied in: the type's underlying type
// is a byte, and a cast of a constant out of the enumerators' range is flagged by the analyzer).
MoveKind kind_of(int k) {
  const std::uint8_t v = static_cast<std::uint8_t>(k);
  MoveKind kind;
  std::memcpy(&kind, &v, sizeof kind);
  return kind;
}

// ---- the reference: the brief's rules, one after the other, in double ----
struct Ref {
  double wait, step_s, step, learn, relax, blocked_s;
  double cap[kMoveKinds];
  double fl[kMoveKinds] = {0, 0, 0, 0};
  bool active = false, learned = false, blocked = false;
  int kind = 0;
  double start_floor = 0, t_still = 0, frozen = 0, t_limit = 0;

  explicit Ref(const BreakawayParams& p)
      : wait(p.wait_s), step_s(p.step_s), step(p.step), learn(p.learn), relax(p.relax), blocked_s(p.blocked_s) {
    for (std::size_t k = 0; k < kMoveKinds; ++k) cap[k] = p.cap[k];
  }

  void end_drive() {
    active = learned = blocked = false;
    start_floor = t_still = frozen = t_limit = 0;
  }
  void reset() {
    for (double& f : fl) f = 0;
    end_drive();
  }
  void set_floor(int kd, double v) {
    if (kd < 0 || kd >= 4) return;
    fl[kd] = std::isnan(v) ? 0 : std::min(std::max(v, 0.0), cap[kd]);
  }
  double floor_of(int kd) const { return (kd >= 0 && kd < 4) ? fl[kd] : 0; }

  double tick(int kd, double asked, bool moving, double dts) {
    if (kd < 0 || kd >= 4 || !(asked > 0) || !std::isfinite(asked)) {
      end_drive();
      return 0;
    }
    if (!active || kd != kind) {
      end_drive();
      active = true;
      kind = kd;
      start_floor = fl[kd];
    }
    const double dt = (std::isfinite(dts) && dts > 0) ? std::min(dts, 0.5) : 0;
    const double c = cap[kd];
    const bool pass = asked >= c - 1e-5;
    double base = std::max(asked, start_floor);
    double room = 0;
    if (!pass) {
      base = std::min(base, c);
      room = c - base;
    }
    if (!moving) t_still += dt;
    double n = 0;
    if (t_still >= wait - 1e-5) n = 1 + std::floor((t_still - wait + 1e-5) / step_s);
    const double boost = pass ? 0 : std::max(0.0, std::min(frozen + n * step, room));
    if (moving) {
      if (!learned) {
        learned = true;
        if (boost > 1e-5) {
          const double level = base + boost;
          fl[kd] = fl[kd] < 1e-5 ? level : fl[kd] + learn * (level - fl[kd]);
          fl[kd] = std::min(std::max(fl[kd], 0.0), c);
        } else if (fl[kd] > asked + 1e-5 && t_still < wait - 1e-5) {
          fl[kd] = std::max(0.0, fl[kd] - relax);
        }
      }
      frozen = boost;
      t_still = 0;
      t_limit = 0;
      blocked = false;
    } else if (boost >= room - 1e-5) {
      t_limit += dt;
      if (t_limit >= blocked_s - 1e-5) blocked = true;
    } else {
      t_limit = 0;
      blocked = false;
    }
    return pass ? asked : base + boost;
  }
};

// ---- the plant of the brief: moving on the next tick when the level applied is >= S (was still) or >= K ----
struct Plant {
  float S = 0.52f, K = 0.30f;
  bool moving = false;
  void feed(float applied) { moving = applied >= (moving ? K : S); }
};

// `ticks` ticks of one drive of h seconds on the plant; the levels applied go to lv.
void drive(Breakaway& b, Plant& pl, MoveKind kd, float asked, float h, int ticks, std::vector<float>& lv) {
  lv.clear();
  for (int i = 0; i < ticks; ++i) {
    const float l = b.tick(kd, asked, pl.moving, h);
    lv.push_back(l);
    pl.feed(l);
  }
}
void stop(Breakaway& b, Plant& pl, MoveKind kd) {
  b.tick(kd, 0.0f, pl.moving, 0.02f);
  pl.feed(0.0f);
}

// ---- the brief's worked example ----
void worked_example(float h, int per_ms) {
  Breakaway b;
  Plant pl;
  std::vector<float> lv;
  const int ticks = static_cast<int>(1500.0f / (h * 1000.0f));
  drive(b, pl, MoveKind::kForward, 0.35f, h, ticks, lv);
  // Level at tick i (i * h of stillness): 0.35 until 0.40 s, then 0.05 more every 0.20 s up to 0.55; then it moves.
  for (int i = 1; i <= ticks; ++i) {
    const long t_ms = static_cast<long>(i) * per_ms;
    const int n = t_ms < 400 ? 0 : static_cast<int>(1 + (t_ms - 400) / 200);
    double want = 0.35 + 0.05 * std::min(n, 4);
    check(near(lv[static_cast<std::size_t>(i - 1)], want), "worked: level at its time", lv[static_cast<std::size_t>(i - 1)], want);
  }
  check(near(b.floor_of(MoveKind::kForward), 0.55), "worked: first floor 0.55", b.floor_of(MoveKind::kForward));
  check(!b.blocked(), "worked: not blocked");
  stop(b, pl, MoveKind::kForward);
  // The second drive starts at 0.55, moves at once; floor 0.53.
  drive(b, pl, MoveKind::kForward, 0.35f, h, 30, lv);
  check(near(lv.front(), 0.55) && near(lv.back(), 0.55), "worked: second drive at 0.55", lv.front(), lv.back());
  check(near(b.floor_of(MoveKind::kForward), 0.53), "worked: floor 0.53", b.floor_of(MoveKind::kForward));
  stop(b, pl, MoveKind::kForward);
  drive(b, pl, MoveKind::kForward, 0.35f, h, 30, lv);
  check(near(lv.front(), 0.53) && near(lv.back(), 0.53), "worked: third drive at 0.53", lv.front(), lv.back());
  check(near(b.floor_of(MoveKind::kForward), 0.51), "worked: floor 0.51", b.floor_of(MoveKind::kForward));
  stop(b, pl, MoveKind::kForward);
  // The fourth starts at 0.51 (< S), is still, raised to 0.56 after 0.40 s, moves: floor 0.51 + 0.5 * 0.05.
  drive(b, pl, MoveKind::kForward, 0.35f, h, 60, lv);
  check(near(lv.front(), 0.51), "worked: fourth drive starts at 0.51", lv.front());
  check(near(lv.back(), 0.56), "worked: fourth drive ends at 0.56", lv.back());
  check(near(b.floor_of(MoveKind::kForward), 0.535), "worked: floor 0.535", b.floor_of(MoveKind::kForward));
  for (std::size_t k = 1; k < kMoveKinds; ++k) check(b.floor_of(kind_of(static_cast<int>(k))) == 0.0f, "worked: other kinds");
}

// ---- the 0.05 steps in float against the 1e-5 tolerance: the exact rule counted in whole milliseconds ----
// A plant that never moves, ticks of h_ms ms, to see every level and the tick at which blocked() turns on.
void float_edges(const BreakawayParams& p, float asked, int h_ms, int ticks, int step_ms, int wait_ms, int blocked_ms,
                 int steps_to_limit, double cap) {
  Breakaway b(p);
  const float h = static_cast<float>(h_ms) / 1000.0f;
  long first_limit = -1;
  bool blocked_seen = false;
  for (int m = 1; m <= ticks; ++m) {
    const float l = b.tick(MoveKind::kForward, asked, false, h);
    const long t_ms = static_cast<long>(m) * h_ms;
    const long n = t_ms < wait_ms ? 0 : 1 + (t_ms - wait_ms) / step_ms;
    const double want = std::min(static_cast<double>(asked) + 0.05 * static_cast<double>(n), cap);
    if (!near(l, want)) {
      check(false, "float edge: raises one more or fewer than the rule", l, want);
      return;
    }
    if (first_limit < 0 && n >= steps_to_limit) first_limit = m;
    // blocked: the tick that reaches the limit counts, and blocked_ms of them are needed.
    const bool want_blocked = first_limit > 0 && (m - first_limit + 1) * static_cast<long>(h_ms) >= blocked_ms;
    if (b.blocked() != want_blocked) {
      check(false, "float edge: blocked() at the wrong tick", m, want_blocked);
      return;
    }
    blocked_seen = blocked_seen || b.blocked();
  }
  check(true, "float edge: all ticks agree");
  check(blocked_seen, "float edge: blocked() was reached");
}

void float_edge_cases() {
  BreakawayParams d;
  // asked 0.1 on the default caps: room 0.70, 14 raises, the limit is at 0.4 + 13 * 0.2 = 3.0 s.
  for (int h_ms : {20, 66, 100}) {
    float_edges(d, 0.1f, h_ms, 6000 / h_ms, 200, 400, 1000, 14, 0.8);
  }
  // A cap far away and a long run: hundreds of raises, where a float sum of the ticks would drift.
  BreakawayParams far;
  for (float& c : far.cap) c = 60.0f;
  for (int h_ms : {20, 66, 100}) {
    float_edges(far, 0.1f, h_ms, 250000 / h_ms, 200, 400, 1000, 1198, 60.0);
  }
}

// ---- the brief's other hand cases ----
void cap_cases() {
  Breakaway b;
  Plant pl;
  pl.S = 0.95f;
  std::vector<float> lv;
  const float h = 0.02f;
  long reach = -1, blk = -1;
  float mx = 0;
  for (int i = 1; i <= 400; ++i) {
    const float l = b.tick(MoveKind::kForward, 0.35f, pl.moving, h);
    pl.feed(l);
    mx = std::max(mx, l);
    if (reach < 0 && l >= 0.80f - 1e-5f) reach = i;
    if (blk < 0 && b.blocked()) blk = i;
    if (blk > 0) check(b.blocked(), "cap: blocked stays");
  }
  check(mx <= 0.80f + 1e-5f, "cap: never above 0.80", mx);
  check(reach > 0 && blk > 0 && std::abs((blk - reach + 1) - 50) <= 1, "cap: blocked 1.0 s after the cap", static_cast<double>(blk - reach), 50);
  check(b.floor_of(MoveKind::kForward) == 0.0f, "cap: no floor learned");
  b.tick(MoveKind::kForward, 0.0f, false, h);
  check(!b.blocked(), "cap: asked 0 clears blocked");
  check(near(b.tick(MoveKind::kForward, 0.35f, false, h), 0.35), "cap: next drive from the asked level");

  // pass-through
  Breakaway c;
  bool blocked_at = false;
  float over_max = 0;
  for (int i = 1; i <= 100; ++i) {
    over_max = std::max(over_max, c.tick(MoveKind::kForward, 0.9f, false, h));
    if (i == 49) check(!c.blocked(), "pass: not blocked before 1.0 s");
    if (i == 50 || i == 51) blocked_at = blocked_at || c.blocked();
  }
  check(near(over_max, 0.9) && over_max <= 0.9f, "pass: returns asked");
  check(blocked_at, "pass: blocked after 1.0 s");

  // pivots: cap 0.55; the other kinds untouched
  Breakaway d;
  Plant pp;
  pp.S = 0.50f;
  float pmax = 0;
  for (int i = 0; i < 200; ++i) {
    const float l = d.tick(MoveKind::kPivotLeft, 0.35f, pp.moving, h);
    pp.feed(l);
    pmax = std::max(pmax, l);
  }
  check(pmax <= 0.55f + 1e-5f, "pivot: cap 0.55", pmax);
  check(near(d.floor_of(MoveKind::kPivotLeft), 0.50, 0.06), "pivot: floor learned near S", d.floor_of(MoveKind::kPivotLeft));
  check(d.floor_of(MoveKind::kPivotRight) == 0.0f && d.floor_of(MoveKind::kForward) == 0.0f &&
            d.floor_of(MoveKind::kReverse) == 0.0f,
        "pivot: other kinds have no floor");
}

void kind_change_and_lost_motion() {
  const float h = 0.02f;
  Breakaway b;
  for (int i = 0; i < 200; ++i) b.tick(MoveKind::kForward, 0.3f, false, h);  // far into the raises, blocked at 0.8
  check(b.blocked(), "kind: blocked before the change");
  const float l = b.tick(MoveKind::kPivotLeft, 0.3f, false, h);
  check(!b.blocked() && near(l, 0.3), "kind: a new kind starts a new drive", l, 0.3);

  // Motion lost in mid-drive: the raise is kept, rises again after wait_s, no second learning.
  Breakaway m;
  float lv = 0;
  for (int i = 0; i < 20; ++i) lv = m.tick(MoveKind::kForward, 0.3f, false, h);  // t = 0.40: one raise
  check(near(lv, 0.35), "lost: first raise", lv);
  lv = m.tick(MoveKind::kForward, 0.3f, true, h);  // moves: learns 0.35 (floor 0 -> 0.35)
  check(near(m.floor_of(MoveKind::kForward), 0.35), "lost: learned", m.floor_of(MoveKind::kForward));
  for (int i = 0; i < 10; ++i) lv = m.tick(MoveKind::kForward, 0.3f, true, h);
  check(near(lv, 0.35), "lost: held while moving", lv);
  for (int i = 0; i < 19; ++i) lv = m.tick(MoveKind::kForward, 0.3f, false, h);  // 0.38 s still
  check(near(lv, 0.35), "lost: frozen level kept while still", lv);
  lv = m.tick(MoveKind::kForward, 0.3f, false, h);  // 0.40 s
  check(near(lv, 0.40), "lost: rises again after wait_s", lv);
  m.tick(MoveKind::kForward, 0.3f, true, h);
  check(near(m.floor_of(MoveKind::kForward), 0.35), "lost: no second learning", m.floor_of(MoveKind::kForward));
}

void bad_input() {
  const float h = 0.02f;
  Breakaway b;
  check(b.tick(MoveKind::kForward, std::nanf(""), false, h) == 0.0f, "bad: asked NaN");
  check(b.tick(MoveKind::kForward, -0.5f, false, h) == 0.0f, "bad: asked negative");
  check(b.tick(MoveKind::kForward, std::numeric_limits<float>::infinity(), false, h) == 0.0f, "bad: asked inf");
  check(b.tick(kind_of(9), 0.5f, false, h) == 0.0f, "bad: unknown kind");
  check(b.floor_of(kind_of(9)) == 0.0f, "bad: unknown kind floor");
  b.set_floor(kind_of(9), 0.5f);
  for (int k = 0; k < 4; ++k) check(b.floor_of(kind_of(k)) == 0.0f, "bad: set_floor of an unknown kind sets nothing");
  for (float dt : {std::nanf(""), -1.0f, 0.0f, 10.0f, std::numeric_limits<float>::infinity()}) {
    Breakaway c;
    float l = 0;
    for (int i = 0; i < 100; ++i) l = c.tick(MoveKind::kReverse, 0.4f, false, dt);
    check(l >= 0.4f - 1e-6f && l <= 0.8f + 1e-5f, "bad: dt keeps the level within the limits", l);
  }
  // a single 10 s tick counts as 0.5 s: wait_s passed, one raise (0.35 -> 0.40), not two
  Breakaway e;
  check(near(e.tick(MoveKind::kForward, 0.35f, false, 10.0f), 0.40), "bad: 10 s counts as 0.5 s");
  check(near(e.tick(MoveKind::kForward, 0.35f, false, 0.0f), 0.40), "bad: dt 0 changes nothing");
  // set_floor and reset
  Breakaway f;
  f.set_floor(MoveKind::kForward, 2.0f);
  f.set_floor(MoveKind::kPivotLeft, 0.9f);
  f.set_floor(MoveKind::kPivotRight, -1.0f);
  f.set_floor(MoveKind::kReverse, std::nanf(""));
  check(f.floor_of(MoveKind::kForward) == 0.80f && f.floor_of(MoveKind::kPivotLeft) == 0.55f &&
            f.floor_of(MoveKind::kPivotRight) == 0.0f && f.floor_of(MoveKind::kReverse) == 0.0f,
        "set_floor clamps to 0..cap");
  for (int i = 0; i < 100; ++i) f.tick(MoveKind::kForward, 0.9f, false, h);
  f.reset();
  check(!f.blocked() && f.floor_of(MoveKind::kForward) == 0.0f && f.floor_of(MoveKind::kPivotLeft) == 0.0f, "reset");
  // garbage parameters do not divide by zero
  BreakawayParams g;
  g.step_s = 0.0f;
  g.blocked_s = std::nanf("");
  g.step = -1.0f;
  g.cap[0] = std::nanf("");
  g.learn = 7.0f;
  Breakaway w(g);
  float l = 0;
  for (int i = 0; i < 500; ++i) l = w.tick(MoveKind::kForward, 0.3f, i % 7 == 0, 0.02f);
  check(std::isfinite(l) && l >= 0.0f && l <= 0.9f, "garbage parameters stay finite", l);
}

// ---- random scenarios: header against the reference, and the invariants ----
struct Rng {
  std::mt19937 g;
  explicit Rng(std::uint32_t s) : g(s) {}
  double u() { return static_cast<double>(g() >> 8) / 16777216.0; }  // [0, 1)
  double between(double a, double b) { return a + (b - a) * u(); }
  int pick(int n) { return static_cast<int>(g() % static_cast<unsigned>(n)); }
  bool chance(double p) { return u() < p; }
};

float random_asked(Rng& r, const BreakawayParams& p, int kind) {
  const double cap = p.cap[kind];
  switch (r.pick(14)) {
    case 0: return 0.0f;
    case 1: return std::nanf("");
    case 2: return static_cast<float>(-r.between(0.001, 1.0));
    case 3: return static_cast<float>(cap);                                        // exactly the cap
    case 4: return static_cast<float>(cap + r.between(0.0, 0.4));                  // at or above it
    case 5: {                                                                      // around the tolerance
      double d = r.between(0.0, 0.00002);
      if (std::fabs(d - 1e-5) < 2e-7) d = 5e-6;  // not on the very edge, where a float and a double may differ
      return static_cast<float>(cap - d);
    }
    case 6: case 7: case 8: return 0.05f * static_cast<float>(1 + r.pick(18));     // the 0.05 grid: ties
    case 9: return std::numeric_limits<float>::infinity();
    default: return static_cast<float>(r.between(0.01, 1.0));
  }
}

float random_dt(Rng& r, float tick_size) {
  switch (r.pick(24)) {
    case 0: return 0.0f;
    case 1: return -0.1f;
    case 2: return std::nanf("");
    case 3: return 10.0f;
    case 4: return 0.5f;
    case 5: return static_cast<float>(r.between(0.0, 0.7));
    case 6: return std::numeric_limits<float>::infinity();
    default: return tick_size;  // mostly the scenario's own tick
  }
}

struct Stats {
  long scenarios = 0, ticks = 0;
};

void random_scenarios(int n, std::uint32_t seed, Stats& st) {
  Rng r(seed);
  BreakawayParams alt;
  alt.wait_s = 0.30f;
  alt.step_s = 0.15f;
  alt.step = 0.04f;
  alt.cap[0] = 0.90f;
  alt.cap[1] = 0.60f;
  alt.cap[2] = 0.50f;
  alt.cap[3] = 0.70f;
  alt.learn = 0.3f;
  alt.relax = 0.05f;
  alt.blocked_s = 0.70f;
  for (int sc = 0; sc < n; ++sc) {
    const BreakawayParams& p = (sc % 2) ? alt : BreakawayParams();
    Breakaway b(p);
    Ref ref(p);
    Plant pl;
    pl.S = static_cast<float>(r.between(0.1, 1.2));
    pl.K = static_cast<float>(r.between(0.05, pl.S));
    const bool plant_mode = r.chance(0.7);
    const float tick_size = r.chance(0.5) ? (r.chance(0.5) ? 0.02f : (r.chance(0.5) ? 0.066f : 0.1f))
                                          : static_cast<float>(r.between(0.01, 0.12));
    const double change_p = r.chance(0.5) ? 0.01 : 0.05;
    int kind = r.pick(4);
    float asked = random_asked(r, p, kind);
    bool moving_rand = false;
    // what the invariants need to know of the tick before
    bool prev_drive = false;
    int prev_kind = 0;
    float prev_asked = 0, prev_level = 0;
    const int nt = 150 + r.pick(450);
    for (int t = 0; t < nt; ++t) {
      bool broke_drive = false;
      if (r.chance(change_p)) asked = random_asked(r, p, kind);
      if (r.chance(change_p / 2)) kind = r.pick(4);
      int use_kind = kind;
      if (r.chance(0.003)) use_kind = 7 + r.pick(5);  // none of the four
      if (r.chance(0.01)) {
        const int k = r.pick(4);
        float v = static_cast<float>(r.between(-0.2, 1.0));
        if (r.chance(0.1)) v = std::nanf("");
        b.set_floor(kind_of(k), v);
        ref.set_floor(k, v);
      }
      if (r.chance(0.004)) {
        b.reset();
        ref.reset();
        broke_drive = true;
      }
      bool moving;
      if (plant_mode) {
        moving = pl.moving;
        if (r.chance(0.03)) moving = !moving;  // motion appears and vanishes on its own
      } else {
        if (r.chance(0.08)) moving_rand = !moving_rand;
        moving = moving_rand;
      }
      const float dt = random_dt(r, tick_size);      const float lb = b.tick(kind_of(use_kind), asked, moving, dt);
      const double lr = ref.tick(use_kind, static_cast<double>(asked), moving, static_cast<double>(dt));
      pl.feed(lb);
      ++st.ticks;
      // header against the reference
      if (!(std::isfinite(lb) && near(lb, lr)) || b.blocked() != ref.blocked) {
        check(false, "random: level or blocked() differ from the reference", lb, lr);
        std::fprintf(stderr, "   scenario %d tick %d kind %d asked %g moving %d dt %g blocked %d/%d\n", sc, t, use_kind,
                     static_cast<double>(asked), moving, static_cast<double>(dt), b.blocked(), ref.blocked);
        if (failures > 40) return;
      } else {
        ++checks;
      }
      for (int k = 0; k < 4; ++k) {
        if (!near(b.floor_of(kind_of(k)), ref.floor_of(k))) {
          check(false, "random: floor differs from the reference", b.floor_of(kind_of(k)), ref.floor_of(k));
          std::fprintf(stderr, "   scenario %d tick %d kind %d\n", sc, t, k);
        } else {
          ++checks;
        }
        check(b.floor_of(kind_of(k)) >= 0.0f && b.floor_of(kind_of(k)) <= p.cap[k], "random: floor within 0..cap");
      }
      // the invariants, on the header alone
      const bool valid = use_kind >= 0 && use_kind < 4 && asked > 0.0f && std::isfinite(asked);
      if (valid) {
        const float cap = p.cap[use_kind];
        check(lb <= std::max(asked, cap) + 1e-6f, "invariant: never above max(asked, cap)", lb, std::max(asked, cap));
        check(lb >= asked - 1e-6f, "invariant: never below asked", lb, asked);
        if (prev_drive && !broke_drive && prev_kind == use_kind && asked >= prev_asked) {
          check(lb >= prev_level - 1.5e-5f,"invariant: never decreasing within a drive", lb, prev_level);
        }
        if (b.blocked()) {
          check(!moving && (asked >= cap - 1e-5f || lb >= cap - 1e-4f), "invariant: blocked only still and at the limit", lb, cap);
        }
        prev_drive = true;
      } else {
        check(lb == 0.0f && !b.blocked(), "invariant: nothing asked -> 0 and not blocked", lb);
        prev_drive = false;
      }
      prev_kind = use_kind;
      prev_asked = asked;
      prev_level = lb;
    }
    ++st.scenarios;
  }
}

}  // namespace

int main() {
  worked_example(0.02f, 20);
  worked_example(0.066f, 66);
  worked_example(0.1f, 100);
  float_edge_cases();
  cap_cases();
  kind_change_and_lost_motion();
  bad_input();
  Stats st;
  random_scenarios(8000, 20261206u, st);
  std::printf("test_breakaway_accept: %ld checks, %ld scenarios, %ld ticks, %d failures\n", checks, st.scenarios,
              st.ticks, failures);
  return failures == 0 ? 0 : 1;
}
