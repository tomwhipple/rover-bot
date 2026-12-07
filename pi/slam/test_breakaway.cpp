// Host test of the breakaway controller (pi/slam/breakaway.hpp): a tiny plant (a static threshold S and a kinetic
// threshold K < S per kind of move) driven by the controller. Built with the repo's flags under ASan and UBSan.
// The controller was written by a local model; test_breakaway_accept.cpp checks it against a reference written from
// the rules alone, which is where the exact tick, float and bad-input cases live.
//
// What is checked, in the order it runs:
//  - the worked example: 0.35 until 0.40 s of stillness, then 0.40 / 0.45 / 0.50 / 0.55 at 0.40 / 0.60 / 0.80 / 1.00 s,
//    then it moves, stays at 0.55 and the floor is 0.55
//  - the next drives: 0.55 (floor 0.53 after), 0.53 (floor 0.51), 0.51 (raises to 0.56, floor 0.535)
//  - the cap (S = 0.95): never above 0.80, blocked() 1.0 s after reaching 0.80 and until the drive ends, false after
//    asked = 0, no floor learned, the next drive starts from max(asked, floor)
//  - pass-through: asked = 0.9 returns 0.9 on every tick; blocked after 1.0 s with S = 0.95
//  - kinds are separate: a pivot-left floor leaves the other kinds at 0; pivots never above 0.55 through raises
//  - a change of kind mid-drive starts a new drive (timers reset, blocked() false)
//  - motion lost mid-drive: rises again after wait_s from the level it had, no second learning in the same drive
//  - tick size does not matter (0.066 s ticks reach each level within one tick of the same times, same floor)
//  - bad input: NaN or negative asked returns 0 and ends the drive; dt_s NaN, negative, zero or 10 s is safe (10 s
//    counts as 0.5 s)
//  - set_floor clamps to 0..cap; reset clears floors and blocked()
//  - 2000 random plants with a fixed seed (never above max(asked, cap), never below asked, never decreasing within a
//    drive, moving or blocked() within 10 s, floors within 0..cap)
#include <cmath>
#include <cstdint>
#include <cstdio>

#include "breakaway.hpp"

namespace {

using rover::slam::Breakaway;
using rover::slam::MoveKind;

int failures = 0;

void check(bool ok, const char* what, double got = 0, double want = 0) {
  if (!ok) {
    std::fprintf(stderr, "FAIL: %s (got %g, want %g)\n", what, got, want);
    ++failures;
  }
}
void check_near(double got, double want, double tol, const char* what) { check(std::fabs(got - want) <= tol, what, got, want); }

// The plant: still, it starts to move on the next tick when the applied level is >= S; moving, it keeps moving at >= K.
struct Plant {
  float S;
  float K;
  bool moving = false;
  void apply(float level) { moving = level >= (moving ? K : S); }
};

// One tick of a drive against the plant, and the plant's answer to it (the plant is still at the start of a drive:
// the rover has stopped between drives).
float step(Breakaway& b, Plant& plant, MoveKind kind, float asked, float dt) {
  const float level = b.tick(kind, asked, plant.moving, dt);
  plant.apply(level);
  return level;
}

// A time that has passed `mark`: the sum of the tick lengths lands a hair either side of it, so a hair of slack, and
// the checks are at the tick after a mark for the same reason.
bool past(float t, float mark) { return t + 1e-5f >= mark; }

// Ends the drive the way a drive ends between moves: a tick that asks for nothing.
void rest(Breakaway& b, MoveKind kind) {
  const float level = b.tick(kind, 0.0f, false, 0.02f);
  check_near(level, 0.0, 1e-6, "rest: a tick that asks for nothing returns 0");
}

void level_at(float level, float want, float t, const char* what) {
  char msg[128];
  std::snprintf(msg, sizeof msg, "%s (at %.3f s)", what, t);
  check_near(level, want, 1e-4, msg);
}

// Worked example, forward, asked 0.35, S = 0.52, K = 0.30, ticks of 0.02 s: the applied level is 0.35 until 0.40 s of
// stillness, then 0.40, then 0.45 at 0.60 s, 0.50 at 0.80 s, 0.55 at 1.00 s; it then moves, stays at 0.55 for the rest
// of the drive, and the floor is 0.55.
void worked_example_test() {
  Breakaway b;
  Plant plant{0.52f, 0.30f};
  const float dt = 0.02f;
  const float mark_s[] = {0.40f, 0.60f, 0.80f, 1.00f};  // the tick that reaches the mark carries the new level
  const float mark_level[] = {0.40f, 0.45f, 0.50f, 0.55f};
  float t = 0.0f;
  int next = 0;
  for (int i = 1; i <= 60; ++i) {
    const float level = step(b, plant, MoveKind::kForward, 0.35f, dt);
    t += dt;
    if (i <= 19) level_at(level, 0.35f, t, "worked example: the level is 0.35 before 0.40 s of stillness");
    if (next < 4 && past(t, mark_s[next])) {
      level_at(level, mark_level[next], t, "worked example: the level");
      ++next;
    }
  }
  check(next == 4, "worked example: every mark was reached", next, 4);
  for (int i = 0; i < 20; ++i) {
    const float level = step(b, plant, MoveKind::kForward, 0.35f, dt);
    level_at(level, 0.55f, t, "worked example: the level stays at 0.55 once the rover moves");
    t += dt;
  }
  check_near(b.floor_of(MoveKind::kForward), 0.55, 1e-4, "worked example: the floor is the level it broke away at");
}

// The next drives with the same plant: the second starts at 0.55 and moves at once, and the floor sinks to 0.53; the
// third starts at 0.53 and sinks to 0.51; the fourth starts at 0.51, which is below S, raises to 0.56 after 0.40 s and
// learns 0.51 + 0.5 * (0.56 - 0.51) = 0.535.
void next_drives_test() {
  Breakaway b;
  Plant plant{0.52f, 0.30f};
  for (int i = 0; i < 80; ++i) step(b, plant, MoveKind::kForward, 0.35f, 0.02f);  // the drive of the worked example
  check_near(b.floor_of(MoveKind::kForward), 0.55, 1e-4, "next drives: the first drive learns 0.55");

  // The second: it starts at the floor, and moving at once at the floor lets the floor sink.
  rest(b, MoveKind::kForward);
  plant = Plant{0.52f, 0.30f};
  level_at(step(b, plant, MoveKind::kForward, 0.35f, 0.02f), 0.55f, 0.02f, "second drive: it starts at the floor");
  for (int i = 0; i < 20; ++i) {
    level_at(step(b, plant, MoveKind::kForward, 0.35f, 0.02f), 0.55f, 0.02f * static_cast<float>(i + 2),
             "second drive: it stays at the floor while it moves");
  }
  check_near(b.floor_of(MoveKind::kForward), 0.53, 1e-4, "second drive: the floor sinks to 0.53");

  // The third: the same again, one sink lower.
  rest(b, MoveKind::kForward);
  plant = Plant{0.52f, 0.30f};
  level_at(step(b, plant, MoveKind::kForward, 0.35f, 0.02f), 0.53f, 0.02f, "third drive: it starts at the floor");
  for (int i = 0; i < 20; ++i) {
    level_at(step(b, plant, MoveKind::kForward, 0.35f, 0.02f), 0.53f, 0.02f * static_cast<float>(i + 2),
             "third drive: it stays at the floor while it moves");
  }
  check_near(b.floor_of(MoveKind::kForward), 0.51, 1e-4, "third drive: the floor sinks to 0.51");

  // The fourth: the floor is now below S, so this drive is still for a while and raises to 0.56.
  rest(b, MoveKind::kForward);
  plant = Plant{0.52f, 0.30f};
  float t = 0.0f;
  bool moved = false;
  for (int i = 1; i <= 60; ++i) {
    const float level = step(b, plant, MoveKind::kForward, 0.35f, 0.02f);
    t += 0.02f;
    if (!moved) {
      check_near(level, past(t, 0.40f) ? 0.56f : 0.51f, 1e-4, "fourth drive: 0.51 until the first raise at 0.40 s");
      moved = plant.moving;
    }
  }
  check(moved, "fourth drive: the rover moved");
  check_near(b.floor_of(MoveKind::kForward), 0.535f, 1e-4, "fourth drive: the floor is halfway to 0.56");
}

// The cap: S = 0.95 is above the forward cap of 0.80, so the rover never breaks away. The level never goes above the
// cap, blocked() is true 1.0 s after the level first reaches it and stays true until the drive ends, no floor is
// learned, and the next drive starts again from max(asked, floor).
void cap_test() {
  Breakaway b;
  Plant plant{0.95f, 0.30f};
  const float dt = 0.02f;
  float t = 0.0f;
  float at_cap_t = -1.0f;
  float blocked_t = -1.0f;
  for (int i = 1; i <= 250; ++i) {  // 5 s
    const float level = step(b, plant, MoveKind::kForward, 0.35f, dt);
    t += dt;
    check(level <= 0.80f + 1e-4, "cap: the level never goes above the cap", level, 0.80);
    if (at_cap_t < 0.0f) {
      if (level >= 0.80f - 1e-4) at_cap_t = t;
    } else if (blocked_t < 0.0f && b.blocked()) {
      blocked_t = t;
    } else if (blocked_t >= 0.0f && !b.blocked()) {
      check(false, "cap: blocked() stays true until the drive ends", b.blocked(), 1);
    }
  }
  check(at_cap_t > 0.0, "cap: the level reaches the cap");
  check(blocked_t > 0.0, "cap: blocked() becomes true");
  check_near(blocked_t - at_cap_t, 1.0, dt + 1e-3, "cap: blocked() is a second after the level reaches the cap");
  check(b.blocked(), "cap: blocked() is still true at the end of the drive");
  check_near(b.floor_of(MoveKind::kForward), 0.0, 1e-6, "cap: no floor was learned");

  // The drive ends: blocked() is cleared, and the next drive starts from max(asked, floor).
  check_near(b.tick(MoveKind::kForward, 0.0f, false, dt), 0.0, 1e-6, "cap: the drive ends with a tick that asks for nothing");
  check(!b.blocked(), "cap: blocked() is cleared when the drive ends");
  Plant again{0.95f, 0.30f};
  level_at(step(b, again, MoveKind::kForward, 0.35f, dt), 0.35f, dt, "cap: the next drive starts at what is asked");
}

// Pass-through: asked at or above the cap, there is nothing to raise into, so the level asked for is what is applied
// (however far above the cap that is), and the rover is still called blocked after blocked_s.
void passthrough_test() {
  Breakaway b;
  Plant plant{0.95f, 0.30f};
  const float dt = 0.02f;
  float t = 0.0f;
  float blocked_t = -1.0f;
  for (int i = 1; i <= 100; ++i) {  // 2 s
    const float level = step(b, plant, MoveKind::kForward, 0.9f, dt);
    check_near(level, 0.9, 1e-6, "pass-through: the level is what is asked, never more");
    t += dt;
    if (blocked_t < 0.0f && b.blocked()) blocked_t = t;
  }
  check_near(blocked_t, 1.0, dt, "pass-through: blocked() a second in");
}

// Kinds are separate: a floor learned for a pivot left leaves the other kinds at 0, and through raises a pivot never
// goes above its own cap.
void kinds_test() {
  Breakaway b;
  Plant plant{0.50f, 0.20f};
  for (int i = 0; i < 80; ++i) step(b, plant, MoveKind::kPivotLeft, 0.30f, 0.02f);
  check_near(b.floor_of(MoveKind::kPivotLeft), 0.50, 1e-4, "kinds: a pivot left that broke away at 0.50 learns it");
  check_near(b.floor_of(MoveKind::kPivotRight), 0.0, 1e-6, "kinds: pivot right is still 0");
  check_near(b.floor_of(MoveKind::kForward), 0.0, 1e-6, "kinds: forward is still 0");
  check_near(b.floor_of(MoveKind::kReverse), 0.0, 1e-6, "kinds: reverse is still 0");

  Breakaway piv;
  Plant stuck{0.95f, 0.30f};
  for (int i = 0; i < 150; ++i) {  // 3 s: enough to reach the cap and be called blocked
    const float level = step(piv, stuck, MoveKind::kPivotLeft, 0.35f, 0.02f);
    check(level <= 0.55f + 1e-4, "kinds: a pivot never goes above 0.55 through raises", level, 0.55);
    check(level >= 0.35f - 1e-4, "kinds: a pivot never goes below what is asked", level, 0.35);
  }
  check(piv.blocked(), "kinds: a pivot that cannot break away is blocked");
}

// A change of kind in the middle of a drive (no tick that asks for nothing between) starts a new drive: the timers are
// the new kind's, and blocked() is false.
void kind_change_test() {
  Breakaway b;
  Plant plant{0.95f, 0.30f};  // nothing breaks away here: the drives are still from end to end
  const float dt = 0.02f;
  for (int i = 0; i < 200; ++i) step(b, plant, MoveKind::kForward, 0.35f, dt);  // 4 s: at the cap, blocked
  check(b.blocked(), "change of kind: the forward drive is blocked at the cap");

  // The very next tick asks for a pivot left instead: a new drive, with its own timers.
  float t = 0.0f;
  for (int i = 1; i <= 25; ++i) {
    const float pivot = step(b, plant, MoveKind::kPivotLeft, 0.30f, dt);
    t += dt;
    if (i == 1) {
      check(!b.blocked(), "change of kind: a new drive is not blocked");
      check_near(pivot, 0.30, 1e-6, "change of kind: the new drive starts at what is asked");
    } else if (past(t, 0.40f)) {
      check(pivot > 0.30f + 1e-4, "change of kind: the pivot raises after its own 0.40 s", pivot, 0.30);
    } else {
      check_near(pivot, 0.30, 1e-4, "change of kind: the pivot is at 0.30 before its own 0.40 s");
    }
  }
}

// Motion lost in mid-drive: the rover stops although the level is the one that broke it away. The level starts rising
// again after wait_s of stillness, from the level it had, and the floor is not learned a second time in the drive.
void motion_lost_test() {
  Breakaway b;
  Plant plant{0.52f, 0.30f};
  const float dt = 0.02f;
  for (int i = 0; i < 60; ++i) step(b, plant, MoveKind::kForward, 0.35f, dt);
  check_near(b.floor_of(MoveKind::kForward), 0.55, 1e-4, "motion lost: the drive broke away at 0.55 and learned it");

  // The rover is on a mat now: both of the plant's thresholds are above the level it is given (K alone would have it
  // start again at S).
  plant.K = 0.90f;
  plant.S = 0.90f;
  step(b, plant, MoveKind::kForward, 0.35f, dt);  // the tick that shows the rover has stopped
  check(!plant.moving, "motion lost: the plant has stopped");

  float t = 0.0f;
  float raised_t = -1.0f;
  for (int i = 1; i <= 60; ++i) {
    const float level = step(b, plant, MoveKind::kForward, 0.35f, dt);
    t += dt;
    check(level >= 0.55f - 1e-4, "motion lost: the level does not drop below the one it had", level, 0.55);
    check(level <= 0.80f + 1e-4, "motion lost: the level does not go above the cap", level, 0.80);
    if (raised_t < 0.0f && level > 0.55f + 1e-4) {
      raised_t = t;
      check_near(level, 0.60, 1e-4, "motion lost: the raise resumes from the level it had, one step on");
    }
  }
  check(raised_t > 0.0f, "motion lost: the level rises again");
  check_near(raised_t, 0.40, dt + 1e-3, "motion lost: the rise waits its wait_s of stillness");
  check_near(b.floor_of(MoveKind::kForward), 0.55, 1e-4, "motion lost: no second learning in the same drive");
}

// Tick size does not matter: the worked example with ticks of 0.066 s reaches each level within one tick of the same
// times, and ends with the same floor.
void tick_size_test() {
  Breakaway b;
  Plant plant{0.52f, 0.30f};
  const float dt = 0.066f;
  const float mark_s[] = {0.40f, 0.60f, 0.80f, 1.00f};
  const float mark_level[] = {0.40f, 0.45f, 0.50f, 0.55f};
  float reached[4] = {-1.0f, -1.0f, -1.0f, -1.0f};
  float t = 0.0f;
  for (int i = 0; i < 40; ++i) {  // 2.64 s: enough to break away, move and learn
    const float level = step(b, plant, MoveKind::kForward, 0.35f, dt);
    t += dt;
    for (int j = 0; j < 4; ++j) {
      if (reached[j] < 0.0f && std::fabs(level - mark_level[j]) < 1e-4) reached[j] = t;
    }
  }
  for (int j = 0; j < 4; ++j) {
    check(reached[j] > 0.0f, "tick size: the level is reached at all", mark_level[j], mark_s[j]);
    if (reached[j] > 0.0f) {
      check(reached[j] >= mark_s[j] - dt && reached[j] <= mark_s[j] + dt + 1e-3,
            "tick size: each level is within one tick of the time in the 0.02 s drive", reached[j] - mark_s[j], 0.0);
    }
  }
  check_near(b.floor_of(MoveKind::kForward), 0.55, 1e-4, "tick size: the same floor");
}

// Bad input: an ask that is not a level, and a dt that is not a time.
void bad_input_test() {
  const float nan = std::nanf("");
  Breakaway b;
  Plant plant{0.52f, 0.30f};
  for (int i = 0; i < 30; ++i) step(b, plant, MoveKind::kForward, 0.35f, 0.02f);
  const float risen = step(b, plant, MoveKind::kForward, 0.35f, 0.02f);
  check(risen > 0.35f + 1e-4, "bad input: the drive has risen by now", risen, 0.35);
  check_near(b.tick(MoveKind::kForward, nan, true, 0.02f), 0.0, 1e-6, "bad input: a NaN ask returns 0");
  check_near(b.tick(MoveKind::kForward, -0.5f, true, 0.02f), 0.0, 1e-6, "bad input: a negative ask returns 0");
  // The drive is over: the next tick starts again at what is asked, not at the level it had risen to.
  check_near(step(b, plant, MoveKind::kForward, 0.35f, 0.02f), 0.35, 1e-4,
             "bad input: the drive ended: the next tick starts again at what is asked");

  // A dt that is not a time counts as no time at all: no raise, however long the run.
  const float no_time[] = {nan, -1.0f, -0.0f, 0.0f};
  for (int j = 0; j < 4; ++j) {
    Breakaway d;
    Plant p{0.52f, 0.30f};
    for (int i = 0; i < 50; ++i) {
      const float level = d.tick(MoveKind::kForward, 0.35f, p.moving, no_time[j]);
      p.apply(level);
      check(level >= 0.35f - 1e-4 && level <= 0.80f + 1e-4, "bad input: the level stays within its limits", level, 0.35);
      check_near(level, 0.35, 1e-4, "bad input: a dt that is not a time earns no raise");
    }
  }
  // A dt that is far too long counts as half a second, not as the whole of it: one raise, not five.
  const float long_dt[] = {10.0f, 1e30f};
  for (int j = 0; j < 2; ++j) {
    Breakaway ten;
    Plant p{0.52f, 0.30f};
    check_near(ten.tick(MoveKind::kForward, 0.35f, p.moving, long_dt[j]), 0.40, 1e-4,
               "bad input: a 10 s tick counts as 0.5 s");
    check_near(ten.tick(MoveKind::kForward, 0.35f, p.moving, long_dt[j]), 0.55, 1e-4,
               "bad input: two 10 s ticks are 1 s of stillness: four raises");
  }
}

// set_floor clamps to 0..cap of that kind and is what the next drive starts from; reset forgets the floors and the
// blocked flag.
void floor_io_test() {
  Breakaway b;
  b.set_floor(MoveKind::kForward, 0.5f);
  check_near(b.floor_of(MoveKind::kForward), 0.5, 1e-6, "set_floor: a level within the cap is kept");
  b.set_floor(MoveKind::kForward, 1.5f);
  check_near(b.floor_of(MoveKind::kForward), 0.80, 1e-6, "set_floor: a level above the cap is clamped to it");
  b.set_floor(MoveKind::kForward, -0.5f);
  check_near(b.floor_of(MoveKind::kForward), 0.0, 1e-6, "set_floor: a negative level is clamped to 0");
  b.set_floor(MoveKind::kPivotRight, 0.9f);
  check_near(b.floor_of(MoveKind::kPivotRight), 0.55, 1e-6, "set_floor: a pivot is clamped to its own cap");

  Breakaway starts;
  starts.set_floor(MoveKind::kForward, 0.5f);
  Plant stuck{0.95f, 0.30f};
  check_near(step(starts, stuck, MoveKind::kForward, 0.35f, 0.02f), 0.5, 1e-4,
             "set_floor: the next drive starts at max(asked, floor)");

  Breakaway r;
  Plant plant{0.95f, 0.30f};
  for (int i = 0; i < 200; ++i) step(r, plant, MoveKind::kForward, 0.35f, 0.02f);  // 4 s: blocked at the cap
  r.set_floor(MoveKind::kReverse, 0.4f);
  check(r.blocked(), "reset: the drive was blocked");
  r.reset();
  check(!r.blocked(), "reset: blocked() is cleared");
  check_near(r.floor_of(MoveKind::kForward), 0.0, 1e-6, "reset: the floor is forgotten");
  check_near(r.floor_of(MoveKind::kReverse), 0.0, 1e-6, "reset: a restored floor is forgotten too");
}

// A fixed-seed random source, so that the same 2000 plants are drawn every run.
struct Rng {
  std::uint32_t s = 0x2545f491u;
  std::uint32_t next() {
    s ^= s << 13;
    s ^= s >> 17;
    s ^= s << 5;
    return s;
  }
  float unit() { return static_cast<float>(next() >> 8) * (1.0f / 16777216.0f); }  // 0 .. 1
  float range(float lo, float hi) { return lo + (hi - lo) * unit(); }
};

// Random plants: 2000 cases, each a kind, a level asked for, a plant (S and K) and 10 s of ticks of a random length.
// The level never goes above max(asked, cap), never below asked and never falls within a drive; within 10 s the rover
// is either moving or blocked; a floor stays within 0..cap of its kind.
void random_test() {
  Rng rng;
  constexpr float kCap[rover::slam::kMoveKinds] = {0.80f, 0.80f, 0.55f, 0.55f};
  for (int c = 0; c < 2000; ++c) {
    const std::size_t k = static_cast<std::size_t>(rng.next() % 4);
    const auto kind = static_cast<MoveKind>(k);
    const float asked = rng.range(0.1f, 1.0f);
    const float S = rng.range(0.1f, 1.2f);
    const float K = rng.range(0.05f, S);
    const float hi = asked > kCap[k] ? asked : kCap[k];
    Breakaway b;
    Plant plant{S, K};
    double t = 0.0;
    float prev = 0.0f;
    bool first = true;
    bool too_high = false, too_low = false, fell = false, floor_out = false, stuck = false;
    while (t < 10.0) {
      const float dt = rng.range(0.01f, 0.1f);
      const float level = step(b, plant, kind, asked, dt);
      t += dt;
      if (!(level <= hi + 1e-4)) too_high = true;
      if (!(level >= asked - 1e-4)) too_low = true;
      if (!first && !(level >= prev - 1e-4)) fell = true;
      first = false;
      prev = level;
      for (std::size_t j = 0; j < rover::slam::kMoveKinds; ++j) {
        const float f = b.floor_of(static_cast<MoveKind>(j));
        if (!(f >= -1e-6 && f <= kCap[j] + 1e-6)) floor_out = true;
      }
    }
    // Within 10 s of driving the rover is either moving or blocked.
    if (!(plant.moving || b.blocked())) stuck = true;
    if (too_high || too_low || fell || floor_out || stuck) {
      std::fprintf(stderr,
                   "FAIL: random case %d: kind %zu asked %g S %g K %g: %s%s%s%s%s\n", c, k, asked, S, K,
                   too_high ? "above max(asked, cap) " : "", too_low ? "below asked " : "", fell ? "fell in a drive " : "",
                   floor_out ? "a floor outside 0..cap " : "", stuck ? "neither moving nor blocked at 10 s" : "");
      ++failures;
    }
  }
}

}  // namespace

int main() {
  worked_example_test();
  next_drives_test();
  cap_test();
  passthrough_test();
  kinds_test();
  kind_change_test();
  motion_lost_test();
  tick_size_test();
  bad_input_test();
  floor_io_test();
  random_test();
  if (failures != 0) {
    std::fprintf(stderr, "pi/slam/breakaway: %d failed\n", failures);
    return 1;
  }
  std::printf("pi/slam/breakaway: ok\n");
  return 0;
}