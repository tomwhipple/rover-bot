// Host test of the rover's trail (pi/slam/trail.hpp): which poses are kept, the flags they carry, the
// spacings as they grow, the revision, and the invariants a long random walk must never break. Every
// expected count and every expected point is worked out by hand in the comment beside its check, with
// spacings and steps that are exact in binary (multiples of 1/64, 1/32, 1/128, ...); the expectations are
// not computed with a copy of the code under test.
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <limits>

#include "trail.hpp"

namespace {

int failures = 0;

void check(bool ok, const char* what, long long got = 0, long long want = 0) {
  if (!ok) {
    std::fprintf(stderr, "FAIL: %s (got %lld, want %lld)\n", what, got, want);
    ++failures;
  }
}
void check_eq(long long got, long long want, const char* what) { check(got == want, what, got, want); }
// The x values here are exact multiples of 1/1024, so x * 1024 is an integer and the comparison is exact.
void check_x(float got_x, int want_scaled, const char* what) {
  check_eq(static_cast<long long>(std::lround(got_x * 1024.0f)), want_scaled, what);
}
void check_near(float got, float want, const char* what) {
  // For the path-length sums, where the order of the additions rounds; a tolerance of 1e-4 relative.
  const float d = std::fabs(got - want);
  check(d <= 1e-4f * (1.0f + std::fabs(want)), what, static_cast<long long>(got * 10000),
        static_cast<long long>(want * 10000));
}

const float kPi = 3.1415927f;     // pi, as a float
const float kTwoPi = 6.2831855f;  // 2 pi, as a float

// A straight line of 65 poses at 0.015625 m steps from x = 0, on the trail the task gives as its example
// (Trail<64>, spacing_m 0.0625, spacing_rad 0.125, jump 0.25). The pose is kept when the distance from
// the last kept point reaches 0.0625 m, which is every 4th pose (4 * 0.015625 = 0.0625). Kept: k = 0, 4,
// 8, ..., 64, which is 17 points at x = 0, 0.0625, 0.125, ..., 1.0 (the j-th at x = 0.0625 * j). Only the
// first starts a segment (no jump, no break). path_length_m sums the 16 gaps of exactly 0.0625 m between
// consecutive kept points (the step into the first, a segment start, is skipped): 16 * 0.0625 = 1.0.
void straight_line_test() {
  rover::slam::Trail<64> t(0.0625f, 0.125f, 0.25f);
  int kept = 0;
  for (int k = 0; k < 65; ++k) {
    const float x = static_cast<float>(k) * 0.015625f;  // exact: k/64
    const bool r = t.add(x, 0.0f, 0.0f, static_cast<std::uint32_t>(k), false);
    check(r == (k % 4 == 0), "straight line: kept every 4th pose", k, k % 4 == 0);
    if (r) ++kept;
  }
  check_eq(kept, 17, "straight line: 17 kept");
  check_eq(static_cast<long long>(t.size()), 17, "straight line: size");
  for (int j = 0; j < 17; ++j) {
    check_x(t[j].x_m, j * 64, "straight line: kept x = 0.0625 * j");  // 0.0625 * j * 1024 = j * 64
    check(((t[j].flags & rover::slam::kTrailSegmentStart) != 0) == (j == 0),
          "straight line: only the first point starts a segment", j, j == 0);
  }
  check_near(t.path_length_m(), 1.0f, "straight line: path length 16 * 0.0625");
}

// Turning on the spot in 0.03125 rad steps for more than a full turn: 205 poses, headings 0 .. 204 *
// 0.03125 = 6.375 rad > 2 pi, each given already wrapped into (-pi, pi]. spacing_rad is 0.125 = 4 steps,
// so the pose is kept every 4th step: k = 0, 4, ..., 204, which is 52 points. x = y = 0, so the distance
// clause never keeps and the step is 0 (never a jump). Where the heading wraps from +pi to -pi (between
// k = 100, h = 3.125, and k = 101, h = 3.15625 -> -3.1269) the wrapped difference stays small (0.03125,
// 0.0625, 0.09375, all < 0.125), so no extra point is kept there; the next kept point, k = 104, has a
// wrapped difference of exactly 0.125 (all these values are exact in binary), so none is missing.
void turning_test() {
  rover::slam::Trail<128> t(0.25f, 0.125f, 2.0f);
  int kept = 0;
  for (int k = 0; k < 205; ++k) {
    float h = static_cast<float>(k) * 0.03125f;  // exact: k/32
    if (h > kPi) h -= kTwoPi;                     // wrap into (-pi, pi]; one subtraction is exact here
    const bool r = t.add(0.0f, 0.0f, h, static_cast<std::uint32_t>(k), false);
    check(r == (k % 4 == 0), "turning: kept every 4th step", k, k % 4 == 0);
    if (r) ++kept;
  }
  check_eq(kept, 52, "turning: 52 kept");
  check_eq(static_cast<long long>(t.size()), 52, "turning: size");
}

// A pose that neither moved nor turned enough is not kept, and a slow creep of many tiny steps IS kept once
// the distance from the last kept point reaches the spacing (rule 3d measures from the last kept point, not
// from the last offered pose). spacing_m 0.125, step 0.03125: the distance from the last kept point
// reaches 0.125 every 4 offered steps, so the creep is kept every 4th. If the rule measured from the last
// offered pose instead, each step (0.03125 < 0.125) would never keep and nothing after the first would be
// kept; it does not, because the distance accumulates from the last kept point.
void creep_test() {
  rover::slam::Trail<128> t(0.125f, 0.5f, 2.0f);
  check(t.add(0.0f, 0.0f, 0.0f, 0, false), "creep: first pose kept");
  // A pose that has not moved at all: distance 0 < 0.125, heading 0 < 0.5, no by-hand change -> not kept.
  check(!t.add(0.0f, 0.0f, 0.0f, 1, false), "creep: a pose that did not move is not kept");
  // The slow creep: 0.03125 m steps. Kept when the distance from the last kept point reaches 0.125,
  // which is every 4th offered step (k = 4, 8, ..., 32): 8 more, 9 kept in all.
  int kept = 1;
  for (int k = 1; k < 36; ++k) {
    const float x = static_cast<float>(k) * 0.03125f;
    const bool r = t.add(x, 0.0f, 0.0f, static_cast<std::uint32_t>(k), false);
    check(r == (k % 4 == 0), "creep: kept every 4th from the last kept point", k, k % 4 == 0);
    if (r) ++kept;
  }
  check_eq(kept, 9, "creep: 9 kept");
  check_eq(static_cast<long long>(t.size()), 9, "creep: size");
}

// By-hand changes: on, off, on again, each change kept at once with the right flags and no segment start.
// The poses move a little each time (less than the spacing 0.25), so only the by-hand change keeps them.
void by_hand_test() {
  rover::slam::Trail<128> t(0.25f, 0.5f, 2.0f);
  check(t.add(0.0f, 0.0f, 0.0f, 0, false), "by-hand: first pose kept");
  check(!t.add(0.03125f, 0.0f, 0.0f, 1, false), "by-hand: a small step is not kept");
  // by-hand on: the change keeps it, kTrailByHand set, no segment start.
  check(t.add(0.0625f, 0.0f, 0.0f, 2, true), "by-hand: the change to on is kept");
  check((t[1].flags & rover::slam::kTrailByHand) != 0, "by-hand: kTrailByHand set");
  check((t[1].flags & rover::slam::kTrailSegmentStart) == 0, "by-hand: no segment start");
  // by-hand off: kept again, flag clear, no segment start.
  check(t.add(0.09375f, 0.0f, 0.0f, 3, false), "by-hand: the change to off is kept");
  check((t[2].flags & rover::slam::kTrailByHand) == 0, "by-hand: kTrailByHand clear");
  check((t[2].flags & rover::slam::kTrailSegmentStart) == 0, "by-hand: no segment start");
  // by-hand on again: kept, flag set, no segment start.
  check(t.add(0.125f, 0.0f, 0.0f, 4, true), "by-hand: the change to on again is kept");
  check((t[3].flags & rover::slam::kTrailByHand) != 0, "by-hand: kTrailByHand set again");
  check((t[3].flags & rover::slam::kTrailSegmentStart) == 0, "by-hand: no segment start again");
  check_eq(static_cast<long long>(t.size()), 4, "by-hand: 4 kept");
}

// A jump (a step of 0.5 m, greater than jump_m 0.25): kept with kTrailSegmentStart; path_length_m does
// not include the jump. A slow drift where every step is small never counts as a jump however far it goes
// in total: the jump is the STEP from the last offered pose, not the total distance.
void jump_test() {
  rover::slam::Trail<128> t(0.0625f, 0.5f, 0.25f);
  check(t.add(0.0f, 0.0f, 0.0f, 0, false), "jump: first pose kept");
  check(!t.add(0.03125f, 0.0f, 0.0f, 1, false), "jump: a small step is not kept");
  // The last offered pose is at x = 0.03125; a step of 0.5 m from it (to x = 0.53125) is greater than
  // jump_m 0.25, so this is a jump: kept with kTrailSegmentStart.
  check(t.add(0.53125f, 0.0f, 0.0f, 2, false), "jump: the jump is kept");
  check((t[1].flags & rover::slam::kTrailSegmentStart) != 0, "jump: kTrailSegmentStart set");
  // path_length_m skips the step INTO the segment start, so the jump is not counted. The only kept points
  // are x = 0 (segment start) and x = 0.53125 (segment start); the step into the second is skipped, so the
  // path length is 0.
  check_near(t.path_length_m(), 0.0f, "jump: the jump is not in the path length");
  // A slow drift of 200 steps of 0.01 m (1.99 m in total, far more than jump_m 0.25) with spacing 0.5:
  // no single step exceeds jump_m, so no jump and no segment start after the first.
  rover::slam::Trail<128> d(0.5f, 0.5f, 0.25f);
  int segments = 0;
  for (int k = 0; k < 200; ++k) {
    const bool r = d.add(static_cast<float>(k) * 0.01f, 0.0f, 0.0f, static_cast<std::uint32_t>(k), false);
    if (r && (d[d.size() - 1].flags & rover::slam::kTrailSegmentStart) != 0) ++segments;
  }
  check_eq(segments, 1, "drift: only the first point starts a segment");
}

// break_segment(): the next pose is kept with kTrailSegmentStart even if it has not moved; called twice it
// still breaks once; called on an empty trail it changes nothing visible.
void break_test() {
  rover::slam::Trail<128> t(0.25f, 0.5f, 2.0f);
  check(t.add(0.0f, 0.0f, 0.0f, 0, false), "break: first pose kept");
  check(!t.add(0.03125f, 0.0f, 0.0f, 1, false), "break: a small step is not kept");
  t.break_segment();
  // The next pose has not moved (x is still 0.03125), but the break keeps it with a segment start.
  check(t.add(0.03125f, 0.0f, 0.0f, 2, false), "break: the pose after the break is kept");
  check((t[1].flags & rover::slam::kTrailSegmentStart) != 0, "break: kTrailSegmentStart set");
  // Called twice before an add, it still breaks once: the next pose is kept with one segment start.
  t.break_segment();
  t.break_segment();
  check(t.add(0.0625f, 0.0f, 0.0f, 3, false), "break: twice still breaks once");
  check((t[2].flags & rover::slam::kTrailSegmentStart) != 0, "break: one segment start");
  // On an empty trail it changes nothing visible: the first pose is kept with a segment start anyway.
  rover::slam::Trail<128> e(0.25f, 0.5f, 2.0f);
  e.break_segment();
  check_eq(static_cast<long long>(e.size()), 0, "break: empty trail, break changes nothing");
  check(e.add(0.0f, 0.0f, 0.0f, 0, false), "break: the first pose after a break is kept");
  check((e[0].flags & rover::slam::kTrailSegmentStart) != 0, "break: the first pose starts a segment");
}

// Filling a Trail<16> exactly. spacing_m 0.0625, step 0.015625: the pose is kept every 4th (4 * 0.015625
// = 0.0625). The 16 kept points are the j-th at x = 0.0625 * j (j = 0 .. 15), i.e. x = 0 .. 0.9375. The
// 17th kept point (x = 1.0) finds the trail full. Thinning (spacing 0.0625 < 8 * 0.0625 = 0.5): the oldest
// (x = 0) and the newest (x = 0.9375) are kept; the 14 middle points are removable and lose every second
// one (7 removed). size 16 - 7 = 9, not > 3 * 16 / 4 = 12, so no oldest-points rule. Both spacings double
// (0.125 and 0.5). The 17th point is appended: size 10. The oldest (x = 0) and the newest old point
// (x = 0.9375) remain. The next pose (x = 1.125, 0.125 from the last) is kept at the doubled spacing.
void fill_test() {
  rover::slam::Trail<16> t(0.0625f, 0.25f, 2.0f);
  int kept = 0;
  for (int k = 0; k <= 60; k += 4) {  // the 16 kept points, x = 0.015625 * k = 0.0625 * (k / 4)
    const bool r = t.add(static_cast<float>(k) * 0.015625f, 0.0f, 0.0f, static_cast<std::uint32_t>(k),
                         false);
    check(r, "fill: kept while filling", k, 1);
    if (r) ++kept;
  }
  check_eq(kept, 16, "fill: 16 kept before the 17th");
  check_eq(static_cast<long long>(t.size()), 16, "fill: size 16 before the 17th");
  check_x(t[0].x_m, 0, "fill: oldest is x = 0");
  check_x(t[15].x_m, 9375 * 1024 / 10000, "fill: newest old point is x = 0.9375");  // 0.9375 * 1024 = 960
  // The 17th kept point (x = 1.0) finds the trail full and triggers thinning.
  check(t.add(1.0f, 0.0f, 0.0f, 64, false), "fill: the 17th is kept");
  check_eq(static_cast<long long>(t.size()), 10, "fill: size 10 after thinning + append");
  check_near(t.spacing_m(), 0.125f, "fill: spacing_m doubled");
  check_near(t.spacing_rad(), 0.5f, "fill: spacing_rad doubled");
  check_x(t[0].x_m, 0, "fill: the oldest point remains");
  bool has_newest_old = false;
  for (std::size_t i = 0; i < t.size(); ++i)
    if (std::fabs(t[i].x_m - 0.9375f) < 1e-5f) has_newest_old = true;
  check(has_newest_old, "fill: the newest old point remains");
  // The next pose is kept at the doubled spacing 0.125 (0.125 from the last kept point, x = 1.0).
  check(t.add(1.125f, 0.0f, 0.0f, 65, false), "fill: the next pose is kept at the doubled spacing");
}

// Thinning keeps every segment-start point and every by-hand change point. spacing_m 0.0625, jump 0.1.
// Sixteen kept points are built (x = 0.0625 * j for j = 0 .. 15, except a jump at the 6th): the point
// with t_ms 5 is a jump (a 0.5 m step, a segment start) and the point with t_ms 8 is a by-hand change.
// The 17th (t_ms 16) triggers thinning. The removable points are t_ms 1,2,3,4,6,7,9,10,11,12,13,14 (12 of
// them); the alternation keeps t_ms 1,3,6,9,11,13 and removes t_ms 2,4,7,10,12,14. t_ms 5 (segment start)
// and t_ms 8 (by-hand change) are not removable, so both survive. size after: 10 thinned + 1 appended =
// 11 (10 is not > 12, so no oldest-points rule).
void thinning_protection_test() {
  rover::slam::Trail<16> t(0.0625f, 0.25f, 0.1f);
  // t_ms 0..4: x = 0, 0.0625, 0.125, 0.1875, 0.25, all kept by distance (0.0625 each).
  for (int j = 0; j < 5; ++j)
    check(t.add(static_cast<float>(j) * 0.0625f, 0.0f, 0.0f, static_cast<std::uint32_t>(j), false),
          "protection: kept while filling", j, 1);
  // t_ms 5: a jump of 0.5 m from x = 0.25 (to x = 0.75), kept with a segment start.
  check(t.add(0.75f, 0.0f, 0.0f, 5, false), "protection: the jump is kept");
  // t_ms 6, 7: x = 0.8125, 0.875, kept by distance.
  check(t.add(0.8125f, 0.0f, 0.0f, 6, false), "protection: kept");
  check(t.add(0.875f, 0.0f, 0.0f, 7, false), "protection: kept");
  // t_ms 8: a by-hand change (x = 0.9375), kept with kTrailByHand.
  check(t.add(0.9375f, 0.0f, 0.0f, 8, true), "protection: the by-hand change is kept");
  // t_ms 9..15: x = 1.0 .. 1.375 (0.0625 each), all by-hand (no further change), kept by distance.
  for (int j = 9; j <= 15; ++j)
    check(t.add(static_cast<float>(j) * 0.0625f + 0.4375f, 0.0f, 0.0f, static_cast<std::uint32_t>(j), true),
          "protection: kept while filling", j, 1);
  check_eq(static_cast<long long>(t.size()), 16, "protection: 16 kept before the 17th");
  // t_ms 16: x = 1.4375, 0.0625 from the last, kept; the trail is full, so thinning runs.
  check(t.add(1.4375f, 0.0f, 0.0f, 16, false), "protection: the 17th is kept");
  check_eq(static_cast<long long>(t.size()), 11, "protection: size 11 after thinning + append");
  // The segment-start point (t_ms 5) and the by-hand point (t_ms 8) both survive.
  bool seg5 = false, hand8 = false;
  for (std::size_t i = 0; i < t.size(); ++i) {
    if (t[i].t_ms == 5 && (t[i].flags & rover::slam::kTrailSegmentStart) != 0) seg5 = true;
    if (t[i].t_ms == 8 && (t[i].flags & rover::slam::kTrailByHand) != 0) hand8 = true;
  }
  check(seg5, "protection: the segment-start point survives thinning");
  check(hand8, "protection: the by-hand point survives thinning");
}

// The spacing limit: after three thinnings the spacing is 8 times the first value; the next time the trail
// is full the oldest points go, size() is N / 2 plus the new point, and the oldest remaining point has
// kTrailSegmentStart. spacing0 0.0625: three thinnings give 0.0625 * 2^3 = 0.5 = 8 * 0.0625, so the next
// time the trail is full there is no thinning (0.5 is not < 0.5) and the oldest-points rule (16 > 12) cuts
// it to N / 2 = 8 before the new point is appended: size 9.
void spacing_limit_test() {
  rover::slam::Trail<16> t(0.0625f, 0.25f, 2.0f);
  float x = 0.0f;
  // Three thinnings. Each: fill to 16 with points one spacing apart (each kept), then add one more (the
  // 17th) so the trail is full and a thinning runs, doubling both spacings.
  for (int thin = 0; thin < 3; ++thin) {
    for (int guard = 0; t.size() < 16 && guard < 100; ++guard) {
      x += t.spacing_m();
      check(t.add(x, 0.0f, 0.0f, 3000 + static_cast<std::uint32_t>(x * 1000), false),
            "spacing limit: a point one spacing apart is kept", thin, 1);
    }
    x += t.spacing_m();
    check(t.add(x, 0.0f, 0.0f, 4000 + static_cast<std::uint32_t>(x * 1000), false),
          "spacing limit: the 17th is kept", thin, 1);
  }
  check_near(t.spacing_m(), 0.5f, "spacing limit: 8 times the first after three thinnings");
  check_near(t.spacing_rad(), 2.0f, "spacing limit: spacing_rad also grew");
  // The next time the trail is full: fill to 16, then add one more. No thinning (the spacing is at the
  // limit); the oldest-points rule cuts 16 to 8, the new point is appended: size 9.
  for (int guard = 0; t.size() < 16 && guard < 100; ++guard) {
    x += t.spacing_m();
    check(t.add(x, 0.0f, 0.0f, 5000 + static_cast<std::uint32_t>(x * 1000), false),
          "spacing limit: a point one spacing apart is kept", guard, 1);
  }
  x += t.spacing_m();
  check(t.add(x, 0.0f, 0.0f, 6000, false), "spacing limit: the next full add is kept");
  check_eq(static_cast<long long>(t.size()), 9, "spacing limit: size N/2 + 1");
  check((t[0].flags & rover::slam::kTrailSegmentStart) != 0,
        "spacing limit: the oldest remaining point starts a segment");
}

// The worst case for thinning: a trail made only of segment starts (every pose a jump). Thinning removes
// nothing (every point has kTrailSegmentStart, so none is removable), the oldest-points rule applies, and
// the trail never exceeds N. spacing 0.0625, jump 0.1: every 0.5 m step is a jump, kept with a segment
// start.
void worst_case_test() {
  rover::slam::Trail<16> t(0.0625f, 0.25f, 0.1f);
  float x = 0.0f;
  for (int k = 0; k < 100; ++k) {
    x += 0.5f;  // a jump every time
    t.add(x, 0.0f, 0.0f, static_cast<std::uint32_t>(k), false);
    check(static_cast<long long>(t.size()) <= 16, "worst case: the trail never exceeds N",
          static_cast<long long>(t.size()), 16);
    bool all_segments = true;
    for (std::size_t i = 0; i < t.size(); ++i)
      if ((t[i].flags & rover::slam::kTrailSegmentStart) == 0) all_segments = false;
    check(all_segments, "worst case: every point is a segment start");
    check((t[0].flags & rover::slam::kTrailSegmentStart) != 0,
          "worst case: the oldest starts a segment");
  }
}

// Non-finite input (NaN and infinity in each of the three fields): refused, size, revision and the
// following behaviour unchanged. A refused pose changes nothing at all, not even the remembered last
// offered pose (checked at the end: the step of the next valid pose is still measured from the pose before
// the refusals).
void non_finite_test() {
  rover::slam::Trail<128> t(0.0625f, 0.5f, 0.25f);
  check(t.add(0.0f, 0.0f, 0.0f, 0, false), "non-finite: first pose kept");
  const std::uint32_t rev0 = t.revision();
  const std::size_t sz0 = t.size();
  const float nan = std::nanf("");
  const float inf = std::numeric_limits<float>::infinity();
  // NaN in each field, then +inf and -inf in each field: all nine are refused.
  check(!t.add(nan, 0.0f, 0.0f, 1, false), "non-finite: NaN x refused");
  check(!t.add(0.0f, nan, 0.0f, 2, false), "non-finite: NaN y refused");
  check(!t.add(0.0f, 0.0f, nan, 3, false), "non-finite: NaN heading refused");
  check(!t.add(inf, 0.0f, 0.0f, 4, false), "non-finite: +inf x refused");
  check(!t.add(0.0f, inf, 0.0f, 5, false), "non-finite: +inf y refused");
  check(!t.add(0.0f, 0.0f, inf, 6, false), "non-finite: +inf heading refused");
  check(!t.add(-inf, 0.0f, 0.0f, 7, false), "non-finite: -inf x refused");
  check(!t.add(0.0f, -inf, 0.0f, 8, false), "non-finite: -inf y refused");
  check(!t.add(0.0f, 0.0f, -inf, 9, false), "non-finite: -inf heading refused");
  // size and revision unchanged by the refusals.
  check_eq(static_cast<long long>(t.size()), static_cast<long long>(sz0), "non-finite: size unchanged");
  check_eq(static_cast<long long>(t.revision()), static_cast<long long>(rev0),
           "non-finite: revision unchanged");
  // The following behaviour is unchanged: the last offered pose is still the first pose (x = 0), so a step
  // of 0.53125 m from it is still a jump (greater than jump_m 0.25), kept with a segment start.
  check(t.add(0.53125f, 0.0f, 0.0f, 10, false), "non-finite: the next jump is still kept");
  check((t[1].flags & rover::slam::kTrailSegmentStart) != 0,
        "non-finite: the step is still measured from the pose before the refusals");
}

// clear(): empty, spacings back to the constructor's values, revision one higher (never back to 0), and
// the next pose kept with kTrailSegmentStart. A thinning is run first so the spacings have grown, then
// clear() must put them back.
void clear_test() {
  rover::slam::Trail<16> t(0.0625f, 0.25f, 2.0f);
  // Fill to 16 and add one more so a thinning runs and the spacings double to 0.125 and 0.5.
  float x = 0.0f;
  for (int guard = 0; t.size() < 16 && guard < 100; ++guard) {
    x += t.spacing_m();
    t.add(x, 0.0f, 0.0f, static_cast<std::uint32_t>(guard), false);
  }
  x += t.spacing_m();
  t.add(x, 0.0f, 0.0f, 100, false);  // the 17th: thinning, spacings now 0.125 and 0.5
  check_near(t.spacing_m(), 0.125f, "clear: spacing grew before clear");
  const std::uint32_t rev_before = t.revision();
  t.clear();
  check_eq(static_cast<long long>(t.size()), 0, "clear: empty");
  check_near(t.spacing_m(), 0.0625f, "clear: spacing_m back to the constructor's");
  check_near(t.spacing_rad(), 0.25f, "clear: spacing_rad back to the constructor's");
  check_eq(static_cast<long long>(t.revision()), static_cast<long long>(rev_before) + 1,
           "clear: revision one higher");
  check(t.revision() != 0, "clear: revision never back to 0");
  // The next pose is kept with kTrailSegmentStart.
  check(t.add(0.0f, 0.0f, 0.0f, 200, false), "clear: the next pose is kept");
  check((t[0].flags & rover::slam::kTrailSegmentStart) != 0, "clear: the next pose starts a segment");
}

// revision(): exact values along a scripted sequence that includes refused poses, poses not kept, kept
// poses, a thinning, break_segment() and clear(). Trail<8>, spacing 0.0625, step 0.03125. The revision
// goes up by one per kept add (a thinning in the same call is part of it, not a second step), by one per
// clear(), and not at all for a refused pose, a pose not kept, or break_segment().
void revision_test() {
  rover::slam::Trail<8> t(0.0625f, 0.25f, 2.0f);
  check_eq(static_cast<long long>(t.revision()), 0, "revision: starts at 0");
  check(t.add(0.0f, 0.0f, 0.0f, 0, false), "revision: kept");
  check_eq(static_cast<long long>(t.revision()), 1, "revision: 1 after the first kept");
  check(!t.add(std::numeric_limits<float>::quiet_NaN(), 0.0f, 0.0f, 1, false), "revision: refused");
  check_eq(static_cast<long long>(t.revision()), 1, "revision: unchanged by a refusal");
  check(!t.add(0.03125f, 0.0f, 0.0f, 2, false), "revision: not kept");
  check_eq(static_cast<long long>(t.revision()), 1, "revision: unchanged by a pose not kept");
  check(t.add(0.0625f, 0.0f, 0.0f, 3, false), "revision: kept");
  check_eq(static_cast<long long>(t.revision()), 2, "revision: 2");
  t.break_segment();
  check_eq(static_cast<long long>(t.revision()), 2, "revision: unchanged by break_segment");
  check(t.add(0.09375f, 0.0f, 0.0f, 4, false), "revision: kept after the break");
  check_eq(static_cast<long long>(t.revision()), 3, "revision: 3");
  // Fill to 8 kept (five more, one spacing apart), each kept: revision 4 .. 8.
  float x = 0.09375f;
  for (int j = 0; j < 5; ++j) {
    x += 0.0625f;
    check(t.add(x, 0.0f, 0.0f, 5 + static_cast<std::uint32_t>(j), false), "revision: kept while filling",
          j, 1);
  }
  check_eq(static_cast<long long>(t.revision()), 8, "revision: 8 after filling to 8 kept");
  check_eq(static_cast<long long>(t.size()), 8, "revision: full at 8");
  // The 9th kept add finds the trail full: a thinning runs in the same call, which is part of this step,
  // not a second one. Revision 9.
  x += 0.0625f;
  check(t.add(x, 0.0f, 0.0f, 10, false), "revision: the thinning add is kept");
  check_eq(static_cast<long long>(t.revision()), 9, "revision: 9 (thinning is not a second step)");
  t.break_segment();
  check_eq(static_cast<long long>(t.revision()), 9, "revision: unchanged by break_segment");
  check(t.add(x + 0.0625f, 0.0f, 0.0f, 11, false), "revision: kept after the break");
  check_eq(static_cast<long long>(t.revision()), 10, "revision: 10");
  t.clear();
  check_eq(static_cast<long long>(t.revision()), 11, "revision: 11 after clear");
  check(t.add(0.0f, 0.0f, 0.0f, 12, false), "revision: kept after clear");
  check_eq(static_cast<long long>(t.revision()), 12, "revision: 12");
}

// Wrap a heading difference into (-pi, pi]. Used only to check the random walk's invariant that the newest
// kept point is within spacing_rad of the last offered pose in heading; it is not an expected value.
float wrap_heading(float a) {
  const float two_pi = 6.2831855f;
  float w = std::fmod(a, two_pi);
  if (w > 3.1415927f) w -= two_pi;
  if (w <= -3.1415927f) w += two_pi;
  return w;
}

// A random walk of 200000 poses with a fixed seed on a Trail<64> (default spacings: 0.05 m, 0.0872665 rad,
// jump 0.25 m): small steps, turns, occasional jumps, by-hand periods, occasional break_segment(). After
// every call: size() <= 64; the oldest point has kTrailSegmentStart; t_ms never decreases along the trail;
// the newest kept point is within spacing_m() in distance and spacing_rad() in heading of the last offered
// pose; revision() never decreases and changed exactly when add returned true; path_length_m() is finite
// and not negative.
void random_walk_test() {
  rover::slam::Trail<64> t;
  std::uint32_t seed = 1234567u;
  auto rnd = [&seed]() {
    seed = seed * 1664525u + 1013904223u;
    return seed;
  };
  float x = 0.0f, y = 0.0f, heading = 0.0f;
  for (int k = 0; k < 200000; ++k) {
    if (k % 5000 == 4999) t.break_segment();
    const bool by_hand = ((k / 4000) % 2) == 0;
    float dx = (static_cast<float>(rnd() % 6001u) - 3000.0f) / 100000.0f;  // [-0.03, 0.03]
    float dy = (static_cast<float>(rnd() % 6001u) - 3000.0f) / 100000.0f;
    float dh = (static_cast<float>(rnd() % 10001u) - 5000.0f) / 100000.0f;  // [-0.05, 0.05]
    if (k % 700 == 699) {  // an occasional jump: a 0.4 m step, greater than the jump 0.25
      dx = 0.4f;
      dy = 0.0f;
    }
    x += dx;
    y += dy;
    heading = wrap_heading(heading + dh);  // keep the heading in (-pi, pi] so the differences stay exact
    const std::uint32_t rev_before = t.revision();
    const bool kept = t.add(x, y, heading, static_cast<std::uint32_t>(k), by_hand);
    check(static_cast<long long>(t.size()) <= 64, "random walk: size <= 64", k, 64);
    if (t.size() > 0) {
      check((t[0].flags & rover::slam::kTrailSegmentStart) != 0,
            "random walk: the oldest point starts a segment", k, 1);
      bool ordered = true;
      for (std::size_t i = 1; i < t.size(); ++i)
        if (t[i].t_ms < t[i - 1].t_ms) ordered = false;
      check(ordered, "random walk: t_ms never decreases", k, 1);
      const rover::slam::TrailPoint& newest = t[t.size() - 1];
      const float ddx = newest.x_m - x, ddy = newest.y_m - y;
      check(std::sqrt(ddx * ddx + ddy * ddy) <= t.spacing_m(),
            "random walk: the newest kept point is within spacing_m of the offered pose", k, 1);
      check(std::fabs(wrap_heading(newest.heading_rad - heading)) <= t.spacing_rad(),
            "random walk: the newest kept point is within spacing_rad of the offered pose", k, 1);
    }
    const std::uint32_t rev_after = t.revision();
    check(rev_after >= rev_before, "random walk: revision never decreases", k, 1);
    check((rev_after != rev_before) == kept, "random walk: revision changed exactly when kept", k, 1);
    const float plen = t.path_length_m();
    check(std::isfinite(plen) && plen >= 0.0f, "random walk: path length is finite and not negative", k, 1);
  }
}
}  // namespace

int main() {
  straight_line_test();
  turning_test();
  creep_test();
  by_hand_test();
  jump_test();
  break_test();
  fill_test();
  thinning_protection_test();
  spacing_limit_test();
  worst_case_test();
  non_finite_test();
  clear_test();
  revision_test();
  random_walk_test();
  if (failures != 0) {
    std::fprintf(stderr, "pi/slam/trail: %d failed\n", failures);
    return 1;
  }
  std::printf("pi/slam/trail: ok\n");
  return 0;
}