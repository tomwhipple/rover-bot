// Host test of the drive's own camera speed (pi/slam/drive_scale.hpp, docs/2026-12-12-drive-scale.md): when a drive's speed is believed, what the weak gate and
// the Hampel test leave out, that a drive ends and begins again, and the quality figure. Every number is worked out by hand beside its check.
#include <chrono>
#include <cmath>
#include <cstdio>
#include <string>

#include "drive_scale.hpp"

namespace {

int failures = 0;

void check(bool ok, const char* what, double got = 0, double want = 0) {
  if (!ok) {
    std::fprintf(stderr, "FAIL: %s (got %g, want %g)\n", what, got, want);
    ++failures;
  }
}
void check_near(double got, double want, double tol, const char* what) { check(std::fabs(got - want) <= tol, what, got, want); }

using rover::slam::DriveScale;
using rover::slam::DriveScaleConfig;

// One frame of 1/15 s on which the fit moved `mm` forward (a speed of mm / 1000 x 15 m/s), with a good fit.
void drive(DriveScale* d, const DriveScaleConfig& c, double mm) { d->frame(c, true, false, 1.0 / 15.0, true, 30, 0.9, 0.3, mm * 1e-3, 0.0); }

}  // namespace

int main(int argc, char** argv) {
  DriveScaleConfig c;
  c.enabled = true;

  if (argc > 1 && std::string(argv[1]) == "--bench") {  // the cost of one frame: a ring of 12 with a speed that wanders, a million frames
    DriveScale d;
    d.reset();
    const int n = 1000000;
    double sink = 0;
    const auto t0 = std::chrono::steady_clock::now();
    for (int i = 0; i < n; ++i) {
      d.frame(c, true, false, 1.0 / 15.0, true, 30, 0.9, 0.3, (10.0 + (i % 7)) * 1e-3, 0.0);
      sink += d.speed() + d.sigma(c);
    }
    const double ns = std::chrono::duration<double, std::nano>(std::chrono::steady_clock::now() - t0).count() / n;
    std::printf("drive_scale: %.0f ns per frame (%.3f of 66.7 ms; checksum %.3f)\n", ns, ns / 66.7e6, sink);
    return 0;
  }

  // 1. Twelve frames of 10 mm: 0.15 m/s. Not believed before six speeds, believed from the sixth, with no spread (a relative error of 0).
  {
    DriveScale d;
    d.reset();
    for (int i = 0; i < 5; ++i) drive(&d, c, 10.0);
    check(!d.good(c), "five speeds are not enough");
    drive(&d, c, 10.0);
    check(d.good(c), "six speeds of 0.15 m/s are a drive");
    check_near(d.speed(), 0.15, 1e-9, "the median of equal speeds is that speed");
    check_near(d.rel_se(), 0.0, 1e-9, "no spread, no error");
    check_near(d.quality(c), 0.5, 1e-9, "a ring half full (6 of 12) with no error is 0.5");
    for (int i = 0; i < 6; ++i) drive(&d, c, 10.0);
    check_near(d.quality(c), 1.0, 1e-9, "a full ring with no error is 1");
    check_near(d.sigma(c), 0.25 * 0.15, 1e-9, "the filter is told at least a quarter of the speed");
  }

  // 2. The weak gate: a frame with 11 inliers, a quality of 0.29, a residual of 0.71 px, or a sideways motion over 0.7 of the forward one plus 4 mm, is not offered.
  {
    DriveScale d;
    d.reset();
    for (int i = 0; i < 8; ++i) drive(&d, c, 10.0);
    const int n = d.frames();
    d.frame(c, true, false, 1.0 / 15.0, true, 11, 0.9, 0.3, 0.050, 0.0);
    d.frame(c, true, false, 1.0 / 15.0, true, 30, 0.29, 0.3, 0.050, 0.0);
    d.frame(c, true, false, 1.0 / 15.0, true, 30, 0.9, 0.71, 0.050, 0.0);
    d.frame(c, true, false, 1.0 / 15.0, true, 30, 0.9, 0.3, 0.010, 0.012);  // 12 mm sideways over 10 forward: over 0.7 x 10 + 4 = 11 mm
    d.frame(c, true, false, 1.0 / 15.0, false, 30, 0.9, 0.3, 0.010, 0.0);   // no fit at all
    check(d.frames() == n, "frames that fail the weak gate are not kept", d.frames(), n);
    d.frame(c, true, false, 1.0 / 15.0, true, 12, 0.3, 0.7, 0.010, 0.011);  // exactly at the limits (11 mm is allowed): kept
    check(d.frames() == n + 1, "a frame at the limits is kept", d.frames(), n + 1);
  }

  // 3. The Hampel test: against a median of 0.15 m/s with no spread the least tolerance is a quarter of it, 0.0375, times 3 = 0.1125 m/s: a speed of 0.30 m/s
  // (20 mm in a frame) is 0.15 away and is left out, a speed of 0.25 (16.7 mm) is 0.10 away and kept.
  {
    DriveScale d;
    d.reset();
    for (int i = 0; i < 8; ++i) drive(&d, c, 10.0);
    const int n = d.frames();
    drive(&d, c, 20.0);
    check(d.frames() == n, "a speed of twice the median is a spike and is left out", d.frames(), n);
    drive(&d, c, 16.0);  // 0.24 m/s, 0.09 away
    check(d.frames() == n + 1, "a speed 0.09 m/s from the median is kept", d.frames(), n + 1);
    check_near(d.speed(), 0.15, 1e-9, "one kept outlier does not move the median of nine equal ones");
  }

  // 4. A noisy drive: speeds alternating 0.09 and 0.21 (6 mm and 14 mm a frame) around 0.15: the median of an even count is 0.15; the deviations are all 0.06, MAD
  // 0.06, sd 1.4826 x 0.06 = 0.0890, over sqrt(12) = 0.02568, over 0.15 = 0.171: good (under 0.30) with a quality of (12/12) x (1 - 0.171/0.30) = 0.43.
  {
    DriveScale d;
    d.reset();
    // Six frames (the Hampel test starts at the sixth speed's end, so none is left out): sd 0.0890, over sqrt(6) = 0.0363, over 0.15 = 0.2423: good (under 0.30),
    // quality (6/12) x (1 - 0.2423/0.30) = 0.0962.
    for (int i = 0; i < 6; ++i) drive(&d, c, i % 2 == 0 ? 6.0 : 14.0);
    check(d.good(c), "a noisy drive is still a drive");
    check_near(d.speed(), 0.15, 1e-9, "its median");
    check_near(d.rel_se(), 0.2423, 2e-3, "its relative standard error");
    check_near(d.quality(c), 0.0962, 0.005, "its quality");
    // twice as noisy: 0.03 and 0.27 (2 and 18 mm): MAD 0.12, sd 0.1779, se 0.0726, relative 0.484: not believed
    DriveScale e;
    e.reset();
    for (int i = 0; i < 6; ++i) drive(&e, c, i % 2 == 0 ? 2.0 : 18.0);
    check(!e.good(c), "a drive whose speeds scatter by more than the limit says nothing", e.rel_se(), 0.484);
  }

  // 5. The drive ends: the wheels still for 0.4 s (6 frames of 1/15 s = 0.4 s) empty the ring; a pivot empties it at once; a short stop does not.
  {
    DriveScale d;
    d.reset();
    for (int i = 0; i < 8; ++i) drive(&d, c, 10.0);
    for (int i = 0; i < 5; ++i) d.frame(c, false, false, 1.0 / 15.0, true, 30, 0.9, 0.3, 0.0, 0.0);  // 0.333 s
    check(d.frames() == 8, "a stop of a third of a second keeps the drive", d.frames(), 8);
    d.frame(c, false, false, 1.0 / 15.0, true, 30, 0.9, 0.3, 0.0, 0.0);  // 0.4 s
    check(d.frames() == 0, "a stop of 0.4 s ends it", d.frames(), 0);
    for (int i = 0; i < 8; ++i) drive(&d, c, 10.0);
    d.frame(c, true, true, 1.0 / 15.0, true, 30, 0.9, 0.3, 0.010, 0.0);
    check(d.frames() == 0, "a pivot ends it at once", d.frames(), 0);
    check(!d.good(c), "and nothing is believed after it");
  }

  // 6. The breakaway: a speed under min_speed (a median of 0.02 m/s) is not a drive's speed whatever its spread.
  {
    DriveScale d;
    d.reset();
    for (int i = 0; i < 8; ++i) drive(&d, c, 1.33);  // 0.02 m/s
    check(!d.good(c), "a median under 0.03 m/s is not a drive");
    check_near(d.quality(c), 0.0, 1e-9, "and has no quality");
  }

  // 7. A new level: 12 speeds of 0.15, then 12 of 0.30 (20 mm). A speed of 0.30 is 0.15 from the median, over 0.1125, and is left out three times; the fourth
  // in a row starts the ring again from itself (n = 1), and the eight after it join it: nine speeds of 0.30, a drive again.
  {
    DriveScale d;
    d.reset();
    for (int i = 0; i < 12; ++i) drive(&d, c, 10.0);
    for (int i = 0; i < 3; ++i) drive(&d, c, 20.0);
    check_near(d.speed(), 0.15, 1e-9, "three speeds of 0.30 are spikes");
    check(d.frames() == 12, "and are not kept", d.frames(), 12);
    for (int i = 0; i < 9; ++i) drive(&d, c, 20.0);
    check_near(d.speed(), 0.30, 1e-9, "the fourth begins a new level");
    check(d.frames() == 9, "of nine speeds (the fourth and eight more)", d.frames(), 9);
  }

  if (failures == 0) std::puts("test_drive_scale: all checks passed");
  return failures == 0 ? 0 : 1;
}
