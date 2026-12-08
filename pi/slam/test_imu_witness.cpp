// Host test of the IMU rest witness's feature (imu_witness.hpp) on synthetic gyro signals, no OpenCV: the band passes what rolling shakes with and
// rejects a turn and the gear tones, three axes add in power, a hole restarts the filters and the window is not whole across it, a short window or
// a missing run is not whole, an old or equal time is ignored, and the same signal gives the number sim/imu_witness.py gives (the Python test pins
// the same figure). A sample costs no allocation. Built with the sanitizers (mk/slam.mk).
#include <cmath>
#include <cstdint>
#include <cstdio>

#include "imu_witness.hpp"

namespace {

using namespace rover::slam;

int failures = 0;
void check(bool ok, const char* what, double got = 0, double want = 0) {
  if (!ok) {
    std::fprintf(stderr, "FAIL: %s (got %.9g, want %.9g)\n", what, got, want);
    ++failures;
  }
}

constexpr double kPi = 3.14159265358979323846;
constexpr std::int64_t kT0 = 10000000000;  // 10 s

// 4 s of a sine at f_hz and amp on axis 0 (and on the others when all_axes), 100 Hz, from kT0.
std::int64_t feed(ImuWitness* w, double f_hz, double amp, double from_s, double to_s, bool all_axes = false) {
  std::int64_t t = 0;
  for (int i = static_cast<int>(std::lround(from_s * 100)); i < static_cast<int>(std::lround(to_s * 100)); ++i) {
    t = kT0 + static_cast<std::int64_t>(i) * 10000000;
    const double v = amp * std::sin(2 * kPi * f_hz * i * 0.01);
    w->add_gyro(t, v, all_axes ? v : 0.0, all_axes ? v : 0.0);
  }
  return t;
}

double rms_end(double f_hz, double amp, bool all_axes = false) {
  ImuWitness w;
  const std::int64_t t = feed(&w, f_hz, amp, 0, 4.0, all_axes);
  double r = -1;
  check(w.rms_at(t, &r), "the window is whole after 4 s of samples");
  return r;
}

void test_the_band() {
  const double in_band = rms_end(3.0, 0.1);
  check(std::fabs(in_band - 0.066637742) < 2e-8, "3 Hz, 0.1 rad/s: the number the Python gives", in_band, 0.066637742);
  check(in_band > 0.1 / std::sqrt(2.0) * 0.8 && in_band < 0.1 / std::sqrt(2.0) * 1.15, "near unity gain at 3 Hz", in_band, 0.0707);
  check(rms_end(0.3, 0.1) < 0.1 / std::sqrt(2.0) * 0.1, "a turn's own slow rate is rejected", rms_end(0.3, 0.1), 0);
  check(rms_end(25.0, 0.1) < 0.1 / std::sqrt(2.0) * 0.1, "the gear tones are rejected", rms_end(25.0, 0.1), 0);
  check(rms_end(0.0, 0.0) == 0.0, "nothing in, nothing out", rms_end(0.0, 0.0), 0);
  check(std::fabs(rms_end(3.0, 0.1, true) - std::sqrt(3.0) * in_band) < 1e-9, "three axes add in power", rms_end(3.0, 0.1, true), std::sqrt(3.0) * in_band);
}

void test_holes_and_short_windows() {
  ImuWitness w;
  double r = 0;
  std::int64_t t = feed(&w, 3.0, 0.1, 0, 3.0);
  check(w.rms_at(t, &r), "whole before the hole");
  const double before = r;
  // a 0.3 s hole, then samples again
  t = feed(&w, 3.0, 0.1, 3.3, 3.6);
  check(!w.rms_at(t, &r), "the hole is inside the window: not whole");
  t = feed(&w, 3.0, 0.1, 3.6, 3.7);
  check(!w.rms_at(t, &r), "0.4 s after the hole: the filters have only just settled, the window still holds their first samples");
  t = feed(&w, 3.0, 0.1, 3.7, 4.5);
  check(w.rms_at(t, &r), "a second after the hole it is whole again");
  check(std::fabs(r - before) < 0.1 * before, "and reads what it read", r, before);
  // a window asked for where there are no samples
  check(!w.rms_at(t + 3000000000, &r), "no samples at all: not whole");
  // a restart noted by the reader
  w.add_restart(t);
  t = feed(&w, 3.0, 0.1, 4.5, 4.9);
  check(!w.rms_at(t, &r), "after a restart the first 0.4 s are not trusted");
  t = feed(&w, 3.0, 0.1, 4.9, 6.0);
  check(w.rms_at(t, &r), "and then it is whole");
  // a time that does not advance is ignored
  ImuWitness v;
  v.add_gyro(kT0, 1.0, 0, 0);
  v.add_gyro(kT0, 5.0, 0, 0);
  v.add_gyro(kT0 - 10000000, 5.0, 0, 0);
  t = feed(&v, 3.0, 0.1, 0.01, 3.0);
  check(v.rms_at(t, &r), "old samples were ignored, the stream goes on");
  // too few samples in the window (every other one missing, and not a hole of 3)
  ImuWitness s;
  for (int i = 0; i < 400; i += 2) s.add_gyro(kT0 + static_cast<std::int64_t>(i) * 10000000, 0.1 * std::sin(2 * kPi * 3.0 * i * 0.01), 0, 0);
  const bool ok = s.rms_at(kT0 + 398 * 10000000LL, &r);
  check(!ok, "half the samples (a sample every 20 ms, under the 50 ms hole limit): under 80 % of the window is not whole", ok, 0);
}

}  // namespace

int main() {
  test_the_band();
  test_holes_and_short_windows();
  if (failures != 0) {
    std::fprintf(stderr, "test_imu_witness: %d failures\n", failures);
    return 1;
  }
  std::puts("test_imu_witness: ok");
  return 0;
}
