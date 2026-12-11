// Host test of the tilt watch (pi/slam/tilt_watch.hpp, rover-bot#123): synthetic accelerometer, gyro and game-rotation-vector streams.
// It trips on a climb held past the hold and on nothing else the real recordings show (a quaternion artefact, accelerometer spikes, a pivot's rock,
// a slope, a level the caster changed), takes the same time at 100 and 250 Hz, clears when level, keeps its reference while tilted. `--bench` prints
// the cost per sample on this machine.
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <functional>

#include "tilt_watch.hpp"

namespace {

using namespace rover::slam;

int failures = 0;
void check(bool ok, const char* what, double got = 0, double want = 0) {
  if (!ok) {
    std::fprintf(stderr, "FAIL: %s (got %g, want %g)\n", what, got, want);
    ++failures;
  }
}

constexpr double kPi = 3.14159265358979323846;
constexpr double kG = 9.80665;
double rad(double d) { return d * kPi / 180.0; }

struct Quat {
  double x, y, z, w;
};
Quat qx(double a) { return {std::sin(a / 2), 0, 0, std::cos(a / 2)}; }
Quat qy(double a) { return {0, std::sin(a / 2), 0, std::cos(a / 2)}; }
Quat mul(const Quat& a, const Quat& b) {
  return {a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y, a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x, a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w,
          a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z};
}
void up_of(const Quat& q, double* u) {
  u[0] = 2 * (q.x * q.z - q.w * q.y);
  u[1] = 2 * (q.y * q.z + q.w * q.x);
  u[2] = 1 - 2 * (q.x * q.x + q.y * q.y);
}

// A synthetic IMU: at `hz` samples a second it feeds a TiltWatch what a body with pitch(t) (nose down) and roll(t) (right side down) in degrees would
// read, with an optional quaternion offset (an artefact) and accelerometer spikes, a gyro that is quiet or not, and commands.
struct Rig {
  TiltWatch w;
  double hz;
  std::function<double(double)> pitch = [](double) { return 0.0; };
  std::function<double(double)> roll = [](double) { return 0.0; };
  std::function<double(double)> grv_extra_roll = [](double) { return 0.0; };  // the quaternion reads this much more roll than the body has
  std::function<double(double)> accel_spike_roll = [](double) { return 0.0; };
  std::function<double(double)> gyro_rate = [](double) { return 0.0; };       // rad/s about z
  std::function<double(double)> command = [](double) { return 0.0; };
  std::int64_t first_trip_ns = 0;
  explicit Rig(double rate, const TiltConfig& c = TiltConfig()) : w(c), hz(rate) {}

  void run(double from_s, double to_s) {
    const double dt = 1.0 / hz;
    for (double t = from_s; t < to_s; t += dt) {
      const std::int64_t tn = static_cast<std::int64_t>(t * 1e9) + 1000000000LL;
      w.on_command(tn, command(t));
      // the gyro turns with the body: its x and y rates are the tilt's own rates
      w.add_gyro(tn, rad(roll(t) - roll(t - dt)) / dt, rad(pitch(t) - pitch(t - dt)) / dt, gyro_rate(t));
      const Quat q = mul(qy(rad(pitch(t))), qx(rad(roll(t) + grv_extra_roll(t))));
      w.add_grv(tn, q.x, q.y, q.z, q.w);
      const Quat qa = mul(qy(rad(pitch(t))), qx(rad(roll(t) + accel_spike_roll(t))));
      double u[3];
      up_of(qa, u);
      w.add_accel(tn, kG * u[0], kG * u[1], kG * u[2]);
      if (w.tilted() && first_trip_ns == 0) first_trip_ns = tn - 1000000000LL;
    }
  }
};

}  // namespace

int main(int argc, char** argv) {
  const bool bench = argc > 1 && std::strcmp(argv[1], "--bench") == 0;

  // a level rover: no trip, a departure near zero
  {
    Rig r(100);
    r.run(0, 20);
    check(!r.w.tilted() && r.w.trips() == 0, "level: no trip");
    check(r.w.departure_deg() < 0.1, "level: the departure is nothing", r.w.departure_deg(), 0);
  }

  // the climb: roll 0 to 15 degrees in 0.2 s at t = 10 and stay: trips hold_s later, with the numbers of the climb
  for (const double hz : {100.0, 250.0}) {
    Rig r(hz);
    r.roll = [](double t) { return t < 10.0 ? 0.0 : std::min(15.0, (t - 10.0) / 0.2 * 15.0); };
    r.run(0, 14);
    check(r.w.tilted() && r.w.trips() == 1, "climb: trips once", static_cast<double>(r.w.trips()), 1);
    // 6 degrees is reached 0.08 s into the climb; the hold is 0.2 s
    const double dt = static_cast<double>(r.first_trip_ns) * 1e-9 - 10.0;
    // 6 degrees is reached by the quaternion 0.08 s into the climb, by the accelerometer's average (0.15 s) about 0.1 s later: hold_s on top
    check(dt > 0.30 && dt < 0.45, "climb: trips about hold_s after both measures crossed the threshold", dt, 0.38);
    check(std::fabs(r.w.last_trip().roll_right_deg - 15.0) < 2.5 || r.w.last_trip().roll_right_deg > 6.0, "climb: the trip says a roll to the right", r.w.last_trip().roll_right_deg, 15);
    check(std::fabs(r.w.last_trip().pitch_down_deg) < 1.0, "climb: and no pitch", r.w.last_trip().pitch_down_deg, 0);
    check(std::fabs(r.w.peak_deg() - 15.0) < 0.6, "climb: the peak is 15 degrees", r.w.peak_deg(), 15);
  }

  // the same climb as a pitch (nose up 12 degrees): pitch_down is negative
  {
    Rig r(100);
    r.pitch = [](double t) { return t < 5.0 ? 0.0 : -12.0; };
    r.run(0, 8);
    check(r.w.tilted(), "nose up: trips");
    check(r.w.last_trip().pitch_down_deg < -5.0, "nose up: pitch_down is negative", r.w.last_trip().pitch_down_deg, -12);
  }

  // a hold shorter than hold_s: a 0.15 s pulse to 15 degrees is not a trip
  {
    Rig r(100);
    r.roll = [](double t) { return (t >= 10.0 && t < 10.15) ? 15.0 : 0.0; };
    r.run(0, 14);
    check(!r.w.tilted() && r.w.trips() == 0, "a 0.15 s pulse is not a trip");
  }

  // the quaternion's artefact: it reads 16 degrees more roll for 3 s, the accelerometer says level (20261209-233118, t 507)
  {
    Rig r(100);
    r.grv_extra_roll = [](double t) { return (t >= 10.0 && t < 13.0) ? 16.0 : 0.0; };
    r.run(0, 20);
    check(r.w.trips() == 0, "a quaternion artefact with a level accelerometer is not a trip", static_cast<double>(r.w.trips()), 0);
  }

  // the accelerometer's spikes: single samples at 8 degrees every 0.1 s, the quaternion level
  {
    Rig r(100);
    r.accel_spike_roll = [](double t) { return (static_cast<long>(t * 100.0) % 10 == 0) ? 8.0 : 0.0; };
    r.run(0, 20);
    check(r.w.trips() == 0, "accelerometer spikes with a level quaternion are not a trip", static_cast<double>(r.w.trips()), 0);
  }

  // the accelerometer and the quaternion disagree in sign: a 10 degree artefact the other way
  {
    Rig r(100);
    r.roll = [](double t) { return (t >= 10.0 && t < 14.0) ? -9.0 : 0.0; };
    r.grv_extra_roll = [](double t) { return (t >= 10.0 && t < 14.0) ? 18.0 : 0.0; };  // the quaternion reads +9, the body is at -9
    r.run(0, 20);
    check(r.w.trips() == 0, "opposite departures are not a trip", static_cast<double>(r.w.trips()), 0);
  }

  // a pivot's rock: 5 degrees of roll for 0.5 s while the gyro turns at 1 rad/s: under the threshold, no trip
  {
    Rig r(100);
    r.roll = [](double t) { return (t >= 10.0 && t < 10.5) ? 5.0 : 0.0; };
    r.gyro_rate = [](double t) { return (t >= 10.0 && t < 10.6) ? 1.0 : 0.0; };
    r.run(0, 14);
    check(r.w.trips() == 0, "a 5 degree rock is not a trip");
  }

  // a slope the rover is driven up: 3 degrees over 20 s (0.15 deg/s), then 8 degrees over 40 s: followed, no trip
  {
    Rig r(100);
    r.roll = [](double t) { return t < 5.0 ? 0.0 : std::min(8.0, (t - 5.0) * 0.15); };
    r.run(0, 70);
    check(r.w.trips() == 0, "a gentle slope is followed, not a trip", static_cast<double>(r.w.trips()), 0);
    check(r.w.departure_deg() < 1.5, "and the departure after it is small", r.w.departure_deg(), 0);
  }

  // the caster changes the rover's level by 4.5 degrees during a pivot, and the next leg starts at once with a forward command: the leg's own level is
  // taken (without the command the 4.5 degrees would be a departure of 4.5, still under 6; with a climb of 3 more after it, it must not be 7.5)
  {
    Rig r(100);
    r.roll = [](double t) { return t < 10.0 ? 0.0 : (t < 12.5 ? 4.5 : 4.5 + 3.0); };
    r.gyro_rate = [](double t) { return (t >= 10.0 && t < 13.0) ? 1.0 : 0.0; };  // (turning on and off: never quiet, so the rest following does not take it)
    r.command = [](double t) { return t >= 11.0 ? 0.45 : 0.0; };
    r.run(0, 16);
    check(r.w.trips() == 0, "a leg starts from the level it starts at: 4.5 then 3 degrees is not a 6 degree departure", static_cast<double>(r.w.trips()), 0);
  }
  // ... and the same without the command is a trip (the reference does not know about the new level yet: a person pushing it, a real climb)
  {
    Rig r(100);
    r.roll = [](double t) { return t < 10.0 ? 0.0 : (t < 12.5 ? 4.5 : 4.5 + 3.0); };
    r.gyro_rate = [](double t) { return (t >= 10.0 && t < 13.0) ? 1.0 : 0.0; };
    r.run(0, 16);
    check(r.w.trips() == 1, "without the command the 7.5 degrees from the old level are a trip", static_cast<double>(r.w.trips()), 1);
  }

  // the reference is kept while tilted: a rover that sits at 15 degrees for 60 s stays TILTED, and clears when it is back
  {
    Rig r(100);
    r.roll = [](double t) { return (t >= 10.0 && t < 70.0) ? 15.0 : 0.0; };
    r.run(0, 69);
    check(r.w.tilted() && r.w.trips() == 1, "a long stay at 15 degrees stays tilted (the reference does not follow it)");
    check(std::fabs(r.w.departure_deg() - 15.0) < 0.5, "and the departure is still 15", r.w.departure_deg(), 15);
    r.run(69, 72.0);
    check(!r.w.tilted() && r.w.trips() == 1, "back to level: cleared after clear_hold_s, one trip in all");
  }

  // no quaternion, or an old one: never ready, never trips
  {
    Rig r(100);
    r.grv_extra_roll = [](double) { return 0.0; };
    TiltWatch w;
    for (int i = 0; i < 1000; ++i) w.add_accel(1000000000LL + i * 10000000LL, kG * std::sin(rad(15)), 0, kG * std::cos(rad(15)));
    check(!w.tilted() && !w.ready(1000000000LL + 9990000000LL), "no quaternion: not ready, not tilted");
  }

  // junk: NaN and out-of-order samples are ignored
  {
    TiltWatch w;
    w.add_accel(1000000000LL, std::nan(""), 0, kG);
    w.add_grv(1000000000LL, std::nan(""), 0, 0, 1);
    w.add_gyro(1000000000LL, std::nan(""), 0, 0);
    w.add_accel(1010000000LL, 0, 0, kG);
    w.add_accel(1000000000LL, kG, 0, 0);  // older: ignored
    w.add_grv(1010000000LL, 0, 0, 0, 1);
    w.add_accel(1020000000LL, 0, 0, kG);
    check(!w.tilted() && w.departure_deg() < 0.01, "junk samples change nothing");
  }

  // the cost of a sample (this machine; the Pi 4 is not measured here)
  if (bench) {
    TiltWatch w;
    const int n = 4000000;
    volatile double sink = 0;
    const auto t0 = std::chrono::steady_clock::now();
    std::int64_t t = 1000000000LL;
    for (int i = 0; i < n; ++i) {
      t += 4000000;  // 250 Hz
      const double e = 0.01 * std::sin(i * 0.01);
      w.add_gyro(t, 0.001, 0.0, e);
      w.add_grv(t, 0.001 * std::sin(i * 0.02), 0.002, 0.0, 0.999995);
      w.add_accel(t, kG * e, 0.1, kG * 0.9999);
      sink = sink + w.departure_deg() * 0.0;
    }
    const auto t1 = std::chrono::steady_clock::now();
    const double ns = std::chrono::duration<double, std::nano>(t1 - t0).count() / n;
    std::printf("tilt_watch: %.1f ns for one gyro + quaternion + accelerometer sample (a call of each, with departure_deg: more than the live path) on this machine\n", ns);
  }

  if (failures != 0) {
    std::fprintf(stderr, "test_tilt_watch: %d failure(s)\n", failures);
    return 1;
  }
  std::printf("test_tilt_watch: OK\n");
  return 0;
}
