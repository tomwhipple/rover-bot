// Host test of the attitude track (pi/slam/attitude.hpp) and of the body attitude in the rays (match_geometry.hpp):
// known pitches and rolls come back from gravity vectors, a shaken board or a short window is refused, and the ray of the
// image centre leans the way a nose-down body leans it.
#include <cmath>
#include <cstdint>
#include <cstdio>

#include "attitude.hpp"
#include "match_geometry.hpp"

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

// What an accelerometer reads at rest on a body whose nose is down by p and whose right side is down by r: gravity's reaction,
// up, in the body's axes (x ahead, y left, z up). Pitch about y then roll about x, as the rays apply them.
void gravity(double p, double r, double* ax, double* ay, double* az) {
  *ax = -kG * std::sin(p);
  *ay = kG * std::cos(p) * std::sin(r);
  *az = kG * std::cos(p) * std::cos(r);
}

}  // namespace

int main() {
  AttitudeTrack t;
  // 100 samples a second for 3 s at 5 degrees nose down and 2 degrees right side down, quantised like the hub's Q8
  {
    double ax, ay, az;
    gravity(rad(5), rad(2), &ax, &ay, &az);
    for (int i = 0; i < 300; ++i) {
      const double q = 1.0 / 256.0;
      t.add_accel(i * 10000000LL, std::round(ax / q) * q, std::round(ay / q) * q, std::round(az / q) * q);
    }
    const Attitude a = t.at(1500000000LL);
    check(a.valid, "a quiet board gives an attitude");
    check(std::fabs(a.pitch_down_rad - rad(5)) < rad(0.3), "pitch 5 degrees nose down", a.pitch_down_rad / rad(1), 5);
    check(std::fabs(a.roll_right_rad - rad(2)) < rad(0.3), "roll 2 degrees right side down", a.roll_right_rad / rad(1), 2);
    check(a.n >= 55 && a.n <= 62, "the window holds about 0.6 s of samples", a.n, 60);
    const Attitude edge = t.at(-1000000000LL);
    check(!edge.valid && edge.n == 0, "a time before the samples gives none");
  }
  // a shaken board (motors): +-2 m/s^2 on every axis
  {
    AttitudeTrack s;
    for (int i = 0; i < 200; ++i) {
      const double j = (i % 2 == 0) ? 1.5 : -1.5;
      s.add_accel(i * 10000000LL, j, -j, kG);
    }
    check(!s.at(1000000000LL).valid, "a shaken board gives none");
  }
  // not gravity at all (a hard push): the vector is 14 m/s^2
  {
    AttitudeTrack s;
    for (int i = 0; i < 200; ++i) s.add_accel(i * 10000000LL, 0, 0, 14.0);
    check(!s.at(1000000000LL).valid, "a vector that is not 1 g gives none");
  }
  // the ring wraps
  {
    AttitudeTrack s;
    double ax, ay, az;
    gravity(rad(-3), rad(-1), &ax, &ay, &az);
    const int n = static_cast<int>(AttitudeTrack::kRing) + 500;
    for (int i = 0; i < n; ++i) s.add_accel(i * 10000000LL, ax, ay, az);
    const Attitude a = s.at((n - 100) * 10000000LL);
    check(a.valid && std::fabs(a.pitch_down_rad + rad(3)) < rad(0.1), "after the ring wrapped", a.pitch_down_rad / rad(1), -3);
  }
  // rays: the image centre at pan 0 looks along the body's x; a nose-down body turns it down by the pitch
  {
    geom::CameraIntrinsics k;
    k.body_pitch_rad = rad(5);
    const geom::Ray r = geom::ray_from_pixel(k, k.cx, k.cy, 0.0);
    check(std::fabs(r.z + std::sin(rad(5))) < 1e-9, "a nose-down body looks down", r.z, -std::sin(rad(5)));
    check(std::fabs(r.x - std::cos(rad(5))) < 1e-9, "and still ahead", r.x, std::cos(rad(5)));
    k.body_pitch_rad = 0;
    k.body_roll_rad = rad(4);  // right side down: a ray to the left goes up, to the right goes down
    k.tilt_rad = 0;
    geom::Ray left = geom::ray_from_pixel(k, k.cx - 0.5 * k.f, k.cy, 0.0);
    check(left.z > 0.0, "right side down: the left ray rises", left.z, 0.0);
    // pan 90 degrees to the left with the nose down: the ray points left, and the pitch shows as a roll toward the right
    k.body_roll_rad = 0;
    k.body_pitch_rad = rad(5);
    const geom::Ray p90 = geom::ray_from_pixel(k, k.cx, k.cy, kPi / 2);
    check(std::fabs(p90.z) < 1e-9 && p90.y > 0.99, "the centre ray at pan 90 is level: a nose-down body does not tip a ray along y", p90.z, 0.0);
  }
  if (failures == 0) std::puts("test_attitude: all passed");
  return failures == 0 ? 0 : 1;
}
