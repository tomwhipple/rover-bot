// Host test of the front end's geometry and fits (pi/slam/camera_model.hpp, rigid_fit.hpp): pixels to
// floor metres and back, the turn a shift of the image stands for, the horizon, the rigid RANSAC (a
// known motion recovered through outliers and noise, the same answer for the same seed, nothing
// accepted from too few pairs) and the median. No OpenCV; built with the repo's flags under ASan and
// UBSan.
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <vector>

#include "camera_model.hpp"
#include "rigid_fit.hpp"

namespace {

using namespace rover::slam;

int failures = 0;

void check(bool ok, const char* what, double got = 0, double want = 0) {
  if (!ok) {
    std::fprintf(stderr, "FAIL: %s (got %g, want %g)\n", what, got, want);
    ++failures;
  }
}
void near(double got, double want, double tol, const char* what) { check(std::fabs(got - want) <= tol, what, got, want); }

CameraModel model(double height, double tilt) {
  CameraConfig c;
  c.height_m = height;
  c.tilt_deg = tilt;
  return CameraModel(c, 324, 243);
}

// A tiny deterministic generator for the tests.
struct Rng {
  unsigned s = 12345;
  double u() {  // 0..1
    s = s * 1664525u + 1013904223u;
    return static_cast<double>(s >> 8) / 16777216.0;
  }
};

void test_model() {
  const CameraModel m = model(0.28, 0.0);
  near(m.focal(), 316.0, 1e-9, "the focal length scales to the half-size image (632 px at 648 wide)");
  near(m.cx(), 162.0, 1e-9, "the principal point is the image's centre, u");
  near(m.cy(), 121.5, 1e-9, "and v");
  near(m.horizon_row(), 121.5, 1e-9, "a level camera's horizon is the centre row");

  double x = 0, y = 0;
  check(m.pixel_to_floor(162.0, 243.0, &x, &y), "the bottom row reaches the floor");
  near(x, 0.28 * 316.0 / 121.5, 1e-9, "the bottom centre pixel is h f / (v - cy) ahead: 0.728 m");
  near(y, 0.0, 1e-9, "and on the axis");
  check(m.pixel_to_floor(162.0 - 100.0, 200.0, &x, &y), "a pixel left of centre");
  check(y > 0, "is to the left on the floor", y, 1);
  check(!m.pixel_to_floor(100.0, 121.5, &x, &y), "the horizon row does not reach the floor");
  check(!m.pixel_to_floor(100.0, 60.0, &x, &y), "nor does a pixel above it");
  check(!m.pixel_to_floor(162.0, 122.0, &x, &y, 10.0), "a pixel just under the horizon is beyond a 10 m range limit");
  check(m.pixel_to_floor(162.0, 122.0, &x, &y, 1000.0), "and within a larger one");

  // A tilt of 10 degrees down: the centre pixel looks at h / tan(10 deg) ahead; the horizon moves up.
  const CameraModel t = model(0.30, 10.0);
  check(t.pixel_to_floor(162.0, 121.5, &x, &y), "with a tilt the centre pixel reaches the floor");
  near(x, 0.30 / std::tan(deg_to_rad(10.0)), 1e-9, "at h / tan(tilt)");
  near(t.horizon_row(), 121.5 - 316.0 * std::tan(deg_to_rad(10.0)), 1e-9, "and the horizon moves up by f tan(tilt)");
  const double hr = t.horizon_row();
  check(!t.pixel_to_floor(162.0, hr - 1.0, &x, &y), "a pixel above the tilted horizon has no floor");
  check(t.pixel_to_floor(162.0, hr + 1.0, &x, &y, 1000.0), "one below it does");
}

void test_roundtrip() {
  for (double tilt : {-5.0, 0.0, 7.5, 20.0}) {
    for (double h : {0.2, 0.28, 0.5}) {
      const CameraModel m = model(h, tilt);
      int n = 0;
      double worst = 0;
      for (int iv = 0; iv < 20; ++iv) {
        const double v = 100 + 7.3 * iv;
        for (int iu = 0; iu < 28; ++iu) {
          const double u = 11.9 * iu;
          double x = 0, y = 0, u2 = 0, v2 = 0;
          if (!m.pixel_to_floor(u, v, &x, &y, 30.0)) continue;
          if (!m.floor_to_pixel(x, y, &u2, &v2)) {
            check(false, "a floor position found from a pixel maps back");
            continue;
          }
          worst = std::fmax(worst, std::fmax(std::fabs(u2 - u), std::fabs(v2 - v)));
          ++n;
        }
      }
      check(n > 100, "the round trip covered many pixels", n, 100);
      check(worst < 1e-6, "pixel to floor and back returns the pixel", worst, 0);
    }
  }
  // And the other way: a floor position to a pixel and back.
  const CameraModel m = model(0.28, 3.0);
  for (double fx : {0.8, 1.2, 2.0, 3.5}) {
    for (double fy : {-0.5, 0.0, 0.3}) {
      double u = 0, v = 0, x = 0, y = 0;
      check(m.floor_to_pixel(fx, fy, &u, &v), "a floor position ahead lands in the image plane");
      check(m.pixel_to_floor(u, v, &x, &y, 30.0), "and back to the floor");
      near(x, fx, 1e-9, "forward is returned");
      near(y, fy, 1e-9, "sideways is returned");
    }
  }
  double u = 0, v = 0;
  check(!m.floor_to_pixel(-5.0, 0.0, &u, &v), "a floor position far behind the camera has no pixel");
  // Left on the floor is to the left in the image.
  double ul = 0, vl = 0, ur = 0, vr = 0;
  m.floor_to_pixel(1.0, 0.2, &ul, &vl);
  m.floor_to_pixel(1.0, -0.2, &ur, &vr);
  check(ul < ur, "a point to the left of the camera is left in the image", ul, ur);
}

void test_turn() {
  const CameraModel m = model(0.28, 0.0);
  // A far point at the centre column moves to f tan(theta) when the camera turns left by theta.
  for (double deg : {0.1, 1.0, 5.0, -3.0}) {
    const double u1 = m.cx() + m.focal() * std::tan(deg_to_rad(deg));
    near(rad_to_deg(m.turn_from_shift(m.cx(), u1)), deg, 1e-9, "the turn a shift stands for (at the centre)");
  }
  // Off the centre the same rotation shifts the point by more pixels, and the bearing difference still returns it.
  const double u0 = 40.0;
  const double b0 = m.bearing(u0);
  const double theta = deg_to_rad(4.0);
  const double u1 = m.cx() + m.focal() * std::tan(b0 + theta);
  near(rad_to_deg(m.turn_from_shift(u0, u1)), 4.0, 1e-9, "and off the centre");
  check(u1 - u0 > m.focal() * std::tan(theta), "which is a larger shift in pixels than at the centre", u1 - u0, m.focal() * std::tan(theta));
  check(m.turn_from_shift(100.0, 103.0) > 0, "a shift to the right is a turn to the left");
}

// pairs seen after a motion: b = R(psi) a + t.
std::vector<FloorPair> make_pairs(int n, double psi, double tx, double ty, double noise_m, int outliers, Rng* rng) {
  std::vector<FloorPair> out;
  const double c = std::cos(psi), s = std::sin(psi);
  for (int i = 0; i < n; ++i) {
    FloorPair p;
    const double ax = 0.8 + 1.5 * rng->u(), ay = -0.6 + 1.2 * rng->u();
    double bx = c * ax - s * ay + tx + noise_m * (rng->u() - 0.5);
    double by = s * ax + c * ay + ty + noise_m * (rng->u() - 0.5);
    if (i < outliers) {
      bx += 0.2 * (rng->u() - 0.5) + 0.05;
      by += 0.2 * (rng->u() - 0.5) - 0.05;
    }
    p.ax = static_cast<float>(ax);
    p.ay = static_cast<float>(ay);
    p.bx = static_cast<float>(bx);
    p.by = static_cast<float>(by);
    p.tol = 0.006f;
    out.push_back(p);
  }
  return out;
}

void test_rigid_fit() {
  Rng rng;
  RigidRansac ransac(256);
  for (double psi_deg : {0.0, 0.8, -2.0, 5.0}) {
    const double psi = deg_to_rad(psi_deg);
    const std::vector<FloorPair> pairs = make_pairs(120, psi, 0.04, -0.012, 0.003, 36, &rng);
    const RigidFit f = ransac.fit(pairs.data(), static_cast<int>(pairs.size()), 7);
    check(f.ok, "a fit through 30 % outliers");
    near(f.psi, psi, deg_to_rad(0.05), "the turn is recovered to 0.05 deg");
    near(f.tx, 0.04, 0.0015, "forward to 1.5 mm");
    near(f.ty, -0.012, 0.0015, "sideways to 1.5 mm");
    check(f.inliers >= 70 && f.inliers <= 90, "the inliers are the clean pairs", f.inliers, 84);
    check(f.quality > 0.5 && f.quality <= 1.0, "a good fit has a quality", f.quality, 0.7);
    check(f.rms_px < 1.0, "residual under a pixel's worth", f.rms_px, 0.5);
  }
  // Still: zero motion.
  {
    const std::vector<FloorPair> pairs = make_pairs(60, 0.0, 0.0, 0.0, 0.0005, 0, &rng);
    const RigidFit f = ransac.fit(pairs.data(), static_cast<int>(pairs.size()), 3);
    check(f.ok, "a still pair set fits");
    near(f.psi, 0.0, deg_to_rad(0.02), "to no turn");
    near(f.tx, 0.0, 0.0005, "and no forward motion");
    near(f.ty, 0.0, 0.0005, "or sideways");
    check(f.inliers == 60, "with every pair an inlier", f.inliers, 60);
  }
  // Determinism: the same input and seed, the same answer, bit for bit; another seed may differ a little.
  {
    const std::vector<FloorPair> pairs = make_pairs(100, deg_to_rad(1.5), 0.03, 0.01, 0.004, 40, &rng);
    const RigidFit a = ransac.fit(pairs.data(), 100, 9), b = ransac.fit(pairs.data(), 100, 9);
    check(a.psi == b.psi && a.tx == b.tx && a.ty == b.ty && a.inliers == b.inliers, "the same seed gives the same fit exactly");
  }
  // Too few pairs, or nothing consistent.
  {
    const std::vector<FloorPair> pairs = make_pairs(5, 0.0, 0.01, 0.0, 0.0, 0, &rng);
    check(!ransac.fit(pairs.data(), 5, 1).ok, "five pairs are too few to fit");
    check(!ransac.fit(pairs.data(), 0, 1).ok, "no pairs, no fit");
    std::vector<FloorPair> junk = make_pairs(60, 0.0, 0.0, 0.0, 0.0, 0, &rng);
    for (FloorPair& p : junk) {
      p.bx = static_cast<float>(3.0 * rng.u());
      p.by = static_cast<float>(3.0 * rng.u() - 1.5);
    }
    const RigidFit f = ransac.fit(junk.data(), 60, 1);
    check(!f.ok || f.quality < 0.4, "random pairs give no confident fit", f.quality, 0);
  }
  // The capacity bounds the pairs used (no overrun).
  {
    RigidRansac small(20);
    const std::vector<FloorPair> pairs = make_pairs(100, 0.01, 0.02, 0.0, 0.0, 0, &rng);
    const RigidFit f = small.fit(pairs.data(), 100, 1);
    check(f.pairs == 20, "pairs beyond the capacity are not read", f.pairs, 20);
  }
}

void test_median() {
  std::vector<float> a{5, 1, 4, 2, 3};
  near(static_cast<double>(median_inplace(a.data(), 5)), 3.0, 0, "median of five");
  std::vector<float> b{4, 1, 3, 2};
  near(static_cast<double>(median_inplace(b.data(), 4)), 2.5, 0, "median of four is the mean of the middle two");
  std::vector<float> c{7};
  near(static_cast<double>(median_inplace(c.data(), 1)), 7.0, 0, "median of one");
  near(static_cast<double>(median_inplace(c.data(), 0)), 0.0, 0, "median of none is zero");
  std::vector<float> d{100, -100, 0.1f, 0.2f, 0.15f, 0.12f, 0.18f};
  near(static_cast<double>(median_inplace(d.data(), 7)), 0.15, 1e-6, "outliers do not move the median");
}

}  // namespace

int main() {
  test_model();
  test_roundtrip();
  test_turn();
  test_rigid_fit();
  test_median();
  if (failures != 0) {
    std::fprintf(stderr, "test_geometry: %d failures\n", failures);
    return 1;
  }
  std::puts("test_geometry: ok");
  return 0;
}
