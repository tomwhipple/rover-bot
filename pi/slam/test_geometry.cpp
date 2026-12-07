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

// The mounted camera (CameraConfig::mounted, pan_mount.hpp): with a level mount it is the level model; with the real mount its floor
// points, its far-field turn and its horizon are those of the geometry, for every pan.
CameraModel mounted_model(const PanMount& pm, double height) {
  CameraConfig c;
  c.height_m = height;
  c.mounted = true;
  c.mount = pm;
  return CameraModel(c, 324, 243);
}

PanMount real_mount() {
  PanMount pm;
  pm.axis_pitch = deg_to_rad(-2.04);
  pm.axis_roll = deg_to_rad(-0.15);
  pm.mount_pitch = deg_to_rad(-2.66);
  pm.mount_roll = deg_to_rad(2.34);
  pm.gain = 1.016;
  pm.lens_ahead_m = 0.05;
  pm.pivot_height_m = 0.15;
  return pm;
}

void test_mounted_level() {
  for (double tilt : {0.0, 0.07, -0.05}) {
    PanMount pm;
    pm.mount_pitch = tilt;
    pm.pivot_height_m = 0.165;
    const CameraModel lv = model(0.165, rad_to_deg(tilt));
    const CameraModel mm = mounted_model(pm, 0.165);
    near(mm.horizon_row(), lv.horizon_row(), 1e-9, "a level mount has the level model's horizon");
    for (double pan : {-0.8, 0.0, 0.3, 1.1}) {
      const CameraModel::Pose pose = mm.pose_at(pan);
      check(pose.ok, "the pose of a level mount");
      Rng g;
      for (int i = 0; i < 200; ++i) {
        const double u = 324 * g.u(), v = 243 * g.u();
        double x0 = 0, y0 = 0, x1 = 0, y1 = 0;
        const bool a = lv.pixel_to_floor(u, v, &x0, &y0, 8.0);
        const bool b = mm.pixel_to_floor(pose, u, v, &x1, &y1, 1e9);
        const bool in_range = a && x0 < 8.0;
        if (!in_range) continue;
        check(b, "a level mount reaches the floor where the level model does");
        if (!b) continue;
        near(x1, x0, 1e-9, "x of a level mount at any pan is the level model's");
        near(y1, y0, 1e-9, "and y");
        if (tilt == 0.0 && x0 > 0.2) {
          near(mm.metres_per_pixel(pose, x1, y1), lv.metres_per_pixel(x0) * 1.0, 0.02 * lv.metres_per_pixel(x0) + 1e-3 * std::fabs(y1),
               "metres per pixel of a level mount is x^2 / (f h) on the axis, nearly off it");
        }
      }
      // the turn of a far point
      if (tilt == 0.0) {
        near(mm.turn_from_shift(pose, 100.0, 40.0, 130.0, 40.0), lv.turn_from_shift(100.0, 130.0), 1e-9, "the far turn of a level mount is the level model's");
      }
    }
  }
}

void test_mounted_real() {
  const PanMount pm = real_mount();
  const CameraModel mm = mounted_model(pm, 0.15);
  // the horizon moves down the image for a camera looking up, and the pan-0 attitude is the one the fit gave
  check(mm.horizon_row() > 121.5 + 20 && mm.horizon_row() < 121.5 + 30, "a camera looking up 4.7 degrees has its horizon 26 rows below the centre", mm.horizon_row(), 147.5);
  Rng g;
  for (double pan : {-1.0, -0.4, 0.0, 0.5, 0.8}) {
    const CameraModel::Pose pose = mm.pose_at(pan);
    const PanPose raw = pan_pose(pm, pan);
    check(pose.ok && raw.ok, "poses of the real mount");
    const double a = pm.gain * pan, c = std::cos(a), s = std::sin(a);
    const Intrinsics k{mm.focal(), mm.cx(), mm.cy()};
    for (int i = 0; i < 100; ++i) {
      // a floor point of the body frame (relative to the point under the pivot), 0.4 to 1.5 m away
      const double wx = 0.3 + 1.2 * g.u(), wy = -0.5 + 1.0 * g.u();
      double u = 0, v = 0;
      if (!floor_to_pixel(raw, k, wx, wy, &u, &v) || u < 0 || u > 324 || v < 0 || v > 243) continue;
      double xh = 0, yh = 0;
      check(mm.pixel_to_floor(pose, u, v, &xh, &yh, 50.0), "the pixel of a floor point reaches the floor");
      // the head's frame about the lens: the body frame turned by -gain x pan, the lens subtracted
      const double ex = c * (wx - raw.lens.x) + s * (wy - raw.lens.y), ey = -s * (wx - raw.lens.x) + c * (wy - raw.lens.y);
      near(xh, ex, 1e-9, "the floor point in the head's frame, x");
      near(yh, ey, 1e-9, "and y");
      double u2 = 0, v2 = 0;
      check(mm.floor_to_pixel(pose, xh, yh, &u2, &v2), "and back");
      near(u2, u, 1e-6, "to the same column");
      near(v2, v, 1e-6, "and row");
      // and through the model's own current pose
      CameraModel m2 = mm;
      m2.set_pan(pan);
      double x3 = 0, y3 = 0;
      check(m2.pixel_to_floor(u, v, &x3, &y3, 50.0), "the current pose reaches the floor");
      near(x3, xh, 1e-12, "the current pose's x is the pose's");
    }
    // The far turn: a point at infinity, the body turning by psi about the vertical: the camera's rays are R^T of the directions
    for (int i = 0; i < 50; ++i) {
      const double az = -1.0 + 2.0 * g.u(), el = 0.05 + 0.3 * g.u(), psi = -0.05 + 0.1 * g.u();
      const double dx = std::cos(az) * std::cos(el), dy = std::sin(az) * std::cos(el), dz = std::sin(el);
      const double dx2 = std::cos(az - psi) * std::cos(el), dy2 = std::sin(az - psi) * std::cos(el);  // the body turned left by psi: the direction's azimuth falls
      const Mat3& r = raw.r;
      auto pix = [&](double x, double y, double z, double* pu, double* pv) {
        const double cx_ = r.m[0][0] * x + r.m[1][0] * y + r.m[2][0] * z, cy_ = r.m[0][1] * x + r.m[1][1] * y + r.m[2][1] * z,
                     cz_ = r.m[0][2] * x + r.m[1][2] * y + r.m[2][2] * z;
        *pu = mm.cx() - mm.focal() * cy_ / cx_;
        *pv = mm.cy() - mm.focal() * cz_ / cx_;
      };
      double u0, v0, u1, v1;
      pix(dx, dy, dz, &u0, &v0);
      pix(dx2, dy2, dz, &u1, &v1);
      if (u0 < 0 || u0 > 324 || u1 < 0 || u1 > 324 || v0 < 0 || v0 > 243 || v1 < 0 || v1 > 243) continue;
      near(mm.turn_from_shift(pose, u0, v0, u1, v1), psi, 1e-9, "a far point's shift is the body's turn, whatever the camera's pitch, roll and pan");
    }
  }
  // a pose from a bad pan is not ok
  check(!mm.pose_at(std::nan("")).ok, "a NaN pan has no pose");
}

int main() {
  test_mounted_level();
  test_mounted_real();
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
