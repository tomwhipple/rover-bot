// Acceptance test of pi/slam/pan_mount.hpp, written from the specification alone (the brief of the unit and the
// frames in the header's comment), before the unit's own test was read: an independent reference (the three
// rotation matrices typed out from their definitions, composed the long way), the hand-worked cases, 20000 random
// cases with a fixed seed, the signs, the agreement with camera_model.hpp (level axis, a pitch only), and extreme and
// non-finite input under the sanitizers. Plain main, no framework.
#include <cfloat>
#include <cmath>
#include <cstdint>
#include <cstdio>

#include "camera_model.hpp"
#include "pan_mount.hpp"

namespace {

using rover::slam::Intrinsics;
using rover::slam::PanMount;
using rover::slam::Mat3;
using rover::slam::Vec3;

int failures = 0;
void check(bool ok, const char* what, double got = 0, double want = 0) {
  if (!ok) {
    if (failures < 100000) std::fprintf(stderr, "FAIL: %s (got %.12g, want %.12g)\n", what, got, want);
    ++failures;
  }
}
void near(double got, double want, double tol, const char* what) {
  check(std::fabs(got - want) <= tol || (got == want), what, got, want);
}

// ---- the reference: plain arrays, typed from the definitions ---------------------------------------------------
struct RM {
  double a[3][3];
};
RM mul(const RM& x, const RM& y) {
  RM r;
  for (int i = 0; i < 3; ++i)
    for (int j = 0; j < 3; ++j) r.a[i][j] = x.a[i][0] * y.a[0][j] + x.a[i][1] * y.a[1][j] + x.a[i][2] * y.a[2][j];
  return r;
}
RM Rx(double t) {
  const double c = std::cos(t), s = std::sin(t);
  return RM{{{1, 0, 0}, {0, c, -s}, {0, s, c}}};
}
RM Ry(double t) {
  const double c = std::cos(t), s = std::sin(t);
  return RM{{{c, 0, s}, {0, 1, 0}, {-s, 0, c}}};
}
RM Rz(double t) {
  const double c = std::cos(t), s = std::sin(t);
  return RM{{{c, -s, 0}, {s, c, 0}, {0, 0, 1}}};
}
// Ry(axis_pitch) * Rx(axis_roll) * Rz(gain * pan) * Ry(mount_pitch) * Rx(mount_roll), composed left to right.
RM ref_R(const PanMount& pm, double pan) {
  RM r = Ry(pm.axis_pitch);
  r = mul(r, Rx(pm.axis_roll));
  r = mul(r, Rz(pm.gain * pan));
  r = mul(r, Ry(pm.mount_pitch));
  r = mul(r, Rx(pm.mount_roll));
  return r;
}
void ref_lens(const PanMount& pm, double pan, double out[3]) {
  RM r = Ry(pm.axis_pitch);
  r = mul(r, Rx(pm.axis_roll));
  r = mul(r, Rz(pm.gain * pan));
  for (int i = 0; i < 3; ++i) out[i] = r.a[i][0] * pm.lens_ahead_m;
}
void ref_ray(const PanMount& pm, double pan, const Intrinsics& k, double u, double v, double out[3]) {
  const RM r = ref_R(pm, pan);
  const double d[3] = {1.0, -(u - k.cx) / k.f, -(v - k.cy) / k.f};
  double w[3];
  for (int i = 0; i < 3; ++i) w[i] = r.a[i][0] * d[0] + r.a[i][1] * d[1] + r.a[i][2] * d[2];
  const double n = std::sqrt(w[0] * w[0] + w[1] * w[1] + w[2] * w[2]);
  for (int i = 0; i < 3; ++i) out[i] = w[i] / n;
}
// The floor crossing by the reference; returns 0 true, 1 ray does not go down, 2 lens at or under the floor
// (crossing behind it), 3 too far.
int ref_p2f(const PanMount& pm, double pan, const Intrinsics& k, double u, double v, double max_range, double* x,
            double* y) {
  double l[3], ray[3];
  ref_lens(pm, pan, l);
  ref_ray(pm, pan, k, u, v, ray);
  if (ray[2] >= -1e-9) return 1;
  const double t = (-pm.pivot_height_m - l[2]) / ray[2];
  if (t <= 0) return 2;
  if (std::hypot(t * ray[0], t * ray[1]) > max_range) return 3;
  *x = l[0] + t * ray[0];
  *y = l[1] + t * ray[1];
  return 0;
}
bool ref_f2p(const PanMount& pm, double pan, const Intrinsics& k, double x, double y, double* u, double* v) {
  double l[3];
  ref_lens(pm, pan, l);
  const RM r = ref_R(pm, pan);
  const double w[3] = {x - l[0], y - l[1], -pm.pivot_height_m - l[2]};
  double c[3];
  for (int j = 0; j < 3; ++j) c[j] = r.a[0][j] * w[0] + r.a[1][j] * w[1] + r.a[2][j] * w[2];
  if (c[0] <= 1e-9) return false;
  *u = k.cx - k.f * c[1] / c[0];
  *v = k.cy - k.f * c[2] / c[0];
  return true;
}

// xorshift64*: a fixed-seed generator
struct Rnd {
  std::uint64_t s;
  explicit Rnd(std::uint64_t seed) : s(seed) {}
  double u01() {
    s ^= s >> 12;
    s ^= s << 25;
    s ^= s >> 27;
    const std::uint64_t r = s * 2685821657736338717ULL;
    return static_cast<double>(r >> 11) / 9007199254740992.0;
  }
  double range(double lo, double hi) { return lo + (hi - lo) * u01(); }
};

double rad(double deg) { return deg * 3.14159265358979323846 / 180.0; }
double deg(double r) { return r * 180.0 / 3.14159265358979323846; }

PanMount random_mount(Rnd* r) {
  PanMount pm;
  pm.axis_pitch = r->range(-0.2, 0.2);
  pm.axis_roll = r->range(-0.2, 0.2);
  pm.mount_pitch = r->range(-0.2, 0.2);
  pm.mount_roll = r->range(-0.2, 0.2);
  pm.gain = r->range(0.9, 1.1);
  pm.lens_ahead_m = r->range(0.0, 0.1);
  pm.pivot_height_m = r->range(0.05, 0.5);
  return pm;
}

// ---- hand-worked cases -------------------------------------------------------------------------------------------
void test_all_zero() {
  PanMount pm;
  pm.lens_ahead_m = 0.05;
  pm.pivot_height_m = 0.165;
  const Intrinsics k;
  const Mat3 r = rover::slam::rotation(pm, 0.0);
  for (int i = 0; i < 3; ++i)
    for (int j = 0; j < 3; ++j) near(r.m[i][j], i == j ? 1.0 : 0.0, 0.0, "identity rotation");
  const Vec3 c = rover::slam::ray_body(pm, 0.0, k, k.cx, k.cy);
  near(c.x, 1, 1e-15, "centre ray x");
  near(c.y, 0, 1e-15, "centre ray y");
  near(c.z, 0, 1e-15, "centre ray z");
  const rover::slam::CameraAttitude a =rover::slam::camera_attitude(pm, 0.0);
  check(a.heading == 0 && a.pitch_down == 0 && a.roll == 0, "zero attitude");
  const Vec3 l = rover::slam::lens_position(pm, 0.0);
  near(l.x, 0.05, 1e-15, "lens x");
  near(l.y, 0, 1e-15, "lens y");
  near(l.z, 0, 1e-15, "lens z");
  // A pixel (u, v) below the centre: the ray (1, -(u-cx)/f, -(v-cy)/f) drops v' = (v-cy)/f per metre ahead, so it
  // meets the floor h below at x_from_lens = h * f / (v - cy), and sideways at y = -x_from_lens * (u - cx) / f.
  const double us[] = {324, 0, 648, 100, 500, 324.5};
  const double vs[] = {244, 300, 486, 250, 400, 243.25};
  for (int i = 0; i < 6; ++i) {
    double x = -9, y = -9;
    check(rover::slam::pixel_to_floor(pm, 0.0, k, us[i], vs[i], &x, &y, 1e6), "zero case floor point");
    const double xl = 0.165 * 632.0 / (vs[i] - 243.0);
    near(x, xl + 0.05, 1e-9, "zero case x");
    near(y, -xl * (us[i] - 324.0) / 632.0, 1e-9, "zero case y");
    double u = 0, v = 0;
    check(rover::slam::floor_to_pixel(pm, 0.0, k, x, y, &u, &v), "zero case back");
    near(u, us[i], 1e-6, "zero case back u");
    near(v, vs[i], 1e-6, "zero case back v");
  }
  // The centre pixel and the rows above it never reach the floor.
  double x = -9, y = -9;
  check(!rover::slam::pixel_to_floor(pm, 0.0, k, 324, 243, &x, &y), "centre ray is parallel to the floor");
  check(!rover::slam::pixel_to_floor(pm, 0.0, k, 324, 100, &x, &y), "above the horizon");
  check(x == -9 && y == -9, "refusals leave the output");
}

void test_signs() {
  const Intrinsics k;
  {
    PanMount pm;
    pm.mount_pitch = 0.1;
    const Vec3 c = rover::slam::ray_body(pm, 0, k, k.cx, k.cy);
    near(c.z, -std::sin(0.1), 1e-15, "mount pitch + points down");
    near(c.x, std::cos(0.1), 1e-15, "mount pitch + x");
  }
  {
    PanMount pm;
    const Vec3 c = rover::slam::ray_body(pm, 0.3, k, k.cx, k.cy);
    near(c.y, std::sin(0.3), 1e-15, "pan + turns left");
    near(rover::slam::camera_attitude(pm, 0.3).heading, 0.3, 1e-15, "heading = pan");
  }
  {
    PanMount pm;
    pm.mount_roll = 0.1;
    const Vec3 c = rover::slam::ray_body(pm, 0, k, k.cx, k.cy);
    near(c.y, 0, 1e-15, "roll leaves the centre ray (y)");
    near(c.z, 0, 1e-15, "roll leaves the centre ray (z)");
    const Vec3 r = rover::slam::ray_body(pm, 0, k, k.cx + 100, k.cy);
    check(r.z < 0, "roll +: the right side is lower", r.z, -1);
    const Vec3 l = rover::slam::ray_body(pm, 0, k, k.cx - 100, k.cy);
    check(l.z > 0, "roll +: the left side is higher", l.z, 1);
    near(rover::slam::camera_attitude(pm, 0).roll, 0.1, 1e-15, "attitude roll");
  }
  {
    PanMount pm;
    pm.gain = 1.02;
    near(rover::slam::camera_attitude(pm, 0.5).heading, 0.51, 1e-15, "gain");
  }
  {
    // pitch down and the right-hand image side: a pixel to the right of the centre looks to the right (y < 0)
    PanMount pm;
    const Vec3 r = rover::slam::ray_body(pm, 0, k, k.cx + 100, k.cy);
    check(r.y < 0, "pixel to the right looks right");
  }
}

void test_axis_pitch_effect() {
  const double as[] = {0.05, -0.03};
  for (double a : as) {
    PanMount pm;
    pm.axis_pitch = a;
    rover::slam::CameraAttitude t =rover::slam::camera_attitude(pm, 0);
    near(t.pitch_down, a, 1e-12, "axis pitch at pan 0: pitch");
    near(t.roll, 0, 1e-12, "axis pitch at pan 0: roll");
    t = rover::slam::camera_attitude(pm, 1.5707963267948966);
    near(t.pitch_down, 0, 1e-12, "axis pitch at pan +90: pitch");
    near(t.heading, 1.5707963267948966, 1e-12, "axis pitch at pan +90: heading");
    near(t.roll, a, 1e-12, "axis pitch at pan +90: roll");
    t = rover::slam::camera_attitude(pm, -1.5707963267948966);
    near(t.pitch_down, 0, 1e-12, "axis pitch at pan -90: pitch");
    near(t.roll, -a, 1e-12, "axis pitch at pan -90: roll");
    // and a tilted axis turns the lens around a tilted circle: at pan 0 the lens is 0.1 ahead and lowered by a
    pm.lens_ahead_m = 0.1;
    const Vec3 l = rover::slam::lens_position(pm, 0);
    near(l.x, 0.1 * std::cos(a), 1e-15, "lens x on a tilted axis");
    near(l.z, -0.1 * std::sin(a), 1e-15, "lens z on a tilted axis (pitch down lowers the nose)");
  }
}

void test_real_figures() {
  PanMount pm;
  pm.axis_pitch = rad(-1.8);
  pm.axis_roll = rad(0.2);
  pm.mount_pitch = rad(-2.9);
  pm.mount_roll = rad(2.0);
  pm.gain = 1.016;
  const auto a0 = rover::slam::camera_attitude(pm, 0);
  near(deg(a0.pitch_down), -4.7, 0.1, "real figures: pitch at pan 0");
  near(deg(a0.roll), 2.2, 0.1, "real figures: roll at pan 0");
  // The brief says the angles rise from pan -30 to +45 (pitch) and the roll falls. With the brief's five numbers
  // the pitch is mount_pitch + axis_pitch cos(g pan) - axis_roll sin(g pan) (small angles): -4.36 at -30, -4.7 at 0,
  // -4.3 at +45: it FALLS first (its minimum is near pan +6), so only the end to end rise holds; the record's
  // -5 / -3.7 need other axis numbers (the fit on the real data settles that). The roll does fall all the way.
  const auto am30 = rover::slam::camera_attitude(pm, rad(-30));
  const auto a45 = rover::slam::camera_attitude(pm, rad(45));
  std::printf("real figures: pan -30 pitch_down %.3f roll %.3f; pan +45 pitch_down %.3f roll %.3f (record: -5, 2.6; -3.7, 0.5)\n",
              deg(am30.pitch_down), deg(am30.roll), deg(a45.pitch_down), deg(a45.roll));
  check(a45.pitch_down > am30.pitch_down, "pitch_down rises from pan -30 to +45");
  check(a45.roll < am30.roll, "roll falls from pan -30 to +45");
  double lr = 1e9;
  for (double p = -30; p <= 45.001; p += 5) {
    const auto a = rover::slam::camera_attitude(pm, rad(p));
    check(a.roll < lr, "roll decreases with pan -30..45");
    lr = a.roll;
    // the small-angle form, to a twentieth of a degree
    const double th = pm.gain * rad(p);
    const double sp = deg(pm.mount_pitch + pm.axis_pitch * std::cos(th) - pm.axis_roll * std::sin(th));
    const double sr = deg(pm.mount_roll + pm.axis_roll * std::cos(th) + pm.axis_pitch * std::sin(th));
    near(deg(a.pitch_down), sp, 0.05, "small-angle pitch");
    near(deg(a.roll), sr, 0.05, "small-angle roll");
  }
}

// ---- random cases against the reference ------------------------------------------------------------------------
void test_random() {
  Rnd r(20261207);
  int n_true = 0, n_false = 0, n_f2p_true = 0, n_f2p_false = 0;
  double worst_rot = 0, worst_ray = 0, worst_xy = 0, worst_att = 0, worst_line = 0, worst_pix = 0;
  for (int it = 0; it < 20000; ++it) {
    const PanMount pm = random_mount(&r);
    const double pan = r.range(-1.6, 1.6);
    Intrinsics k;
    k.f = r.range(300, 900);
    k.cx = r.range(200, 450);
    k.cy = r.range(150, 330);
    const double u = r.range(0, 648), v = r.range(0, 486);
    const double maxr = r.range(0.3, 60);

    const Mat3 R = rover::slam::rotation(pm, pan);
    const RM ref = ref_R(pm, pan);
    double dmax = 0;
    for (int i = 0; i < 3; ++i)
      for (int j = 0; j < 3; ++j) dmax = std::fmax(dmax, std::fabs(R.m[i][j] - ref.a[i][j]));
    worst_rot = std::fmax(worst_rot, dmax);
    // orthonormal, determinant +1
    for (int i = 0; i < 3; ++i)
      for (int j = 0; j < 3; ++j) {
        double s = 0;
        for (int q = 0; q < 3; ++q) s += R.m[q][i] * R.m[q][j];
        near(s, i == j ? 1.0 : 0.0, 1e-12, "orthonormal");
      }
    const double det = R.m[0][0] * (R.m[1][1] * R.m[2][2] - R.m[1][2] * R.m[2][1]) -
                       R.m[0][1] * (R.m[1][0] * R.m[2][2] - R.m[1][2] * R.m[2][0]) +
                       R.m[0][2] * (R.m[1][0] * R.m[2][1] - R.m[1][1] * R.m[2][0]);
    near(det, 1.0, 1e-12, "determinant");

    const Vec3 ray = rover::slam::ray_body(pm, pan, k, u, v);
    double rr[3];
    ref_ray(pm, pan, k, u, v, rr);
    worst_ray = std::fmax(worst_ray, std::fmax(std::fabs(ray.x - rr[0]), std::fmax(std::fabs(ray.y - rr[1]), std::fabs(ray.z - rr[2]))));
    near(std::sqrt(ray.x * ray.x + ray.y * ray.y + ray.z * ray.z), 1.0, 1e-12, "unit ray");

    const Vec3 lens = rover::slam::lens_position(pm, pan);
    double rl[3];
    ref_lens(pm, pan, rl);
    near(lens.x, rl[0], 1e-12, "lens x");
    near(lens.y, rl[1], 1e-12, "lens y");
    near(lens.z, rl[2], 1e-12, "lens z");

    // The attitude recomposed as Rz(heading) Ry(pitch_down) Rx(roll) is the rotation (|pitch| < 90 degrees here)
    const auto at = rover::slam::camera_attitude(pm, pan);
    const RM rec = mul(mul(Rz(at.heading), Ry(at.pitch_down)), Rx(at.roll));
    double da = 0;
    for (int i = 0; i < 3; ++i)
      for (int j = 0; j < 3; ++j) da = std::fmax(da, std::fabs(rec.a[i][j] - ref.a[i][j]));
    worst_att = std::fmax(worst_att, da);

    double x = -7, y = -7, rx = 0, ry = 0;
    const bool ok = rover::slam::pixel_to_floor(pm, pan, k, u, v, &x, &y, maxr);
    const int why = ref_p2f(pm, pan, k, u, v, maxr, &rx, &ry);
    check(ok == (why == 0), "pixel_to_floor agrees with the reference on the reason", ok, why);
    if (ok && why == 0) {
      ++n_true;
      worst_xy = std::fmax(worst_xy, std::fmax(std::fabs(x - rx), std::fabs(y - ry)));
      // on the lens's ray: lens + t ray at height -pivot
      const double t = (-pm.pivot_height_m - lens.z) / ray.z;
      check(t > 0, "t > 0");
      worst_line = std::fmax(worst_line, std::fmax(std::fabs(x - (lens.x + t * ray.x)), std::fabs(y - (lens.y + t * ray.y))));
      double bu = 0, bv = 0;
      if (rover::slam::floor_to_pixel(pm, pan, k, x, y, &bu, &bv)) {
        worst_pix = std::fmax(worst_pix, std::fmax(std::fabs(bu - u), std::fabs(bv - v)));
      } else {
        check(false, "floor_to_pixel of a floor point that pixel_to_floor gave");
      }
    } else {
      ++n_false;
      check(x == -7 && y == -7, "false leaves the output");
    }

    // a random floor point
    const double fx = r.range(-3, 3), fy = r.range(-3, 3);
    double fu = -5, fv = -5, ru = 0, rv = 0;
    const bool fo = rover::slam::floor_to_pixel(pm, pan, k, fx, fy, &fu, &fv);
    const bool ro = ref_f2p(pm, pan, k, fx, fy, &ru, &rv);
    check(fo == ro, "floor_to_pixel agrees with the reference on the reason", fo, ro);
    if (fo && ro) {
      ++n_f2p_true;
      near(fu, ru, 1e-9 * (1 + std::fabs(ru)), "f2p u");
      near(fv, rv, 1e-9 * (1 + std::fabs(rv)), "f2p v");
    } else {
      ++n_f2p_false;
      check(fu == -5 && fv == -5, "f2p false leaves the output");
    }
  }
  std::printf("random: rot %.2g ray %.2g xy %.2g att %.2g line %.2g pixel %.2g; p2f true %d false %d; f2p true %d false %d\n",
              worst_rot, worst_ray, worst_xy, worst_att, worst_line, worst_pix, n_true, n_false, n_f2p_true, n_f2p_false);
  check(worst_rot <= 1e-12, "rotation vs reference", worst_rot, 0);
  check(worst_ray <= 1e-12, "ray vs reference", worst_ray, 0);
  check(worst_xy <= 1e-9, "floor point vs reference", worst_xy, 0);
  check(worst_att <= 1e-9, "attitude recomposed", worst_att, 0);
  check(worst_line <= 1e-9, "floor point on the lens ray", worst_line, 0);
  check(worst_pix <= 1e-6, "round trip pixel", worst_pix, 0);
  check(n_true > 2000 && n_false > 2000 && n_f2p_true > 2000 && n_f2p_false > 200, "the random cases cover both branches");
}

void test_range_and_behind() {
  PanMount pm;
  pm.lens_ahead_m = 0.05;
  const Intrinsics k;
  // v = cy + f * h / d puts the point d ahead of the lens; with the lens 0.05 ahead of the pivot the point is d + 0.05
  const double d = 2.0;
  const double v = k.cy + k.f * pm.pivot_height_m / d;
  double x = 0, y = 0;
  check(rover::slam::pixel_to_floor(pm, 0, k, k.cx, v, &x, &y, d + 1e-6), "just inside max range");
  near(x, d + 0.05, 1e-9, "range point");
  x = -9;
  check(!rover::slam::pixel_to_floor(pm, 0, k, k.cx, v, &x, &y, d - 1e-6), "just outside max range");
  check(x == -9, "untouched beyond range");
  // range is measured along the floor from the lens, not the pivot
  check(rover::slam::pixel_to_floor(pm, 0, k, k.cx, v, &x, &y, d + 1e-6), "range from the lens (a)");
  // behind the camera
  double u = -3, w = -3;
  check(!rover::slam::floor_to_pixel(pm, 0, k, -1.0, 0.0, &u, &w), "point behind the camera");
  check(u == -3 && w == -3, "untouched behind");
  check(!rover::slam::floor_to_pixel(pm, 0, k, 0.05, 0.0, &u, &w), "point under the lens (forward x <= 0)");
  check(rover::slam::floor_to_pixel(pm, 0, k, 0.5, 0.0, &u, &w), "point ahead");
  // lens below the floor (a tilted axis with a tiny pivot height): the ray cannot reach the floor
  PanMount low;
  low.axis_pitch = 0.2;
  low.lens_ahead_m = 0.1;
  low.pivot_height_m = 0.005;
  x = -9;
  check(!rover::slam::pixel_to_floor(low, 0, k, 324, 400, &x, &y), "lens under the floor: no crossing");
  check(x == -9, "untouched");
}

// ---- agreement with camera_model.hpp ------------------------------------------------------------------------------
// camera_model.hpp's tilt is pan_mount's mount_pitch with a level axis, pan 0 and no lens offset; floor positions
// are the same x ahead / y left. With the lens ahead of the pivot the camera_model's x is lens-relative: x_pan =
// x_cam + lens_ahead. At pan p the camera_model's picture is turned by Rz(p) about the pivot.
void test_matches_camera_model() {
  Rnd r(77);
  double worst = 0;
  for (int it = 0; it < 3000; ++it) {
    const double tilt_deg = r.range(-10, 20);
    const double h = r.range(0.1, 0.4);
    const double L = r.range(0, 0.1);
    const double pan = it % 3 == 0 ? 0.0 : r.range(-1.5, 1.5);
    rover::slam::CameraConfig cc;
    cc.height_m = h;
    cc.tilt_deg = tilt_deg;
    rover::slam::CameraModel cm(cc, 648, 486);
    PanMount pm;
    pm.mount_pitch = rad(tilt_deg);
    pm.lens_ahead_m = L;
    pm.pivot_height_m = h;
    Intrinsics k;
    k.f = cm.focal();
    k.cx = cm.cx();
    k.cy = cm.cy();
    const double u = r.range(0, 648), v = r.range(0, 486);
    double cx_ = 0, cy_ = 0, px = 0, py = 0;
    // (the two units measure max range differently: along x for camera_model, along the floor for pan_mount)
    const bool a = cm.pixel_to_floor(u, v, &cx_, &cy_, 1e9);
    const bool b = rover::slam::pixel_to_floor(pm, pan, k, u, v, &px, &py, 1e9);
    if (a != b) {
      // only a pixel within a hair of the horizon may disagree (the two cut-offs differ: 1e-6 and 1e-9)
      const double hz = cm.horizon_row();
      check(std::fabs(v - hz) < 1e-3, "pixel_to_floor agrees with camera_model on the reason", v, hz);
      continue;
    }
    if (!a) continue;
    // camera_model: (cx_, cy_) from the lens; pan_mount: relative to the pivot, camera turned by pan.
    const double c = std::cos(pan), s = std::sin(pan);
    const double ex = c * (cx_ + L) - s * cy_, ey = s * (cx_ + L) + c * cy_;
    worst = std::fmax(worst, std::fmax(std::fabs(px - ex), std::fabs(py - ey)) / (1 + std::fabs(ex) + std::fabs(ey)));
    // the inverse, at pan 0
    if (pan == 0.0) {
      double u2 = 0, v2 = 0, u3 = 0, v3 = 0;
      check(cm.floor_to_pixel(cx_, cy_, &u2, &v2), "camera_model f2p");
      check(rover::slam::floor_to_pixel(pm, 0, k, cx_ + L, cy_, &u3, &v3), "pan_mount f2p");
      worst = std::fmax(worst, std::fmax(std::fabs(u2 - u3), std::fabs(v2 - v3)) / (1 + std::fabs(u2) + std::fabs(v2)));
    }
  }
  std::printf("camera_model agreement: worst relative difference %.3g\n", worst);
  check(worst <= 1e-9, "pan_mount equals camera_model when the axis is level and the mount only pitches", worst, 0);
}

// ---- extreme and non-finite input -------------------------------------------------------------------------------
bool finite3(const Vec3& v) { return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z); }

void test_extreme() {
  const double inf = HUGE_VAL, nan = std::nan("");
  const double vals[] = {0.0, 1.0, -1.0, 1e-300, -1e-300, 1e-310, 1e300, -1e300, DBL_MAX, -DBL_MAX, DBL_MIN, 7.5, inf, -inf, nan};
  const int nv = static_cast<int>(sizeof(vals) / sizeof(vals[0]));
  int calls = 0;
  // Every field of the mount, the pan, the intrinsics and the pixel through every extreme value, one at a time and
  // together in a rotating pattern.
  for (int field = 0; field < 14; ++field) {
    for (int a = 0; a < nv; ++a) {
      for (int b = 0; b < nv; b += 3) {
        PanMount pm;
        pm.lens_ahead_m = 0.05;
        Intrinsics k;
        double pan = 0.3, u = 100, v = 400, x = 0.5, y = 0.1, maxr = 50;
        double* f[14] = {&pm.axis_pitch, &pm.axis_roll, &pm.mount_pitch, &pm.mount_roll, &pm.gain, &pm.lens_ahead_m,
                         &pm.pivot_height_m, &pan, &k.f, &k.cx, &k.cy, &u, &v, &maxr};
        *f[field] = vals[a];
        *f[(field + 5) % 14] = vals[b];
        const double ix = x, iy = y;
        ++calls;
        const bool inputs_finite = std::isfinite(pm.axis_pitch) && std::isfinite(pm.axis_roll) && std::isfinite(pm.mount_pitch) &&
                                   std::isfinite(pm.mount_roll) && std::isfinite(pm.gain) && std::isfinite(pm.lens_ahead_m) &&
                                   std::isfinite(pm.pivot_height_m) && std::isfinite(pan);

        const Mat3 R = rover::slam::rotation(pm, pan);
        bool rfin = true;
        for (int i = 0; i < 3; ++i)
          for (int j = 0; j < 3; ++j) rfin = rfin && std::isfinite(R.m[i][j]);
        check(rfin, "rotation is finite for any input", 0, 1);
        if (!inputs_finite) {
          bool id = true;
          for (int i = 0; i < 3; ++i)
            for (int j = 0; j < 3; ++j) id = id && R.m[i][j] == (i == j ? 1.0 : 0.0);
          check(id, "rotation is the identity on non-finite input");
          const Vec3 lp = rover::slam::lens_position(pm, pan);
          check(lp.x == 0 && lp.y == 0 && lp.z == 0, "lens position zero on non-finite input");
          const auto at = rover::slam::camera_attitude(pm, pan);
          check(at.heading == 0 && at.pitch_down == 0 && at.roll == 0, "attitude zero on non-finite input");
        }
        const Vec3 lp = rover::slam::lens_position(pm, pan);
        check(finite3(lp), "lens position finite for any input");
        const auto at = rover::slam::camera_attitude(pm, pan);
        check(std::isfinite(at.heading) && std::isfinite(at.pitch_down) && std::isfinite(at.roll), "attitude finite");
        const Vec3 rb = rover::slam::ray_body(pm, pan, k, u, v);
        check(finite3(rb), "ray finite for any input");
        if (inputs_finite && std::isfinite(k.f) && k.f > 0 && std::isfinite(u) && std::isfinite(v) && std::isfinite(k.cx) &&
            std::isfinite(k.cy))
          near(std::sqrt(rb.x * rb.x + rb.y * rb.y + rb.z * rb.z), 1.0, 1e-9, "ray stays unit on extreme finite input");

        double ox = -4, oy = -4;
        const bool ok = rover::slam::pixel_to_floor(pm, pan, k, u, v, &ox, &oy, maxr);
        const bool bad = !inputs_finite || !std::isfinite(k.f) || k.f <= 0 || !std::isfinite(k.cx) || !std::isfinite(k.cy) ||
                         !std::isfinite(u) || !std::isfinite(v) || std::isnan(maxr);
        if (bad) check(!ok, "pixel_to_floor false on non-finite input");
        if (ok) check(std::isfinite(ox) && std::isfinite(oy), "pixel_to_floor true only with finite output", ox, oy);
        if (!ok) check(ox == -4 && oy == -4, "pixel_to_floor false leaves the output");

        double ou = -4, ov = -4;
        const bool ok2 = rover::slam::floor_to_pixel(pm, pan, k, x, y, &ou, &ov);
        const bool bad2 = !inputs_finite || !std::isfinite(k.f) || k.f <= 0 || !std::isfinite(k.cx) || !std::isfinite(k.cy);
        if (bad2) check(!ok2, "floor_to_pixel false on non-finite input");
        if (ok2) check(std::isfinite(ou) && std::isfinite(ov), "floor_to_pixel true only with finite output", ou, ov);
        if (!ok2) check(ou == -4 && ov == -4, "floor_to_pixel false leaves the output");
        (void)ix;
        (void)iy;
      }
    }
  }
  // the floor point itself extreme
  PanMount pm;
  const Intrinsics k;
  for (int a = 0; a < nv; ++a)
    for (int b = 0; b < nv; ++b) {
      double ou = -4, ov = -4;
      const bool ok = rover::slam::floor_to_pixel(pm, 0.1, k, vals[a], vals[b], &ou, &ov);
      if (!std::isfinite(vals[a]) || !std::isfinite(vals[b])) check(!ok, "floor_to_pixel false on a non-finite point");
      if (ok) check(std::isfinite(ou) && std::isfinite(ov), "floor_to_pixel finite output for an extreme point", ou, ov);
      else check(ou == -4 && ov == -4, "floor_to_pixel false leaves the output (extreme point)");
    }
  std::printf("extreme: %d combinations\n", calls);

  // documented spot checks
  {
    PanMount p2;
    p2.axis_pitch = inf;
    double x = -4, y = -4;
    check(!rover::slam::pixel_to_floor(p2, 0, k, 100, 400, &x, &y) && x == -4, "infinite axis_pitch");
  }
  {
    Intrinsics kz;
    kz.f = 0;
    double x = -4, y = -4;
    check(!rover::slam::pixel_to_floor(pm, 0, kz, 100, 400, &x, &y) && x == -4, "f = 0");
    check(!rover::slam::floor_to_pixel(pm, 0, kz, 1, 0, &x, &y) && x == -4, "f = 0 (f2p)");
    const Vec3 rb = rover::slam::ray_body(pm, 0, kz, 100, 400);
    check(rb.x == 1 && rb.y == 0 && rb.z == 0, "f = 0: ray (1,0,0)");
    kz.f = -3;
    check(!rover::slam::pixel_to_floor(pm, 0, kz, 100, 400, &x, &y), "f < 0");
  }
  {
    double x = -4, y = -4;
    check(!rover::slam::pixel_to_floor(pm, std::nan(""), k, 100, 400, &x, &y) && x == -4, "NaN pan");
    check(!rover::slam::pixel_to_floor(pm, 0, k, std::nan(""), 400, &x, &y) && x == -4, "NaN pixel");
  }
  // an infinite max range is a legal request ("no limit"), not bad input
  {
    double x = -4, y = -4;
    check(rover::slam::pixel_to_floor(pm, 0, k, 324, 300, &x, &y, inf), "infinite max range means no limit");
  }
  // a huge pan or gain that overflows the product
  {
    PanMount p3;
    p3.gain = 1.1;
    const Mat3 R = rover::slam::rotation(p3, DBL_MAX);
    bool fin = true;
    for (int i = 0; i < 3; ++i)
      for (int j = 0; j < 3; ++j) fin = fin && std::isfinite(R.m[i][j]);
    check(fin, "gain * pan overflowing gives a finite rotation");
  }
  // a crossing so far that the range arithmetic overflows must be refused, never reported as true with NaN
  {
    PanMount p4;
    p4.pivot_height_m = 1e300;
    double x = -4, y = -4;
    const bool ok = rover::slam::pixel_to_floor(p4, 0, k, 324, 244, &x, &y);
    check(!ok && x == -4 && y == -4, "overflowing range is refused");
    p4.pivot_height_m = DBL_MAX;
    const bool ok2 = rover::slam::pixel_to_floor(p4, 0, k, 324, 486, &x, &y, inf);
    check(!ok2 || (std::isfinite(x) && std::isfinite(y)), "no NaN from an overflowing crossing");
  }
}

}  // namespace

int main() {
  test_all_zero();
  test_signs();
  test_axis_pitch_effect();
  test_real_figures();
  test_random();
  test_range_and_behind();
  test_matches_camera_model();
  test_extreme();
  if (failures) {
    std::fprintf(stderr, "test_pan_mount_accept: %d FAILED\n", failures);
    return 1;
  }
  std::printf("test_pan_mount_accept: ok\n");
  return 0;
}
