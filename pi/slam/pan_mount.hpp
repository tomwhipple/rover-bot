// pi/slam/pan_mount.hpp: where the camera really points when the head pans. The real rover's head is
// not a level pan axis with a square camera on it: the axis is tilted and the camera is mounted at an
// angle, so the camera's pitch and roll change with the pan angle (the first measurement against a
// calibration board, docs/2026-12-06-board-ground-truth.md: at pan 0 the camera looks up 4.7 degrees and
// rolls 2.2). This is the geometry that turns that into numbers: from the pan angle to the camera's
// rotation in the body frame, to rays, and to points on the floor. No allocation, no exceptions, only
// <cmath>: tested on its own (test_pan_mount_accept.cpp).
//
// Written by the local model qwen4 from a brief, reviewed and corrected (overflow, non-finite output, the
// name Attitude, the per-pixel cost) before it landed: docs/2026-12-07-pan-mount.md.
//
// Frames and signs (the same as everywhere else in roverslam's odometry):
//   * body frame: x ahead, y to the left, z up. Rotations are right-handed 3x3 matrices acting on
//     column vectors, in double precision:
//       Rx(a): rows (1,0,0) (0,cos a,-sin a) (0,sin a,cos a)
//       Ry(a): rows (cos a,0,sin a) (0,1,0) (-sin a,0,cos a)
//       Rz(a): rows (cos a,-sin a,0) (sin a,cos a,0) (0,0,1)
//       a positive Ry angle points the x axis DOWN (pitch down positive), a positive Rz angle turns
//       it LEFT (pan and heading positive to the left), a positive Rx angle lowers the right-hand
//       side (roll positive: the image's right side down).
//   * the camera's own forward frame: x along the optical axis, y to the image's left, z to the
//     image's top. A pixel (u, v) with focal length f and centre (cx, cy) (u to the right, v down)
//     looks along d = (1, -(u - cx) / f, -(v - cy) / f) in that frame.
//
// The model:
//   R(pan) = Ry(axis_pitch) * Rx(axis_roll) * Rz(gain * pan) * Ry(mount_pitch) * Rx(mount_roll)
// takes a vector in the camera's forward frame to the body frame, and the lens sits lens_ahead_m in
// front of the pan axis, at
//   Ry(axis_pitch) * Rx(axis_roll) * Rz(gain * pan) * (lens_ahead_m, 0, 0)
// relative to the pivot. The floor is the plane z = -pivot_height_m in the body frame (the body frame
// is level here; the tilt of the body is inside axis_pitch and axis_roll).
//
// Against camera_model.hpp (the level-axis model): with axis_pitch = axis_roll = mount_roll = 0 and no lens
// offset, mount_pitch is camera_model's tilt (positive down, radians) and pivot_height_m its height, and both
// give the same floor point and pixel (a test says so to 1e-9); pan_mount's floor point at pan p is
// camera_model's turned by Rz(p) about the pivot, plus the lens offset. A single roll (CameraIntrinsics::roll_deg
// of the station matcher) is mount_roll at axis angles of zero. The one difference in meaning: max_range_m here is
// the distance along the floor from the lens (x and y), camera_model's is the distance ahead (x only).
//
// For a loop over pixels at one pan use pan_pose() once and the PanPose overloads: the per-pixel cost is then
// nine multiplications, a square root and a division. The PanMount overloads build the pose on every call (five
// sines and cosines and four matrix products).
//
// Bad input: a non-finite pan or field of pm (or a gain * pan that overflows), or k.f <= 0 or a non-finite k,
// makes the bool functions return false (outputs untouched) and rotation, lens_position, camera_attitude and
// ray_body return the identity, the zero vector, the zero attitude and (1, 0, 0). A non-finite pixel gives
// (1, 0, 0) from ray_body. A result that would not be finite (a point beyond 1e308) is refused too: true always
// means finite outputs.
#ifndef ROVER_SLAM_PAN_MOUNT_HPP
#define ROVER_SLAM_PAN_MOUNT_HPP

#include <cmath>

namespace rover {
namespace slam {

struct Vec3 {
  double x = 0, y = 0, z = 0;
};

// m[row][col]. The default is the identity.
struct Mat3 {
  double m[3][3] = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};
};

struct PanMount {  // all angles in radians
  double axis_pitch = 0, axis_roll = 0;    // the pan axis's tilt from vertical
  double mount_pitch = 0, mount_roll = 0;  // the camera on the head
  double gain = 1.0;                       // camera degrees per commanded pan degree
  double lens_ahead_m = 0;                 // lens in front of the pan axis
  double pivot_height_m = 0.114;           // the pivot point above the floor (the new head's design; the old mast's was 0.165)
};

struct Intrinsics {
  double f = 632, cx = 324, cy = 243;
};

// Of the camera in the body frame: R = Rz(heading) * Ry(pitch_down) * Rx(roll). (Not Attitude: that is the
// body's pitch and roll from the IMU, attitude.hpp.)
struct CameraAttitude {
  double heading = 0, pitch_down = 0, roll = 0;
};

// Whether every field of pm and pan is finite, and gain * pan too.
inline bool pm_finite(const PanMount& pm, double pan) {
  return std::isfinite(pm.axis_pitch) && std::isfinite(pm.axis_roll) && std::isfinite(pm.mount_pitch) &&
         std::isfinite(pm.mount_roll) && std::isfinite(pm.gain) && std::isfinite(pm.lens_ahead_m) &&
         std::isfinite(pm.pivot_height_m) && std::isfinite(pan) && std::isfinite(pm.gain * pan);
}

inline bool intrinsics_ok(const Intrinsics& k) {
  return std::isfinite(k.f) && std::isfinite(k.cx) && std::isfinite(k.cy) && k.f > 0;
}

inline Mat3 mat_mul(const Mat3& a, const Mat3& b) {
  Mat3 r;
  for (int i = 0; i < 3; ++i)
    for (int j = 0; j < 3; ++j) {
      double s = 0;
      for (int k = 0; k < 3; ++k) s += a.m[i][k] * b.m[k][j];
      r.m[i][j] = s;
    }
  return r;
}

inline Mat3 rot_x(double a) {
  Mat3 r;  // the identity is already there
  const double c = std::cos(a), s = std::sin(a);
  r.m[1][1] = c;
  r.m[1][2] = -s;
  r.m[2][1] = s;
  r.m[2][2] = c;
  return r;
}

inline Mat3 rot_y(double a) {
  Mat3 r;
  const double c = std::cos(a), s = std::sin(a);
  r.m[0][0] = c;
  r.m[0][2] = s;
  r.m[2][0] = -s;
  r.m[2][2] = c;
  return r;
}

inline Mat3 rot_z(double a) {
  Mat3 r;
  const double c = std::cos(a), s = std::sin(a);
  r.m[0][0] = c;
  r.m[0][1] = -s;
  r.m[1][0] = s;
  r.m[1][1] = c;
  return r;
}

// Everything one pan angle fixes: R(pan), the lens relative to the pivot, and the pivot's height. ok is false
// for bad input (then r is the identity and the lens the zero vector).
struct PanPose {
  Mat3 r;
  Vec3 lens;
  double height_m = 0.165;
  bool ok = false;
};

inline PanPose pan_pose(const PanMount& pm, double pan) {
  PanPose p;
  if (!pm_finite(pm, pan)) return p;
  // The head's frame: the tilted axis turned by the pan. Its first column carries the lens.
  const Mat3 head = mat_mul(mat_mul(rot_y(pm.axis_pitch), rot_x(pm.axis_roll)), rot_z(pm.gain * pan));
  p.r = mat_mul(mat_mul(head, rot_y(pm.mount_pitch)), rot_x(pm.mount_roll));
  p.lens = Vec3{pm.lens_ahead_m * head.m[0][0], pm.lens_ahead_m * head.m[1][0], pm.lens_ahead_m * head.m[2][0]};
  p.height_m = pm.pivot_height_m;
  p.ok = true;
  return p;
}

// R(pan), the camera's forward frame to the body frame. The identity on bad input.
inline Mat3 rotation(const PanMount& pm, double pan) { return pan_pose(pm, pan).r; }

// The lens's position relative to the pivot, in the body frame. The zero vector on bad input.
inline Vec3 lens_position(const PanMount& pm, double pan) { return pan_pose(pm, pan).lens; }

// The camera's attitude in the body frame: pitch_down = -asin(R[2][0]), heading = atan2(R[1][0], R[0][0]),
// roll = atan2(R[2][1], R[2][2]). The zero attitude on bad input. (At a pitch of exactly +-90 degrees the
// heading and roll are not separable: heading 0, roll from the matrix.)
inline CameraAttitude camera_attitude(const Mat3& r) {
  CameraAttitude a;
  double s = r.m[2][0];
  if (s > 1) s = 1;
  if (s < -1) s = -1;
  a.pitch_down = -std::asin(s);
  a.heading = std::atan2(r.m[1][0], r.m[0][0]);
  a.roll = std::atan2(r.m[2][1], r.m[2][2]);
  return a;
}
inline CameraAttitude camera_attitude(const PanMount& pm, double pan) {
  const PanPose p = pan_pose(pm, pan);
  return p.ok ? camera_attitude(p.r) : CameraAttitude();
}

// The unit ray of a pixel, in the body frame: R * d, d = (1, -(u - cx) / f, -(v - cy) / f), normalised.
// (1, 0, 0) on bad input, a non-finite pixel included. Safe for pixels of any finite size.
inline Vec3 ray_body(const PanPose& p, const Intrinsics& k, double u, double v) {
  const Vec3 fwd{1, 0, 0};
  if (!p.ok || !intrinsics_ok(k)) return fwd;
  const double xn = (u - k.cx) / k.f;
  const double yn = (v - k.cy) / k.f;
  if (!std::isfinite(xn) || !std::isfinite(yn)) return fwd;
  double dx = p.r.m[0][0] - p.r.m[0][1] * xn - p.r.m[0][2] * yn;
  double dy = p.r.m[1][0] - p.r.m[1][1] * xn - p.r.m[1][2] * yn;
  double dz = p.r.m[2][0] - p.r.m[2][1] * xn - p.r.m[2][2] * yn;
  // Scale by the largest component first: the squares of a 1e200-pixel ray overflow, its direction does not.
  const double m = std::fmax(std::fabs(dx), std::fmax(std::fabs(dy), std::fabs(dz)));
  if (!(m > 0) || !std::isfinite(m)) return fwd;
  dx /= m;
  dy /= m;
  dz /= m;
  const double n = std::sqrt(dx * dx + dy * dy + dz * dz);
  return Vec3{dx / n, dy / n, dz / n};
}
inline Vec3 ray_body(const PanMount& pm, double pan, const Intrinsics& k, double u, double v) {
  return ray_body(pan_pose(pm, pan), k, u, v);
}

// Where the pixel's ray meets the floor (the plane z = -pivot_height_m), relative to the point on the
// floor under the pivot: x ahead, y left. False (outputs untouched) when the ray does not go down
// (unit ray z >= -1e-9), when the crossing is at or behind the lens (the lens at or below the floor), when
// the point is further than max_range_m from the lens measured along the floor (+infinity means no limit,
// NaN is bad input), when the result is not finite, or when any input is not finite.
inline bool pixel_to_floor(const PanPose& p, const Intrinsics& k, double u, double v, double* x_ahead,
                           double* y_left, double max_range_m = 50.0) {
  if (!p.ok || !intrinsics_ok(k) || std::isnan(max_range_m)) return false;
  const double xn = (u - k.cx) / k.f;
  const double yn = (v - k.cy) / k.f;
  const double n2 = 1.0 + xn * xn + yn * yn;  // |d|^2, and R keeps lengths
  if (!std::isfinite(n2)) return false;       // a pixel 1e154 focal lengths from the centre: not a floor point
  const double dx = p.r.m[0][0] - p.r.m[0][1] * xn - p.r.m[0][2] * yn;
  const double dy = p.r.m[1][0] - p.r.m[1][1] * xn - p.r.m[1][2] * yn;
  const double dz = p.r.m[2][0] - p.r.m[2][1] * xn - p.r.m[2][2] * yn;
  if (!(dz < -1e-9 * std::sqrt(n2))) return false;  // the unit ray's z is dz / |d|
  const double t = (-p.height_m - p.lens.z) / dz;
  if (!std::isfinite(t) || !(t > 0)) return false;
  const double ex = t * dx, ey = t * dy;
  if (!(std::hypot(ex, ey) <= max_range_m)) return false;  // also false for a NaN
  const double x = p.lens.x + ex, y = p.lens.y + ey;
  if (!std::isfinite(x) || !std::isfinite(y)) return false;
  *x_ahead = x;
  *y_left = y;
  return true;
}
inline bool pixel_to_floor(const PanMount& pm, double pan, const Intrinsics& k, double u, double v,
                           double* x_ahead, double* y_left, double max_range_m = 50.0) {
  return pixel_to_floor(pan_pose(pm, pan), k, u, v, x_ahead, y_left, max_range_m);
}

// The pixel a floor point (x_ahead, y_left, relative to the point under the pivot, as pixel_to_floor
// reports them) lands on. False when the point is behind the camera (its forward-frame x <= 1e-9), when the
// result is not finite, or when any input is not finite. No check against the image's size.
inline bool floor_to_pixel(const PanPose& p, const Intrinsics& k, double x_ahead, double y_left, double* u,
                           double* v) {
  if (!p.ok || !intrinsics_ok(k) || !std::isfinite(x_ahead) || !std::isfinite(y_left)) return false;
  // The vector from the lens to the point, in the camera's forward frame (R transposed).
  const double wx = x_ahead - p.lens.x, wy = y_left - p.lens.y, wz = -p.height_m - p.lens.z;
  const double ax = p.r.m[0][0] * wx + p.r.m[1][0] * wy + p.r.m[2][0] * wz;
  const double ay = p.r.m[0][1] * wx + p.r.m[1][1] * wy + p.r.m[2][1] * wz;
  const double az = p.r.m[0][2] * wx + p.r.m[1][2] * wy + p.r.m[2][2] * wz;
  if (!(ax > 1e-9)) return false;  // also false for a NaN
  const double pu = k.cx - k.f * ay / ax;
  const double pv = k.cy - k.f * az / ax;
  if (!std::isfinite(pu) || !std::isfinite(pv)) return false;
  *u = pu;
  *v = pv;
  return true;
}
inline bool floor_to_pixel(const PanMount& pm, double pan, const Intrinsics& k, double x_ahead,
                           double y_left, double* u, double* v) {
  return floor_to_pixel(pan_pose(pm, pan), k, x_ahead, y_left, u, v);
}

}  // namespace slam
}  // namespace rover

#endif  // ROVER_SLAM_PAN_MOUNT_HPP
