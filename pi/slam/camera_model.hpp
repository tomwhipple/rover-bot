// pi/slam/camera_model.hpp: the camera as the front end sees it: a pinhole at a height above the floor,
// pitched down by a tilt, looking at a half-size grey image. Pixels to floor positions in metres and
// back, and the turn a horizontal shift of the image stands for. No OpenCV, no I/O, no allocation:
// plain arithmetic, tested on its own (test_geometry.cpp).
//
// Conventions, used everywhere in roverslam's odometry:
//   * pixel (u, v): u to the right, v down, in the image the front end is given (half size, 324 x 243).
//     The principal point is the image's centre (the first calibration found it within a pixel,
//     docs/2026-12-04-slam-measurements.md).
//   * floor position (x, y) in metres: x ahead of the camera, y to its left, on the floor below it.
//   * a turn is positive to the LEFT (counter-clockwise seen from above), in radians unless a name
//     says degrees. A point that is fixed in the world appears further right in the image when the
//     camera turns left.
//   * tilt is the camera's pitch down from level, positive down.
//
// The height and the tilt are the owner's ruler measurement of the real rover (about a centimetre; "about"
// level), not a calibration (rover-bot#39 is to come): CameraConfig says so (calibrated = false) and every
// output that depends on them is marked "measured by hand, not calibrated".
#ifndef ROVER_SLAM_CAMERA_MODEL_HPP
#define ROVER_SLAM_CAMERA_MODEL_HPP

#include <cmath>

#include "pan_mount.hpp"

namespace rover {
namespace slam {

constexpr double kPi = 3.14159265358979323846;
inline double deg_to_rad(double d) { return d * kPi / 180.0; }
inline double rad_to_deg(double r) { return r * 180.0 / kPi; }

struct CameraConfig {
  // Measured, provisionally (the board sweep of 2026-12-04): 632 px at the stream's 648 x 486.
  double focal_px_full = 632.0;
  int full_width = 648;  // the width focal_px_full belongs to (the decoded image is half of it)
  // The new pan head's design (rover-bot#226; the old mast's ruler figure was 0.165 m): the lens is 0.119 m above the floor and
  // faces straight out; not calibrated (rover-bot#39). The twin sets its own true geometry.
  double height_m = 0.119;
  double tilt_deg = 0.0;
  double roll_deg = 0.0;    // about the optical axis (positive: the image's right side down); station matching only (the floor fit assumes 0)
  bool calibrated = false;  // true only when height and tilt come from a calibration
  // An overall factor on the floor fit's metres (forward and sideways, not the turn), 1 = the geometry above as it stands. The real rover's
  // fit read 0.65 of the taped distance on 2026-12-07 (docs/2026-12-07-tape-drive.md) and the data cannot say which of pitch, height,
  // principal point and focal length it is, so the factor is named and measured instead of being hidden in a false height.
  double floor_scale = 1.0;
  // The camera as the real rover has it (docs/2026-12-07-measured-camera.md): on a head whose pan axis is tilted, the camera's
  // pitch and roll change with the pan. mounted = false (the default, and the twin's) keeps the level model above, exactly as it
  // was; mounted = true uses `mount` (pan_mount.hpp) instead of height_m, tilt_deg and roll_deg for the floor fit, the far field's
  // turn and the floor follower. Angles in `mount` are radians.
  bool mounted = false;
  PanMount mount;
};

class CameraModel {
 public:
  CameraModel() = default;
  // The image is width x height pixels (the decoder's half-size grey).
  CameraModel(const CameraConfig& c, int width, int height) { set(c, width, height); }

  void set(const CameraConfig& c, int width, int height) {
    cfg_ = c;
    w_ = width;
    h_ = height;
    f_ = c.focal_px_full * static_cast<double>(width) / static_cast<double>(c.full_width);
    cx_ = 0.5 * static_cast<double>(width);
    cy_ = 0.5 * static_cast<double>(height);
    tilt_ = deg_to_rad(c.tilt_deg);
    st_ = std::sin(tilt_);
    ct_ = std::cos(tilt_);
    cur_ = PanPose();
    horizon0_ = cy_ - f_ * std::tan(tilt_);
    if (c.mounted) {
      const PanPose p0 = pose_at(0.0);
      if (p0.ok && p0.r.m[2][2] > 1e-6) horizon0_ = cy_ + f_ * p0.r.m[2][0] / p0.r.m[2][2];
      cur_ = p0;
    }
  }

  // ---- the mounted camera (cfg.mounted): the camera's attitude as a function of the pan ----
  // A Pose is the camera at one pan angle, in the HEAD'S frame: the body frame turned about the pan axis by the head's own turn
  // (gain x pan), so that the head's rotation about the pivot is the frame's rotation and a world-fixed point moves in it as it
  // does in the camera's own floor frame of the level model: x along where the head points, y to its left, the origin the point
  // on the floor under the lens. Built once per frame (five sines and cosines and a few products); the per-pixel functions then
  // cost nine multiplications, a square root and a division, no trigonometry. The pan is in radians, positive to the left, after
  // the pan sign (the mount's gain is applied here).
  using Pose = PanPose;

  bool mounted() const { return cfg_.mounted; }

  Pose pose_at(double pan_rad) const {
    Pose p = pan_pose(cfg_.mount, pan_rad);
    if (!p.ok) return p;
    const double a = cfg_.mount.gain * pan_rad;
    const double c = std::cos(a), s = std::sin(a);
    for (int j = 0; j < 3; ++j) {  // Rz(-a) on the rows x and y
      const double x = p.r.m[0][j], y = p.r.m[1][j];
      p.r.m[0][j] = c * x + s * y;
      p.r.m[1][j] = -s * x + c * y;
    }
    const double lx = p.lens.x, ly = p.lens.y;
    p.lens.x = c * lx + s * ly;
    p.lens.y = -s * lx + c * ly;
    return p;
  }

  // The current pose, for the functions below that take none (the follower's geometry): pan 0 until set_pan.
  void set_pan(double pan_rad) {
    if (cfg_.mounted) cur_ = pose_at(pan_rad);
  }
  const Pose& pose() const { return cur_; }

  // The floor under pixel (u, v) at a pose, relative to the point under the lens: x along the head, y to its left. False when the
  // ray does not reach the floor or only beyond max_range_m (measured along the floor from the lens: x and y, not x alone).
  bool pixel_to_floor(const Pose& p, double u, double v, double* x_ahead, double* y_left, double max_range_m = 50.0) const {
    double ex = 0, ey = 0;
    if (!slam::pixel_to_floor(p, Intrinsics{f_, cx_, cy_}, u, v, &ex, &ey, max_range_m)) return false;
    *x_ahead = ex - p.lens.x;
    *y_left = ey - p.lens.y;
    return true;
  }

  // The pixel a floor point (relative to the point under the lens, as above) lands on.
  bool floor_to_pixel(const Pose& p, double x_ahead, double y_left, double* u, double* v) const {
    return slam::floor_to_pixel(p, Intrinsics{f_, cx_, cy_}, x_ahead + p.lens.x, y_left + p.lens.y, u, v);
  }

  // The turn (to the left, radians) a far-away point's move from pixel (u0, v0) to (u1, v1) stands for at a pose: the change of
  // the point's azimuth in the head's frame (a point at infinity turns by the camera's turn about the vertical, whatever
  // the camera's pitch and roll; the legacy turn_from_shift is the same for a level camera and a point at the horizon).
  double turn_from_shift(const Pose& p, double u0, double v0, double u1, double v1) const {
    const double x0 = (u0 - cx_) / f_, y0 = (v0 - cy_) / f_, x1 = (u1 - cx_) / f_, y1 = (v1 - cy_) / f_;
    const double ax = p.r.m[0][0] - p.r.m[0][1] * x0 - p.r.m[0][2] * y0;
    const double ay = p.r.m[1][0] - p.r.m[1][1] * x0 - p.r.m[1][2] * y0;
    const double bx = p.r.m[0][0] - p.r.m[0][1] * x1 - p.r.m[0][2] * y1;
    const double by = p.r.m[1][0] - p.r.m[1][1] * x1 - p.r.m[1][2] * y1;
    return -std::atan2(ax * by - ay * bx, ax * bx + ay * by);  // azimuth(b) - azimuth(a), negated: a fixed point turns right when the camera turns left
  }

  // Metres of floor that one pixel of image motion stands for at a floor point at a pose (the level model's x^2 / (f h) for a level
  // camera): (r^2 + h^2) / (f h) times the squared cosine between the ray and the optical axis, r the distance along the floor
  // from the lens, h the lens's height. The pair's tolerance in the fit scales with it.
  double metres_per_pixel(const Pose& p, double x_ahead, double y_left) const {
    const double h = p.height_m + p.lens.z;
    const double r2 = x_ahead * x_ahead + y_left * y_left;
    const double rho2 = r2 + h * h;
    const double along = p.r.m[0][0] * x_ahead + p.r.m[1][0] * y_left - p.r.m[2][0] * h;  // ray . optical axis (head frame)
    const double c2 = rho2 > 0 ? along * along / rho2 : 1.0;
    const double r2c = r2 > 0.04 ? r2 : 0.04;  // not nearer than 0.2 m, as the level model
    return (r2c + h * h) / (f_ * h) * c2;
  }

  const CameraConfig& config() const { return cfg_; }
  int width() const { return w_; }
  int height() const { return h_; }
  double focal() const { return f_; }
  double cx() const { return cx_; }
  double cy() const { return cy_; }
  bool calibrated() const { return cfg_.calibrated; }

  // The row of the horizon (where rays parallel to the floor land).
  // (Mounted: at pan 0, in the middle column; the horizon moves a few pixels with the pan and is tilted by the roll.)
  double horizon_row() const { return horizon0_; }

  // The bearing of an image column from the optical axis, positive to the right (radians).
  double bearing(double u) const { return std::atan((u - cx_) / f_); }

  // The turn (to the left, radians) that moves a far-away point from column u0 to column u1: the
  // point's bearing grows by the turn.
  double turn_from_shift(double u0, double u1) const { return bearing(u1) - bearing(u0); }

  // The floor position under pixel (u, v). False when the ray does not reach the floor, or only at
  // more than max_range_m (the pixel is at or above the horizon, or within a hair of it).
  bool pixel_to_floor(double u, double v, double* x_ahead, double* y_left, double max_range_m = 50.0) const {
    if (cfg_.mounted) return pixel_to_floor(cur_, u, v, x_ahead, y_left, max_range_m);  // at the current pose (set_pan)
    const double xn = (u - cx_) / f_;
    const double yn = (v - cy_) / f_;
    const double down = yn * ct_ + st_;   // the ray's drop, in a level frame
    const double ahead = ct_ - yn * st_;  // and its advance
    if (down <= 1e-6 || ahead <= 0) return false;
    const double s = cfg_.height_m / down;
    if (ahead * s > max_range_m) return false;
    *x_ahead = ahead * s;
    *y_left = -xn * s;
    return true;
  }

  // The pixel a floor position lands on. False when it is behind the camera plane.
  bool floor_to_pixel(double x_ahead, double y_left, double* u, double* v) const {
    if (cfg_.mounted) return floor_to_pixel(cur_, x_ahead, y_left, u, v);
    const double right = -y_left;
    const double cyc = cfg_.height_m * ct_ - x_ahead * st_;  // along the camera's down axis
    const double czc = cfg_.height_m * st_ + x_ahead * ct_;  // along its optical axis
    if (czc <= 1e-9) return false;
    *u = cx_ + f_ * right / czc;
    *v = cy_ + f_ * cyc / czc;
    return true;
  }

  // Metres of floor that one pixel of image motion stands for at a floor position, ahead of the
  // camera: about x^2 / (f h) for a level camera. Used to scale the fit's tolerance to the pixel
  // noise, which is the same everywhere in the image while metres per pixel grow with range.
  double metres_per_pixel(double x_ahead) const {
    const double x = x_ahead > 0.2 ? x_ahead : 0.2;
    return x * x / (f_ * cfg_.height_m);
  }

 private:
  CameraConfig cfg_;
  int w_ = 0, h_ = 0;
  double f_ = 316.0, cx_ = 0, cy_ = 0;
  double tilt_ = 0, st_ = 0, ct_ = 1;
  double horizon0_ = 0;
  PanPose cur_;
};

}  // namespace slam
}  // namespace rover

#endif  // ROVER_SLAM_CAMERA_MODEL_HPP
