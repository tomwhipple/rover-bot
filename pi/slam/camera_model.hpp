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

namespace rover {
namespace slam {

constexpr double kPi = 3.14159265358979323846;
inline double deg_to_rad(double d) { return d * kPi / 180.0; }
inline double rad_to_deg(double r) { return r * 180.0 / kPi; }

struct CameraConfig {
  // Measured, provisionally (the board sweep of 2026-12-04): 632 px at the stream's 648 x 486.
  double focal_px_full = 632.0;
  int full_width = 648;  // the width focal_px_full belongs to (the decoded image is half of it)
  // Measured by hand (ruler, to about a centimetre) on the real rover: the lens is 0.165 m above the floor and
  // faces straight out; not calibrated (rover-bot#39). The twin sets its own true geometry.
  double height_m = 0.165;
  double tilt_deg = 0.0;
  double roll_deg = 0.0;    // about the optical axis (positive: the image's right side down); station matching only (the floor fit assumes 0)
  bool calibrated = false;  // true only when height and tilt come from a calibration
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
  }

  const CameraConfig& config() const { return cfg_; }
  int width() const { return w_; }
  int height() const { return h_; }
  double focal() const { return f_; }
  double cx() const { return cx_; }
  double cy() const { return cy_; }
  bool calibrated() const { return cfg_.calibrated; }

  // The row of the horizon (where rays parallel to the floor land).
  double horizon_row() const { return cy_ - f_ * std::tan(tilt_); }

  // The bearing of an image column from the optical axis, positive to the right (radians).
  double bearing(double u) const { return std::atan((u - cx_) / f_); }

  // The turn (to the left, radians) that moves a far-away point from column u0 to column u1: the
  // point's bearing grows by the turn.
  double turn_from_shift(double u0, double u1) const { return bearing(u1) - bearing(u0); }

  // The floor position under pixel (u, v). False when the ray does not reach the floor, or only at
  // more than max_range_m (the pixel is at or above the horizon, or within a hair of it).
  bool pixel_to_floor(double u, double v, double* x_ahead, double* y_left, double max_range_m = 50.0) const {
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
};

}  // namespace slam
}  // namespace rover

#endif  // ROVER_SLAM_CAMERA_MODEL_HPP
