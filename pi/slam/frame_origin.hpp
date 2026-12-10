// pi/slam/frame_origin.hpp: where the filter's frame sits in the map's. The filter starts every run at (0, 0, 0). A run that
// is not on a new map but goes on with a saved one (--continue-map) is told the rover is where the saved map last had it,
// and from then on every pose is carried over by that one rigid transform: the mapper draws into the saved map at
// the carried poses, the stations and keyframes are in the saved map's frame, and the pose published as `map_pose`
// is in it too (`odom_pose` stays the filter's own). Nothing checks the claim (matching is to come): the pose is flagged
// MAP_UNVERIFIED for as long as it is made.
#ifndef ROVER_SLAM_FRAME_ORIGIN_HPP
#define ROVER_SLAM_FRAME_ORIGIN_HPP

#include <cmath>

namespace rover {
namespace slam {

struct FrameOrigin {
  bool on = false;
  double x = 0, y = 0, heading = 0;  // the filter's (0, 0, 0) is here in the map's frame
  // How well that is known, when a person placed the rover (load --at-home): added to the pose's covariance (0 = a saved pose, whose own
  // covariance the filter's start already carries).
  double sd_pos_m = 0, sd_heading_rad = 0;

  static double wrap(double a) {
    constexpr double pi = 3.14159265358979323846;
    while (a > pi) a -= 2 * pi;
    while (a <= -pi) a += 2 * pi;
    return a;
  }

  // `a` after `b`: the rigid transform that does b and then a (both "on"; the result is on).
  static FrameOrigin compose(const FrameOrigin& a, const FrameOrigin& b) {
    FrameOrigin o;
    o.on = true;
    const double c = std::cos(a.heading), s = std::sin(a.heading);
    o.x = a.x + c * b.x - s * b.y;
    o.y = a.y + s * b.x + c * b.y;
    o.heading = wrap(a.heading + b.heading);
    o.sd_pos_m = std::hypot(a.sd_pos_m, b.sd_pos_m);
    o.sd_heading_rad = std::hypot(a.sd_heading_rad, b.sd_heading_rad);
    return o;
  }

  // The pose (px, py, ph) of the filter's frame in the map's; cov is the 3 x 3 of (x, y, yaw), row-major, or null.
  void apply(double* px, double* py, double* ph, double* cov) const {
    if (!on) return;
    const double c = std::cos(heading), s = std::sin(heading);
    const double nx = x + c * *px - s * *py, ny = y + s * *px + c * *py;
    *px = nx;
    *py = ny;
    *ph = wrap(*ph + heading);
    if (cov == nullptr) return;
    // P' = J P J^T, J = [R 0; 0 1]
    const double R[3][3] = {{c, -s, 0}, {s, c, 0}, {0, 0, 1}};
    double t[3][3], o[3][3];
    for (int i = 0; i < 3; ++i)
      for (int j = 0; j < 3; ++j) {
        t[i][j] = 0;
        for (int k = 0; k < 3; ++k) t[i][j] += R[i][k] * cov[k * 3 + j];
      }
    for (int i = 0; i < 3; ++i)
      for (int j = 0; j < 3; ++j) {
        o[i][j] = 0;
        for (int k = 0; k < 3; ++k) o[i][j] += t[i][k] * R[j][k];
      }
    for (int i = 0; i < 3; ++i)
      for (int j = 0; j < 3; ++j) cov[i * 3 + j] = o[i][j];
    cov[0] += sd_pos_m * sd_pos_m;  // (the placement's error is round: rotation leaves it as it is)
    cov[4] += sd_pos_m * sd_pos_m;
    cov[8] += sd_heading_rad * sd_heading_rad;
  }
};

}  // namespace slam
}  // namespace rover

#endif  // ROVER_SLAM_FRAME_ORIGIN_HPP
