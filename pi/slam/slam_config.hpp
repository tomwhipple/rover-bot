// pi/slam/slam_config.hpp: the library's and the front end's settings from /etc/rover.conf (rover_conf.hpp),
// the same for roverslam and the replay tool, so that a recording replays with the settings it ran with.
#ifndef ROVER_SLAM_SLAM_CONFIG_HPP
#define ROVER_SLAM_SLAM_CONFIG_HPP

#include <cstdio>
#include <string>

#include "../rover_conf.hpp"
#include "frame_result.hpp"

namespace rover {
namespace slam {

inline CoreConfig core_config_from(const rover_conf::Conf& conf) {
  CoreConfig c;
  if (conf.at("slam_odom_profile") == "twin") c.odom = OdomConfig::twin();
  c.camera.focal_px_full = std::stod(conf.at("slam_cam_focal_px"));
  c.camera.full_width = std::stoi(conf.at("stream_width"));
  c.camera.height_m = std::stod(conf.at("slam_cam_height_mm")) / 1000.0;
  c.camera.tilt_deg = std::stod(conf.at("slam_cam_tilt_decideg")) / 10.0;
  c.camera.roll_deg = std::stod(conf.at("slam_cam_roll_decideg")) / 10.0;
  c.camera.calibrated = conf.at("slam_cam_calibrated") == "1";
  c.gyro_sign = std::stod(conf.at("slam_gyro_sign"));
  c.pan_sign = std::stod(conf.at("slam_pan_sign"));
  c.gyro_gap_ns = static_cast<std::int64_t>(std::stoi(conf.at("slam_gyro_gap_ms"))) * 1000000;
  c.pan_lag_ns = static_cast<std::int64_t>(std::stoi(conf.at("slam_pan_lag_ms"))) * 1000000;
  c.odom.wheel_lag_ns = static_cast<double>(std::stoi(conf.at("slam_wheel_lag_ms"))) * 1e6;
  c.odom.track_m = std::stod(conf.at("slam_track_mm")) / 1000.0;
  c.odom.head_ahead_m = std::stod(conf.at("slam_cam_ahead_mm")) / 1000.0 - c.odom.cam_ahead_of_head_m;
  return c;
}

// One line saying what the geometry is, for outputs: the floor numbers depend on it.
inline std::string geometry_text(const CameraConfig& c) {
  char buf[200];
  std::snprintf(buf, sizeof buf, "focal %.1f px at %d wide, height %.3f m, tilt %.1f deg down, %s", c.focal_px_full, c.full_width,
                c.height_m, c.tilt_deg,
                c.calibrated ? "calibrated" : "measured by hand, not calibrated (height and tilt: ruler, to about a cm; rover-bot#39)");
  return buf;
}

}  // namespace slam
}  // namespace rover

#endif  // ROVER_SLAM_SLAM_CONFIG_HPP
