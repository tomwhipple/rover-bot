// pi/slam/slam_config.hpp: the library's and the front end's settings from /etc/rover.conf (rover_conf.hpp),
// the same for roverslam and the replay tool, so that a recording replays with the settings it ran with.
#ifndef ROVER_SLAM_SLAM_CONFIG_HPP
#define ROVER_SLAM_SLAM_CONFIG_HPP

#include <cstdio>
#include <string>

#include "../rover_conf.hpp"
#include "frame_result.hpp"
#include "recording_mount.hpp"
#include "tof_geometry.hpp"

namespace rover {
namespace slam {

// The rule for simulated sensors (--sim-sensors, --sim-true-pose, --rehearse-real-profile): nullptr when the combination is allowed, else the
// refusal's text. A real rover must never run on simulated sensors by accident: they are for the twin, whose profile (slam_odom_profile = twin)
// is the default way in. The rehearsal switch is the explicit other way: the REAL profile on simulated sensors, only with the sensors' file and no
// real IMU, and never together with the twin's profile (which would say two things at once).
inline const char* sim_sensors_refusal(bool sensors_file_given, bool true_pose, bool rehearse_real, bool real_imu, const std::string& profile) {
  if (!sensors_file_given && !true_pose && !rehearse_real) return nullptr;  // nothing simulated
  if (!sensors_file_given)
    return "--sim-true-pose and --rehearse-real-profile are for the simulated twin only: they need --sim-sensors FILE";
  if (real_imu)
    return "--sim-sensors is for the simulated twin only: it needs --no-imu (a real IMU and a simulated one never share a run)";
  if (rehearse_real) {
    if (profile != "rover")
      return "--rehearse-real-profile runs the REAL rover's odometry profile on the simulated twin only: it needs slam_odom_profile = rover (the default), not twin";
    return nullptr;
  }
  if (profile != "twin")
    return "--sim-sensors and --sim-true-pose are for the simulated twin only: they need slam_odom_profile = twin in the settings "
           "(or --rehearse-real-profile for the real profile on simulated sensors)";
  return nullptr;
}

// The rule for the twin's hanging IMU bus (--sim-imu-hang, sim_imu_bus.hpp; rover-bot#240 gap 1 end to end): nullptr when allowed, else the refusal's
// text. The IMU is then a simulated hub, not the device, so on a real rover it would be a run without its gyro: it needs the twin's profile. And it IS
// the run's IMU: it needs the IMU on, and no other simulated gyro beside it.
inline const char* sim_imu_hang_refusal(bool given, bool imu_on, bool sensors_file_given, const std::string& profile) {
  if (!given) return nullptr;
  if (profile != "twin") return "--sim-imu-hang is for the simulated twin only: it needs slam_odom_profile = twin in the settings";
  if (sensors_file_given) return "--sim-imu-hang is the run's IMU: it does not go with --sim-sensors (the twin's gyro), give one of them";
  if (!imu_on) return "--sim-imu-hang simulates the IMU's bus: it needs the IMU on (no --no-imu, a report rate above 0)";
  return nullptr;
}

inline CoreConfig core_config_from(const rover_conf::Conf& conf) {
  CoreConfig c;
  c.twin_profile = conf.at("slam_odom_profile") == "twin";
  if (c.twin_profile) c.odom = OdomConfig::twin();
  c.odom.drive_scale.enabled = conf.at("slam_drive_scale") == "on";  // each straight drive's own camera speed (drive_scale.hpp)
  c.camera.focal_px_full = std::stod(conf.at("slam_cam_focal_px"));
  c.camera.full_width = std::stoi(conf.at("stream_width"));
  c.camera.height_m = std::stod(conf.at("slam_cam_height_mm")) / 1000.0;
  c.camera.tilt_deg = std::stod(conf.at("slam_cam_tilt_decideg")) / 10.0;
  c.camera.roll_deg = std::stod(conf.at("slam_cam_roll_decideg")) / 10.0;
  c.camera.calibrated = conf.at("slam_cam_calibrated") == "1";
  c.corner_min_eig = std::stod(conf.at("slam_corner_min_eig_milli")) / 1000.0;
  c.floor_corner_min_eig = std::stod(conf.at("slam_floor_corner_min_eig_milli")) / 1000.0;
  // The factor is the real rover's (fitted to its taped drives); the twin's camera is true by construction and keeps 1.
  // The twin's own camera (0.28 m up, level) keeps 1; a twin with the real rover's low mount (rover_twin.py --cam-height-m 0.119, the new head; --mount old:
  // 0.165 m and 4.7 degrees up, sim/slam_drive.py REAL_MOUNT_SLAM) reads its floor short and says by how much in slam_twin_floor_scale_permille
  // (docs/2026-12-10-go-home.md, docs/2026-12-14-new-head-geometry.md).
  if (conf.at("slam_odom_profile") != "twin") c.camera.floor_scale = std::stod(conf.at("slam_floor_scale_permille")) / 1000.0;
  else c.camera.floor_scale = std::stod(conf.at("slam_twin_floor_scale_permille")) / 1000.0;
  c.odom.stuck_floor_speed *= c.camera.floor_scale;  // tuned in the level model's metres, with scale 1
  c.odom.stuck_mean_speed *= c.camera.floor_scale;
  c.gyro_sign = std::stod(conf.at("slam_gyro_sign"));
  c.pan_sign = std::stod(conf.at("slam_pan_sign"));
  c.gyro_gap_ns = static_cast<std::int64_t>(std::stoi(conf.at("slam_gyro_gap_ms"))) * 1000000;
  c.pan_lag_ns = static_cast<std::int64_t>(std::stoi(conf.at("slam_pan_lag_ms"))) * 1000000;
  c.odom.wheel_lag_ns = static_cast<double>(std::stoi(conf.at("slam_wheel_lag_ms"))) * 1e6;
  c.odom.track_m = std::stod(conf.at("slam_track_mm")) / 1000.0;
  // The floor's gain prior and its band (the twin's motors keep OdomConfig::twin()'s).
  if (conf.at("slam_odom_profile") != "twin") {
    c.odom.gain0 = std::stod(conf.at("slam_wheel_gain_milli")) / 1000.0;
    c.odom.gain_band_ratio = std::stod(conf.at("slam_wheel_gain_band_permille")) / 1000.0;
    c.odom.gain_right_ratio = std::stod(conf.at("slam_wheel_gain_right_permille")) / 1000.0;
  }
  // The IMU's rest witness: the real gyro's vibration, which the twin has none of (its profile keeps the witness off).
  if (conf.at("slam_odom_profile") != "twin") {
    c.odom.imu_rest_rms = std::stod(conf.at("slam_imu_rest_mrads")) / 1000.0;
    c.odom.imu_rest_release_rms = 2.0 * c.odom.imu_rest_rms;
    c.odom.imu_rest_quiet_s = std::stod(conf.at("slam_imu_rest_quiet_ms")) / 1000.0;
  }
  // The twin's own camera is level (TWIN_CAMERA says slam_cam_mount = level); the twin wearing the real rover's head (rover_twin.py --mount, rover-bot#226)
  // runs the mounted model like the real rover, with its geometry: what the twin's profile keeps its own are the odometry's constants (the head's
  // measured response is the real head's, the twin has its own: OdomConfig::twin()).
  if (conf.at("slam_cam_mount") == "pan") {
    PanMount& m = c.camera.mount;
    c.camera.mounted = true;
    m.axis_pitch = deg_to_rad(std::stod(conf.at("slam_mount_axis_pitch_decideg")) / 10.0);
    m.axis_roll = deg_to_rad(std::stod(conf.at("slam_mount_axis_roll_decideg")) / 10.0);
    m.mount_pitch = deg_to_rad(std::stod(conf.at("slam_mount_pitch_decideg")) / 10.0);
    m.mount_roll = deg_to_rad(std::stod(conf.at("slam_mount_roll_decideg")) / 10.0);
    m.gain = std::stod(conf.at("slam_mount_gain_permille")) / 1000.0;
    m.lens_ahead_m = std::stod(conf.at("slam_mount_lens_ahead_mm")) / 1000.0;
    m.pivot_height_m = std::stod(conf.at("slam_mount_height_mm")) / 1000.0;
    c.camera.height_m = m.pivot_height_m;  // what the outputs that name a height say
    // What the legacy fields say for everything that still reads them (the bus's CameraModel: "below the horizontal, positive down, with the
    // head at pan 0"; the station matcher's tilt and roll): the camera's attitude at pan 0. The pan's change of it is not in them.
    const CameraAttitude a0 = camera_attitude(m, 0.0);
    c.camera.tilt_deg = rad_to_deg(a0.pitch_down);
    c.camera.roll_deg = rad_to_deg(a0.roll);
    // The floor fit and the far field are then in the head's frame about the lens, with the head's turn (gain x pan) in it: Core
    // scales the pan by the gain, and what is left of the level model's empirical response to the head (turn gain 0.87, forward
    // -0.15 m and sideways +0.13 m per radian) is what the sweeps of floor-02 with the wheels off still show with the mounted camera
    // (docs/2026-12-07-measured-camera.md): 0.985 of the head's turn, +0.07 m forward and 0.00 m sideways per radian. Checked on
    // floor-03 and floor-06's sweeps: 0.958, +0.074, +0.026.
    c.odom.cam_ahead_of_head_m = m.lens_ahead_m;
    if (!c.twin_profile) {
      c.odom.pan_turn_gain = 0.985;
      c.odom.pan_lever_fwd_m = 0.07;
      c.odom.pan_lever_left_m = 0.0;
    }
    // The mounted camera's floor fit reads 1.6 times the level model's distances (the median and the 75th percentile of the stall's quiet
    // frames: 8.7 -> 14.0 and 26 -> 42.5 mm/s), so the speed under which a fit counts as "not moving" for STUCK (tuned in the level
    // model's metres) grows with it.
    if (!c.twin_profile) {
      c.odom.stuck_floor_speed *= 1.6;
      c.odom.stuck_mean_speed *= 1.6;
    }
  }
  c.odom.head_ahead_m = std::stod(conf.at("slam_cam_ahead_mm")) / 1000.0 - c.odom.cam_ahead_of_head_m;
  return c;
}

// The time-of-flight sensor's place on the head, from slam_tof_ahead_mm and slam_tof_left_mm, at slam_tof_height_mm or (0) the lens's height: the
// camera's pivot height with the pan mount, else its own (docs/pan-head.md; no pitch, roll or yaw: the design). Read once, at configuration.
inline TofMount tof_mount_from(const rover_conf::Conf& conf, const CameraConfig& cam) {
  TofMount m;
  m.ahead_m = std::stod(conf.at("slam_tof_ahead_mm")) / 1000.0;
  m.left_m = std::stod(conf.at("slam_tof_left_mm")) / 1000.0;
  const double h = std::stod(conf.at("slam_tof_height_mm"));
  m.height_m = h > 0 ? h / 1000.0 : (cam.mounted ? cam.mount.pivot_height_m : cam.height_m);
  return m;
}

// What the floor scale says (nothing when it is 1): the factor, where it comes from and how uncertain it is.
inline std::string scale_text(const CameraConfig& c) {
  if (c.floor_scale == 1.0) return "";
  char b[200];
  if (c.mounted)
    std::snprintf(b, sizeof b, "; floor scale x%.2f, fitted to taped drives 2026-12-07 (+-0.1; the front end alone reads them at 0.98: docs/2026-12-09-measured-camera-adopted.md)",
                  c.floor_scale);
  else
    std::snprintf(b, sizeof b, "; floor scale x%.2f, fitted to taped drives 2026-12-07 (+-0.2, cause not separated: docs/2026-12-07-floor-tracking-carpet.md)",
                  c.floor_scale);
  return b;
}

// One line saying what the geometry is, for outputs: the floor numbers depend on it.
inline std::string geometry_text(const CameraConfig& c) {
  char buf[320];
  if (c.mounted) {
    const PanMount& m = c.mount;
    const CameraAttitude a = camera_attitude(m, 0.0);
    std::snprintf(buf, sizeof buf,
                  "focal %.1f px at %d wide, pan-mounted: pivot height %.3f m, pitch down %.1f and roll %.1f deg at pan 0 (axis %.1f/%.1f, mount %.1f/%.1f, gain %.3f, lens %.0f mm ahead), %s",
                  c.focal_px_full, c.full_width, m.pivot_height_m, rad_to_deg(a.pitch_down), rad_to_deg(a.roll), rad_to_deg(m.axis_pitch),
                  rad_to_deg(m.axis_roll), rad_to_deg(m.mount_pitch), rad_to_deg(m.mount_roll), m.gain, 1000.0 * m.lens_ahead_m,
                  c.calibrated ? "calibrated" : "measured from the board and the floor tag in recordings, not calibrated (rover-bot#39)");
    return buf + scale_text(c);
  }
  std::snprintf(buf, sizeof buf, "focal %.1f px at %d wide, height %.3f m, tilt %.1f deg down, %s", c.focal_px_full, c.full_width,
                c.height_m, c.tilt_deg,
                c.calibrated ? "calibrated" : "measured by hand, not calibrated (height and tilt: ruler, to about a cm; rover-bot#39)");
  return buf + scale_text(c);
}

}  // namespace slam
}  // namespace rover

#endif  // ROVER_SLAM_SLAM_CONFIG_HPP
