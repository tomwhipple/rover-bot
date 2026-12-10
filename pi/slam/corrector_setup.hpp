// pi/slam/corrector_setup.hpp: the corrector's matcher settings from the core's own (the camera, the head's mount, the sweep's head offset), in one
// place so that roverslam (main.cpp) and the tools that replay it (slam_landmarks.cpp) match through the same camera.
#ifndef ROVER_SLAM_CORRECTOR_SETUP_HPP
#define ROVER_SLAM_CORRECTOR_SETUP_HPP

#include <cstdint>

#include "camera_model.hpp"
#include "corrector.hpp"
#include "frame_result.hpp"
#include "mapper.hpp"

namespace rover {
namespace slam {

// What main.cpp used to set inline: the matcher looks through the camera the core describes (the head's measured mount when slam_cam_mount = pan),
// the sonar veto and the graph use the head's place the mapper uses.
inline void corrector_config_from(const CoreConfig& core, const MapConfig& map, int pan_tau_ms, CorrectorConfig* out) {
  StationMatchParams& mp = out->match;
  mp.cam.f = core.camera.focal_px_full;
  mp.cam_width = core.camera.full_width;
  mp.cam.tilt_rad = core.camera.tilt_deg * 3.14159265358979323846 / 180.0;
  mp.cam.roll_rad = core.camera.roll_deg * 3.14159265358979323846 / 180.0;
  mp.mounted = core.camera.mounted;  // slam_cam_mount = pan: the rays come from the head's measured mount (docs/2026-12-07-match-real.md)
  mp.mount = core.camera.mount;
  mp.sweep.head_ahead_m = map.head_ahead_m;
  mp.sweep.pan_lag_ns = map.pan_lag_ns;
  mp.sweep.pan_tau_ns = static_cast<std::int64_t>(pan_tau_ms) * 1000000LL;
  out->solve.head_ahead_m = map.head_ahead_m;
}

}  // namespace slam
}  // namespace rover

#endif  // ROVER_SLAM_CORRECTOR_SETUP_HPP
