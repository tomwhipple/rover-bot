// pi/slam/corrector_setup.hpp: the corrector's matcher settings from the core's own (the camera, the head's mount, the sweep's head offset), in one
// place so that roverslam (main.cpp) and the tools that replay it (slam_landmarks.cpp) match through the same camera.
#ifndef ROVER_SLAM_CORRECTOR_SETUP_HPP
#define ROVER_SLAM_CORRECTOR_SETUP_HPP

#include <cstdint>
#include <functional>

#include "../rover_conf.hpp"
#include "camera_model.hpp"
#include "corrector.hpp"
#include "frame_result.hpp"
#include "map_service.hpp"
#include "mapper.hpp"
#include "recording_mount.hpp"
#include "slam_config.hpp"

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

// The matcher's settings for a saved map made with another mount (map_join.hpp JoinConfig corr_for_mount, rover-bot#164): `base` (the settings'
// own corrector, with whatever the caller set on it) with the camera, the head's mount and the head's offset worked out again from `conf` with
// the mount put in. The settings and base are copied into the function.
inline std::function<CorrectorConfig(const MountLines&)> corrector_for_mount(const rover_conf::Conf& conf, const CorrectorConfig& base, int pan_tau_ms) {
  return [conf, base, pan_tau_ms](const MountLines& m) {
    rover_conf::Conf c = conf;
    apply_mount_lines(&c, m);
    const CoreConfig core = core_config_from(c);
    CorrectorConfig out = base;
    corrector_config_from(core, map_config_from(core), pan_tau_ms, &out);
    return out;
  };
}

}  // namespace slam
}  // namespace rover

#endif  // ROVER_SLAM_CORRECTOR_SETUP_HPP
