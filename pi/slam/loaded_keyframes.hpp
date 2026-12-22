// pi/slam/loaded_keyframes.hpp: the keyframes of a map that was loaded, as the bus thread's StationPublisher holds them to answer a query on
// robot/<id>/map/keyframe (station_publisher.hpp), and the camera each was taken with, as Keyframe.camera says it. A consumer places what it
// sees in a picture through that camera, so a station of another head (an old map continued on the new head, a join of two mounts:
// station_mount.hpp) says its own head's height, place and pitch, not the settings'; one whose mount the map does not tell says no camera.
// Plain functions on a manifest's RevisionInfo; run once at the start.
#ifndef ROVER_SLAM_LOADED_KEYFRAMES_HPP
#define ROVER_SLAM_LOADED_KEYFRAMES_HPP

#include <cstddef>
#include <cstdint>
#include <map>
#include <string>
#include <vector>

#include "map_dir.hpp"
#include "recording_mount.hpp"
#include "slam_config.hpp"
#include "station_encode.hpp"
#include "station_mount.hpp"
#include "station_publisher.hpp"

namespace rover {
namespace slam {

// Keyframe.camera for these settings (`core`: core_config_from(conf)).
inline CameraMsg camera_msg(const rover_conf::Conf& conf, const CoreConfig& core) {
  CameraMsg cam;
  cam.width = static_cast<std::uint32_t>(std::stoi(conf.at("stream_width")));
  cam.height = static_cast<std::uint32_t>(std::stoi(conf.at("stream_height")));
  cam.fx = cam.fy = static_cast<float>(std::stod(conf.at("slam_cam_focal_px")));
  cam.cx = 0.5f * static_cast<float>(cam.width);
  cam.cy = 0.5f * static_cast<float>(cam.height);
  cam.mount_x_m = static_cast<float>(std::stod(conf.at("slam_cam_ahead_mm")) / 1000.0);
  cam.mount_height_m = static_cast<float>(core.camera.height_m);
  cam.mount_pitch_rad = static_cast<float>(core.camera.tilt_deg * 3.14159265358979323846 / 180.0);
  return cam;
}

struct LoadedKeyframes {
  std::vector<HeldKeyframe> keyframes;  // in the manifest's order
  std::vector<CameraMsg> cameras;       // what HeldKeyframe camera counts from 1 (0 is the run's own camera)
};

// Every keyframe the loaded revision lists. `conf`: this run's settings. A single view (view_keyframe.hpp) has no station to say its mount: it
// has the map's when all the stations have one head, else none is said.
inline LoadedKeyframes loaded_keyframes(const RevisionInfo& info, const rover_conf::Conf& conf) {
  LoadedKeyframes out;
  const MountLines settings = mount_lines(conf);
  const MountLines map_mount = saved_map_mount(info.mount, info.saved_wall_ns, settings, nullptr);
  const std::vector<MountLines> mounts = station_mounts(info, map_mount, settings, nullptr);
  std::vector<MountLines> seen;  // out.cameras' mounts
  const auto camera_of = [&](const MountLines& own) -> int {
    if (own.empty()) return kNoCamera;
    const MountLines& m = matching_mount(own, settings);
    if (same_camera_mount(m, settings)) return 0;
    for (std::size_t k = 0; k < seen.size(); ++k)
      if (same_camera_mount(seen[k], m)) return static_cast<int>(k) + 1;
    rover_conf::Conf c = conf;
    apply_mount_lines(&c, m);
    seen.push_back(m);
    out.cameras.push_back(camera_msg(c, core_config_from(c)));
    return static_cast<int>(seen.size());
  };
  std::map<std::uint32_t, int> by_station;
  int view_camera = info.stations.empty() ? camera_of(map_mount) : kNoCamera;
  for (std::size_t k = 0; k < info.stations.size(); ++k) {
    const int c = camera_of(mounts[k]);
    by_station[info.stations[k].id] = c;
    if (k == 0) view_camera = c;
    else if (c != view_camera) view_camera = kNoCamera;
  }
  out.keyframes.reserve(info.keyframes.size());
  for (const KeyframeRow& r : info.keyframes) {
    HeldKeyframe h;
    h.id = r.id;
    h.station_id = r.station_id;
    h.x = static_cast<float>(r.x);
    h.y = static_cast<float>(r.y);
    h.yaw = static_cast<float>(r.heading);
    h.pan_rad = static_cast<float>(r.pan_deg * 3.14159265358979323846 / 180.0);
    h.capture_wall_ns = static_cast<std::uint64_t>(r.capture_wall_ns);
    const auto it = by_station.find(r.station_id);
    h.camera = it != by_station.end() ? it->second : view_camera;
    out.keyframes.push_back(h);
  }
  return out;
}

}  // namespace slam
}  // namespace rover

#endif  // ROVER_SLAM_LOADED_KEYFRAMES_HPP
