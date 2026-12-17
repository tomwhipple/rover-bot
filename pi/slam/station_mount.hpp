// pi/slam/station_mount.hpp: the camera mount each station of a saved map was taken with (rover-bot#164), as the keeper, the live corrector's
// restore and the join read it. Plain functions on a manifest's RevisionInfo; never called by the frame loop.
//
// A station says its mount in the manifest (map_dir.hpp StationRow mount_id: 0 the map's own `mount` lines, else an other_mount). A manifest with
// no per-station lines is a one-mount map: every station is the map's own mount (recording_mount.hpp saved_map_mount), with one exception, the
// NEW-HEAD HINT: when the map's own mount is the old mast's head and the settings are another head, a station stamped on or after 2026-12-14
// (MST, kNewHeadFromWallNs, the day the head replaced the mast) was taken with the settings' head. That is an old-mast map continued on the new
// head by a roverslam that wrote no per-station lines (before rover-bot#164 Next 7, or an older build that saved a mixed map again and dropped
// them). The keeper writes the hint's result into the next revision, so it is applied once.
#ifndef ROVER_SLAM_STATION_MOUNT_HPP
#define ROVER_SLAM_STATION_MOUNT_HPP

#include <cstddef>
#include <vector>

#include "map_dir.hpp"
#include "recording_mount.hpp"

namespace rover {
namespace slam {

// Whether a manifest says any station's mount on its own (an other_mount or a station_mount line).
inline bool has_station_mounts(const RevisionInfo& info) {
  if (!info.other_mounts.empty()) return true;
  for (const StationRow& r : info.stations)
    if (r.mount_id != 0) return true;
  return false;
}

// Each station's mount (manifest order): its own lines, empty for kMountUnknown (left out of matching). `map_mount`: the map's own (info.mount, or
// saved_map_mount's for a manifest with none); `settings`: this run's (empty: no new-head hint). *hinted: how many the hint gave the settings'.
inline std::vector<MountLines> station_mounts(const RevisionInfo& info, const MountLines& map_mount, const MountLines& settings, std::size_t* hinted) {
  std::vector<MountLines> out;
  out.reserve(info.stations.size());
  const bool hint = !settings.empty() && !has_station_mounts(info) && same_physical_head(map_mount, old_mast_lines()) &&
                    !same_physical_head(settings, old_mast_lines());
  std::size_t n = 0;
  for (const StationRow& r : info.stations) {
    if (hint && r.stamp_wall_ns >= kNewHeadFromWallNs) {
      out.push_back(settings);
      ++n;
    } else {
      out.push_back(station_mount_lines(info, r, map_mount));
    }
  }
  if (hinted != nullptr) *hinted = n;
  return out;
}

// The mount to match a station of mount `lines` through: the settings' when it is the settings' physical head (map_dir.hpp same_physical_head: the
// head's calibration as it now stands, not the values saved with the station), else its own lines.
inline const MountLines& matching_mount(const MountLines& lines, const MountLines& settings) {
  return !settings.empty() && same_physical_head(lines, settings) ? settings : lines;
}

}  // namespace slam
}  // namespace rover

#endif  // ROVER_SLAM_STATION_MOUNT_HPP
