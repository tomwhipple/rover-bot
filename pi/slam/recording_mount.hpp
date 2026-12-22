// pi/slam/recording_mount.hpp: a recording says which mount it was made with (rover-bot#226).
//
// Where the camera and the time-of-flight sensor stand on the rover is the settings' mount keys (rover_conf.hpp mount_keys(): the lens's height,
// its pitch and roll at pan 0, how far ahead of the pan axis, the sensor's place). Every distance the front end and the floor layer work out from a
// picture depends on them. So roverslam writes the EFFECTIVE values into the recording's meta.txt as "mount_<key>=<value>" lines (mount_meta_lines),
// and the replay tools read a recording with its own mount (apply_recording_mount): a replay never reads an old recording with a new head's height.
//
// A recording whose meta.txt has no mount lines was made before the change, on the old mast (to 2026-12-12; pi/mounts/mast-2026-12-06.conf), and is
// replayed with that mount. A saved map says its mount in its manifest (saved_map_mount, below). Plain functions on text and a directory; never
// called by the frame loop.
#ifndef ROVER_SLAM_RECORDING_MOUNT_HPP
#define ROVER_SLAM_RECORDING_MOUNT_HPP

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <fstream>
#include <iterator>
#include <map>
#include <string>
#include <utility>
#include <vector>

#include "../rover_conf.hpp"

namespace rover {
namespace slam {

// The lines for meta.txt: "mount_<key>" and the effective value, for every mount key.
inline std::vector<std::pair<std::string, std::string>> mount_meta_lines(const rover_conf::Conf& conf) {
  std::vector<std::pair<std::string, std::string>> out;
  std::size_t n = 0;
  const char* const* keys = rover_conf::mount_keys(&n);
  for (std::size_t i = 0; i < n; ++i) {
    const auto it = conf.find(keys[i]);
    if (it != conf.end()) out.emplace_back(std::string("mount_") + keys[i], it->second);
  }
  return out;
}

// The "mount_*" lines of a meta.txt's text, as key (without the prefix) to value.
inline std::map<std::string, std::string> mount_from_meta_text(const std::string& text) {
  std::map<std::string, std::string> m;
  std::size_t k = 0;
  while (k < text.size()) {
    std::size_t end = text.find('\n', k);
    if (end == std::string::npos) end = text.size();
    std::string line = text.substr(k, end - k);
    if (!line.empty() && line.back() == '\r') line.pop_back();
    const std::size_t eq = line.find('=');
    if (eq != std::string::npos && line.compare(0, 6, "mount_") == 0) m[line.substr(6, eq - 6)] = line.substr(eq + 1);
    k = end + 1;
  }
  return m;
}

// The old mast's settings, as a map (what a recording with no mount lines was made with).
inline std::map<std::string, std::string> old_mast_mount() {
  std::map<std::string, std::string> m;
  std::size_t n = 0;
  const char* const* keys = rover_conf::mount_keys(&n);
  const char* const* vals = rover_conf::old_mast_values();
  for (std::size_t i = 0; i < n; ++i) m[keys[i]] = vals[i];
  return m;
}

// Puts a meta.txt's mount (its own, or the old mast's when it has none) into conf; the keys the conf does not know are ignored. Returns "recording"
// when the text had mount lines, else "old-mast".
inline std::string apply_mount_text(rover_conf::Conf* conf, const std::string& meta_text) {
  std::map<std::string, std::string> m = mount_from_meta_text(meta_text);
  const bool own = !m.empty();
  if (!own) m = old_mast_mount();
  for (const auto& kv : m)
    if (conf->count(kv.first) != 0) (*conf)[kv.first] = kv.second;
  return own ? "recording" : "old-mast";
}

// The shipped defaults with the old mast's mount: for tests and tools that replay recordings made before the change.
inline rover_conf::Conf defaults_old_mast() {
  rover_conf::Conf c = rover_conf::defaults();
  apply_mount_text(&c, "");
  return c;
}

// The same for a recording's directory (its meta.txt; a missing one is an old recording too). The replay tools call this right after reading the
// settings and before their own --set overrides.
// ROVER_MOUNT=conf in the environment keeps the settings file's own mount (to try a recording on another mount on purpose).
inline std::string apply_recording_mount(rover_conf::Conf* conf, const std::string& dir) {
  const char* env = std::getenv("ROVER_MOUNT");
  if (env != nullptr && std::string(env) == "conf") return "conf";
  std::string text;
  std::ifstream in(dir + "/meta.txt");
  if (in) text.assign(std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>());
  return apply_mount_text(conf, text);
}

// The FLOOR SCALE a recording was made with, in thousandths (slam_floor_scale_permille), from its meta.txt's geometry line ("frontend_geometry=...; floor
// scale x0.73, ..."; slam_config.hpp scale_text says nothing when it is 1), or 0 when the text does not say: no geometry line, or no mount lines (a
// recording of before them is replayed through the old mast's camera, which may not be the one its scale was fitted for).
// The scale is not a mount key: a replay that asks "what would today's settings make of this recording" wants the settings' own. A replay that is held
// against a truth wants the run's: the doorway world of the twin is driven at 730 and lab_home at 1000, and replaying both at the real rover's default of 1150 made every
// leg of the first 1.4 times too long (docs/2026-12-22-graph-gain.md).
inline int recording_floor_scale_permille(const std::string& meta_text) {
  if (mount_from_meta_text(meta_text).empty()) return 0;
  const std::string key = "frontend_geometry=", say = "floor scale x";
  std::size_t at = meta_text.compare(0, key.size(), key) == 0 ? 0 : meta_text.find("\n" + key);
  if (at == std::string::npos) return 0;
  if (meta_text[at] == '\n') ++at;
  const std::string line = meta_text.substr(at, meta_text.find('\n', at) - at);
  const std::size_t k = line.find(say);
  if (k == std::string::npos) return 1000;
  const double v = std::strtod(line.c_str() + k + say.size(), nullptr);
  return v >= 0.3 && v <= 3.0 ? static_cast<int>(std::lround(v * 1000.0)) : 0;  // (the setting's own range, rover_conf.hpp)
}

// Puts it into conf, for a recording's directory. Returns what was put there, 0 when the recording does not say or ROVER_MOUNT=conf (as above).
inline int apply_recording_floor_scale(rover_conf::Conf* conf, const std::string& dir) {
  const char* env = std::getenv("ROVER_MOUNT");
  if (env != nullptr && std::string(env) == "conf") return 0;
  std::string text;
  std::ifstream in(dir + "/meta.txt");
  if (in) text.assign(std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>());
  const int permille = recording_floor_scale_permille(text);
  if (permille > 0) (*conf)["slam_floor_scale_permille"] = std::to_string(permille);
  return permille;
}

// A SAVED MAP's mount (rover-bot#164): the keyframes' features are pixels, and the matcher makes rays of them through the mount, so a map is matched
// through the mount it was made with, not the settings'. A manifest says it in "mount <key> <value>" lines (map_dir.hpp RevisionInfo mount), the
// settings' keys as rover_conf.hpp mount_keys() names them. A map saved with none was saved before the lines were written: before the new head
// (2026-12-14, MST) on the old mast, after it with the head the settings describe.
using MountLines = std::vector<std::pair<std::string, std::string>>;

// 2026-12-14 00:00 MST: the pan head replaced the old mast that day (pi/mounts/mast-2026-12-06.conf); the last map saved on the old mast is of 12-12.
constexpr std::int64_t kNewHeadFromWallNs = 1797231600LL * 1000000000LL;

// The mount keys of a settings map, in mount_keys() order.
inline MountLines mount_lines(const rover_conf::Conf& conf) {
  MountLines out;
  std::size_t n = 0;
  const char* const* keys = rover_conf::mount_keys(&n);
  for (std::size_t i = 0; i < n; ++i) {
    const auto it = conf.find(keys[i]);
    if (it != conf.end()) out.emplace_back(keys[i], it->second);
  }
  return out;
}

// The old mast's, in mount_keys() order.
inline MountLines old_mast_lines() {
  MountLines out;
  std::size_t n = 0;
  const char* const* keys = rover_conf::mount_keys(&n);
  const char* const* vals = rover_conf::old_mast_values();
  for (std::size_t i = 0; i < n; ++i) out.emplace_back(keys[i], vals[i]);
  return out;
}

// The mount a saved map was made with: its own lines, else by its save time (above). *source: "own", "old mast (saved before 2026-12-14 with no
// mount)" or "the settings' (saved with no mount)".
inline MountLines saved_map_mount(const MountLines& own, std::int64_t saved_wall_ns, const MountLines& settings, std::string* source) {
  if (!own.empty()) {
    if (source != nullptr) *source = "own";
    return own;
  }
  if (saved_wall_ns < kNewHeadFromWallNs) {
    if (source != nullptr) *source = "old mast (saved before 2026-12-14 with no mount)";
    return old_mast_lines();
  }
  if (source != nullptr) *source = "the settings' (saved with no mount)";
  return settings;
}

// Whether two mounts put the camera at one place and attitude (every key but the time-of-flight sensor's, which the matcher does not use).
inline bool same_camera_mount(const MountLines& a, const MountLines& b) {
  std::map<std::string, std::string> ma, mb;
  for (const auto& kv : a)
    if (kv.first.compare(0, 9, "slam_tof_") != 0) ma[kv.first] = kv.second;
  for (const auto& kv : b)
    if (kv.first.compare(0, 9, "slam_tof_") != 0) mb[kv.first] = kv.second;
  return ma == mb;
}

// Puts a mount into conf (the keys the conf does not know are ignored).
inline void apply_mount_lines(rover_conf::Conf* conf, const MountLines& m) {
  for (const auto& kv : m)
    if (conf->count(kv.first) != 0) (*conf)[kv.first] = kv.second;
}

}  // namespace slam
}  // namespace rover

#endif  // ROVER_SLAM_RECORDING_MOUNT_HPP
