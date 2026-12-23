// pi/slam/map_dir.hpp: a saved map on disk, in a directory of its own: <root>/<map_id>/ (docs/slam.md, "Keeping the
// map"). Plain C++17 and POSIX; it allocates and does I/O, so it belongs to the worker thread that saves
// (station_worker.hpp), never to rs-core.
//
//   <root>/<map_id>/objects/st-000003.rvst   one station: its pose, covariance, sweep and keyframe ids
//                    objects/kf-000012.jpg   a keyframe's JPEG, the bytes the camera sent
//                    objects/kf-000012.rvkf  its metadata, corner keypoints and descriptors
//                    rev-000000007/          one saved REVISION of the map:
//                        tiles.rvmap           the tiles, in the map store's file (map_store.hpp)
//                        floor.rvfm            the camera's learnt floor model when it has one (floor_model_store.hpp), named in the manifest
//                        manifest              what the revision is made of: the map's numbers, the station graph, the
//                                              keyframes, the pose the rover was at, whether it was a clean shutdown;
//                                              its last line is the CRC-32 of the lines before it
//
// A REVISION IS COMPLETE OR IT IS NOT THERE. Objects are never changed after they are written (a station and a
// keyframe are measurements; the corrections that matching will make go in a revision's own graph), so every
// revision names objects that stay as they are. A save is, in this order:
//   1. each new object is written to NAME.tmp, fsynced, closed and renamed; then the objects directory is fsynced;
//   2. the revision is built in rev-N.tmp/ (the tiles through MapStore, whose own save is atomic; the manifest the
//      same way) and the directory is fsynced;
//   3. rev-N.tmp is renamed to rev-N and <map_id>/ is fsynced. That rename is the commit.
// A power cut or a kill before the commit leaves objects no revision names and maybe a rev-N.tmp: ignored at
// load and removed at the next open. After the commit the revision is whole. A loader takes the newest revision
// that checks out (manifest CRC, every tile record, every station object it names, every keyframe file it names at
// the size it names) and falls back to the one before it when the newest does not, so a damaged card costs the
// last station, not the map. The newest kKeepRevisions revisions are kept; objects stay for the life of the map.
//
// The number of a revision is a count of saves (`seq`), kept apart from the map's own revision (the tiles'
// counter, which the bus carries and which only rises when a cell changes).
#ifndef ROVER_SLAM_MAP_DIR_HPP
#define ROVER_SLAM_MAP_DIR_HPP

#include <dirent.h>
#include <fcntl.h>
#include <sys/stat.h>
#include <sys/types.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <cinttypes>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <map>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "crc32.hpp"
#include "keyframe.hpp"
#include "map_files.hpp"
#include "map_store.hpp"
#include "station.hpp"

namespace rover {
namespace slam {

constexpr int kKeepRevisions = 5;

// A map id is a directory name: letters, digits, '.', '_' and '-', 1 to 64 of them, not starting with '.'.
// A file in the maps' directory (not a map: list_maps only looks at directories): the console asked for a new map. The next start of
// roverslam begins one even when it was told to continue the newest, and removes the file.
constexpr const char* kStartNewMarker = ".start-new";

inline bool valid_map_id(const std::string& id) {
  if (id.empty() || id.size() > 64 || id[0] == '.') return false;
  for (const char c : id) {
    const bool ok = (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9') || c == '.' || c == '_' || c == '-';
    if (!ok) return false;
  }
  return true;
}

// The station graph's row in a manifest: the station as the revision has it (the pose is corrected by later
// work; the station object holds the measured one).
struct StationRow {
  std::uint32_t id = 0;
  double x = 0, y = 0, heading = 0;
  double cov[9] = {0, 0, 0, 0, 0, 0, 0, 0, 0};
  std::int64_t t_stop_boot_ns = 0;
  std::int64_t stamp_wall_ns = 0;  // UTC, when the rover stopped there
  std::vector<std::uint32_t> keyframe_ids;
  // The corrector's side (corrector.hpp), kept so that a restart keeps the graph: the pose in the odometry frame (what the odometry
  // edges are made from; x, y, heading above are the map frame's, corrected) and the covariance of the leg from the station before.
  bool has_odom = false;
  double odom_x = 0, odom_y = 0, odom_h = 0;
  double leg_cov[9] = {0, 0, 0, 0, 0, 0, 0, 0, 0};
  // The camera mount its keyframes were taken with (rover-bot#164): 0, the map's own (RevisionInfo mount), else one of RevisionInfo other_mounts.
  // In the manifest as a "station_mount <station id> <mount id>" line for a station whose mount is not 0; a manifest from before has none.
  std::uint32_t mount_id = 0;
};

// A match edge of the station graph, by position in the manifest's station list (corrector.hpp: sd already inflated).
struct MatchRow {
  std::uint32_t i = 0, j = 0, tag = 0;
  double delta = 0, sd_delta = 0, alpha = 0, sd_alpha = 0;
  bool has_dir = false, rejected = false;
};

struct KeyframeRow {
  std::uint32_t id = 0, station_id = 0;
  double pan_deg = 0;  // positive to the left
  double x = 0, y = 0, heading = 0;
  std::int64_t capture_wall_ns = 0;  // UTC, the exposure start
  std::uint32_t jpeg_size = 0, jpeg_crc = 0, n_features = 0;
  // The body's attitude from the IMU when the frame was taken (attitude.hpp): pitch positive nose down, roll positive right side
  // down, radians, in the IMU's own level (the mount's offset from it is the mount calibration's). Not valid: the IMU was off,
  // the board shaken or the frame at a time with no samples. Manifests written before this have no such fields: not valid.
  bool att_valid = false;
  double att_pitch_rad = 0, att_roll_rad = 0;
};

// What a revision's manifest says.
struct RevisionInfo {
  std::uint64_t seq = 0;           // saves so far: this revision's number
  std::uint64_t map_revision = 0;  // the tiles' revision
  std::int64_t saved_wall_ns = 0;
  bool clean = false;              // written at a clean shutdown
  bool have_last_pose = false;
  double last_x = 0, last_y = 0, last_heading = 0;  // where the rover was when this was saved (map frame)
  bool have_last_sd = false;                        // and how well that was known: false in a manifest from before 2026-12-23
  double last_sd_m = 0, last_sd_rad = 0;            // (the position's larger axis; the heading)
  std::string map_id, boot_id;     // boot_id: the kernel's id of the boot the save was made in ("" when unknown)
  float cell_m = 0.05f;
  std::uint32_t tile_count = 0;
  std::vector<StationRow> stations;
  std::vector<KeyframeRow> keyframes;
  bool has_correction = false;                 // the correction C (map = C o odometry frame) and the match edges
  double corr_x = 0, corr_y = 0, corr_h = 0;
  std::vector<MatchRow> matches;
  // The breakaway controller's floors, the drive level that broke the rover free per kind of move (breakaway.hpp: forward, reverse,
  // pivot left, pivot right), and the two layers' tile counts (the layers are in surface.rvmap and stuck.rvmap beside tiles.rvmap).
  // A manifest from before has none of these: no floors (a run then starts from the last saved ones), no layers.
  bool has_floors = false;
  float floors[4] = {0, 0, 0, 0};
  std::uint32_t surface_tiles = 0, stuck_tiles = 0;
  // The off-limits rectangles in force when the revision was saved (OffLimits::to_text, "offlimits 1\n" and a line per rectangle): in the
  // manifest as an "offlimits 1" line and an "offrect <id> <x0> <y0> <x1> <y1>" line per rectangle. A manifest from before has none
  // (has_off_limits false: the configured list is used); a saved empty list is "offlimits 1" alone, and is a list like any other.
  bool has_off_limits = false;
  std::string off_limits_text;
  // Whether this map's ORIGIN IS THE HOME MARKER (the yellow triangle on the floor: the map was begun with the rover on it, map +x toward its point;
  // docs/2026-12-09-home-fix.md): a "home 1" (or "home 0") line in the manifest, set when the map is made and kept by every revision. A manifest
  // from before has none (has_home false): such a map has no home, whatever the setting says.
  bool has_home = false;
  bool home_marker = false;
  // The camera's learnt floor model (floor_follower.hpp FloorModel::to_bytes, its own magic and version first) in floor.rvfm beside tiles.rvmap,
  // named in the manifest by a "floor_model <bytes> <crc32>" line (rover-bot#123). A revision saved with no model, or before, has none.
  bool has_floor_model = false;
  std::uint32_t floor_model_bytes = 0, floor_model_crc = 0;
  // The camera's mount the map's keyframes were taken with (the settings' mount keys and values, rover_conf.hpp mount_keys()): a "mount <key>
  // <value>" line each, set when the map is made and kept by every revision. A manifest from before has none (recording_mount.hpp
  // saved_map_mount: by the save's time, the old mast or the settings'). The matcher makes rays of the keyframes' pixels through it (rover-bot#164).
  std::vector<std::pair<std::string, std::string>> mount;
  // The other mounts some of its stations were taken with (StationRow mount_id; rover-bot#164): an old map continued on another head, a join of
  // two maps of different mounts. Id 1 and up, an "other_mount <id> <key> <value>" line each key. A reader from before ignores these lines and
  // the station_mount ones, and reads every station through `mount`, as it did. A manifest from before has none: every station is the map's.
  std::map<std::uint32_t, std::vector<std::pair<std::string, std::string>>> other_mounts;
  // What was wrong with those lines (not written): parse_manifest does not refuse a manifest for a bad other_mount or station_mount line (the map
  // would fall back to an older revision, and a joined map of one revision would not load at all). It skips the line, says so here, and a station
  // whose mount cannot be told is kMountUnknown: kept in the map, left out of matching.
  std::string mount_note;
};

// StationRow mount_id of a station whose mount the manifest does not tell (a bad line: RevisionInfo mount_note). Written back as it is.
constexpr std::uint32_t kMountUnknown = 0xFFFFFFFFu;

// Whether two mounts' lines say the same (every key and value, in any order).
inline bool same_mount_lines(const std::vector<std::pair<std::string, std::string>>& a, const std::vector<std::pair<std::string, std::string>>& b) {
  return std::map<std::string, std::string>(a.begin(), a.end()) == std::map<std::string, std::string>(b.begin(), b.end());
}

// Whether two mounts are the same PHYSICAL head (rover-bot#164): the same kind of mount, the lens and the pan pivot at about one height (within
// 25 mm: the old mast's 165 against the new head's 119, and a ruler's correction of a design height stays the same head) and at about one place
// ahead (within 10 mm: the lens 50 / 27 mm ahead of the pan axis, the camera 130 / 107 mm ahead of the axle). The calibration (tilt, roll, the
// axis's and the camera's pitch and roll, the gain) and the time-of-flight sensor's place are not the head's identity: a calibration of the head a
// map was made with is a better description of its keyframes than the design values saved with them. A key neither mount says is the same.
inline bool same_physical_head(const std::vector<std::pair<std::string, std::string>>& a, const std::vector<std::pair<std::string, std::string>>& b) {
  const std::map<std::string, std::string> ma(a.begin(), a.end()), mb(b.begin(), b.end());
  const auto val = [](const std::map<std::string, std::string>& m, const char* k) {
    const auto it = m.find(k);
    return it == m.end() ? std::string() : it->second;
  };
  if (val(ma, "slam_cam_mount") != val(mb, "slam_cam_mount")) return false;
  const struct {
    const char* key;
    long tol;
  } near[] = {{"slam_cam_height_mm", 25}, {"slam_mount_height_mm", 25}, {"slam_mount_lens_ahead_mm", 10}, {"slam_cam_ahead_mm", 10}};
  for (const auto& n : near) {
    const std::string va = val(ma, n.key), vb = val(mb, n.key);
    if (va.empty() || vb.empty()) {
      if (va != vb) return false;
      continue;
    }
    if (std::labs(std::strtol(va.c_str(), nullptr, 10) - std::strtol(vb.c_str(), nullptr, 10)) > n.tol) return false;
  }
  return true;
}

// A station row's mount's lines: the map's (`map_mount`: info.mount, or what it stands for when the manifest says none: recording_mount.hpp
// saved_map_mount) for mount 0, else the other mount it names; none (empty) for kMountUnknown.
inline const std::vector<std::pair<std::string, std::string>>& station_mount_lines(const RevisionInfo& info, const StationRow& row,
                                                                                    const std::vector<std::pair<std::string, std::string>>& map_mount) {
  static const std::vector<std::pair<std::string, std::string>> kNone;
  if (row.mount_id == 0) return map_mount;
  const auto it = info.other_mounts.find(row.mount_id);
  return it != info.other_mounts.end() ? it->second : kNone;  // (parse_manifest makes a station naming a mount it does not have kMountUnknown)
}

// The id in *info of a mount: 0 when it is the map's own head (or `lines` is empty: a mount not known), an other mount of the same physical head
// (same_physical_head: a calibration change is not a new mount), or a new other mount added for it.
inline std::uint32_t mount_id_for(RevisionInfo* info, const std::vector<std::pair<std::string, std::string>>& lines) {
  if (lines.empty() || same_physical_head(lines, info->mount)) return 0;
  std::uint32_t next = 1;
  for (const auto& kv : info->other_mounts) {
    if (same_physical_head(lines, kv.second)) return kv.first;
    if (kv.first != kMountUnknown) next = std::max(next, kv.first + 1);
  }
  info->other_mounts[next] = lines;
  return next;
}

// The floor model's file in a revision.
constexpr const char* kFloorModelFile = "floor.rvfm";

// A map read back: the newest revision that checked out.
struct LoadedMap {
  RevisionInfo info;
  std::unique_ptr<TileGrid> grid;
  std::unique_ptr<TileGrid> surface, stuck;        // the layers when the revision has them and they check out (else null, with a note)
  std::vector<std::unique_ptr<Station>> stations;  // the station objects (sweeps), in the manifest's order
  std::uint32_t revisions_refused = 0;             // newer revisions that did not check out
  std::string note;                                // why, in words
  // The floor model's bytes when the revision names one and its file is the size and CRC-32 the manifest says (else empty). Advisory like the
  // layers: a model file that is torn or not the one named leaves this empty, says why in floor_model_note, and the revision still loads.
  std::vector<unsigned char> floor_model;
  std::string floor_model_note;
};

namespace map_dir_detail {

using map_store_detail::dir_of;
using map_store_detail::fsync_all;
using map_store_detail::get_u32;
using map_store_detail::get_u64;
using map_store_detail::put_f32;
using map_store_detail::put_u32;
using map_store_detail::put_u64;
using map_store_detail::write_all;

inline std::string errno_text(const char* what, const std::string& path) { return std::string(what) + " " + path + ": " + std::strerror(errno); }

inline bool is_dir(const std::string& p) {
  struct stat st;
  return ::stat(p.c_str(), &st) == 0 && S_ISDIR(st.st_mode);
}

inline bool read_whole(const std::string& path, std::vector<unsigned char>* out, std::size_t max_bytes = std::size_t{64} << 20) {
  const int fd = ::open(path.c_str(), O_RDONLY | O_CLOEXEC);
  if (fd < 0) return false;
  out->clear();
  unsigned char buf[8192];
  for (;;) {
    const ssize_t n = ::read(fd, buf, sizeof buf);
    if (n < 0 && errno == EINTR) continue;
    if (n <= 0) {
      ::close(fd);
      return n == 0;
    }
    out->insert(out->end(), buf, buf + n);
    if (out->size() > max_bytes) {
      ::close(fd);
      return false;
    }
  }
}

// fsync of a directory.
inline bool sync_dir(const std::string& dir) {
  const int fd = ::open(dir.c_str(), O_RDONLY | O_CLOEXEC);
  if (fd < 0) return false;
  const bool ok = fsync_all(fd);
  ::close(fd);
  return ok;
}

// path.tmp, fsync, rename: the file at path is the old one or the new one, whole. The directory is not synced here.
inline bool atomic_write(const std::string& path, const void* data, std::size_t n, std::string* err) {
  const std::string tmp = path + ".tmp";
  const int fd = ::open(tmp.c_str(), O_WRONLY | O_CREAT | O_TRUNC | O_CLOEXEC, 0644);
  if (fd < 0) {
    *err = errno_text("cannot create", tmp);
    return false;
  }
  bool ok = write_all(fd, data, n);
  if (!ok) *err = errno_text("cannot write", tmp);
  if (ok && !fsync_all(fd)) {
    ok = false;
    *err = errno_text("cannot fsync", tmp);
  }
  ::close(fd);
  if (ok && ::rename(tmp.c_str(), path.c_str()) != 0) {
    ok = false;
    *err = errno_text("cannot rename to", path);
  }
  if (!ok) ::unlink(tmp.c_str());
  return ok;
}

// Little-endian byte buffer.
struct Bytes {
  std::vector<unsigned char> v;
  void u32(std::uint32_t x) {
    unsigned char b[4];
    put_u32(b, x);
    v.insert(v.end(), b, b + 4);
  }
  void i32(std::int32_t x) { u32(static_cast<std::uint32_t>(x)); }
  void u64(std::uint64_t x) {
    unsigned char b[8];
    put_u64(b, x);
    v.insert(v.end(), b, b + 8);
  }
  void i64(std::int64_t x) { u64(static_cast<std::uint64_t>(x)); }
  void f32(float x) {
    unsigned char b[4];
    put_f32(b, x);
    v.insert(v.end(), b, b + 4);
  }
  void f64(double x) {
    std::uint64_t u;
    std::memcpy(&u, &x, 8);
    u64(u);
  }
  void raw(const void* p, std::size_t n) { v.insert(v.end(), static_cast<const unsigned char*>(p), static_cast<const unsigned char*>(p) + n); }
  void seal() { u32(crc32(v.data(), v.size())); }  // the CRC-32 of everything before it
};

// A reader over a sealed buffer: every read is checked against the end.
struct Cursor {
  const unsigned char* p;
  const unsigned char* end;
  bool bad = false;
  bool need(std::size_t n) {
    if (static_cast<std::size_t>(end - p) < n) bad = true;
    return !bad;
  }
  std::uint32_t u32() { return need(4) ? (p += 4, get_u32(p - 4)) : 0; }
  std::int32_t i32() { return static_cast<std::int32_t>(u32()); }
  std::uint64_t u64() { return need(8) ? (p += 8, get_u64(p - 8)) : 0; }
  std::int64_t i64() { return static_cast<std::int64_t>(u64()); }
  float f32() {
    const std::uint32_t u = u32();
    float x;
    std::memcpy(&x, &u, 4);
    return x;
  }
  double f64() {
    const std::uint64_t u = u64();
    double x;
    std::memcpy(&x, &u, 8);
    return x;
  }
};

// True when the buffer ends in the CRC-32 of the bytes before it.
inline bool sealed_ok(const std::vector<unsigned char>& b) {
  return b.size() >= 4 && get_u32(b.data() + b.size() - 4) == crc32(b.data(), b.size() - 4);
}

constexpr unsigned char kStationMagic[8] = {'R', 'V', 'S', 'T', 'N', 0, 0, 1};
constexpr unsigned char kKeyframeMagic[8] = {'R', 'V', 'K', 'F', 'R', 0, 0, 1};

inline std::string object_path(const std::string& dir, const char* prefix, std::uint32_t id, const char* ext) {
  char name[48];
  std::snprintf(name, sizeof name, "/objects/%s-%06u.%s", prefix, static_cast<unsigned>(id), ext);
  return dir + name;
}

inline std::string rev_name(std::uint64_t seq) {
  char name[32];
  std::snprintf(name, sizeof name, "rev-%09llu", static_cast<unsigned long long>(seq));
  return name;
}

// The sequence numbers of the finished revisions in a map's directory, newest first.
inline std::vector<std::uint64_t> list_revisions(const std::string& dir) {
  std::vector<std::uint64_t> out;
  DIR* d = ::opendir(dir.c_str());
  if (d == nullptr) return out;
  while (const dirent* e = ::readdir(d)) {
    unsigned long long n = 0;
    char tail = 0;
    if (std::sscanf(e->d_name, "rev-%9llu%c", &n, &tail) == 1 && std::strlen(e->d_name) == 13) out.push_back(n);
  }
  ::closedir(d);
  std::sort(out.begin(), out.end(), [](std::uint64_t a, std::uint64_t b) { return a > b; });
  return out;
}

// Removes a directory that holds only plain files (a revision, or a leftover rev-N.tmp): its files one by one, then it.
inline void remove_flat_dir(const std::string& dir) {
  DIR* d = ::opendir(dir.c_str());
  if (d == nullptr) return;
  std::vector<std::string> names;
  while (const dirent* e = ::readdir(d)) {
    if (std::strcmp(e->d_name, ".") != 0 && std::strcmp(e->d_name, "..") != 0) names.emplace_back(e->d_name);
  }
  ::closedir(d);
  for (const std::string& n : names) ::unlink((dir + "/" + n).c_str());
  ::rmdir(dir.c_str());
}

}  // namespace map_dir_detail

// One map's directory, for writing.
class MapDir {
 public:
  MapDir(std::string root, std::string map_id) : root_(std::move(root)), id_(std::move(map_id)), dir_(root_ + "/" + id_) {}

  const std::string& root() const { return root_; }
  const std::string& map_id() const { return id_; }
  const std::string& path() const { return dir_; }
  const std::string& error() const { return err_; }

  // Where a keyframe's JPEG is (what the HTTP endpoint serves).
  std::string keyframe_jpeg_path(std::uint32_t id) const { return map_dir_detail::object_path(dir_, "kf", id, "jpg"); }

  // Makes the directories and removes what a save that did not finish left (a rev-N.tmp, a .tmp object).
  // `next_seq` is set to one past the newest revision there is.
  bool open(std::uint64_t* next_seq) {
    using namespace map_dir_detail;
    err_.clear();
    if (!valid_map_id(id_)) {
      err_ = "not a usable map id: " + id_;
      return false;
    }
    if (!make_dirs(dir_ + "/objects")) {
      err_ = errno_text("cannot make", dir_ + "/objects");
      return false;
    }
    if (DIR* d = ::opendir(dir_.c_str())) {
      std::vector<std::string> stale;
      while (const dirent* e = ::readdir(d)) {
        const std::string n = e->d_name;
        if (n.size() > 4 && n.compare(0, 4, "rev-") == 0 && n.size() >= 4 + 4 && n.compare(n.size() - 4, 4, ".tmp") == 0) stale.push_back(n);
      }
      ::closedir(d);
      for (const std::string& n : stale) remove_flat_dir(dir_ + "/" + n);
    }
    if (DIR* d = ::opendir((dir_ + "/objects").c_str())) {
      std::vector<std::string> stale;
      while (const dirent* e = ::readdir(d)) {
        const std::string n = e->d_name;
        if (n.size() > 4 && n.compare(n.size() - 4, 4, ".tmp") == 0) stale.push_back(n);
      }
      ::closedir(d);
      for (const std::string& n : stale) ::unlink((dir_ + "/objects/" + n).c_str());
    }
    const std::vector<std::uint64_t> revs = list_revisions(dir_);
    *next_seq = revs.empty() ? 1 : revs.front() + 1;
    return true;
  }

  // A station object. The keyframe ids it holds must be set. `stamp_wall_ns`: UTC of the stop.
  bool write_station(const Station& s, std::int64_t stamp_wall_ns) {
    using namespace map_dir_detail;
    Bytes b;
    b.raw(kStationMagic, 8);
    b.u32(s.id);
    b.i64(s.t_stop_ns);
    b.i64(s.t_end_ns);
    b.i64(stamp_wall_ns);
    b.f64(s.x);
    b.f64(s.y);
    b.f64(s.heading);
    for (int k = 0; k < 9; ++k) b.f64(s.cov[k]);
    b.f32(s.pan_min_deg);
    b.f32(s.pan_max_deg);
    b.u32(s.n_keyframes);
    for (std::uint32_t k = 0; k < s.n_keyframes; ++k) b.u32(s.keyframe_ids[k]);
    b.u32(s.n_sweep);
    for (std::uint32_t k = 0; k < s.n_sweep; ++k) {
      b.i64(s.sweep[k].t_ns);
      b.f32(s.sweep[k].pan_deg);
      b.f32(s.sweep[k].range_cm);
    }
    b.seal();
    return atomic_write(object_path(dir_, "st", s.id, "rvst"), b.v.data(), b.v.size(), &err_);
  }

  // A keyframe's JPEG (the camera's bytes) and its metadata with the corner features. Fills row.jpeg_size/crc.
  bool write_keyframe(KeyframeRow* row, std::int64_t t_boot_ns, const unsigned char* jpeg, std::size_t jpeg_n, const FeatureSet& f) {
    using namespace map_dir_detail;
    row->jpeg_size = static_cast<std::uint32_t>(jpeg_n);
    row->jpeg_crc = crc32(jpeg, jpeg_n);
    row->n_features = static_cast<std::uint32_t>(f.points.size());
    if (!atomic_write(object_path(dir_, "kf", row->id, "jpg"), jpeg, jpeg_n, &err_)) return false;
    Bytes b;
    b.raw(kKeyframeMagic, 8);
    b.u32(row->id);
    b.u32(row->station_id);
    b.f64(row->pan_deg);
    b.f64(row->x);
    b.f64(row->y);
    b.f64(row->heading);
    b.i64(row->capture_wall_ns);
    b.i64(t_boot_ns);
    b.u32(row->jpeg_size);
    b.u32(row->jpeg_crc);
    b.i32(f.width);
    b.i32(f.height);
    b.u32(row->n_features);
    for (const KeyPointRec& k : f.points) {
      b.f32(k.x);
      b.f32(k.y);
      b.f32(k.size);
      b.f32(k.angle);
      b.f32(k.response);
      b.i32(k.octave);
    }
    b.raw(f.descriptors.data(), f.points.size() * kDescriptorBytes);
    b.seal();
    return atomic_write(object_path(dir_, "kf", row->id, "rvkf"), b.v.data(), b.v.size(), &err_);
  }

  // The commit of a revision (the order is at the top of the file). `tiles` are the map's tiles; info.seq must be
  // the next number (open() says which) and info.tile_count is set here.
  // `surface` and `stuck`: the layers' tiles (null or empty: none), saved beside the map's in files of the same format.
  // `floor_model`: the camera's floor model's bytes (null or empty: none), floor.rvfm, named in the manifest by its size and CRC-32.
  bool commit(RevisionInfo* info, const MapStore::TileRef* tiles, std::size_t n_tiles, const std::vector<MapStore::TileRef>* surface = nullptr,
              const std::vector<MapStore::TileRef>* stuck = nullptr, std::uint64_t surface_rev = 0, std::uint64_t stuck_rev = 0,
              const std::vector<unsigned char>* floor_model = nullptr) {
    using namespace map_dir_detail;
    err_.clear();
    info->map_id = id_;
    info->tile_count = static_cast<std::uint32_t>(n_tiles);
    info->surface_tiles = surface != nullptr ? static_cast<std::uint32_t>(surface->size()) : 0;
    info->stuck_tiles = stuck != nullptr ? static_cast<std::uint32_t>(stuck->size()) : 0;
    info->has_floor_model = floor_model != nullptr && !floor_model->empty();
    info->floor_model_bytes = info->has_floor_model ? static_cast<std::uint32_t>(floor_model->size()) : 0;
    info->floor_model_crc = info->has_floor_model ? crc32(floor_model->data(), floor_model->size()) : 0;
    if (!sync_dir(dir_ + "/objects")) {
      err_ = errno_text("cannot fsync", dir_ + "/objects");
      return false;
    }
    const std::string name = rev_name(info->seq);
    const std::string tmp = dir_ + "/" + name + ".tmp", fin = dir_ + "/" + name;
    remove_flat_dir(tmp);  // (a leftover of this number, which open() would have taken)
    if (::mkdir(tmp.c_str(), 0755) != 0) {
      err_ = errno_text("cannot make", tmp);
      return false;
    }
    MapStore store;
    if (!store.save_tiles(tiles, n_tiles, info->cell_m, info->map_revision, (tmp + "/tiles.rvmap").c_str())) {
      err_ = store.error();
      remove_flat_dir(tmp);
      return false;
    }
    for (int layer = 0; layer < 2; ++layer) {
      const std::vector<MapStore::TileRef>* l = layer == 0 ? surface : stuck;
      if (l == nullptr || l->empty()) continue;
      MapStore ls;
      if (!ls.save_tiles(l->data(), l->size(), info->cell_m, layer == 0 ? surface_rev : stuck_rev, (tmp + (layer == 0 ? "/surface.rvmap" : "/stuck.rvmap")).c_str())) {
        err_ = ls.error();
        remove_flat_dir(tmp);
        return false;
      }
    }
    if (info->has_floor_model && !atomic_write(tmp + "/" + kFloorModelFile, floor_model->data(), floor_model->size(), &err_)) {
      remove_flat_dir(tmp);
      return false;
    }
    const std::string text = manifest_text(*info);
    if (!atomic_write(tmp + "/manifest", text.data(), text.size(), &err_) || !sync_dir(tmp)) {
      if (err_.empty()) err_ = errno_text("cannot fsync", tmp);
      remove_flat_dir(tmp);
      return false;
    }
    if (::rename(tmp.c_str(), fin.c_str()) != 0) {
      err_ = errno_text("cannot rename to", fin);
      remove_flat_dir(tmp);
      return false;
    }
    if (!sync_dir(dir_)) {
      err_ = errno_text("revision committed, but its directory cannot be fsynced:", dir_);
      return false;
    }
    // Old revisions go; the newest kKeepRevisions stay.
    const std::vector<std::uint64_t> revs = list_revisions(dir_);
    for (std::size_t i = static_cast<std::size_t>(kKeepRevisions); i < revs.size(); ++i) remove_flat_dir(dir_ + "/" + rev_name(revs[i]));
    return true;
  }

  // The manifest's text (also for the tests).
  static std::string manifest_text(const RevisionInfo& r) {
    std::string t;
    char line[512];
    const auto add = [&](const char* fmt, auto... args) {
      std::snprintf(line, sizeof line, fmt, args...);
      t += line;
    };
    t += "rovermap 1\n";
    add("map_id %s\n", r.map_id.c_str());
    add("seq %llu\n", static_cast<unsigned long long>(r.seq));
    add("map_revision %llu\n", static_cast<unsigned long long>(r.map_revision));
    add("saved_wall_ns %lld\n", static_cast<long long>(r.saved_wall_ns));
    add("clean %d\n", r.clean ? 1 : 0);
    add("boot_id %s\n", r.boot_id.empty() ? "-" : r.boot_id.c_str());
    add("cell_m %.9g\n", static_cast<double>(r.cell_m));
    add("tiles %u\n", static_cast<unsigned>(r.tile_count));
    if (r.has_floors) add("floors %.9g %.9g %.9g %.9g\n", static_cast<double>(r.floors[0]), static_cast<double>(r.floors[1]), static_cast<double>(r.floors[2]), static_cast<double>(r.floors[3]));
    if (r.surface_tiles > 0 || r.stuck_tiles > 0) add("layers %u %u\n", static_cast<unsigned>(r.surface_tiles), static_cast<unsigned>(r.stuck_tiles));
    if (r.have_last_pose) add("last_pose %.17g %.17g %.17g\n", r.last_x, r.last_y, r.last_heading);
    if (r.have_last_pose && r.have_last_sd) add("last_pose_sd %.17g %.17g\n", r.last_sd_m, r.last_sd_rad);
    if (r.has_home) add("home %d\n", r.home_marker ? 1 : 0);
    if (r.has_floor_model) add("floor_model %u %08x\n", static_cast<unsigned>(r.floor_model_bytes), static_cast<unsigned>(r.floor_model_crc));
    for (const auto& kv : r.mount) add("mount %.63s %.63s\n", kv.first.c_str(), kv.second.c_str());
    for (const auto& om : r.other_mounts)
      for (const auto& kv : om.second) add("other_mount %u %.63s %.63s\n", static_cast<unsigned>(om.first), kv.first.c_str(), kv.second.c_str());
    if (r.has_off_limits) {  // OffLimits::to_text: its first line as it is, each rectangle's behind "offrect "
      std::size_t p = 0;
      for (bool first = true; p < r.off_limits_text.size(); first = false) {
        std::size_t e = r.off_limits_text.find('\n', p);
        if (e == std::string::npos) e = r.off_limits_text.size();
        if (!first) t += "offrect ";
        t.append(r.off_limits_text, p, e - p);
        t += "\n";
        p = e + 1;
      }
    }
    for (const StationRow& s : r.stations) {
      add("station %u %.17g %.17g %.17g", static_cast<unsigned>(s.id), s.x, s.y, s.heading);
      for (int k = 0; k < 9; ++k) add(" %.17g", s.cov[k]);
      add(" %lld %lld %u", static_cast<long long>(s.t_stop_boot_ns), static_cast<long long>(s.stamp_wall_ns), static_cast<unsigned>(s.keyframe_ids.size()));
      for (const std::uint32_t k : s.keyframe_ids) add(" %u", static_cast<unsigned>(k));
      t += "\n";
    }
    for (const StationRow& s : r.stations)
      if (s.mount_id != 0) add("station_mount %u %u\n", static_cast<unsigned>(s.id), static_cast<unsigned>(s.mount_id));
    for (const StationRow& s : r.stations) {
      if (!s.has_odom) continue;
      add("odom %u %.17g %.17g %.17g", static_cast<unsigned>(s.id), s.odom_x, s.odom_y, s.odom_h);
      for (int k = 0; k < 9; ++k) add(" %.17g", s.leg_cov[k]);
      t += "\n";
    }
    if (r.has_correction) add("correction %.17g %.17g %.17g\n", r.corr_x, r.corr_y, r.corr_h);
    for (const MatchRow& m : r.matches)
      add("match %u %u %.17g %.17g %d %.17g %.17g %u %d\n", static_cast<unsigned>(m.i), static_cast<unsigned>(m.j), m.delta, m.sd_delta, m.has_dir ? 1 : 0, m.alpha, m.sd_alpha,
          static_cast<unsigned>(m.tag), m.rejected ? 1 : 0);
    for (const KeyframeRow& k : r.keyframes) {
      add("keyframe %u %u %.17g %.17g %.17g %.17g %lld %u %u %u %d %.9g %.9g\n", static_cast<unsigned>(k.id), static_cast<unsigned>(k.station_id), k.pan_deg, k.x, k.y,
          k.heading, static_cast<long long>(k.capture_wall_ns), static_cast<unsigned>(k.jpeg_size), static_cast<unsigned>(k.jpeg_crc),
          static_cast<unsigned>(k.n_features), k.att_valid ? 1 : 0, k.att_pitch_rad, k.att_roll_rad);
    }
    t += "end\n";
    const std::uint32_t crc = crc32(t.data(), t.size());
    add("crc32 %08x\n", static_cast<unsigned>(crc));
    return t;
  }

 private:
  std::string root_, id_, dir_;
  std::string err_;
};

// ---- reading ----

// Parses a manifest; false (with why) when its CRC or any line is wrong.
inline bool parse_manifest(const std::vector<unsigned char>& bytes, RevisionInfo* out, std::string* why) {
  // the last line is "crc32 XXXXXXXX\n" (15 bytes)
  if (bytes.size() < 16 + 4) {
    *why = "manifest too short";
    return false;
  }
  const std::size_t body = bytes.size() - 15;
  unsigned crc_text = 0;
  char tail = 0;
  if (std::memcmp(bytes.data() + body, "crc32 ", 6) != 0 || std::sscanf(reinterpret_cast<const char*>(bytes.data()) + body + 6, "%8x%c", &crc_text, &tail) != 2 ||
      tail != '\n') {
    *why = "manifest has no CRC line";
    return false;
  }
  if (crc32(bytes.data(), body) != crc_text) {
    *why = "manifest CRC does not match";
    return false;
  }
  RevisionInfo r;
  bool saw_header = false, saw_end = false;
  const auto bad_mount_line = [&r](const char* what) {  // (each kind said once)
    if (r.mount_note.find(what) != std::string::npos) return;
    r.mount_note += (r.mount_note.empty() ? "" : "; ") + std::string(what);
  };
  std::size_t pos = 0;
  while (pos < body) {
    std::size_t e = pos;
    while (e < body && bytes[e] != '\n') ++e;
    const std::string line(reinterpret_cast<const char*>(bytes.data()) + pos, e - pos);
    pos = e + 1;
    const char* s = line.c_str();
    char key[32];
    int used = 0;
    if (std::sscanf(s, "%31s%n", key, &used) < 1) continue;
    const std::string k = key;
    s += used;
    if (k == "rovermap") {
      saw_header = std::atoi(s) == 1;
    } else if (k == "map_id") {
      char id[80];
      if (std::sscanf(s, "%79s", id) == 1) r.map_id = id;
    } else if (k == "seq") {
      r.seq = std::strtoull(s, nullptr, 10);
    } else if (k == "map_revision") {
      r.map_revision = std::strtoull(s, nullptr, 10);
    } else if (k == "saved_wall_ns") {
      r.saved_wall_ns = std::strtoll(s, nullptr, 10);
    } else if (k == "clean") {
      r.clean = std::atoi(s) != 0;
    } else if (k == "boot_id") {
      char id[80];
      if (std::sscanf(s, "%79s", id) == 1 && std::strcmp(id, "-") != 0) r.boot_id = id;
    } else if (k == "cell_m") {
      r.cell_m = static_cast<float>(std::strtod(s, nullptr));
    } else if (k == "tiles") {
      r.tile_count = static_cast<std::uint32_t>(std::strtoul(s, nullptr, 10));
    } else if (k == "floors") {
      double f[4];
      if (std::sscanf(s, "%lf %lf %lf %lf", &f[0], &f[1], &f[2], &f[3]) != 4) {
        *why = "a floors line is wrong";
        return false;
      }
      r.has_floors = true;
      for (int c = 0; c < 4; ++c) r.floors[c] = static_cast<float>(f[c] > 0.0 && f[c] < 1.0 ? f[c] : 0.0);
    } else if (k == "layers") {
      unsigned a = 0, b = 0;
      if (std::sscanf(s, "%u %u", &a, &b) != 2) {
        *why = "a layers line is wrong";
        return false;
      }
      r.surface_tiles = a;
      r.stuck_tiles = b;
    } else if (k == "home") {
      const int v = std::atoi(s);
      if (v != 0 && v != 1) {
        *why = "a home line is wrong";
        return false;
      }
      r.has_home = true;
      r.home_marker = v == 1;
    } else if (k == "floor_model") {
      unsigned n = 0, crc = 0;
      if (std::sscanf(s, "%u %8x", &n, &crc) != 2 || n == 0) {
        *why = "a floor_model line is wrong";
        return false;
      }
      r.has_floor_model = true;
      r.floor_model_bytes = n;
      r.floor_model_crc = crc;
    } else if (k == "mount") {
      char mk[64], mv[64];
      if (std::sscanf(s, "%63s %63s", mk, mv) != 2) {
        *why = "a mount line is wrong";
        return false;
      }
      r.mount.emplace_back(mk, mv);
    } else if (k == "other_mount") {  // (a bad one is skipped with a note: RevisionInfo mount_note)
      unsigned id = 0;
      char mk[64], mv[64];
      if (std::sscanf(s, "%u %63s %63s", &id, mk, mv) != 3 || id == 0 || id == kMountUnknown) {
        bad_mount_line("an other_mount line is wrong");
        continue;
      }
      r.other_mounts[id].emplace_back(mk, mv);
    } else if (k == "station_mount") {  // (likewise; a station the line names but whose mount it does not tell is kMountUnknown)
      unsigned id = 0, mid = 0;
      const int got = std::sscanf(s, "%u %u", &id, &mid);
      if (got < 1) {
        bad_mount_line("a station_mount line is wrong");
        continue;
      }
      bool found = false;
      for (StationRow& st : r.stations)
        if (st.id == id) {
          st.mount_id = got == 2 ? mid : kMountUnknown;
          found = true;
        }
      if (!found) bad_mount_line("a station_mount line names a station the manifest does not list");
      else if (got != 2) bad_mount_line("a station_mount line is wrong");
    } else if (k == "offlimits") {
      if (std::atoi(s) != 1) {
        *why = "an offlimits line is wrong";
        return false;
      }
      r.has_off_limits = true;
      r.off_limits_text = "offlimits 1\n";
    } else if (k == "offrect") {
      if (!r.has_off_limits || *s != ' ') {
        *why = "an offrect line is wrong";
        return false;
      }
      r.off_limits_text += std::string(s + 1) + "\n";
    } else if (k == "last_pose") {
      r.have_last_pose = std::sscanf(s, "%lf %lf %lf", &r.last_x, &r.last_y, &r.last_heading) == 3;
    } else if (k == "last_pose_sd") {
      r.have_last_sd = std::sscanf(s, "%lf %lf", &r.last_sd_m, &r.last_sd_rad) == 2 && std::isfinite(r.last_sd_m) && std::isfinite(r.last_sd_rad) &&
                       r.last_sd_m >= 0 && r.last_sd_rad >= 0;
    } else if (k == "station") {
      StationRow st;
      unsigned id = 0, nk = 0;
      long long t_stop = 0, stamp = 0;
      int n = 0;
      if (std::sscanf(s, "%u %lf %lf %lf%n", &id, &st.x, &st.y, &st.heading, &n) != 4) {
        *why = "a station line is wrong";
        return false;
      }
      s += n;
      for (int c = 0; c < 9; ++c) {
        if (std::sscanf(s, "%lf%n", &st.cov[c], &n) != 1) {
          *why = "a station line is wrong";
          return false;
        }
        s += n;
      }
      if (std::sscanf(s, "%lld %lld %u%n", &t_stop, &stamp, &nk, &n) != 3 || nk > kMaxStationKeyframes) {
        *why = "a station line is wrong";
        return false;
      }
      s += n;
      for (unsigned c = 0; c < nk; ++c) {
        unsigned kid = 0;
        if (std::sscanf(s, "%u%n", &kid, &n) != 1) {
          *why = "a station line is wrong";
          return false;
        }
        s += n;
        st.keyframe_ids.push_back(kid);
      }
      st.id = id;
      st.t_stop_boot_ns = t_stop;
      st.stamp_wall_ns = stamp;
      r.stations.push_back(st);
    } else if (k == "odom") {
      unsigned id = 0;
      double v[12];
      int n = 0;
      if (std::sscanf(s, "%u%n", &id, &n) != 1) {
        *why = "an odom line is wrong";
        return false;
      }
      s += n;
      for (double& d : v) {
        if (std::sscanf(s, "%lf%n", &d, &n) != 1) {
          *why = "an odom line is wrong";
          return false;
        }
        s += n;
      }
      for (StationRow& st : r.stations)
        if (st.id == id) {
          st.has_odom = true;
          st.odom_x = v[0];
          st.odom_y = v[1];
          st.odom_h = v[2];
          for (int c = 0; c < 9; ++c) st.leg_cov[c] = v[3 + c];
        }
    } else if (k == "correction") {
      r.has_correction = std::sscanf(s, "%lf %lf %lf", &r.corr_x, &r.corr_y, &r.corr_h) == 3;
    } else if (k == "match") {
      MatchRow m;
      unsigned i = 0, j = 0, tag = 0;
      int dir = 0, rej = 0;
      if (std::sscanf(s, "%u %u %lf %lf %d %lf %lf %u %d", &i, &j, &m.delta, &m.sd_delta, &dir, &m.alpha, &m.sd_alpha, &tag, &rej) != 9) {
        *why = "a match line is wrong";
        return false;
      }
      m.i = i;
      m.j = j;
      m.tag = tag;
      m.has_dir = dir != 0;
      m.rejected = rej != 0;
      r.matches.push_back(m);
    } else if (k == "keyframe") {
      KeyframeRow kf;
      unsigned id = 0, sid = 0, size = 0, crc = 0, nf = 0;
      long long cap = 0;
      int av = 0;
      // ten fields before the attitude was kept, thirteen after (the attitude's validity, pitch, roll)
      const int got = std::sscanf(s, "%u %u %lf %lf %lf %lf %lld %u %u %u %d %lf %lf", &id, &sid, &kf.pan_deg, &kf.x, &kf.y, &kf.heading, &cap, &size, &crc, &nf,
                                  &av, &kf.att_pitch_rad, &kf.att_roll_rad);
      if (got != 10 && got != 13) {
        *why = "a keyframe line is wrong";
        return false;
      }
      kf.att_valid = got == 13 && av != 0;
      if (got != 13) kf.att_pitch_rad = kf.att_roll_rad = 0;
      kf.id = id;
      kf.station_id = sid;
      kf.capture_wall_ns = cap;
      kf.jpeg_size = size;
      kf.jpeg_crc = crc;
      kf.n_features = nf;
      r.keyframes.push_back(kf);
    } else if (k == "end") {
      saw_end = true;
    }
  }
  if (!saw_header || !saw_end || r.map_id.empty() || r.seq == 0) {
    *why = "manifest is incomplete";
    return false;
  }
  std::size_t unknown = 0;
  for (StationRow& st : r.stations)
    if (st.mount_id != 0 && r.other_mounts.count(st.mount_id) == 0) {
      if (st.mount_id != kMountUnknown) bad_mount_line("a station_mount line names a mount the manifest does not have");
      st.mount_id = kMountUnknown;
      ++unknown;
    }
  if (unknown > 0) r.mount_note += " (" + std::to_string(unknown) + " stations of no known mount: left out of matching)";
  *out = std::move(r);
  return true;
}

// Reads a station object (CRC checked).
inline bool read_station_object(const std::string& path, Station* s, std::int64_t* stamp_wall_ns) {
  using namespace map_dir_detail;
  std::vector<unsigned char> b;
  if (!read_whole(path, &b) || !sealed_ok(b) || b.size() < 8 + 4 || std::memcmp(b.data(), kStationMagic, 8) != 0) return false;
  Cursor c{b.data() + 8, b.data() + b.size() - 4};
  s->id = c.u32();
  s->t_stop_ns = c.i64();
  s->t_end_ns = c.i64();
  *stamp_wall_ns = c.i64();
  s->x = c.f64();
  s->y = c.f64();
  s->heading = c.f64();
  for (int k = 0; k < 9; ++k) s->cov[k] = c.f64();
  s->pan_min_deg = c.f32();
  s->pan_max_deg = c.f32();
  s->n_keyframes = c.u32();
  if (s->n_keyframes > kMaxStationKeyframes) return false;
  for (std::uint32_t k = 0; k < s->n_keyframes; ++k) s->keyframe_ids[k] = c.u32();
  s->n_sweep = c.u32();
  if (s->n_sweep > kMaxSweep) return false;
  for (std::uint32_t k = 0; k < s->n_sweep; ++k) {
    s->sweep[k].t_ns = c.i64();
    s->sweep[k].pan_deg = c.f32();
    s->sweep[k].range_cm = c.f32();
  }
  return !c.bad && c.p == c.end;
}

// Reads a keyframe's features back (CRC checked): the metadata row's id must match.
inline bool read_keyframe_object(const std::string& path, KeyframeRow* row, std::int64_t* t_boot_ns, FeatureSet* f) {
  using namespace map_dir_detail;
  std::vector<unsigned char> b;
  if (!read_whole(path, &b) || !sealed_ok(b) || b.size() < 8 + 4 || std::memcmp(b.data(), kKeyframeMagic, 8) != 0) return false;
  Cursor c{b.data() + 8, b.data() + b.size() - 4};
  row->id = c.u32();
  row->station_id = c.u32();
  row->pan_deg = c.f64();
  row->x = c.f64();
  row->y = c.f64();
  row->heading = c.f64();
  row->capture_wall_ns = c.i64();
  *t_boot_ns = c.i64();
  row->jpeg_size = c.u32();
  row->jpeg_crc = c.u32();
  f->width = c.i32();
  f->height = c.i32();
  row->n_features = c.u32();
  if (row->n_features > 100000) return false;
  f->points.resize(row->n_features);
  for (KeyPointRec& k : f->points) {
    k.x = c.f32();
    k.y = c.f32();
    k.size = c.f32();
    k.angle = c.f32();
    k.response = c.f32();
    k.octave = c.i32();
  }
  const std::size_t dn = static_cast<std::size_t>(row->n_features) * kDescriptorBytes;
  if (!c.need(dn)) return false;
  f->descriptors.assign(c.p, c.p + dn);
  c.p += dn;
  return !c.bad && c.p == c.end;
}

// Loads one revision of a map (every check at the top of the file). False with why when it does not check out.
inline bool load_revision(const std::string& root, const std::string& map_id, std::uint64_t seq, std::size_t max_tiles, LoadedMap* out, std::string* why) {
  using namespace map_dir_detail;
  const std::string dir = root + "/" + map_id, rev = dir + "/" + rev_name(seq);
  std::vector<unsigned char> mb;
  if (!read_whole(rev + "/manifest", &mb, std::size_t{16} << 20)) {
    *why = "no manifest";
    return false;
  }
  RevisionInfo info;
  if (!parse_manifest(mb, &info, why)) return false;
  if (info.map_id != map_id || info.seq != seq) {
    *why = "manifest names another map or revision";
    return false;
  }
  auto grid = std::make_unique<TileGrid>(info.cell_m, max_tiles);
  MapStore store;
  if (!store.load(grid.get(), (rev + "/tiles.rvmap").c_str()) || store.tiles_skipped() != 0 || grid->tiles() != info.tile_count) {
    *why = "tiles: " + (store.error().empty() ? std::string("damaged or not the number the manifest says") : store.error());
    return false;
  }
  if (grid->revision() != info.map_revision) {
    *why = "tiles are of another revision than the manifest says";
    return false;
  }
  std::vector<std::unique_ptr<Station>> stations;
  for (const StationRow& row : info.stations) {
    auto s = std::make_unique<Station>();
    std::int64_t stamp = 0;
    if (!read_station_object(object_path(dir, "st", row.id, "rvst"), s.get(), &stamp) || s->id != row.id) {
      *why = "station object " + std::to_string(row.id) + " is missing or damaged";
      return false;
    }
    stations.push_back(std::move(s));
  }
  for (const KeyframeRow& row : info.keyframes) {
    struct stat st;
    if (::stat(object_path(dir, "kf", row.id, "jpg").c_str(), &st) != 0 || static_cast<std::uint64_t>(st.st_size) != row.jpeg_size ||
        ::stat(object_path(dir, "kf", row.id, "rvkf").c_str(), &st) != 0 || st.st_size < 12) {
      *why = "keyframe " + std::to_string(row.id) + " is missing or the wrong size";
      return false;
    }
  }
  // The layers are advisory (a cost to the planner, a picture): a layer file that is missing or damaged leaves that layer empty and says
  // so in the note, it does not make the revision unusable.
  std::unique_ptr<TileGrid> layer_grid[2];
  std::string layer_note;
  for (int layer = 0; layer < 2; ++layer) {
    const std::uint32_t want = layer == 0 ? info.surface_tiles : info.stuck_tiles;
    if (want == 0) continue;
    auto g = std::make_unique<TileGrid>(info.cell_m, max_tiles);
    MapStore ls;
    if (ls.load(g.get(), (rev + (layer == 0 ? "/surface.rvmap" : "/stuck.rvmap")).c_str()) && ls.tiles_skipped() == 0 && g->tiles() == want) {
      layer_grid[layer] = std::move(g);
    } else {
      layer_note += std::string(layer_note.empty() ? "" : "; ") + (layer == 0 ? "surface" : "stuck") + " layer not loaded: " + (ls.error().empty() ? "damaged" : ls.error());
    }
  }
  // The floor model is advisory too: a file that is missing, torn or not the one the manifest names is refused (the run starts from the default
  // model and says why); the revision is the map either way.
  std::vector<unsigned char> fm;
  std::string fm_note;
  if (info.has_floor_model) {
    if (!read_whole(rev + "/" + kFloorModelFile, &fm, std::size_t{64} << 10)) {
      fm_note = std::string("no readable ") + kFloorModelFile;
    } else if (fm.size() != info.floor_model_bytes) {
      fm_note = std::string(kFloorModelFile) + " is " + std::to_string(fm.size()) + " bytes, the manifest names " + std::to_string(info.floor_model_bytes) + " (torn)";
    } else if (crc32(fm.data(), fm.size()) != info.floor_model_crc) {
      fm_note = std::string(kFloorModelFile) + "'s CRC-32 is not the one the manifest names (damaged or another model)";
    }
    if (!fm_note.empty()) fm.clear();
  }
  out->info = std::move(info);
  out->grid = std::move(grid);
  out->surface = std::move(layer_grid[0]);
  out->stuck = std::move(layer_grid[1]);
  out->stations = std::move(stations);
  out->floor_model = std::move(fm);
  out->floor_model_note = fm_note;
  if (!layer_note.empty()) out->note = layer_note;
  return true;
}

// The newest revision of a map that checks out, falling back to older ones.
inline bool load_map(const std::string& root, const std::string& map_id, std::size_t max_tiles, LoadedMap* out, std::string* why) {
  const std::string dir = root + "/" + map_id;
  const std::vector<std::uint64_t> revs = map_dir_detail::list_revisions(dir);
  if (revs.empty()) {
    *why = "no saved revision";
    return false;
  }
  std::string note;
  std::uint32_t refused = 0;
  for (const std::uint64_t seq : revs) {
    std::string w;
    LoadedMap lm;
    if (load_revision(root, map_id, seq, max_tiles, &lm, &w)) {
      lm.revisions_refused = refused;
      lm.note = note.empty() ? lm.note : (lm.note.empty() ? note : note + "; " + lm.note);
      *out = std::move(lm);
      return true;
    }
    ++refused;
    note += (note.empty() ? "" : "; ") + map_dir_detail::rev_name(seq) + " refused: " + w;
  }
  *why = note;
  return false;
}

// The saved maps under root, newest first by the time of their newest revision (found by reading each's newest
// manifest): id and that time. Maps with no readable manifest are left out.
struct MapSummary {
  std::string id;
  std::int64_t saved_wall_ns = 0;
  std::uint64_t seq = 0;
  bool join_only = false;  // a join's output nothing has gone on with yet (kJoinedMarker): not where the rover has been
};

// A file in a map's directory that a join of saved maps writes (map_join.hpp join_maps, rover-bot#164): the revision it wrote, in decimal. While
// that is still the map's newest, the map is a join's output only, and the start rule passes it by (continuable_maps): its revision is
// stamped with the time of the join, so it would otherwise be "the newest saved map" and be continued at the next boot, though the rover was
// never on it. A load of it (by name) goes on with it, and its first saving after that makes it a map like any other.
constexpr const char* kJoinedMarker = "joined";

inline std::vector<MapSummary> list_maps(const std::string& root) {
  std::vector<MapSummary> out;
  DIR* d = ::opendir(root.c_str());
  if (d == nullptr) return out;
  std::vector<std::string> ids;
  while (const dirent* e = ::readdir(d)) {
    const std::string n = e->d_name;
    if (valid_map_id(n) && map_dir_detail::is_dir(root + "/" + n)) ids.push_back(n);
  }
  ::closedir(d);
  for (const std::string& id : ids) {
    for (const std::uint64_t seq : map_dir_detail::list_revisions(root + "/" + id)) {
      std::vector<unsigned char> mb;
      RevisionInfo info;
      std::string why;
      if (map_dir_detail::read_whole(root + "/" + id + "/" + map_dir_detail::rev_name(seq) + "/manifest", &mb, std::size_t{16} << 20) &&
          parse_manifest(mb, &info, &why)) {
        MapSummary s{id, info.saved_wall_ns, seq};
        std::vector<unsigned char> jb;
        if (map_dir_detail::read_whole(root + "/" + id + "/" + kJoinedMarker, &jb, 64)) {
          const std::string t(jb.begin(), jb.end());
          s.join_only = std::strtoull(t.c_str(), nullptr, 10) == seq;
        }
        out.push_back(s);
        break;
      }
    }
  }
  std::sort(out.begin(), out.end(), [](const MapSummary& a, const MapSummary& b) {
    return a.saved_wall_ns != b.saved_wall_ns ? a.saved_wall_ns > b.saved_wall_ns : a.id > b.id;
  });
  return out;
}

// The saved maps the start rule may go on with (main.cpp: slam_map_start verified, continue), newest first: list_maps less a join's output that
// nothing has gone on with (MapSummary join_only). A load names its map and takes any.
inline std::vector<MapSummary> continuable_maps(const std::string& root) {
  std::vector<MapSummary> out;
  for (MapSummary& m : list_maps(root))
    if (!m.join_only) out.push_back(std::move(m));
  return out;
}

// The name a console gave a saved map (MapCommand SAVE_MAP: the file <root>/<id>/name, the name's bytes alone); "" when it has none.
inline std::string saved_map_name(const std::string& root, const std::string& id) {
  std::string name;
  if (std::FILE* f = std::fopen((root + "/" + id + "/name").c_str(), "r")) {
    char b[512] = {};
    const std::size_t got = std::fread(b, 1, sizeof b - 1, f);
    std::fclose(f);
    name.assign(b, got);
  }
  return name;
}

// The saved maps a console can load by name (MapCommand LOAD_MAP), newest saved first: (name, id), at most `max`. A map never named is
// not listed; of maps with the same name only the newest is (it is the one a load by that name takes).
inline std::vector<std::pair<std::string, std::string>> named_maps(const std::string& root, std::size_t max = 1000) {
  std::vector<std::pair<std::string, std::string>> out;
  for (const MapSummary& m : list_maps(root)) {
    if (out.size() >= max) break;
    const std::string name = saved_map_name(root, m.id);
    if (name.empty()) continue;
    bool dup = false;
    for (const auto& p : out) dup = dup || p.first == name;
    if (!dup) out.emplace_back(name, m.id);
  }
  return out;
}

// A file in the maps' directory beside .start-new: the console asked to load a saved map. It holds that map's id (and a newline); the
// next start of roverslam continues that map as --continue-map --map-id ID would, and removes the file.
constexpr const char* kStartLoadMarker = ".start-load";

// What a load marker says (line 1: the map's id; line 2, when someone vouched for the pose):
//   at-home <who>                               the operator says the rover is on the home marker (LOAD_MAP at_home, rover-bot#46)
//   carried <x> <y> <heading> <sd_m> <sd_rad> <boot_id> <boot_ns> <who>
//                                               a join carried the rover's pose into this map (JOIN_AND_CONTINUE, rover-bot#164,
//                                               docs/2026-12-21-continue-from-join.md): the map frame's pose, metres and radians, its sd, and
//                                               the kernel's boot id and boot clock when it was written (carried_fresh: the pose holds only for
//                                               the restart that follows, not for a start after a power cycle or a long stop)
// An older roverslam knows only `at-home`: a `carried` line is then a plain load, unverified. A `carried` line whose numbers are not usable (not
// finite, over 1000 m, an sd not in (0, 10], no boot id or clock) is a plain load too (`carried_bad` says so).
struct StartLoad {
  std::string id;
  bool at_home = false;
  bool carried = false, carried_bad = false;
  double x = 0, y = 0, heading = 0, sd_m = 0, sd_rad = 0;
  std::string boot_id;          // carried: the boot the marker was written in
  std::int64_t boot_ns = 0;     // carried: CLOCK_BOOTTIME when it was written
  std::string by;  // who vouched (at-home or carried)
};

inline StartLoad parse_start_load(const std::string& text) {
  StartLoad s;
  std::string id = text, extra;
  const std::size_t nl = id.find('\n');
  if (nl != std::string::npos) {
    extra = id.substr(nl + 1);
    id.resize(nl);
  }
  while (!id.empty() && id.back() == '\r') id.pop_back();
  while (!extra.empty() && (extra.back() == '\n' || extra.back() == '\r')) extra.pop_back();
  s.id = id;
  if (extra.compare(0, 7, "at-home") == 0) {
    s.at_home = true;
    s.by = extra.size() > 8 ? extra.substr(8) : std::string("(unnamed requester)");
  } else if (extra.compare(0, 8, "carried ") == 0) {
    double v[5] = {0, 0, 0, 0, 0};
    char boot[48] = {};
    long long boot_ns = -1;
    int used = 0;
    const int got = std::sscanf(extra.c_str() + 8, "%lf %lf %lf %lf %lf %47s %lld %n", &v[0], &v[1], &v[2], &v[3], &v[4], boot, &boot_ns, &used);
    bool ok = got == 7 && boot_ns >= 0 && boot[0] != '\0';
    for (const double d : v) ok = ok && std::isfinite(d);
    ok = ok && std::fabs(v[0]) <= 1000.0 && std::fabs(v[1]) <= 1000.0 && std::fabs(v[2]) <= 7.0 && v[3] > 0 && v[3] <= 10.0 && v[4] > 0 && v[4] <= 10.0;
    if (ok) {
      s.carried = true;
      s.x = v[0];
      s.y = v[1];
      s.heading = v[2];
      s.sd_m = v[3];
      s.sd_rad = v[4];
      s.boot_id = boot;
      s.boot_ns = static_cast<std::int64_t>(boot_ns);
      s.by = used > 0 && 8 + static_cast<std::size_t>(used) < extra.size() ? extra.substr(8 + static_cast<std::size_t>(used)) : std::string("(unnamed requester)");
    } else {
      s.carried_bad = true;
    }
  }
  return s;
}

// The marker's text for a load with a carried pose (parse_start_load reads it back to the printed precision: 0.1 mm, 1e-6 rad). `boot_id` must
// hold no space (the kernel's is a UUID; an empty one is written as "-", which no boot has).
inline std::string start_load_carried_text(const std::string& id, double x, double y, double heading, double sd_m, double sd_rad, const std::string& boot_id,
                                           std::int64_t boot_ns, std::string by) {
  for (char& ch : by) ch = (ch == '\n' || ch == '\r') ? ' ' : ch;
  std::string boot = boot_id.empty() ? std::string("-") : boot_id;
  for (char& ch : boot) ch = (ch == ' ' || ch == '\t' || ch == '\n' || ch == '\r') ? '_' : ch;
  char b[256];
  std::snprintf(b, sizeof b, "carried %.4f %.4f %.6f %.4f %.6f %.40s %lld ", x, y, heading, sd_m, sd_rad, boot.c_str(), static_cast<long long>(boot_ns));
  return id + "\n" + b + (by.empty() ? std::string("(unnamed requester)") : by) + "\n";
}

// This boot's id (the kernel's random UUID, one per boot), or "" when it cannot be read.
inline std::string current_boot_id() {
  std::string id;
  if (std::FILE* f = std::fopen("/proc/sys/kernel/random/boot_id", "r")) {
    char b[64] = {};
    if (std::fgets(b, sizeof b, f) != nullptr) id = b;
    std::fclose(f);
  }
  while (!id.empty() && (id.back() == '\n' || id.back() == '\r' || id.back() == ' ')) id.pop_back();
  return id;
}

// How long after it is written a carried pose may still be taken: the restart that follows (roverslam ends, the service manager starts it again)
// takes seconds; a start later than this, or in another boot (a power cycle: the rover may have been carried anywhere), loads the map unverified.
constexpr double kCarriedMaxAgeS = 120.0;
// Whether a marker's carried pose may be taken at a start in boot `boot_id` at boot clock `now_boot_ns`; false with the reason in *why.
inline bool carried_fresh(const StartLoad& s, const std::string& boot_id, std::int64_t now_boot_ns, std::string* why) {
  if (!s.carried) {
    *why = "no carried pose";
    return false;
  }
  if (boot_id.empty() || s.boot_id != boot_id) {
    *why = "the marker was written in another boot (the rover was powered off since: it may have been moved)";
    return false;
  }
  const double age = static_cast<double>(now_boot_ns - s.boot_ns) / 1e9;
  if (age < 0 || age > kCarriedMaxAgeS) {
    char b[120];
    std::snprintf(b, sizeof b, "the marker is %.0f s old (a carried pose holds for %.0f s, the restart that follows the join)", age, kCarriedMaxAgeS);
    *why = b;
    return false;
  }
  return true;
}

// How the newest start went, one line, for `make deploy` and `make deployed` to print: "continuing map X, pose verified (...)", "continuing map X,
// pose NOT verified (...)", "NEW map: why", or "continuing map X: pose check pending". Rewritten when the start's check has an outcome.
constexpr const char* kStartStatusFile = "start-status.txt";
inline bool write_start_status(const std::string& root, const std::string& line) {
  if (root.empty()) return false;
  const std::string text = line + "\n";
  std::string err;
  return map_dir_detail::atomic_write(root + "/" + kStartStatusFile, text.data(), text.size(), &err);
}

// The floors (breakaway.hpp) of the newest saved map under `root` that has any: what a NEW map starts from (the floors belong to the rover and
// the floors it lives on, not to one room; the explorer lets a floor that is too high sink by 0.02 at each start that moves at once). `from` (if
// not null) gets that map's id. Reads only manifests, not tiles. False when no saved map has floors. (A join's output nothing went on with is
// passed by: its floors are older maps'.)
inline bool last_saved_floors(const std::string& root, float out[4], std::string* from = nullptr) {
  for (const MapSummary& m : continuable_maps(root)) {
    for (const std::uint64_t seq : map_dir_detail::list_revisions(root + "/" + m.id)) {
      std::vector<unsigned char> mb;
      RevisionInfo info;
      std::string why;
      if (!map_dir_detail::read_whole(root + "/" + m.id + "/" + map_dir_detail::rev_name(seq) + "/manifest", &mb, std::size_t{16} << 20) ||
          !parse_manifest(mb, &info, &why))
        continue;
      if (info.has_floors && (info.floors[0] > 0 || info.floors[1] > 0 || info.floors[2] > 0 || info.floors[3] > 0)) {
        for (int k = 0; k < 4; ++k) out[k] = info.floors[k];
        if (from != nullptr) *from = m.id;
        return true;
      }
      break;  // the newest readable revision of this map has none: the next map
    }
  }
  return false;
}

}  // namespace slam
}  // namespace rover

#endif  // ROVER_SLAM_MAP_DIR_HPP
