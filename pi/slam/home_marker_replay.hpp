// pi/slam/home_marker_replay.hpp: the home marker detector (home_marker.hpp) over a recording, for the tool (slam_home_marker.cpp)
// and the tests. A frame is decoded the way the floor follower's is (half size, RGB), the head's pan is the State's applied pan at
// t - slam_pan_lag (interpolated; Core's rule), the pose is the recording's own odom.csv row for the frame (the estimate the run
// had on the boot clock: `roverslam --record` and the exploring runs write it), and the map origin's place in the rover's frame
// follows from the pose: the recordings of 2026-12-10 began with the rover standing on the triangle, so the origin is the triangle.
#ifndef ROVER_SLAM_HOME_MARKER_REPLAY_HPP
#define ROVER_SLAM_HOME_MARKER_REPLAY_HPP

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <functional>
#include <map>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

#include "../vision/recording.hpp"
#include "frame_source.hpp"
#include "home_marker.hpp"
#include "messages.hpp"
#include "mount_geometry.hpp"
#include "slam_config.hpp"
#include "state_decode.hpp"

namespace rover {
namespace slam {

struct OdomPose {
  double x = 0, y = 0, heading = 0;  // metres, metres, radians (the odometry frame: x ahead of the start, y left)
};

// odom.csv (odom_csv.hpp): t_ns -> pose. False when the file is not there or has no pose columns.
inline bool load_odom_poses(const std::string& path, std::map<std::int64_t, OdomPose>* out) {
  std::ifstream f(path);
  if (!f) return false;
  std::string line;
  if (!std::getline(f, line)) return false;
  int ct = -1, cx = -1, cy = -1, ch = -1, col = 0;
  {
    std::stringstream ss(line);
    std::string name;
    while (std::getline(ss, name, ',')) {
      if (name == "t_ns") ct = col;
      else if (name == "x_mm") cx = col;
      else if (name == "y_mm") cy = col;
      else if (name == "heading_deg") ch = col;
      ++col;
    }
  }
  if (ct < 0 || cx < 0 || cy < 0 || ch < 0) return false;
  while (std::getline(f, line)) {
    std::stringstream ss(line);
    std::string cell;
    std::int64_t t = 0;
    OdomPose p;
    int c = 0;
    bool ok = true;
    while (std::getline(ss, cell, ',')) {
      if (c == ct) t = std::strtoll(cell.c_str(), nullptr, 10);
      else if (c == cx) p.x = std::strtod(cell.c_str(), nullptr) / 1000.0;
      else if (c == cy) p.y = std::strtod(cell.c_str(), nullptr) / 1000.0;
      else if (c == ch) p.heading = std::strtod(cell.c_str(), nullptr) * kPi / 180.0;
      ++c;
    }
    if (c <= std::max(std::max(ct, cx), std::max(cy, ch))) ok = false;
    if (ok) (*out)[t] = p;
  }
  return !out->empty();
}

// The map's origin in the rover's frame (forward, left) from the pose, and the direction of map +x (the triangle's point, to the south).
inline void origin_in_rover(const OdomPose& p, double* fwd, double* left) {
  *fwd = -p.x * std::cos(p.heading) - p.y * std::sin(p.heading);
  *left = p.x * std::sin(p.heading) - p.y * std::cos(p.heading);
}
inline double map_x_dir_in_rover(const OdomPose& p) { return -p.heading; }

inline double wrap_pi(double a) { return std::remainder(a, 2.0 * kPi); }

struct HomeFrame {
  std::int64_t t_ns = 0;
  std::uint64_t index = 0;           // frame number in the recording
  bool have_pose = false, have_pan = false;
  OdomPose pose;
  double pan_deg = 0;                // State's applied pan at t - lag, degrees (before the pan sign)
  double pred_fwd = 0, pred_left = 0, pred_range = 0;  // the origin's place in the rover frame; range from the pivot
  bool pred_in_view = false;         // the origin falls in the picture, at 0.6 to 2.5 m
  double pred_u = 0, pred_v = 0;     // its pixel, half-size image
  double pred_point_dir = 0;         // the direction of map +x in the rover's frame
  const unsigned char* rgb = nullptr;
  int w = 0, h = 0;
  HomeMarkerResult res;
  double us = 0;                     // the detector's time for the frame, microseconds
};

struct HomeRunOptions {
  HomeMarkerParams params;
  double from_s = 0, to_s = 0;       // seconds from the recording's first item (to_s 0: to the end)
  int every = 1;                     // every Nth frame
  bool need_pose = false;            // frames without an odom row are skipped
};

struct HomeRunSummary {
  bool ok = false;
  std::string error;
  std::uint64_t frames = 0, decode_failures = 0, run = 0, with_pose = 0;
  CameraConfig camera;
  std::int64_t first_ns = 0;
};

// The camera for the real rover: the repo's defaults (pi/rover_conf.hpp), the same mounted camera the front end and the floor follower use.
// (the old mast's mount: the tests' and tools' recordings of the marker were made with it; a tool given a recording reads its own, recording_mount.hpp)
inline CoreConfig home_core_config() { return core_config_from(defaults_old_mast()); }

// Runs the detector over the recording in `dir`; calls fn for each frame (the HomeFrame is valid during the call only).
inline HomeRunSummary home_marker_run(const std::string& dir, GreyDecoder* dec, const CoreConfig& core, const HomeRunOptions& opt,
                                      const std::function<void(const HomeFrame&)>& fn) {
  HomeRunSummary sum;
  sum.camera = core.camera;
  if (dec == nullptr) {
    sum.error = "no JPEG decoder";
    return sum;
  }
  // Pass 1: the States' pans.
  std::vector<std::pair<std::int64_t, double>> pans;
  std::int64_t t_first = 0;
  {
    RecordingReader rd;
    if (!rd.open(dir, sum.error)) return sum;
    Item it;
    bool first = true;
    while (rd.next(it)) {
      if (first) {
        t_first = it.boot_ns;
        first = false;
      }
      if (it.is_frame || it.kind != kEvState) continue;
      BusState s;
      if (decode_state(it.data, it.size, &s) && s.have_pan) pans.emplace_back(it.boot_ns, static_cast<double>(s.pan_applied_deg));
    }
  }
  sum.first_ns = t_first;
  std::map<std::int64_t, OdomPose> poses;
  load_odom_poses(dir + "/odom.csv", &poses);
  const auto pan_at = [&pans](std::int64_t t, double* deg) {
    if (pans.empty()) return false;
    auto it = std::upper_bound(pans.begin(), pans.end(), std::make_pair(t, 1e300));
    if (it == pans.begin()) return false;
    const auto a = *(it - 1);
    if (it == pans.end()) {
      if (t - a.first > 150000000) return false;
      *deg = a.second;
      return true;
    }
    const double span = static_cast<double>(it->first - a.first);
    const double f = span > 0 ? static_cast<double>(t - a.first) / span : 0.0;
    *deg = a.second + (it->second - a.second) * f;
    return true;
  };

  RecordingReader rd;
  if (!rd.open(dir, sum.error)) return sum;
  std::vector<unsigned char> rgb(static_cast<std::size_t>(kHomeMaxW) * kHomeMaxH * 3);
  HomeMarkerDetector det(opt.params);
  Item it;
  bool first = true;
  std::uint64_t n = 0;
  while (rd.next(it)) {
    if (first) {
      t_first = it.boot_ns;
      first = false;
    }
    if (!it.is_frame) continue;
    if (opt.from_s > 0 && it.boot_ns < t_first + static_cast<std::int64_t>(opt.from_s * 1e9)) continue;
    if (opt.to_s > 0 && it.boot_ns > t_first + static_cast<std::int64_t>(opt.to_s * 1e9)) break;
    const std::uint64_t index = n++;
    ++sum.frames;
    if (opt.every > 1 && index % static_cast<std::uint64_t>(opt.every) != 0) continue;
    HomeFrame f;
    f.t_ns = it.boot_ns;
    f.index = index;
    const auto pi = poses.find(it.boot_ns);
    if (pi != poses.end()) {
      f.have_pose = true;
      f.pose = pi->second;
      ++sum.with_pose;
    } else if (opt.need_pose) {
      continue;
    }
    int w = 0, h = 0;
    if (!dec->decode_half_rgb(it.data, it.size, rgb.data(), rgb.size(), &w, &h)) {
      ++sum.decode_failures;
      continue;
    }
    f.rgb = rgb.data();
    f.w = w;
    f.h = h;
    f.have_pan = pan_at(it.boot_ns - core.pan_lag_ns, &f.pan_deg);
    const double pan_rad = core.pan_sign * deg_to_rad(f.pan_deg);
    const CameraModel cam(core.camera, w, h);
    if (f.have_pose) {
      origin_in_rover(f.pose, &f.pred_fwd, &f.pred_left);
      f.pred_point_dir = map_x_dir_in_rover(f.pose);
      // Its pixel: rover frame -> head frame -> image.
      const double a = cam.mounted() ? cam.config().mount.gain * pan_rad : pan_rad;
      const double dx = f.pred_fwd - opt.params.pivot_ahead_m, dy = f.pred_left;
      const double hx = std::cos(a) * dx + std::sin(a) * dy, hy = -std::sin(a) * dx + std::cos(a) * dy;
      f.pred_range = std::hypot(hx, hy);
      double u = 0, v = 0;
      const bool ok = cam.mounted() ? cam.floor_to_pixel(cam.pose_at(pan_rad), hx, hy, &u, &v) : cam.floor_to_pixel(hx, hy, &u, &v);
      if (ok) {
        f.pred_u = u;
        f.pred_v = v;
        f.pred_in_view = u >= 0 && u < w && v >= 0 && v < h && f.pred_range >= 0.6 && f.pred_range <= 2.5;
      }
    }
    const auto t0 = std::chrono::steady_clock::now();
    det.detect(rgb.data(), w, h, cam, pan_rad, &f.res);
    f.us = std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - t0).count();
    ++sum.run;
    fn(f);
  }
  sum.ok = true;
  return sum;
}

}  // namespace slam
}  // namespace rover

#endif  // ROVER_SLAM_HOME_MARKER_REPLAY_HPP
