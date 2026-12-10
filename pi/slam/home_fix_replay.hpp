// pi/slam/home_fix_replay.hpp: the home fix (home_fix.hpp) over recordings, for the tool (slam_home_fix.cpp) and the tests.
//
// Two steps. COLLECT: for each recording, every frame's pose (odom.csv: the filter's own estimate, which the live run had) and, at the bounded
// rate the service uses, the detector's answer for the frame (decoded and projected the way the floor follower's frames are: home_marker_replay.hpp).
// SIMULATE: the fixer fed the same way the live service feeds it (a pose for every frame, the finds at their frames), the shift it asks for applied
// to the map frame when the rover stands. The recorded poses are the filter's, which is NOT rerun: a fix moves the map frame (the transform on top of
// the filter's pose, as in the live service), so the recorded trajectory is the same and the fix changes where it is said to be. The filter's
// own covariance is not rerun either: after a fix its position variance is taken as the fix's, and grows as the recording's does.
// The recordings of one map are simulated in order with one shift carried over, because that is what one roverslam process did: its filter ran
// across the runs (the first pose of a run is the last of the run before).
#ifndef ROVER_SLAM_HOME_FIX_REPLAY_HPP
#define ROVER_SLAM_HOME_FIX_REPLAY_HPP

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <map>
#include <sstream>
#include <string>
#include <vector>

#include "home_fix.hpp"
#include "home_marker_replay.hpp"

namespace rover {
namespace slam {

// One frame of a recording.
struct HomeObs {  // NOLINT(clang-analyzer-optin.performance.Padding)
  std::int64_t t_ns = 0;
  std::uint64_t index = 0;
  double x = 0, y = 0, h = 0;              // the filter's pose (m, m, rad), unshifted
  double v = 0, w = 0;                     // m/s, rad/s
  double var_x = 0, var_y = 0, var_h = 0;  // the filter's
  double us = 0;                           // the detector's time for this frame (when run)
  double pan_deg = 0;                      // the head's pan at the frame (State's, at t - lag), when the detector ran
  bool detected_run = false;               // the detector ran on this frame
  HomeMarkerResult res;
};

struct HomeCollectSummary {
  bool ok = false;
  std::string error;
  std::uint64_t frames = 0, with_pose = 0, detector_runs = 0, found = 0, decode_failures = 0;
  double detect_us_sum = 0, detect_us_max = 0, detect_found_us_sum = 0;
  double first_s = 0, last_s = 0;
};

// odom.csv with the columns the fixer needs.
inline bool load_odom_full(const std::string& path, std::map<std::int64_t, HomeObs>* out) {
  std::ifstream f(path);
  if (!f) return false;
  std::string line;
  if (!std::getline(f, line)) return false;
  int ct = -1, cx = -1, cy = -1, ch = -1, csx = -1, csy = -1, csh = -1, cv = -1, cw = -1, col = 0;
  {
    std::stringstream ss(line);
    std::string name;
    while (std::getline(ss, name, ',')) {
      if (name == "t_ns") ct = col;
      else if (name == "x_mm") cx = col;
      else if (name == "y_mm") cy = col;
      else if (name == "heading_deg") ch = col;
      else if (name == "sd_x_mm") csx = col;
      else if (name == "sd_y_mm") csy = col;
      else if (name == "sd_heading_deg") csh = col;
      else if (name == "v_mps") cv = col;
      else if (name == "w_dps") cw = col;
      ++col;
    }
  }
  if (ct < 0 || cx < 0 || cy < 0 || ch < 0 || csx < 0 || csy < 0 || csh < 0 || cv < 0 || cw < 0) return false;
  const int need = std::max({ct, cx, cy, ch, csx, csy, csh, cv, cw});
  while (std::getline(f, line)) {
    std::stringstream ss(line);
    std::string cell;
    HomeObs o;
    int c = 0;
    while (std::getline(ss, cell, ',')) {
      const double d = std::strtod(cell.c_str(), nullptr);
      if (c == ct) o.t_ns = std::strtoll(cell.c_str(), nullptr, 10);
      else if (c == cx) o.x = d / 1000.0;
      else if (c == cy) o.y = d / 1000.0;
      else if (c == ch) o.h = d * kPi / 180.0;
      else if (c == csx) o.var_x = (d / 1000.0) * (d / 1000.0);
      else if (c == csy) o.var_y = (d / 1000.0) * (d / 1000.0);
      else if (c == csh) o.var_h = (d * kPi / 180.0) * (d * kPi / 180.0);
      else if (c == cv) o.v = d;
      else if (c == cw) o.w = d * kPi / 180.0;
      ++c;
    }
    if (c > need) (*out)[o.t_ns] = o;
  }
  return !out->empty();
}

// Every frame with a pose, and the detector's answer at one frame in 1/rate_hz seconds (and never on a frame without a pose).
inline HomeCollectSummary home_collect(const std::string& dir, GreyDecoder* dec, const CoreConfig& core, double rate_hz, const HomeMarkerParams& params,
                                       std::vector<HomeObs>* out) {
  HomeCollectSummary sum;
  if (dec == nullptr) {
    sum.error = "no JPEG decoder";
    return sum;
  }
  std::vector<std::pair<std::int64_t, double>> pans;
  {
    RecordingReader rd;
    if (!rd.open(dir, sum.error)) return sum;
    Item it;
    while (rd.next(it)) {
      if (it.is_frame || it.kind != kEvState) continue;
      BusState s;
      if (decode_state(it.data, it.size, &s) && s.have_pan) pans.emplace_back(it.boot_ns, static_cast<double>(s.pan_applied_deg));
    }
  }
  std::map<std::int64_t, HomeObs> poses;
  if (!load_odom_full(dir + "/odom.csv", &poses)) {
    sum.error = "no odom.csv with the filter's columns";
    return sum;
  }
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
  HomeMarkerDetector det(params);
  const std::int64_t period = rate_hz > 0 ? static_cast<std::int64_t>(1e9 / rate_hz) : 0;
  std::int64_t last_run = 0, t_first = 0;
  bool have_run = false, first = true;
  std::uint64_t n = 0;
  Item it;
  while (rd.next(it)) {
    if (!it.is_frame) continue;
    const std::uint64_t index = n++;
    ++sum.frames;
    const auto pi = poses.find(it.boot_ns);
    if (pi == poses.end()) continue;
    ++sum.with_pose;
    HomeObs o = pi->second;
    o.index = index;
    if (first) {
      t_first = it.boot_ns;
      sum.first_s = 0;
      first = false;
    }
    sum.last_s = static_cast<double>(it.boot_ns - t_first) * 1e-9;
    if (rate_hz > 0 && (!have_run || it.boot_ns - last_run >= period)) {
      have_run = true;
      last_run = it.boot_ns;
      int w = 0, h = 0;
      if (!dec->decode_half_rgb(it.data, it.size, rgb.data(), rgb.size(), &w, &h)) {
        ++sum.decode_failures;
      } else {
        double pan_deg = 0;
        if (pan_at(it.boot_ns - core.pan_lag_ns, &pan_deg)) {
          const double pan_rad = core.pan_sign * deg_to_rad(pan_deg);
          const CameraModel cam(core.camera, w, h);
          const auto t0 = std::chrono::steady_clock::now();
          det.detect(rgb.data(), w, h, cam, pan_rad, &o.res);
          o.us = std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - t0).count();
          o.detected_run = true;
          o.pan_deg = pan_deg;
          ++sum.detector_runs;
          sum.detect_us_sum += o.us;
          sum.detect_us_max = std::max(sum.detect_us_max, o.us);
          if (o.res.found) {
            ++sum.found;
            sum.detect_found_us_sum += o.us;
          }
        }
      }
    }
    out->push_back(o);
  }
  sum.ok = true;
  return sum;
}

// What a simulation made.
struct HomeSimResult {
  std::vector<HomeFindRow> finds;
  std::vector<HomeFixRow> fixes;
  HomeFixStats stats;
  std::vector<HomeShift> shift_at;  // the map frame's shift in force at each frame (aligned with the frames given)
  HomeShift total;               // the map frame's shift at the end (carry it into the next recording)
  double sd_offset_var = 0;      // the filter's emulated variance reduction, carried
  std::uint64_t applied = 0;
};

inline void shift_compose(const HomeShift& a, const HomeShift& b, HomeShift* out) {  // a after b
  const double c = std::cos(a.turn), s = std::sin(a.turn);
  out->turn = std::remainder(a.turn + b.turn, 2.0 * kPi);
  out->tx = c * b.tx - s * b.ty + a.tx;
  out->ty = s * b.tx + c * b.ty + a.ty;
}

// The recording's frames through a fixer. `carry` is the shift in force at the start (in/out). With cfg.act false nothing is ever applied.
inline void home_simulate(const std::vector<HomeObs>& obs, const HomeFixConfig& cfg, HomeShift* carry, double* carry_var_offset, HomeSimResult* res) {
  HomeFixer fx(cfg);
  fx.set_row_sinks([&](const HomeFindRow& r) { res->finds.push_back(r); }, [&](const HomeFixRow& r) { res->fixes.push_back(r); });
  HomeShift total = *carry;
  double offset = *carry_var_offset;  // the filter's variance taken off by fixes: sd_eff^2 = sd^2 - offset (never under the floor)
  const double floor_var = 0.02 * 0.02;
  res->shift_at.reserve(obs.size());
  for (const HomeObs& o : obs) {
    res->shift_at.push_back(total);
    HomePoseIn p;
    p.t_ns = o.t_ns;
    p.x = o.x;
    p.y = o.y;
    p.h = o.h;
    total.apply(&p.x, &p.y, &p.h);
    p.v = o.v;
    p.w = o.w;
    const double vx = std::max(o.var_x - offset, floor_var), vy = std::max(o.var_y - offset, floor_var);
    p.var_x = vx;
    p.var_y = vy;
    p.var_h = o.var_h;
    fx.on_pose(p);
    if (o.detected_run && o.res.found) fx.on_find(p, o.res);
    HomeShift s;
    HomeFixRow row;
    if (fx.poll(p, &s, &row)) {
      HomeShift next;
      shift_compose(s, total, &next);
      total = next;
      // the filter's covariance after the fix (a consider update: the smaller of the two), the way OdometryFilter::apply_fix leaves it
      const double before = std::max(vx, vy), fixv = row.sigma_m * row.sigma_m;
      const double after = before * fixv / (before + fixv);
      offset += std::max(std::max(o.var_x, o.var_y) - offset - after, 0.0);
      fx.on_applied();
      ++res->applied;
    }
  }
  fx.flush();
  res->stats = fx.stats();
  res->total = total;
  res->sd_offset_var = offset;
  *carry = total;
  *carry_var_offset = offset;
}

}  // namespace slam
}  // namespace rover

#endif  // ROVER_SLAM_HOME_FIX_REPLAY_HPP
