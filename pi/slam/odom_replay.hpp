// pi/slam/odom_replay.hpp: a recording's odom.csv (the live filter's own poses, one row a frame; written by odom_csv.hpp) read back as OdomOut by time, for
// the replay tools that carry the live pose across runs (slam-live). The columns it needs are named in the header line; a file without them is refused.
#ifndef ROVER_SLAM_ODOM_REPLAY_HPP
#define ROVER_SLAM_ODOM_REPLAY_HPP

#include <cstdint>
#include <cstdlib>
#include <fstream>
#include <map>
#include <sstream>
#include <string>
#include <vector>

#include "frame_result.hpp"

namespace rover {
namespace slam {

inline bool load_odom_csv(const std::string& path, std::map<std::int64_t, OdomOut>* out) {
  constexpr double kPiO = 3.14159265358979323846;
  std::ifstream f(path);
  if (!f) return false;
  std::string line;
  if (!std::getline(f, line)) return false;
  std::map<std::string, int> col;
  {
    std::stringstream ss(line);
    std::string n;
    int c = 0;
    while (std::getline(ss, n, ',')) col[n] = c++;
  }
  for (const char* need : {"t_ns", "x_mm", "y_mm", "heading_deg", "sd_x_mm", "sd_y_mm", "sd_heading_deg", "cov_xy_mm2", "v_mps", "w_dps", "flags", "driven"})
    if (col.count(need) == 0) return false;
  while (std::getline(f, line)) {
    std::vector<double> v;
    std::stringstream ss(line);
    std::string cell;
    while (std::getline(ss, cell, ',')) v.push_back(std::strtod(cell.c_str(), nullptr));
    if (v.size() < col.size()) continue;
    OdomOut o;
    o.valid = true;
    o.t_ns = static_cast<std::int64_t>(std::strtoll(line.c_str(), nullptr, 10));
    o.x = v[static_cast<std::size_t>(col["x_mm"])] / 1000.0;
    o.y = v[static_cast<std::size_t>(col["y_mm"])] / 1000.0;
    o.heading = v[static_cast<std::size_t>(col["heading_deg"])] * kPiO / 180.0;
    const double sx = v[static_cast<std::size_t>(col["sd_x_mm"])] / 1000.0, sy = v[static_cast<std::size_t>(col["sd_y_mm"])] / 1000.0;
    const double sh = v[static_cast<std::size_t>(col["sd_heading_deg"])] * kPiO / 180.0;
    o.pose_cov[0] = sx * sx;
    o.pose_cov[4] = sy * sy;
    o.pose_cov[8] = sh * sh;
    o.pose_cov[1] = o.pose_cov[3] = v[static_cast<std::size_t>(col["cov_xy_mm2"])] * 1e-6;
    o.v = v[static_cast<std::size_t>(col["v_mps"])];
    o.w = v[static_cast<std::size_t>(col["w_dps"])] * kPiO / 180.0;
    o.flags = static_cast<std::uint32_t>(v[static_cast<std::size_t>(col["flags"])]);
    o.driven = v[static_cast<std::size_t>(col["driven"])] != 0;
    o.t_ns = static_cast<std::int64_t>(v[static_cast<std::size_t>(col["t_ns"])]);
    (*out)[o.t_ns] = o;
  }
  return !out->empty();
}

}  // namespace slam
}  // namespace rover

#endif  // ROVER_SLAM_ODOM_REPLAY_HPP
