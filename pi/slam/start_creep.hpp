// pi/slam/start_creep.hpp: the creeping first leg, and which way it goes (rover-bot#149, docs/2026-12-28-creep-first-leg.md).
//
// With slam_start_strip = seen a new map's blind strip stays unknown, and some runs looked at every frontier from the spot, gave them all up and ended
// where they began. When that is so, the explorer drives len_m at the creep over the ground nobody has seen, and looks again from there. This file is the
// settings and the choice of direction over the map (plain arithmetic, no allocation); the leg itself is explorer.hpp's (creep_leg_): an ordinary leg with
// every stop of an ordinary leg, and the creeping probe's contact rule (seam_probe.hpp) beside them.
//
// THE ASSUMPTION is the probe's: no drop can be reached. The creep goes onto floor no frame has certified. Off by default (slam_start_creep = on).
#ifndef ROVER_SLAM_START_CREEP_HPP
#define ROVER_SLAM_START_CREEP_HPP

#include <cmath>
#include <cstddef>
#include <cstdint>

#include "../vision/grid.hpp"

namespace rover {
namespace slam {

struct StartCreepParams {
  bool enabled = false;       // slam_start_creep = on with slam_start_strip = seen, on a new map (main.cpp)
  double len_m = 0.20;        // one creep: past the 0.15 m after which the camera layer stops declaring its strip (floor_layer.hpp)
  double mps = 0.05;          // ASKED, as the probe asks it; min_pwm (explorer.hpp) holds every leg at level 0.40 or more: about 0.11 m/s in the twin, 0.09 on the carpet
  double still_s = 2.0;       // the probe's contact rule: moved, then no 1 cm of advance for this long with the wheels driven
  int max_creeps = 3;         // in a run, every one begun (also one the camera refuses before the wheels turn)
  double near_start_m = 0.30; // begun only by a run that has not been farther than this from the new map's start, which is the map's (0, 0)
  int frames = 3;             // it stands until this many frames in a row, taken on this leg, answered with nothing on the picture's bottom row ...
  double wait_s = 2.0;        // ... and gives the leg up when they have not come by then
  // the choice of direction
  double reach_m = 0.90;      // the floor beyond the creep's end is looked at to here (the camera's far_confirm_m from the axle)
  double min_beyond = 0.5;    // at least this share of it is known free
  double again_deg = 30.0;    // a heading nearer than this to one already tried from the same place is not tried again
  double same_place_m = 0.10;
};

// Why slam_start_creep = on has no effect in this start, or null when it has: it is only for the strip `seen` leaves, which is there on a new map only, and
// only with the close approach's camera stop and the push and tilt stops acting.
inline const char* start_creep_no_effect(bool camera_only, bool strip_seen, bool near_stop, bool tilt_stop, bool new_map) {
  if (!camera_only || !strip_seen) return "it is for slam_start_strip = seen on the camera-only rover";
  if (!near_stop) return "it needs slam_camera_stop = near";
  if (!tilt_stop) return "it needs slam_tilt_stop = stop (the push and tilt stops)";
  if (!new_map) return "this is not a new map";
  return nullptr;
}

struct StartCreepTry {
  double x = 0, y = 0, heading = 0;
};

struct StartCreepWay {
  double heading = 0;
  double beyond_m = 0;   // known free floor beyond the creep's end, as a length of the corridor
  double unknown_m = 0;  // floor on the creep's own way that the map does not know, the same way
};

// The way to creep from (x, y): of 36 headings, the one with the most known floor beyond the creep's end less the unknown floor on the way (what stands in
// the strip is left unknown by `seen`, so a way round it is better than a way through); the smaller turn on a tie. A heading is refused when an
// occupied cell lies in the corridor (clear_half_m either side) up to where the body's front ends, when `refused(heading, length)` says so (the
// explorer's marks and off-limits areas), when too little is known beyond, or when it was tried from here. False when none is left.
template <class Refused>
bool start_creep_way(const TileGrid& grid, double x, double y, double facing, const StartCreepParams& p, double clear_half_m, double front_m, int occupied_min,
                     int free_max, const StartCreepTry* tried, std::size_t n_tried, const Refused& refused, StartCreepWay* out) {
  constexpr double kStep = 0.025, kDeg = 3.14159265358979323846 / 180.0;
  constexpr int kHeadings = 36;
  const int n_lat = static_cast<int>(std::ceil(clear_half_m / kStep));
  const double lat_step = clear_half_m / n_lat;
  const double way = p.len_m + front_m;
  const int n_way = static_cast<int>(std::lround(way / kStep)), n_all = static_cast<int>(std::lround(p.reach_m / kStep));
  bool have = false;
  double best = 0;
  for (int k = 0; k < kHeadings; ++k) {
    const int turn = (k % 2 != 0) ? (k + 1) / 2 : -(k / 2);  // 0, +10, -10, +20 ... degrees from where the rover faces: the smaller turn first
    const double h = std::remainder(facing + turn * 360.0 / kHeadings * kDeg, 360.0 * kDeg);
    bool again = false;
    for (std::size_t j = 0; j < n_tried; ++j)
      again = again || (std::hypot(tried[j].x - x, tried[j].y - y) <= p.same_place_m && std::fabs(std::remainder(tried[j].heading - h, 360.0 * kDeg)) < p.again_deg * kDeg);
    if (again) continue;
    const double ux = std::cos(h), uy = std::sin(h);
    double unknown = 0, beyond = 0;
    bool blocked = false, wall = false;
    for (int i = 0; i <= n_all && !blocked && !wall; ++i) {
      int n_free = 0;
      for (int j = -n_lat; j <= n_lat; ++j) {
        const double s = i * kStep, off = j * lat_step;
        const std::int8_t v = grid.get(TileGrid::cell_of(static_cast<float>(x + ux * s - uy * off), grid.cell_m()),
                                       TileGrid::cell_of(static_cast<float>(y + uy * s + ux * off), grid.cell_m()));
        if (v >= occupied_min) {  // (beyond the creep an occupied cell only ends the floor that counts)
          if (i <= n_way) blocked = true;
          else wall = true;
        }
        if (v <= free_max) ++n_free;
      }
      const double share = static_cast<double>(n_free) / (2 * n_lat + 1);
      if (i <= n_way) unknown += (1.0 - share) * kStep;
      else if (!wall) beyond += share * kStep;
    }
    if (blocked || beyond < p.min_beyond * (p.reach_m - way) || refused(h, way)) continue;
    const double score = beyond - unknown;
    if (have && score <= best + 1e-6) continue;
    have = true;
    best = score;
    out->heading = h;
    out->beyond_m = beyond;
    out->unknown_m = unknown;
  }
  return have;
}

}  // namespace slam
}  // namespace rover

#endif  // ROVER_SLAM_START_CREEP_HPP
