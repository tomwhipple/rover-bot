// pi/slam/camera_range.hpp: the camera as the range sensor (rover-bot#123, docs/2026-12-07-camera-range.md). What the floor follower's
// columns (floor_follower.hpp) say, as distances: per image column where the floor ended (a FOOT) or how far it was followed (a CLEAR
// column), in metres on the floor from the lens, for the camera's geometry as it is (level or the measured mount at the pan), and the
// range straight ahead of the body: the nearest foot in a corridor the body's width plus a margin, along a heading.
// Plain C++, no allocation, no clock, no OpenCV. It reads the follower's output only: it adds no work to the frame.
//
// WHAT A RANGE IS HERE. The follower says "the floor, as the model knows it, runs up this column to this row". The row is a distance only
// if what is there is ON the floor: the foot of a wall, a box, a leg is; a dark skirting or a base taken for floor makes the foot (and the
// distance) too far (a point z up a wall reads at h / (h - z) times its true distance); a shadow or a board's edge makes it too near. The
// distance is also only as good as the camera's pitch: a level model of a camera that looks UP 4.7 degrees reads the floor at 0.43 m where
// the floor is 0.565 m, and the error grows with the square of the distance (docs/2026-12-07-camera-range.md).
#ifndef ROVER_SLAM_CAMERA_RANGE_HPP
#define ROVER_SLAM_CAMERA_RANGE_HPP

#include <algorithm>
#include <cmath>
#include <cstdint>

#include "camera_model.hpp"
#include "floor_follower.hpp"

namespace rover {
namespace slam {

// What a column says, as a place: kind as FloorBandState (unknown, clear: the floor was followed this far, foot: it ended here); x ahead
// and y to the left of the lens, in the camera's frame (the head's direction), metres. Valid only when kind is not unknown.
struct BandPoint {
  float x = 0, y = 0;
  std::uint8_t kind = kFloorUnknown;
  bool at_bottom = false;  // a foot in the nearest cell row: the floor is blocked at or inside the nearest the picture shows
  // The third state (model v2, FloorColumns::soft): the foot is where the floor the model knows ends, and what lies beyond has the colours and the grain of a
  // floor it does not know (a new carpet, a light it has not met): "unknown, floor-like", not an obstacle's foot by appearance. The point is still a foot
  // (kind, x, y, the stops and the map treat it as before); a creep-and-learn probe reads this to creep up to it.
  bool soft = false;
};

// The bands' places for the camera model `cam` (at its current pose: CameraModel::set_pan was called for a mounted one). `out` has
// cols.bands entries.
inline void camera_band_points(const FloorColumns& cols, const FloorGeometry& g, const CameraModel& cam, BandPoint* out) {
  for (int b = 0; b < cols.bands && b < kFloorBands; ++b) {
    BandPoint& p = out[b];
    p = BandPoint();
    if (cols.state[b] == kFloorUnknown) continue;
    const std::int8_t row8 = cols.state[b] == kFloorFoot ? cols.foot[b] : cols.reach[b];
    if (row8 < 0) continue;
    const int row = static_cast<unsigned char>(row8);
    p.at_bottom = cols.state[b] == kFloorFoot && row == 0;
    p.soft = cols.state[b] == kFloorFoot && cols.soft[b] != 0;
    double x = 0, y = 0;
    const double v = static_cast<double>(g.h - g.cell_h * row);
    if (!cam.pixel_to_floor(g.u_centre[b], v, &x, &y, 1e6)) {
      // At or above the horizon: not a distance; the floor was followed out of reach.
      p.kind = kFloorClear;
      p.x = 1e3f;
      p.y = 0;
      continue;
    }
    p.kind = cols.state[b];
    p.x = static_cast<float>(x);
    p.y = static_cast<float>(y);
  }
}

// The range ahead along a heading, in a corridor: the head's direction is `rel` radians from that heading (the body's heading, to the
// left), the lens `lens_back_m` behind the body's front (negative: ahead of it); the corridor is |lateral| <= half_m about the heading's
// line through the lens. nearest foot in it (m, from the body's front), or `none` (no foot in the corridor).
struct CorridorRange {
  bool foot = false;       // a foot in the corridor: range_m is the nearest
  double range_m = 0;      // from the body's front; the follower's reach (clear) when no foot
  int bands_foot = 0, bands_clear = 0, bands_unknown = 0;  // bands whose line of sight falls in the corridor, by what they said
  double clear_to_m = 0;   // how far the corridor's clear bands were followed: the shortest of them (0 with none)
  double foot_ay = 0;      // the nearest foot's lateral place in the heading's frame (m, to the left): its bearing from the lens is atan2(foot_ay, range)
  int foot_band = -1;      // the band the nearest foot is in (-1: no foot)
};

inline CorridorRange corridor_range(const BandPoint* pts, int bands, double rel_rad, double lens_to_front_m, double half_m) {
  CorridorRange r;
  const double c = std::cos(rel_rad), s = std::sin(rel_rad);
  double best = 1e9, clear_min = 1e9;
  double best_ay = 0;
  int best_band = -1;
  for (int b = 0; b < bands; ++b) {
    const BandPoint& p = pts[b];
    if (p.kind == kFloorUnknown) {
      continue;
    }
    // The point in the heading's frame: rotate the head's by rel.
    const double ax = c * p.x - s * p.y, ay = s * p.x + c * p.y;
    if (std::fabs(ay) > half_m) continue;
    const double d = ax - lens_to_front_m;
    if (p.kind == kFloorFoot) {
      ++r.bands_foot;
      if (d < best) {
        best = d;
        best_ay = ay;
        best_band = b;
      }
    } else {
      ++r.bands_clear;
      clear_min = std::min(clear_min, d);
    }
  }
  if (r.bands_foot > 0) {
    r.foot = true;
    r.range_m = best;
    r.foot_ay = best_ay;
    r.foot_band = best_band;
  } else if (r.bands_clear > 0) {
    r.range_m = clear_min;
  }
  if (r.bands_clear > 0) r.clear_to_m = clear_min;
  return r;
}

// What the camera says straight ahead of the body for one frame the camera layer dealt with: the explorer's input when it has no range sensor
// (slam_range_sensor = none). Made by the Mapper (mapper.hpp camera_range()) on rs-map, read by the explorer on the same thread.
struct CameraRangeIn {
  std::uint64_t seq = 0;        // frames dealt with so far (0: none yet); it changes with every frame, answered or not
  std::int64_t t_ns = 0;        // the frame's time
  bool answered = false;        // the follower followed the frame and bands fell in the corridor
  bool foot = false;            // a foot in the corridor: range_m is the nearest, from the lens along the heading
  double range_m = 0;           // from the lens (the foot's, or with no foot the shortest followed distance of the clear bands)
  double clear_to_m = 0;        // how far the clear bands in the corridor were followed (0: none)
  int bands_foot = 0, bands_clear = 0;
  bool at_bottom = false;       // the nearest foot is in the picture's bottom row: something at or inside the blind strip
  double foot_bearing_rad = 0;  // the nearest foot's bearing from the lens, from the body's heading (to the left): atan2(its lateral place, range_m)
  int foot_band = -1;           // the image band it is in (-1: none)
  int foot_soft_bands = 0;      // of bands_foot: those the floor model v2 calls "unknown, floor-like" (FloorColumns::soft); 0 under v1
  int foot_tex_bands = 0;      // of bands_foot: those with textured ground above the foot (a carpet beyond a line; not paint)
  int foot_up_bands = 0;      // of bands_foot: those with vertical structure above the foot (FloorConfig::up_t), for the creeping probe's test
  bool seam = false;           // the corridor's clear bands end at a seam (floor of another kind beyond: docs/2026-12-10-floor-seam.md), not at an obstacle
  double seam_m = 0;            // the nearest seam's distance from the lens along the heading (0: none)
  double pan_rad = 0;           // the head's pan at the frame (State's, after the pan sign)
  const char* status = "";      // "used", or why the frame was not followed ("blur (turning)", "model does not describe the floor", ...)
};

}  // namespace slam
}  // namespace rover

#endif  // ROVER_SLAM_CAMERA_RANGE_HPP
