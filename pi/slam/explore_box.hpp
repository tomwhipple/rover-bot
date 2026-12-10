// pi/slam/explore_box.hpp: the explore box a run gets when the command names none (rover-bot#148).
//
// The configured default box (ExploreConfig::box_*, about 3 m around the map's origin) fitted one room. A run must start with the robot
// inside its box and the rover now maps a house, so with no box asked the run's box is the UNION of
//   - the configured default box,
//   - a margin (slam_explore_box_margin_mm, default 3 m) around the robot's start pose, and
//   - a margin around the known map's extent (the tiles the map holds),
// and no side of it is longer than kMaxSide_m (the wire's own limit for a box a console asks for; it bounds the planner's grid: pi/slam/
// grid_planner.hpp holds a square of max-side / 5 cm cells, 27 bytes a cell). A union longer than that on an axis is cut to a window of
// kMaxSide_m that still holds the robot with its margin, as near the union's middle as that allows. An explicit box is never changed.
#ifndef ROVER_SLAM_EXPLORE_BOX_HPP
#define ROVER_SLAM_EXPLORE_BOX_HPP

#include <algorithm>
#include <cstdio>

#include "../vision/grid.hpp"

namespace rover {
namespace slam {

struct BoxRect {
  double x0 = -3, y0 = -3, x1 = 3, y1 = 3;  // metres in the map frame
  bool contains(double x, double y) const { return x >= x0 && x <= x1 && y >= y0 && y <= y1; }
};

constexpr double kExploreBoxMaxSide_m = 40.0;

// One axis of the default box: the union of [lo, hi] (the configured default), [p - m, p + m] and the map's [map_lo, map_hi] widened by m
// (when it has one), cut to at most `cap` and still holding [p - m, p + m] (or p itself, when the cap is smaller than 2 m).
inline void default_axis(double lo, double hi, double p, double m, bool have_map, double map_lo, double map_hi, double cap, double* out_lo,
                         double* out_hi) {
  double a = std::min(lo, p - m), b = std::max(hi, p + m);
  if (have_map) {
    a = std::min(a, map_lo - m);
    b = std::max(b, map_hi + m);
  }
  if (b - a > cap) {
    const double keep = std::min(m, cap / 2);  // what must stay around the robot
    double w0 = (a + b) / 2 - cap / 2;
    w0 = std::min(w0, p - keep);        // the window's start is no later than the robot's margin's
    w0 = std::max(w0, p + keep - cap);  // ... and its end no earlier
    a = w0;
    b = w0 + cap;
  }
  *out_lo = a;
  *out_hi = b;
}

// The default box for a start at (px, py): `base` is the configured default. `grid` is the map (null: none known); its extent is that of the
// tiles it holds (64 cells each), which adds up to a tile of slack on each side.
inline BoxRect default_explore_box(const BoxRect& base, double px, double py, double margin_m, const TileGrid* grid) {
  bool have_map = false;
  double mx0 = 0, my0 = 0, mx1 = 0, my1 = 0;
  if (grid != nullptr && grid->tiles() > 0) {
    int tx0 = 0, ty0 = 0, tx1 = 0, ty1 = 0;
    bool first = true;
    grid->for_each_tile([&](int tx, int ty, const std::int8_t*) {
      if (first) {
        tx0 = tx1 = tx;
        ty0 = ty1 = ty;
        first = false;
      }
      tx0 = std::min(tx0, tx);
      tx1 = std::max(tx1, tx);
      ty0 = std::min(ty0, ty);
      ty1 = std::max(ty1, ty);
    });
    const double side = TileGrid::kTileSide * static_cast<double>(grid->cell_m());
    mx0 = tx0 * side;
    my0 = ty0 * side;
    mx1 = (tx1 + 1) * side;
    my1 = (ty1 + 1) * side;
    have_map = true;
  }
  BoxRect out;
  default_axis(base.x0, base.x1, px, margin_m, have_map, mx0, mx1, kExploreBoxMaxSide_m, &out.x0, &out.x1);
  default_axis(base.y0, base.y1, py, margin_m, have_map, my0, my1, kExploreBoxMaxSide_m, &out.y0, &out.y1);
  return out;
}

// "the robot is at (x, y), outside the explore box (x0 y0 x1 y1): clear the box or give one that contains it" (in `cap` bytes at most).
// The text is the same words always; the numbers lose decimals (the pose's, then the box's) until all of it fits `cap` (the wire's 120).
inline void box_refusal_text(char* out, std::size_t cap, double px, double py, const BoxRect& b) {
  for (int pass = 0; pass < 3; ++pass) {
    const int pd = pass == 0 ? 1 : 0;           // decimals of the pose
    const int bs = pass == 2 ? 3 : 4;           // significant digits of the box's sides
    const int n = std::snprintf(out, cap, "the robot is at (%.*f, %.*f), outside the explore box (%.*g %.*g %.*g %.*g): clear the box or give one that contains it",
                                pd, px, pd, py, bs, b.x0, bs, b.y0, bs, b.x1, bs, b.y1);
    if (n >= 0 && static_cast<std::size_t>(n) < cap) return;
  }
}

}  // namespace slam
}  // namespace rover

#endif  // ROVER_SLAM_EXPLORE_BOX_HPP
