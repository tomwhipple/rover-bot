// pi/slam/surface_layer.hpp: what the floor under the rover's body was like, and what was just in front
// of it, in two layers of the map's grid (rover-bot#44). Plain functions over pi/vision/grid.hpp: no
// allocation, no clock, no OpenCV, and no library beyond <cmath>, <cstddef>, <cstdint> and the grid.
//
// TWO LAYERS, BOTH A GRID OF SIGNED BYTES IN 5 cm CELLS.
//   surface  how well the wheels grip there: a number from the motor model, quantised into the byte
//            (quantise_gain) and blended a cell at a time into the cells under the body (stamp_surface),
//            so a patch of loose ground is learned over several passes and not decided by one.
//   stuck    the rover got stuck with its front here: every cell in the strip just ahead of the body
//            gets a mark (stamp_stuck), saturating at the top of the byte.
//
// THE BODY IS A RECTANGLE IN THE BODY'S FRAME. x forward from -back_m to +front_m, y to the left from
// -half_width_m to +half_width_m; the pose (x_m, y_m, heading_rad) is in the map's frame, heading
// counter-clockwise from the map's x axis. A cell (cx, cy) has its centre at
// ((cx + 0.5) * cell_m, (cy + 0.5) * cell_m); with dx = centre_x - x_m and dy = centre_y - y_m,
//   bx =  dx * cos(h) + dy * sin(h)
//   by = -dx * sin(h) + dy * cos(h)
// and the cell is under the body when -back_m <= bx <= front_m and -half_width_m <= by <= +half_width_m;
// it is in the front strip of depth depth_m when front_m < bx <= front_m + depth_m and the same by.
// Both are worked out in double precision, with exactly these operations (the per-row products dy * sin
// and dy * cos are hoisted out of the column loop, which gives the same doubles), and only the cells of
// a bounding box of the turned rectangle (one cell wider on every side, against rounding) are visited,
// never the whole grid.
//
// WHAT TileGrid::add DOES TO THESE VALUES. add() saturates a cell at -127 and +127, which is narrower
// than a full signed byte, so a stamp whose target falls outside that range is stored at the boundary
// rather than wrapping (a value of -128 is stored as -127). The blend in stamp_surface stays between
// the cell's old value and the new one, so it never wraps on its own account, and a cell that holds -128
// (only possible through the grid's direct tile access) is brought to -127 or above by the first blend.
//
// WHAT IS REFUSED, AND WHY. A pose or box that is not finite, a negative size, or a pose further than
// 1e9 cells from the origin (a cell index must stay an int), writes nothing and returns 0. So does a
// box whose bounding box is more than 1024 cells (51 m at 5 cm) on a side: no rover body is, and the loop
// over it would not end in useful time. A value of 0 means "no data" in the grid and is never written.
//
// WHAT THE WIRING NEEDS (roverslam does not call this yet): stamp_surface once per odometry update with
// quantise_gain of the motor model's gain; stamp_stuck on a STUCK event. See the pull request.
#ifndef ROVER_SLAM_SURFACE_LAYER_HPP
#define ROVER_SLAM_SURFACE_LAYER_HPP

#include <cmath>
#include <cstddef>
#include <cstdint>

#include "../vision/grid.hpp"

namespace rover {
namespace slam {

// The body's rectangle in the body's frame: x forward from -back_m to +front_m, y to the left from
// -half_width_m to +half_width_m.
struct BodyBox {
  float front_m = 0.12f, back_m = 0.10f;
  float half_width_m = 0.09f;
};

namespace detail {

// A cell index must stay an int, with room for the loops' last step and the margin.
constexpr double kMaxCell = 1e9;
// The most cells a bounding box may span on a side.
constexpr int kMaxSpan = 1024;

// A pose, the turn of the body's frame, and the cells to test.
struct Frame {
  double cell, x, y, ch, sh;
  int cx0, cx1, cy0, cy1;
};

// Whether a pose and a box can be used at all: every number finite, and no size negative.
inline bool usable(const BodyBox& box, double x_m, double y_m, double heading_rad) {
  return std::isfinite(x_m) && std::isfinite(y_m) && std::isfinite(heading_rad) &&
         std::isfinite(box.front_m) && std::isfinite(box.back_m) &&
         std::isfinite(box.half_width_m) && box.front_m >= 0.f && box.back_m >= 0.f &&
         box.half_width_m >= 0.f;
}

// Sets up the frame for the rectangle bx in [x_lo, x_hi], by in [-half, +half], turned by heading_rad
// about (x_m, y_m): its four corners in the map's frame, their extremes, and the cells those fall in,
// one more on every side (the cells are tested against the rectangle itself, so the range only has to
// contain them, and a cell whose centre is within rounding of an edge must not be missed). False when
// the cell size is not usable, a cell would leave 1e9, or the range is wider than kMaxSpan.
inline bool make_frame(const TileGrid& g, double x_m, double y_m, double heading_rad, double x_lo,
                       double x_hi, double half, Frame& f) {
  const double cell = static_cast<double>(g.cell_m());
  if (!(cell > 0.0) || !std::isfinite(cell)) return false;
  f.cell = cell;
  f.x = x_m;
  f.y = y_m;
  f.ch = std::cos(heading_rad);
  f.sh = std::sin(heading_rad);

  double minx = HUGE_VAL, maxx = -HUGE_VAL, miny = HUGE_VAL, maxy = -HUGE_VAL;
  for (int i = 0; i < 2; ++i) {
    const double bx = i == 0 ? x_lo : x_hi;
    for (int j = 0; j < 2; ++j) {
      const double by = j == 0 ? -half : half;
      const double px = x_m + bx * f.ch - by * f.sh;
      const double py = y_m + bx * f.sh + by * f.ch;
      if (px < minx) minx = px;
      if (px > maxx) maxx = px;
      if (py < miny) miny = py;
      if (py > maxy) maxy = py;
    }
  }
  // The comparisons are written so that a NaN or an infinity fails them.
  const double limit = kMaxCell * cell;
  if (!(minx > -limit && maxx < limit && miny > -limit && maxy < limit)) return false;
  f.cx0 = static_cast<int>(std::floor(minx / cell)) - 1;
  f.cx1 = static_cast<int>(std::floor(maxx / cell)) + 1;
  f.cy0 = static_cast<int>(std::floor(miny / cell)) - 1;
  f.cy1 = static_cast<int>(std::floor(maxy / cell)) + 1;
  return f.cx1 - f.cx0 < kMaxSpan && f.cy1 - f.cy0 < kMaxSpan;
}

}  // namespace detail

// A gain as a cell value: linear from lo -> 1 to hi -> 127, clamped to 1..127; 0 (meaning "no data")
// when gain, lo or hi is not finite or hi <= lo. Round to nearest.
inline std::int8_t quantise_gain(float gain, float lo, float hi) {
  if (!std::isfinite(gain) || !std::isfinite(lo) || !std::isfinite(hi)) return 0;
  if (!(hi > lo)) return 0;  // hi <= lo: nothing to interpolate between
  const double t = (static_cast<double>(gain) - static_cast<double>(lo)) /
                   (static_cast<double>(hi) - static_cast<double>(lo));
  double v = 1.0 + t * 126.0;
  if (v < 1.0) v = 1.0;
  if (v > 127.0) v = 127.0;
  return static_cast<std::int8_t>(std::lround(v));
}

// Blends `value` into every cell under the body. A cell holding 0 (no data) takes `value`. Otherwise
// with d = value - old: step = d / (1 << shift) (integer division, toward zero); if step == 0 and
// d != 0, step is +1 or -1 toward the value; the cell becomes old + step. `value` 0 writes nothing
// (returns 0). shift is clamped to 0..6. (A blend from one sign to the other that lands on exactly 0
// leaves a cell that reads as "no data"; the next stamp then takes the value at once. Cell values from
// quantise_gain are never negative, so the layer does not meet this.)
// Returns the number of cells under the body (written or already equal); cells the grid refused (no room
// for another tile) are not counted. Visits only cells in a bounding box of the turned rectangle.
inline int stamp_surface(TileGrid& g, double x_m, double y_m, double heading_rad, const BodyBox& box,
                         std::int8_t value, int shift) {
  if (value == 0) return 0;
  if (!detail::usable(box, x_m, y_m, heading_rad)) return 0;

  const double back = static_cast<double>(box.back_m);
  const double front = static_cast<double>(box.front_m);
  const double half = static_cast<double>(box.half_width_m);
  detail::Frame f;
  if (!detail::make_frame(g, x_m, y_m, heading_rad, -back, front, half, f)) return 0;

  const int sh = shift < 0 ? 0 : (shift > 6 ? 6 : shift);  // clamped to 0..6
  const int n = static_cast<int>(value);  // NOLINT(bugprone-signed-char-misuse): a layer byte, signed on purpose
  int count = 0;
  for (int cy = f.cy0; cy <= f.cy1; ++cy) {
    const double dy = (static_cast<double>(cy) + 0.5) * f.cell - f.y;
    const double dys = dy * f.sh, dyc = dy * f.ch;  // the same doubles as inside the column loop
    for (int cx = f.cx0; cx <= f.cx1; ++cx) {
      const double dx = (static_cast<double>(cx) + 0.5) * f.cell - f.x;
      const double bx = dx * f.ch + dys;
      const double by = -dx * f.sh + dyc;
      if (bx < -back || bx > front) continue;
      if (by < -half || by > half) continue;

      const int old = static_cast<int>(g.get(cx, cy));  // NOLINT(bugprone-signed-char-misuse)
      int target;
      if (old == 0) {
        target = n;  // no data yet: the cell takes the value at once, whatever the shift
      } else {
        const int d = n - old;
        int step = d / (1 << sh);
        if (step == 0 && d != 0) step = d > 0 ? 1 : -1;
        target = old + step;
      }
      // add() saturates at -127 and +127, narrower than a signed byte: a target outside that range is
      // stored at the boundary.
      if (target > 127) target = 127;
      if (target < -127) target = -127;
      // already there: counted, and no call to add() to bump the tile's revision
      if (target == old || g.add(cx, cy, target - old)) ++count;
    }
  }
  return count;
}

// Adds `delta` (> 0) to every cell in the front strip, saturating at 127. Returns the number of cells in
// the strip that the grid accepted. depth_m <= 0 or delta <= 0 writes nothing; so does a depth that is not
// finite.
inline int stamp_stuck(TileGrid& g, double x_m, double y_m, double heading_rad, const BodyBox& box,
                       float depth_m, int delta) {
  // Written so that a NaN depth fails it too.
  if (!(depth_m > 0.f) || !std::isfinite(depth_m) || delta <= 0) return 0;
  if (!detail::usable(box, x_m, y_m, heading_rad)) return 0;
  // A cell moves over at most 254 (-127 to +127), and the grid adds in an int: a delta that would
  // overflow it is the same as 254.
  if (delta > 254) delta = 254;

  const double front = static_cast<double>(box.front_m);
  const double half = static_cast<double>(box.half_width_m);
  const double reach = front + static_cast<double>(depth_m);
  detail::Frame f;
  if (!detail::make_frame(g, x_m, y_m, heading_rad, front, reach, half, f)) return 0;

  int count = 0;
  for (int cy = f.cy0; cy <= f.cy1; ++cy) {
    const double dy = (static_cast<double>(cy) + 0.5) * f.cell - f.y;
    const double dys = dy * f.sh, dyc = dy * f.ch;
    for (int cx = f.cx0; cx <= f.cx1; ++cx) {
      const double dx = (static_cast<double>(cx) + 0.5) * f.cell - f.x;
      const double bx = dx * f.ch + dys;
      const double by = -dx * f.sh + dyc;
      if (bx <= front || bx > reach) continue;
      if (by < -half || by > half) continue;
      if (g.add(cx, cy, delta)) ++count;
    }
  }
  return count;
}

// Takes `amount` (> 0) off every marked cell (value > 0) under the body, to zero at the lowest: a rover that drove over a marked cell
// at speed, with a healthy estimate, shows that the mark is out of date (the board was moved, the carpet was a bad moment). Returns the
// number of cells lowered. Same refusals as stamp_surface.
inline int unstamp_stuck(TileGrid& g, double x_m, double y_m, double heading_rad, const BodyBox& box, int amount) {
  if (amount <= 0) return 0;
  if (!detail::usable(box, x_m, y_m, heading_rad)) return 0;
  const double back = static_cast<double>(box.back_m);
  const double front = static_cast<double>(box.front_m);
  const double half = static_cast<double>(box.half_width_m);
  detail::Frame f;
  if (!detail::make_frame(g, x_m, y_m, heading_rad, -back, front, half, f)) return 0;
  int count = 0;
  for (int cy = f.cy0; cy <= f.cy1; ++cy) {
    const double dy = (static_cast<double>(cy) + 0.5) * f.cell - f.y;
    const double dys = dy * f.sh, dyc = dy * f.ch;
    for (int cx = f.cx0; cx <= f.cx1; ++cx) {
      const double dx = (static_cast<double>(cx) + 0.5) * f.cell - f.x;
      const double bx = dx * f.ch + dys;
      const double by = -dx * f.sh + dyc;
      if (bx < -back || bx > front) continue;
      if (by < -half || by > half) continue;
      const int old = static_cast<int>(g.get(cx, cy));  // NOLINT(bugprone-signed-char-misuse)
      if (old <= 0) continue;
      if (g.add(cx, cy, -(old < amount ? old : amount))) ++count;
    }
  }
  return count;
}

}  // namespace slam
}  // namespace rover

#endif  // ROVER_SLAM_SURFACE_LAYER_HPP
