// pi/slam/view_gain.hpp: how much unknown floor a look from a place would show, over the occupancy grid
// (pi/vision/grid.hpp). The explorer drives to frontiers (pi/slam/frontier.hpp) and ranks them by
// distance alone; this unit answers, for a place the rover could stand at and a direction it could look,
// how many cells of the map it has not seen yet a look from there would cover, so that a frontier that
// opens onto a room can be told from a sliver beside a box. It reads the grid and nothing else.
//
// The rule, exactly: a cell's value is v = grid.get(cx, cy). It is UNKNOWN when
// -known_min < v < known_min, OCCUPIED when v >= occ_min (known_min 5 and occ_min 20 by default), and
// anything else is seen floor or weakly seen, which neither counts nor blocks. A view is
// (x_m, y_m, heading_rad, half_angle_rad, range_m), a wedge from the point with half_angle_rad to each
// side of the heading (angles as in the map: counter-clockwise positive, 0 along +x); a half angle of pi
// or more is the whole circle. Its rays are n_rays of them, ray k (0-based) at
// a_k = heading - half + (k + 0.5) * (2 * half / n_rays), each sampled at the distances
// s_j = j * step for j = 1, 2, ... while s_j <= range_m + 1e-6, with step = step_cells * cell_m. The
// sample point is (x_m + s_j cos a_k, y_m + s_j sin a_k), in double precision, and its cell is
// (grid.cell_of(float(px)), grid.cell_of(float(py))). For each sample, in order: a sample in the cell of
// the view point itself is skipped; a sample whose cell is OCCUPIED ends the ray there, counts as one
// blocked ray and the cell is not counted; a sample whose cell is UNKNOWN is counted once, the first
// time any ray reaches it. The result is the count of those cells, its area in square metres, the number
// of rays and the number of blocked ones.
//
// The marks are one byte per cell of a square around the view point, indexed by the cell's offset from
// the view point's cell, and they are cleared at the start of every estimate() — the whole square, which
// is cheap and cannot miss a mark. They are allocated in the constructor; estimate() allocates nothing,
// throws nothing and uses no std::function. Tested in test_view_gain.cpp.
#ifndef ROVER_SLAM_VIEW_GAIN_HPP
#define ROVER_SLAM_VIEW_GAIN_HPP

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <memory>

#include "../vision/grid.hpp"

namespace rover {
namespace slam {

// What counts as unknown, as occupied and how finely a view is sampled.
struct ViewGainParams {
  int known_min = 5;  // a cell under this in absolute value has not been seen
  int occ_min = 20;   // a cell at or above this is occupied, and ends a ray
  int n_rays = 72;    // rays per view
  float step_cells = 0.5f;  // the sample spacing, in cells
};

// What one view is worth: how many unseen cells a look from it would cover, that area in square metres,
// how many rays were sent and how many of them ran into something.
struct ViewGain {
  int unknown_cells = 0;
  float unknown_m2 = 0.f;
  int rays = 0;
  int rays_blocked = 0;
};

// The view-gain estimator. Built for a grid of cell_m cells and views of up to max_range_m metres; the
// marks for that are there before the first estimate(), and no estimate() allocates.
class ViewGainEstimator {
 public:
  // Allocates the marks for views of up to max_range_m on a grid of cell_m cells: a square of side
  // 2 * ceil(max_range_m / cell_m) + 3 cells, one byte each, offset 0 in its middle. Nothing is
  // allocated afterwards.
  ViewGainEstimator(float cell_m, float max_range_m, ViewGainParams p = {})
      : cell_m_(cell_m), max_range_m_(max_range_m), p_(p) {
    // The square reaches half_ cells from the view point's cell in every direction, so its side is
    // 2 * half_ + 1 = 2 * ceil(max_range_m / cell_m) + 3 cells. A cell_m or a max_range_m that is not a
    // usable length says nothing about that size, and leaves the square at its smallest (2 * 1 + 1 = 3
    // cells); every view of such an estimator is then clipped by the offset check below.
    int half = 1;
    if (std::isfinite(cell_m_) && cell_m_ > 0.f && std::isfinite(max_range_m_) && max_range_m_ > 0.f) {
      const double r = static_cast<double>(max_range_m_) / static_cast<double>(cell_m_);
      if (r < kMaxHalfCells) half = static_cast<int>(std::ceil(r)) + 1;
    }
    half_ = half;
    side_ = 2 * half_ + 1;
    params_ok_ = p_.n_rays >= 1 && std::isfinite(p_.step_cells) && p_.step_cells > 0.f &&
                 p_.known_min >= 1 && p_.occ_min > p_.known_min;
    marks_.reset(new std::uint8_t[static_cast<std::size_t>(side_) * static_cast<std::size_t>(side_)]);
  }

  ViewGainEstimator(const ViewGainEstimator&) = delete;
  ViewGainEstimator& operator=(const ViewGainEstimator&) = delete;

  // What a look from a view covers, into *out. False, and *out untouched, when out is null; when any of
  // x_m, y_m, heading_rad, half_angle_rad or range_m is not finite; when range_m is not positive or is
  // over the constructor's maximum; when half_angle_rad is not positive; when the grid is of another
  // cell size (by more than 1e-6); or when the parameters are unusable.
  bool estimate(const TileGrid& grid, float x_m, float y_m, float heading_rad, float half_angle_rad,
                float range_m, ViewGain* out) {
    if (out == nullptr) return false;
    if (!std::isfinite(x_m) || !std::isfinite(y_m) || !std::isfinite(heading_rad) ||
        !std::isfinite(half_angle_rad) || !std::isfinite(range_m))
      return false;
    if (!(range_m > 0.f) || range_m > max_range_m_) return false;
    if (!(half_angle_rad > 0.f)) return false;
    const double cell = static_cast<double>(cell_m_);
    if (std::fabs(static_cast<double>(grid.cell_m()) - cell) > 1e-6) return false;
    if (!params_ok_) return false;

    const int n_rays = p_.n_rays;
    // A half angle of pi or more is the whole circle: the rays then run the full turn from here.
    const double half = half_angle_rad >= kPi ? kPi : static_cast<double>(half_angle_rad);
    const double step = static_cast<double>(p_.step_cells) * cell;
    const double limit = static_cast<double>(range_m) + 1e-6;
    long long samples = static_cast<long long>(std::floor(limit / step));
    if (!(samples > 0)) samples = 0;

    std::memset(marks_.get(), 0,
                static_cast<std::size_t>(side_) * static_cast<std::size_t>(side_));

    const int scx = grid.cell_of(x_m), scy = grid.cell_of(y_m);
    const double a0 = static_cast<double>(heading_rad) - half;
    const double da = (2.0 * half) / n_rays;
    int unknown = 0, blocked = 0;
    for (int k = 0; k < n_rays; ++k) {
      const double a = a0 + (static_cast<double>(k) + 0.5) * da;
      const double c = std::cos(a), s = std::sin(a);
      bool ended = false;
      for (long long j = 1; j <= samples; ++j) {
        const double d = static_cast<double>(j) * step;
        const int cx = grid.cell_of(static_cast<float>(x_m + d * c));
        const int cy = grid.cell_of(static_cast<float>(y_m + d * s));
        if (cx == scx && cy == scy) continue;  // the view point's own cell
        const int dx = cx - scx, dy = cy - scy;
        // A sample further than the square cannot be, by the size above; it is skipped rather than read.
        if (dx < -half_ || dx > half_ || dy < -half_ || dy > half_) continue;
        const int v = grid.get(cx, cy) + 0;  // an int expression: the log-odds are a signed byte, not a character
        if (v >= p_.occ_min) {  // the ray ends here, and the cell is not counted
          ++blocked;
          ended = true;
          break;
        }
        if (v < p_.known_min && v > -p_.known_min) {
          std::uint8_t& m = marks_[static_cast<std::size_t>(dx + half_) * static_cast<std::size_t>(side_) +
                                   static_cast<std::size_t>(dy + half_)];
          if (m == 0) {
            m = 1;
            ++unknown;
          }
        }
      }
      if (ended) continue;  // this ray is done; the rest of its samples were never read
    }

    out->unknown_cells = unknown;
    out->unknown_m2 = static_cast<float>(static_cast<double>(unknown) * cell * cell);
    out->rays = n_rays;
    out->rays_blocked = blocked;
    return true;
  }

  // The parameters this estimator samples with.
  const ViewGainParams& params() const { return p_; }

 private:
  static constexpr double kPi = 3.14159265358979323846;
  // A square wider than this many cells to a side is not built (the range or the cell size is nonsense);
  // the marks are then the smallest square and every sample outside it is skipped.
  static constexpr double kMaxHalfCells = 2000.;  // 100 m of 5 cm cells: a 16 MB square at the very most

  float cell_m_;
  float max_range_m_;
  ViewGainParams p_;
  int half_ = 1;   // the square's half-width in cells, offset 0 in its middle
  int side_ = 3;   // its side in cells
  bool params_ok_ = false;
  std::unique_ptr<std::uint8_t[]> marks_;  // one byte per cell of the square, rows of side_
};

}  // namespace slam
}  // namespace rover

#endif  // ROVER_SLAM_VIEW_GAIN_HPP