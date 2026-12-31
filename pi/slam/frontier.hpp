// pi/slam/frontier.hpp: the rover's frontiers — the free floor it has seen next to the floor it has
// not — found over the occupancy grid (pi/vision/grid.hpp). The explorer drives to one (docs/slam.md
// "Exploring"): a frontier is a run of free cells joined by 8-neighbour steps, so a doorway seen from
// one side is a single frontier and not two halves of it.
//
// The search covers a rectangle of cells the caller names, read straight from the grid: a cell is a
// frontier cell when it is free and one of its four edge neighbours is unknown, and neighbours outside
// the rectangle still count for that test. Each frontier is filled by an explicit queue, so a 64 x 64
// flood fill never touches the call stack. The grid is read once per cell of the rectangle (one pass,
// a row at a time) and the fill works on the marks that pass leaves. The marks, the queue, three rows
// of cells and the output are allocated in the constructor; find() allocates nothing, throws nothing and uses no std::function. Tested in
// test_frontier.cpp.
#ifndef ROVER_SLAM_FRONTIER_HPP
#define ROVER_SLAM_FRONTIER_HPP

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <memory>

#include "../vision/grid.hpp"

namespace rover {
namespace slam {

// A rectangle of cells, both ends included. min_cx > max_cx or min_cy > max_cy is empty.
struct CellRect {
  int min_cx = 0;
  int max_cx = -1;
  int min_cy = 0;
  int max_cy = -1;

  bool empty() const { return max_cx < min_cx || max_cy < min_cy; }
  // 64-bit: a rectangle may span the whole range of int, and its width must not wrap.
  std::int64_t width() const {
    return empty() ? 0 : static_cast<std::int64_t>(max_cx) - min_cx + 1;
  }
  std::int64_t height() const {
    return empty() ? 0 : static_cast<std::int64_t>(max_cy) - min_cy + 1;
  }
};

// A sector of the plane, metres in the grid's frame: the points within r of (x, y) and within half_angle (radians, at
// most pi: a half_angle of pi or more is the whole disc) of the direction heading. What the explorer has looked at.
struct Wedge {
  float x = 0, y = 0, r = 0;
  float heading = 0;
  float half_angle = 3.2f;
  bool by_lost = false;  // the explorer's own (the search does not look at it): given up because VISION_LOST stopped its legs, until the rover is elsewhere
};

// Whether the centre of a cell is in a wedge: its distance at most r, its bearing within half_angle of the heading.
inline bool wedge_has(const Wedge& w, double px, double py) {
  const double dx = px - w.x, dy = py - w.y;
  const double d2 = dx * dx + dy * dy;
  if (d2 > static_cast<double>(w.r) * w.r) return false;
  if (w.half_angle >= 3.14159265358979) return true;
  if (d2 == 0) return true;
  const double c = std::cos(static_cast<double>(w.heading)), s = std::sin(static_cast<double>(w.heading));
  const double along = dx * c + dy * s, across = -dx * s + dy * c;
  return std::fabs(std::atan2(across, along)) <= static_cast<double>(w.half_angle);
}

// What counts as free, as unseen and as worth reporting, for one search.
struct FrontierParams {
  int free_max = -20;  // a cell at or below this log-odds is free floor
  int known_min = 5;   // a cell under this in absolute value has not been seen
  int min_cells = 3;   // a frontier of fewer cells is dropped and counted
};

// One frontier, as reported: how many cells it has, where its middle is, how wide it is, and the cell
// of it nearest that middle (where to drive first).
struct Frontier {
  std::int32_t cells = 0;
  float x_m = 0.f;  // the centroid, the mean of the cell centres: a cell c is at (c + 0.5) * cell_m
  float y_m = 0.f;
  int min_cx = 0;  // the bounding box, in cells
  int max_cx = 0;
  int min_cy = 0;
  int max_cy = 0;
  int near_cx = 0;  // the frontier cell nearest the centroid
  int near_cy = 0;
};

// The order frontiers are reported in: the most cells first, then the smallest bounding-box min_cy,
// then the smallest min_cx. Frontiers that differ in none of those are equally good; either may come
// first.
inline bool frontier_before(const Frontier& a, const Frontier& b) {
  if (a.cells != b.cells) return a.cells > b.cells;
  if (a.min_cy != b.min_cy) return a.min_cy < b.min_cy;
  return a.min_cx < b.min_cx;
}

// The frontier finder. Built for the largest rectangle it will be asked about (max_w by max_h cells)
// and the largest number of frontiers it will report; every byte it needs is there before the first
// find(), and a rectangle larger than the maximum is refused rather than trimmed.
class FrontierFinder {
 public:
  FrontierFinder(std::size_t max_w, std::size_t max_h, std::size_t max_frontiers)
      : max_w_(max_w), max_h_(max_h), max_frontiers_(max_frontiers) {
    // Cells are numbered in 32 bits, so a rectangle of more than INT32_MAX cells (2 GB of marks) is
    // trimmed to that; a side of 0 asks for nothing, but the arrays still exist.
    constexpr std::size_t kMaxCells = 0x7fffffff;
    if (max_w_ > kMaxCells) max_w_ = kMaxCells;
    if (max_w_ != 0 && max_h_ > kMaxCells / max_w_) max_h_ = kMaxCells / max_w_;
    std::size_t n = 1;
    if (max_w_ != 0 && max_h_ != 0) n = max_w_ * max_h_;
    marks_.reset(new std::uint8_t[n]);
    queue_.reset(new std::int32_t[n]);
    rows_.reset(new std::int8_t[3 * (max_w_ + 2)]);
    out_.reset(new Frontier[max_frontiers_ == 0 ? 1 : max_frontiers_]);
  }

  FrontierFinder(const FrontierFinder&) = delete;
  FrontierFinder& operator=(const FrontierFinder&) = delete;

  // The frontiers in the rectangle, largest first, and how many were written. -1 when the rectangle is
  // larger than the finder was built for, which leaves the previous results as they were. An empty
  // rectangle writes nothing (0).
  // `skip`, n_skip: wedges whose cells are not frontier cells (the explorer's "already looked at from here": a
  // cell whose centre lies in one is left out, whatever its neighbours; a frontier is then what is left, which may
  // split it). None by default.
  int find(const TileGrid& grid, CellRect rect, FrontierParams params = FrontierParams(), const Wedge* skip = nullptr,
           std::size_t n_skip = 0) {
    // The sizes are 64-bit: a rectangle spanning the range of int must be refused, not wrapped.
    const std::int64_t w64 = rect.width(), h64 = rect.height();
    if (!rect.empty() && (static_cast<std::uint64_t>(w64) > max_w_ || static_cast<std::uint64_t>(h64) > max_h_))
      return -1;
    n_ = 0;
    dropped_small_ = 0;
    dropped_overflow_ = 0;
    if (rect.empty()) return 0;
    const int w = static_cast<int>(w64), h = static_cast<int>(h64);

    const int free_max = params.free_max, known_min = params.known_min, min_cells = params.min_cells;
    const double cell_m = static_cast<double>(grid.cell_m());
    mark_frontier_cells(grid, rect, w, h, free_max, known_min);
    for (std::size_t k = 0; k < n_skip; ++k) unmark_wedge(skip[k], rect, w, cell_m);

    for (int cy = rect.min_cy; cy <= rect.max_cy; ++cy) {
      for (int cx = rect.min_cx; cx <= rect.max_cx; ++cx) {
        const std::int32_t here = cell_index(cx, cy, rect, w);
        if (marks_[here] != kFrontierCell) continue;

        // The flood fill: the queue holds this frontier's cells, in the order they were found, and each
        // is marked as it joins so that none is queued twice. The queue is the frontier's own list of
        // cells once the fill is done, which is what the nearest cell is picked from. The fill reads
        // only the marks: the grid was read once per cell, above.
        std::int32_t head = 0, qn = 0;
        marks_[here] = kQueued;
        queue_[qn++] = here;
        std::int64_t sum_x = 0, sum_y = 0;
        int min_x = cx, max_x = cx, min_y = cy, max_y = cy;
        while (head < qn) {
          const std::int32_t c = queue_[head++];
          const int x = rect.min_cx + c % w, y = rect.min_cy + c / w;
          sum_x += x;
          sum_y += y;
          if (x < min_x) min_x = x;
          if (x > max_x) max_x = x;
          if (y < min_y) min_y = y;
          if (y > max_y) max_y = y;
          for (int k = 0; k < 8; ++k) {
            const int nx = x + kDx[k], ny = y + kDy[k];
            if (nx < rect.min_cx || nx > rect.max_cx || ny < rect.min_cy || ny > rect.max_cy) continue;
            const std::int32_t nb = cell_index(nx, ny, rect, w);
            if (marks_[nb] != kFrontierCell) continue;
            marks_[nb] = kQueued;
            queue_[qn++] = nb;
          }
        }

        if (qn < min_cells) {
          ++dropped_small_;
          continue;
        }
        Frontier f;
        f.cells = qn;
        f.x_m = static_cast<float>((static_cast<double>(sum_x) / qn + 0.5) * cell_m);
        f.y_m = static_cast<float>((static_cast<double>(sum_y) / qn + 0.5) * cell_m);
        f.min_cx = min_x;
        f.max_cx = max_x;
        f.min_cy = min_y;
        f.max_cy = max_y;
        nearest_cell(queue_.get(), qn, sum_x, sum_y, rect, w, &f);
        keep(f);
      }
    }
    return static_cast<int>(n_);
  }

  // The frontiers written by the last find(), in the order above.
  std::size_t found() const { return n_; }
  const Frontier& at(std::size_t k) const { return out_[k]; }
  const Frontier* begin() const { return out_.get(); }
  const Frontier* end() const { return &out_[0] + n_; }

  // Frontiers dropped for having fewer than min_cells cells, and frontiers left out because
  // max_frontiers were already reported.
  std::uint64_t dropped_small() const { return dropped_small_; }
  std::uint64_t dropped_overflow() const { return dropped_overflow_; }

 private:
  // The eight neighbours, edges and corners: +x, +y, -x, -y and the four diagonals between them.
  static constexpr int kDx[8] = {1, 0, -1, 0, 1, 1, -1, -1};
  static constexpr int kDy[8] = {0, 1, 0, -1, 1, -1, 1, -1};

  // A cell's place in the rectangle's own numbering: rows of w, starting at the rectangle's corner.
  static std::int32_t cell_index(int cx, int cy, CellRect rect, int w) {
    return static_cast<std::int32_t>((cy - rect.min_cy) * w + (cx - rect.min_cx));
  }

  // Clears the marks of the cells whose centres are in a wedge (only the cells of its bounding box are visited).
  void unmark_wedge(const Wedge& wd, CellRect rect, int w, double cell_m) {
    if (!(wd.r > 0)) return;
    const double r = wd.r;
    const auto lo = [&](double v) { return static_cast<int>(std::floor((v - r) / cell_m)); };
    const auto hi = [&](double v) { return static_cast<int>(std::floor((v + r) / cell_m)); };
    const int x0 = std::max(rect.min_cx, lo(wd.x)), x1 = std::min(rect.max_cx, hi(wd.x));
    const int y0 = std::max(rect.min_cy, lo(wd.y)), y1 = std::min(rect.max_cy, hi(wd.y));
    for (int cy = y0; cy <= y1; ++cy) {
      for (int cx = x0; cx <= x1; ++cx) {
        if (wedge_has(wd, (cx + 0.5) * cell_m, (cy + 0.5) * cell_m)) marks_[cell_index(cx, cy, rect, w)] = kNotFrontier;
      }
    }
  }

  // Whether a cell has not been seen: its log-odds is under known_min in absolute value, which a cell
  // of a tile that does not exist is (it reads 0).
  static bool is_unknown(int v, int known_min) { return v < known_min && v > -known_min; }

  // The cell values of one row of the grid, x from x0 for n cells, into out.
  static void load_row(const TileGrid& grid, int x0, int n, int y, std::int8_t* out) {
    for (int i = 0; i < n; ++i) out[i] = grid.get(x0 + i, y);
  }

  // Marks every frontier cell of the rectangle (kFrontierCell) and every other cell (kNotFrontier): a
  // cell is a frontier cell when it is free and one of its four edge neighbours is unknown, whether
  // that neighbour is inside the rectangle or not. The grid is read once per cell, a row at a time
  // (the rows above, at and below the one being marked are kept, one cell wider at each end); the
  // flood fill then needs the grid no more. Cells at the very ends of the range of int are not
  // supported (their neighbours would wrap).
  void mark_frontier_cells(const TileGrid& grid, CellRect rect, int w, int h, int free_max,
                           int known_min) {
    const std::size_t stride = static_cast<std::size_t>(w) + 2;
    std::int8_t* above = rows_.get();
    std::int8_t* here = above + stride;
    std::int8_t* below = here + stride;
    load_row(grid, rect.min_cx - 1, w + 2, rect.min_cy - 1, above);
    load_row(grid, rect.min_cx - 1, w + 2, rect.min_cy, here);
    for (int j = 0; j < h; ++j) {
      load_row(grid, rect.min_cx - 1, w + 2, rect.min_cy + j + 1, below);
      std::uint8_t* m = &marks_[static_cast<std::size_t>(j) * static_cast<std::size_t>(w)];
      for (int i = 0; i < w; ++i) {
        const int v = here[i + 1] + 0;  // an int expression: the log-odds are a signed byte, not a character
        const bool frontier = v <= free_max && (is_unknown(here[i], known_min) ||
                                                is_unknown(here[i + 2], known_min) ||
                                                is_unknown(above[i + 1], known_min) ||
                                                is_unknown(below[i + 1], known_min));
        m[i] = frontier ? kFrontierCell : kNotFrontier;
      }
      std::int8_t* t = above;  // the three rows turn over: here becomes above, below becomes here
      above = here;
      here = below;
      below = t;
    }
  }

  // The cell of a frontier nearest its centroid, by squared distance in cells (the cell size scales
  // every distance alike, so the answer does not depend on it), ties to the smallest cy and then the
  // smallest cx. sum_x and sum_y are the frontier's cell coordinates added up; cells holds them in
  // order.
  static void nearest_cell(const std::int32_t* cells, std::int32_t qn, std::int64_t sum_x,
                           std::int64_t sum_y, CellRect rect, int w, Frontier* f) {
    // Distances are compared exactly, in integers: the centroid is (sum_x / qn, sum_y / qn), so the
    // squared distance times qn squared is (qn x - sum_x)^2 + (qn y - sum_y)^2. In floating point two
    // cells that tie on paper can differ in the last bit and the tie rule never applies. (128 bits: for
    // a big rectangle the squares do not fit in 64.)
    using Wide = __int128;
    Wide best2 = -1;
    for (std::int32_t k = 0; k < qn; ++k) {
      const std::int32_t c = cells[k];
      const int x = rect.min_cx + c % w, y = rect.min_cy + c / w;
      const Wide dx = static_cast<Wide>(qn) * x - sum_x, dy = static_cast<Wide>(qn) * y - sum_y;
      const Wide d2 = dx * dx + dy * dy;
      if (best2 < 0 || d2 < best2 ||
          (d2 == best2 && (y < f->near_cy || (y == f->near_cy && x < f->near_cx)))) {
        best2 = d2;
        f->near_cx = x;
        f->near_cy = y;
      }
    }
  }

  // Adds a frontier to the output, which holds the best max_frontiers_ of them in order; the one that
  // falls off the end, and every frontier once the output is full and this one is no better, is counted
  // in dropped_overflow_.
  void keep(const Frontier& f) {
    if (max_frontiers_ == 0) {
      ++dropped_overflow_;
      return;
    }
    std::size_t k = 0;
    while (k < n_ && !frontier_before(f, out_[k])) ++k;
    if (n_ < max_frontiers_) {
      for (std::size_t j = n_; j > k; --j) out_[j] = out_[j - 1];
      ++n_;
    } else {
      if (!frontier_before(f, out_[max_frontiers_ - 1])) {
        ++dropped_overflow_;
        return;
      }
      for (std::size_t j = n_ - 1; j > k; --j) out_[j] = out_[j - 1];
      ++dropped_overflow_;  // the worst one, which fell off the end
    }
    out_[k] = f;
  }

  std::size_t max_w_, max_h_, max_frontiers_;
  // What a cell of the rectangle is, in marks_: not a frontier cell, a frontier cell not yet reached by
  // a fill, or one that is (or was) in the queue.
  static constexpr std::uint8_t kNotFrontier = 0;
  static constexpr std::uint8_t kFrontierCell = 1;
  static constexpr std::uint8_t kQueued = 2;

  std::unique_ptr<std::uint8_t[]> marks_;  // one byte per cell of the rectangle, rows of w
  std::unique_ptr<std::int8_t[]> rows_;    // three rows of the grid, max_w + 2 cells each
  std::unique_ptr<std::int32_t[]> queue_;   // one frontier's cells, in the order they were found
  std::unique_ptr<Frontier[]> out_;
  std::size_t n_ = 0;
  std::uint64_t dropped_small_ = 0;
  std::uint64_t dropped_overflow_ = 0;
};

}  // namespace slam
}  // namespace rover

#endif  // ROVER_SLAM_FRONTIER_HPP