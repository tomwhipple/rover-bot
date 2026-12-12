// pi/slam/grid_planner.hpp: where the explorer goes next, planned over the occupancy grid (pi/vision/grid.hpp):
// the cheapest path from the rover to a spot from which a frontier (frontier.hpp) can be looked at, for a body
// of a stated radius, and the first leg of it. Plain C++: every array is allocated in the constructor for the
// largest rectangle the planner will be asked about; plan() and leg() allocate nothing, throw nothing and read
// no clock. Tested against a brute-force reference on random grids (test_planner_accept.cpp) and by
// test_planner.cpp.
//
// THE RULES (docs/slam.md "Exploring"; every number is a PlanParams field, the defaults are the rover's):
//   occupied    a cell at or above occupied_min (8) log-odds, or inside a no-go capsule the caller gives (what a
//               STUCK marked: the sonar cannot see it)
//   free        a cell at or below free_max (-8): the only cells the rover drives through (an unknown cell, and one
//               the map is not sure of, is not driven through)
//   kept clear  a driven cell is more than body_radius + margin (0.10 + 0.08 m) from the centre of every
//               occupied cell, and no unknown cell lies within unknown_near (0.10 m, the body's footprint) of it;
//               cells outside the rectangle count as unknown
//   off limits  a driven cell is no nearer than body_radius + margin to an off-limits rectangle either (off_limits.hpp: the ones
//               the operator fenced before the run, set_off_limits: the rectangle grown by that clearance); a frontier whose cell
//               nearest its middle and whose middle lie in it is not gone for (it counts as unreachable), one whose middle is outside
//               it is gone for from a cell outside it, and no leg's straight line enters it
//   preferred   a cell within a further soft_extra (0.10 m) of an occupied cell costs soft_penalty (12) more
//   under it    the floor within self_free (0.15 m) of the rover is free, unless occupied: it is standing there
//   a way out   the rover may start inside the cleared distance of an occupied cell (it was put down there, or
//               it backed away from a STUCK): a step may go to a free cell outside the body's own radius of any
//               occupied cell, whatever its clearance, as long as it is farther from the occupied cells than the
//               cell it leaves (distances to the occupied cells count up to the preferred ring, and no further).
//               The same from inside the clearance of an off-limits rectangle (the operator fenced the spot the rover stands
//               on): a step may go to a free cell outside the body's own radius of any occupied cell that is nearer to leaving
//               that clearance (fewer steps to a cell outside it) than the cell it leaves; from outside, no step goes back in
//   steps      the eight neighbours, 10 a straight step and 14 a diagonal one; a diagonal step does not pass
//               between two occupied cells' corners (neither of its two side cells is occupied)
//   where to    a frontier is looked at from a reachable cell within approach_max (0.60 m) of the frontier's cell
//               nearest its centroid; the planner takes the frontier and the cell with the least
//               path cost + approach_weight (14) per cell of distance from the frontier cell (the distance in tenths
//               of a cell, rounded, times the weight, over 10, whole numbers), ties to the larger
//               frontier and then the smaller cell; frontier cells inside a `looked` wedge (the sector a station
//               swept, frontier.hpp Wedge) are not frontier cells
//   a leg       the furthest cell of the path, within leg_max metres of the rover, that the rover can drive to in a
//               straight line over cells that are all driven-through cells
#ifndef ROVER_SLAM_GRID_PLANNER_HPP
#define ROVER_SLAM_GRID_PLANNER_HPP

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <memory>

#include "../vision/grid.hpp"
#include "frontier.hpp"
#include "off_limits.hpp"

namespace rover {
namespace slam {

struct PlanParams {
  int occupied_min = 8;
  int free_max = -8;
  int known_min = 8;            // |log-odds| under this is unknown: the mapper's own free_at, so no halo of "uncertain"
                                // cells hides the edge of what has been seen from the frontier finder
  int frontier_free_max = -8;   // a frontier cell is free floor at or below this (the mapper's free_at)
  int min_frontier_cells = 4;
  double body_radius_m = 0.10;
  double margin_m = 0.08;
  // The clearance kept from an operator's off-limits rectangle is body_radius_m + off_margin_m, whatever margin_m is: a fence is not a gap to
  // squeeze through (rover-bot#123, docs/2026-12-09-close-approach.md: margin_m is 0.025 on the camera-only rover, a fence keeps 0.08).
  double off_margin_m = 0.08;
  double soft_extra_m = 0.10;
  double unknown_near_m = 0.10;
  // A rover that stands on unknown floor (the start cell's log-odds are under known_min in size: the home triangle, which the camera does not call floor) has
  // the unknown cells within this of it as free (it is standing on that patch, and a patch cannot be a wall round the cell it is on): 2026-12-12, an Explore
  // begun on the triangle found 29 frontiers and a way to one, because every cell it could step to was "near an unknown cell". Occupied cells stay occupied.
  // 0: off.
  double start_unknown_m = 0.40;
  double patch_x = 0, patch_y = 0, patch_near_m = 0.35;  // ... and only when the rover stands within patch_near_m of (patch_x, patch_y), the home triangle (the explorer sets it)
  int start_unknown_known_cells = 400; // ... and only when the map has this many free cells (1 m2) outside that patch: a start on a fresh, empty map is not it
  double self_free_m = 0.15;    //the floor within this of the rover is free (it is standing on it), unless occupied
  int soft_penalty = 12;
  double approach_max_m = 0.60;
  int approach_weight = 14;
  // The map's other layers (set_layers), as a soft cost added to a step INTO a cell, never a wall:
  //   stuck     a cell marked by a leg that ended STUCK or blocked (value 1..127, 40 a mark, so about three marks saturate it)
  //             costs up to stuck_cost_max (60: six straight steps' worth) at the top of the byte, in proportion below. The cost
  //             is capped, so a doorway with a mark in it still costs a detour of about 1.2 m at the most and is used when
  //             nothing else leads there; the layer itself is halved each time a map is loaded, and a clean pass over a mark clears it
  //             (mapper.hpp), so one bad moment fades.
  //   surface   a cell with a known grip (value 1..127, the gain quantised: surface_layer.hpp) costs up to surface_cost_max (6) for the
  //             worst grip and nothing for the best; a cell not yet known costs surface_unknown_cost (2), so known-good floor is
  //             preferred over floor nobody has driven on.
  int stuck_cost_max = 60;
  int surface_cost_max = 6;
  int surface_unknown_cost = 2;
};

// A capsule: the segment A to B, thickened by r (metres, the grid's frame).
struct NoGo {
  float ax = 0, ay = 0, bx = 0, by = 0, r = 0;
};
struct Leg {
  double x = 0, y = 0;     // where it ends (a cell's centre)
  double heading = 0;      // radians, from the rover's position to there
  double length = 0;       // metres
  bool last = false;       // the end of the path: the cell the frontier is looked at from
};

class GridPlanner {
 public:
  enum Status { kOk = 0, kNoFrontier = 1, kNoReachable = 2, kStartOutside = 3, kTooLarge = 4 };

  static constexpr std::int32_t kInf = 0x7fffffff;

  GridPlanner(std::size_t max_w, std::size_t max_h, std::size_t max_frontiers = 32, std::size_t max_path = 4096)
      : max_w_(max_w), max_h_(max_h), max_path_(max_path), finder_(max_w, max_h, max_frontiers) {
    const std::size_t n = (max_w_ == 0 || max_h_ == 0) ? 1 : max_w_ * max_h_;
    cls_.reset(new std::uint8_t[n]);
    d2_.reset(new std::uint16_t[n]);
    near_unknown_.reset(new std::uint8_t[n]);
    extra_.reset(new std::uint8_t[n]);
    cost_.reset(new std::int32_t[n]);
    parent_.reset(new std::int32_t[n]);
    heap_.reset(new std::int32_t[n]);
    pos_.reset(new std::int32_t[n]);
    path_.reset(new std::int32_t[max_path_ == 0 ? 1 : max_path_]);
    off_depth_.reset(new std::uint16_t[n]);
    off_queue_.reset(new std::int32_t[n]);
    fcell_.reset(new std::int32_t[max_frontiers == 0 ? 1 : max_frontiers]);
    ftotal_.reset(new std::int64_t[max_frontiers == 0 ? 1 : max_frontiers]);
  }

  GridPlanner(const GridPlanner&) = delete;
  GridPlanner& operator=(const GridPlanner&) = delete;

  // The map's surface and stuck layers (mapper.hpp), read by plan() as a soft cost (PlanParams); null for none. The grids are read on
  // the thread that plans, and must outlive the planner's use of them.
  void set_layers(const TileGrid* surface, const TileGrid* stuck) {
    surface_ = surface;
    stuck_ = stuck;
  }

  // The rectangles the rover must not drive over (off_limits.hpp), kept clear of by plan() as the rules above say; null or
  // empty for none, and then nothing changes. The list is read on the thread that plans, and must outlive the planner's use of it.
  void set_off_limits(const OffLimits* off) { off_ = off; }

  // Plans from (sx, sy) metres over `rect` (cells, both ends included). The rectangle must be no larger than
  // the planner was built for (kTooLarge) and hold the rover's cell (kStartOutside).
  Status plan(const TileGrid& grid, CellRect rect, double sx, double sy, const PlanParams& p, const NoGo* nogo,
              std::size_t n_nogo, const Wedge* looked, std::size_t n_looked) {
    n_path_ = 0;
    reachable_ = 0;
    frontiers_ = frontiers_unreachable_ = 0;
    goal_cost_ = kInf;
    have_goal_ = false;
    if (rect.empty()) return kStartOutside;
    if (static_cast<std::uint64_t>(rect.width()) > max_w_ || static_cast<std::uint64_t>(rect.height()) > max_h_) return kTooLarge;
    rect_ = rect;
    w_ = static_cast<int>(rect.width());
    h_ = static_cast<int>(rect.height());
    cell_m_ = grid.cell_m();
    p_ = p;
    const int scx = TileGrid::cell_of(static_cast<float>(sx), grid.cell_m());
    const int scy = TileGrid::cell_of(static_cast<float>(sy), grid.cell_m());
    if (!inside(scx, scy)) return kStartOutside;
    start_ = index(scx, scy);

    classify(grid, nogo, n_nogo, sx, sy);
    layer_costs();
    distances();
    off_zone();
    shortest_paths();

    // The frontiers, and the best cell to look at each from.
    FrontierParams fp;
    fp.free_max = p.frontier_free_max;
    fp.known_min = p.known_min;
    fp.min_cells = p.min_frontier_cells;
    const int nf = finder_.find(grid, rect, fp, looked, n_looked);
    frontiers_ = nf > 0 ? nf : 0;
    const double approach_c = p.approach_max_m / cell_m_;
    const int win = static_cast<int>(std::ceil(approach_c));
    std::int64_t best_total = -1;
    int best_cells = 0;
    std::int32_t best_cell = -1;
    int best_frontier = -1;
    for (int k = 0; k < frontiers_; ++k) {
      const Frontier& f = finder_.at(static_cast<std::size_t>(k));
      bool any = false;
      fcell_[static_cast<std::size_t>(k)] = -1;  // this frontier's own best cell below (select(), candidate()): none until one is found
      std::int64_t k_total = -1;
      std::int32_t k_cell = -1;
      // A frontier inside the clearance of an off-limits rectangle (the cell nearest its middle, and its middle) is not gone for. One
      // whose middle is outside it (a frontier that curves past a fence) is gone for from a cell outside it, by the cells below.
      if (off_depth_[index(f.near_cx, f.near_cy)] != 0 && off_->near(f.x_m, f.y_m, off_clear_)) {
        ++frontiers_unreachable_;
        continue;
      }
      const int x0 = std::max(rect.min_cx, f.near_cx - win), x1 = std::min(rect.max_cx, f.near_cx + win);
      const int y0 = std::max(rect.min_cy, f.near_cy - win), y1 = std::min(rect.max_cy, f.near_cy + win);
      for (int cy = y0; cy <= y1; ++cy) {
        for (int cx = x0; cx <= x1; ++cx) {
          const std::int32_t c = index(cx, cy);
          if (cost_[c] == kInf || off_depth_[c] != 0) continue;  // not reachable, or inside that clearance (no goal there)
          const double dx = cx - f.near_cx, dy = cy - f.near_cy;
          const double dist = std::sqrt(dx * dx + dy * dy);
          if (dist > approach_c) continue;
          any = true;
          const std::int64_t total = cost_[c] + static_cast<std::int64_t>(p.approach_weight) * std::llround(dist * 10.0) / 10;
          if (k_total < 0 || total < k_total || (total == k_total && c < k_cell)) {
            k_total = total;
            k_cell = c;
          }
          if (best_total < 0 || total < best_total || (total == best_total && (f.cells > best_cells || (f.cells == best_cells && c < best_cell)))) {
            best_total = total;
            best_cells = f.cells;
            best_cell = c;
            best_frontier = k;
          }
        }
      }
      if (!any) ++frontiers_unreachable_;
      fcell_[static_cast<std::size_t>(k)] = k_cell;
      ftotal_[static_cast<std::size_t>(k)] = k_total;
    }
    if (best_frontier < 0) return frontiers_ == 0 ? kNoFrontier : kNoReachable;
    have_goal_ = true;
    goal_ = best_cell;
    goal_frontier_ = best_frontier;
    goal_cost_ = cost_[best_cell];
    goal_total_ = best_total;
    return build_path(best_cell) ? kOk : kTooLarge;
  }

  // Plans to a PLACE instead of a frontier (go to a map pose, rover-bot#149): the same grid, the same rules, no frontier. The goal is the
  // cell of (gx, gy) when the rover can drive to it (`*exact` true); else, with near_m > 0, the reachable cell within near_m of it with the
  // least path cost + approach_weight per cell of distance from the goal (`*exact` false); else kNoReachable and no path. The end of the
  // path is then (end_x, end_y) and leg() / path_size() / path_cell() are for it. A path of one cell (the rover is there) has no leg().
  Status plan_to(const TileGrid& grid, CellRect rect, double sx, double sy, const PlanParams& p, const NoGo* nogo, std::size_t n_nogo, double gx,
                 double gy, double near_m, bool* exact, double* end_x, double* end_y) {
    n_path_ = 0;
    reachable_ = 0;
    frontiers_ = frontiers_unreachable_ = 0;
    goal_cost_ = kInf;
    have_goal_ = false;
    *exact = false;
    if (rect.empty()) return kStartOutside;
    if (static_cast<std::uint64_t>(rect.width()) > max_w_ || static_cast<std::uint64_t>(rect.height()) > max_h_) return kTooLarge;
    rect_ = rect;
    w_ = static_cast<int>(rect.width());
    h_ = static_cast<int>(rect.height());
    cell_m_ = grid.cell_m();
    p_ = p;
    const int scx = TileGrid::cell_of(static_cast<float>(sx), grid.cell_m());
    const int scy = TileGrid::cell_of(static_cast<float>(sy), grid.cell_m());
    if (!inside(scx, scy)) return kStartOutside;
    start_ = index(scx, scy);
    classify(grid, nogo, n_nogo, sx, sy);
    layer_costs();
    distances();
    off_zone();
    shortest_paths();
    const int gcx = TileGrid::cell_of(static_cast<float>(gx), grid.cell_m());
    const int gcy = TileGrid::cell_of(static_cast<float>(gy), grid.cell_m());
    const double near_c = near_m / cell_m_;
    const int win = static_cast<int>(std::ceil(near_c));
    std::int64_t best_total = -1;
    std::int32_t best_cell = -1;
    for (int cy = std::max(rect.min_cy, gcy - win); cy <= std::min(rect.max_cy, gcy + win); ++cy) {
      for (int cx = std::max(rect.min_cx, gcx - win); cx <= std::min(rect.max_cx, gcx + win); ++cx) {
        const std::int32_t c = index(cx, cy);
        if (cost_[c] == kInf || off_depth_[c] != 0) continue;
        const double dx = cx - gcx, dy = cy - gcy;
        const double dist = std::sqrt(dx * dx + dy * dy);
        if (dist > near_c + 1e-9) continue;
        const std::int64_t total = cost_[c] + static_cast<std::int64_t>(p.approach_weight) * std::llround(dist * 10.0) / 10;
        if (best_total < 0 || total < best_total || (total == best_total && c < best_cell)) {
          best_total = total;
          best_cell = c;
        }
      }
    }
    if (best_cell < 0) return kNoReachable;
    *exact = rect.min_cx + best_cell % w_ == gcx && rect.min_cy + best_cell / w_ == gcy;
    have_goal_ = true;
    goal_ = best_cell;
    goal_frontier_ = 0;
    goal_cost_ = cost_[best_cell];
    goal_total_ = best_total;
    *end_x = (rect.min_cx + best_cell % w_ + 0.5) * cell_m_;
    const int end_row = rect.min_cy + best_cell / w_;
    *end_y = (end_row + 0.5) * cell_m_;
    return build_path(best_cell) ? kOk : kTooLarge;
  }

  // ---- the candidates of the last plan(): every frontier it found, with what a director is told (rover-bot#148) ----
  struct Candidate {
    double x_m = 0, y_m = 0;   // the frontier's middle (its centroid)
    int cells = 0;             // its size, in cells
    bool reachable = false;    // a cell it can be looked at from can be reached
    double path_m = 0;         // the length of the way to that cell (0: none)
    double cost = 0;           // the planner's own total (path cost plus the approach), in cells of a straight step; the rule's measure
    double stand_x = 0, stand_y = 0;  // the cell it is looked at from (the middle of it)
    double look_heading = 0;   // the bearing from there to the frontier's cell nearest its middle
  };
  // Frontier k (0 <= k < frontiers(), largest first) as the last plan() left it. False for an index out of range.
  bool candidate(int k, Candidate* out) const {
    if (k < 0 || k >= frontiers_ || out == nullptr) return false;
    const Frontier& f = finder_.at(static_cast<std::size_t>(k));
    const std::int32_t c = fcell_[static_cast<std::size_t>(k)];
    out->x_m = f.x_m;
    out->y_m = f.y_m;
    out->cells = f.cells;
    out->reachable = c >= 0;
    out->path_m = 0;
    out->cost = 0;
    out->stand_x = out->stand_y = out->look_heading = 0;
    if (c < 0) return true;
    out->cost = static_cast<double>(ftotal_[static_cast<std::size_t>(k)]) / 10.0;
    const int sx = rect_.min_cx + c % w_, sy = rect_.min_cy + c / w_;
    out->stand_x = (sx + 0.5) * cell_m_;
    out->stand_y = (sy + 0.5) * cell_m_;
    const double fx = (f.near_cx + 0.5) * cell_m_, fy = (f.near_cy + 0.5) * cell_m_;
    out->look_heading = std::atan2(fy - out->stand_y, fx - out->stand_x);
    // the way: the parents from its cell back to the rover's, each step a cell or a cell's diagonal
    double len = 0;
    std::size_t guard = 0;
    for (std::int32_t a = c; parent_[a] >= 0 && guard < max_path_; a = parent_[a], ++guard) {
      const int dx = a % w_ - parent_[a] % w_, dy = a / w_ - parent_[a] / w_;
      len += (dx != 0 && dy != 0) ? 1.41421356 : 1.0;
    }
    out->path_m = len * cell_m_;
    return true;
  }
  // The frontier whose middle is nearest (x, y) within r metres and that has a way to it (-1 when none): how the explorer finds again
  // the one it chose when it plans anew from the same place.
  int nearest_candidate(double x, double y, double r) const {
    int best = -1;
    double bd = r;
    for (int k = 0; k < frontiers_; ++k) {
      if (fcell_[static_cast<std::size_t>(k)] < 0) continue;
      const Frontier& f = finder_.at(static_cast<std::size_t>(k));
      const double d = std::hypot(f.x_m - x, f.y_m - y);
      if (d <= bd) {
        bd = d;
        best = k;
      }
    }
    return best;
  }
  // Makes frontier k the goal (its best cell, the path to it) in place of the one the rule chose. False, and nothing changed, when it
  // has no way to it. After this goal_frontier(), leg() and path_size() are for k.
  bool select(int k) {
    if (k < 0 || k >= frontiers_ || fcell_[static_cast<std::size_t>(k)] < 0) return false;
    const std::int32_t c = fcell_[static_cast<std::size_t>(k)];
    const std::int32_t old_goal = goal_;
    if (!build_path(c)) {
      goal_ = old_goal;
      build_path(old_goal);
      return false;
    }
    have_goal_ = true;
    goal_ = c;
    goal_frontier_ = k;
    goal_cost_ = cost_[c];
    goal_total_ = ftotal_[static_cast<std::size_t>(k)];
    return true;
  }
  int goal_index() const { return goal_frontier_; }

  // ---- what plan() found ----
  bool have_goal() const { return have_goal_; }
  int goal_cx() const { return rect_.min_cx + goal_ % w_; }
  int goal_cy() const { return rect_.min_cy + goal_ / w_; }
  std::int32_t goal_cost() const { return goal_cost_; }
  std::int64_t goal_total() const { return goal_total_; }
  const Frontier& goal_frontier() const { return finder_.at(static_cast<std::size_t>(goal_frontier_)); }
  std::size_t path_size() const { return n_path_; }
  void path_cell(std::size_t k, int* cx, int* cy) const {
    *cx = rect_.min_cx + path_[k] % w_;
    *cy = rect_.min_cy + path_[k] / w_;
  }
  // The path cost to a cell (kInf when it cannot be reached, or is outside the rectangle).
  std::int32_t cost_at(int cx, int cy) const { return inside(cx, cy) ? cost_[index(cx, cy)] : kInf; }
  std::size_t reachable() const { return reachable_; }
  int frontiers() const { return frontiers_; }
  int frontiers_unreachable() const { return frontiers_unreachable_; }
  const FrontierFinder& finder() const { return finder_; }
  // Whether a cell is one the rover may drive through (the rules above), after the last plan().
  bool passable_at(int cx, int cy) const { return inside(cx, cy) && passable(index(cx, cy)); }
  bool occupied_at(int cx, int cy) const { return inside(cx, cy) && cls_[index(cx, cy)] == kOcc; }

  // The first leg of the path from (sx, sy): the furthest cell of the path within leg_max_m, straight on over
  // driven-through cells. False when the path is empty or has no step.
  // min_len_m (default 0: off): a straight chord that is shorter than this (a path that bends at once: the first leg 0.07 m, rover-bot#149 2026-12-12) is
  // merged with the next steps of the path up to that length, whether or not the line is straight over driven-through cells: the caller asks its own
  // predicate of the merged leg (Explorer::leg_refused) and falls back to the chord's if it refuses.
  bool leg(double sx, double sy, double leg_max_m, Leg* out, double min_len_m = 0) const {
    if (!have_goal_ || n_path_ < 2) return false;
    std::size_t best = 1;
    for (std::size_t k = 1; k < n_path_; ++k) {
      int cx, cy;
      path_cell(k, &cx, &cy);
      const double tx = (cx + 0.5) * cell_m_, ty = (cy + 0.5) * cell_m_;
      const double len = std::hypot(tx - sx, ty - sy);
      if (k > 1 && len > leg_max_m) break;
      if (k > 1 && !chord_passable(path_[0], path_[k])) break;
      best = k;
    }
    if (min_len_m > 0) {
      int bcx, bcy;
      path_cell(best, &bcx, &bcy);
      if (std::hypot((bcx + 0.5) * cell_m_ - sx, (bcy + 0.5) * cell_m_ - sy) < min_len_m) {
        for (std::size_t k = best + 1; k < n_path_; ++k) {
          int cx, cy;
          path_cell(k, &cx, &cy);
          const double len = std::hypot((cx + 0.5) * cell_m_ - sx, (cy + 0.5) * cell_m_ - sy);
          if (len > leg_max_m) break;
          best = k;
          if (len >= min_len_m) break;
        }
      }
    }
    int cx, cy;
    path_cell(best, &cx, &cy);
    out->x = (cx + 0.5) * cell_m_;
    out->y = (cy + 0.5) * cell_m_;
    out->heading = std::atan2(out->y - sy, out->x - sx);
    out->length = std::hypot(out->x - sx, out->y - sy);
    out->last = best + 1 == n_path_;
    return true;
  }

 private:
  // The path from the rover to `goal_cell`, from the parents Dijkstra left: false (and no path) when it is longer than max_path_.
  bool build_path(std::int32_t goal_cell) {
    std::size_t n = 0;
    for (std::int32_t c = goal_cell; c >= 0; c = parent_[c]) {
      if (n >= max_path_) {
        n_path_ = 0;
        have_goal_ = false;
        return false;
      }
      path_[n++] = c;
    }
    std::int32_t* const first = path_.get();
    std::reverse(first, first + n);
    n_path_ = n;
    return true;
  }

  static constexpr std::uint8_t kFree = 0, kOcc = 1, kUnknown = 2, kUncertain = 3;
  static constexpr int kDx[8] = {1, 0, -1, 0, 1, 1, -1, -1};
  static constexpr int kDy[8] = {0, 1, 0, -1, 1, -1, 1, -1};

  bool inside(int cx, int cy) const { return cx >= rect_.min_cx && cx <= rect_.max_cx && cy >= rect_.min_cy && cy <= rect_.max_cy; }
  std::int32_t index(int cx, int cy) const { return static_cast<std::int32_t>((cy - rect_.min_cy) * w_ + (cx - rect_.min_cx)); }

  // The largest integer squared distance, in cells, that is under r metres.
  int lim2(double r_m) const {
    const double rc = r_m / cell_m_;
    return static_cast<int>(std::ceil(rc * rc - 1e-9)) - 1;  // (the 1e-9: a distance of exactly r is clear, whatever the last bit of r / cell says)
  }

  void classify(const TileGrid& grid, const NoGo* nogo, std::size_t n_nogo, double sx, double sy) {
    const double self2 = p_.self_free_m * p_.self_free_m;
    const double patch2 = p_.start_unknown_m * p_.start_unknown_m;
    bool on_unknown = false;
    int known_free = 0;
    if (patch2 > 0) {
      const int v0 = grid.get(TileGrid::cell_of(static_cast<float>(sx), cell_m_), TileGrid::cell_of(static_cast<float>(sy), cell_m_)) + 0;
      on_unknown = v0 < p_.known_min && v0 > -p_.known_min && std::hypot(sx - p_.patch_x, sy - p_.patch_y) <= p_.patch_near_m;
    }
    for (int cy = rect_.min_cy; cy <= rect_.max_cy; ++cy) {
      for (int cx = rect_.min_cx; cx <= rect_.max_cx; ++cx) {
        const int v = grid.get(cx, cy) + 0;  // an int expression: the log-odds are a signed byte, not a character
        std::uint8_t c;
        if (v >= p_.occupied_min) c = kOcc;
        else if (v <= p_.free_max) c = kFree;
        else if (v < p_.known_min && v > -p_.known_min) c = kUnknown;
        else c = kUncertain;
        if (c != kOcc) {  // the floor under the rover is free: it is standing on it
          const double dx = (cx + 0.5) * cell_m_ - sx, dy = (cy + 0.5) * cell_m_ - sy;
          const double d2m = dx * dx + dy * dy;
          if (d2m <= self2) c = kFree;
          else if (on_unknown && c == kFree && d2m > patch2) ++known_free;
        }
        cls_[index(cx, cy)] = c;
      }
    }
    if (on_unknown && known_free >= p_.start_unknown_known_cells) {  // (a map with floor known beyond the patch: not a fresh start on an empty map)
      for (int cy = rect_.min_cy; cy <= rect_.max_cy; ++cy)
        for (int cx = rect_.min_cx; cx <= rect_.max_cx; ++cx) {
          const double dx = (cx + 0.5) * cell_m_ - sx, dy = (cy + 0.5) * cell_m_ - sy;
          if (dx * dx + dy * dy <= patch2 && cls_[index(cx, cy)] == kUnknown) cls_[index(cx, cy)] = kFree;
        }
    }
    for (std::size_t k = 0; k < n_nogo; ++k) {
      const NoGo& g = nogo[k];
      const double r = g.r;
      const int x0 = std::max(rect_.min_cx, TileGrid::cell_of(std::fmin(g.ax, g.bx) - g.r, grid.cell_m()));
      const int x1 = std::min(rect_.max_cx, TileGrid::cell_of(std::fmax(g.ax, g.bx) + g.r, grid.cell_m()));
      const int y0 = std::max(rect_.min_cy, TileGrid::cell_of(std::fmin(g.ay, g.by) - g.r, grid.cell_m()));
      const int y1 = std::min(rect_.max_cy, TileGrid::cell_of(std::fmax(g.ay, g.by) + g.r, grid.cell_m()));
      const double dx = static_cast<double>(g.bx) - g.ax, dy = static_cast<double>(g.by) - g.ay;
      const double l2 = dx * dx + dy * dy;
      for (int cy = y0; cy <= y1; ++cy) {
        for (int cx = x0; cx <= x1; ++cx) {
          const double px = (cx + 0.5) * cell_m_ - g.ax, py = (cy + 0.5) * cell_m_ - g.ay;
          double t = l2 > 0 ? (px * dx + py * dy) / l2 : 0;
          t = t < 0 ? 0 : (t > 1 ? 1 : t);
          const double ex = px - t * dx, ey = py - t * dy;
          if (ex * ex + ey * ey <= r * r) cls_[index(cx, cy)] = kOcc;
        }
      }
    }
  }

  // extra_: the soft cost of stepping into each cell from the surface and stuck layers (zero when there are none).
  void layer_costs() {
    const int n = w_ * h_;
    layered_ = surface_ != nullptr || stuck_ != nullptr;
    if (!layered_) return;
    for (int cy = rect_.min_cy; cy <= rect_.max_cy; ++cy) {
      for (int cx = rect_.min_cx; cx <= rect_.max_cx; ++cx) {
        int c = 0;
        if (stuck_ != nullptr) {
          const int s = stuck_->get(cx, cy);  // NOLINT(bugprone-signed-char-misuse)
          if (s > 0) c += (s * p_.stuck_cost_max + 63) / 127;
        }
        if (surface_ != nullptr) {
          const int q = surface_->get(cx, cy);  // NOLINT(bugprone-signed-char-misuse)
          c += q > 0 ? ((127 - q) * p_.surface_cost_max + 62) / 126 : p_.surface_unknown_cost;
        }
        extra_[index(cx, cy)] = static_cast<std::uint8_t>(c < 255 ? c : 255);
      }
    }
    (void)n;
  }

  // d2_: the squared distance, in cells, to the nearest occupied cell, up to the soft ring (above it: the cap);
  // near_unknown_: an unknown cell, or the rectangle's edge, within unknown_near.
  void distances() {
    const int hard2 = lim2(p_.body_radius_m + p_.margin_m);
    soft2_ = lim2(p_.body_radius_m + p_.margin_m + p_.soft_extra_m);
    hard2_ = hard2;
    body2_ = lim2(p_.body_radius_m);
    cap_ = static_cast<std::uint16_t>(soft2_ + 1);
    const int n = w_ * h_;
    for (int i = 0; i < n; ++i) d2_[i] = cap_;
    int rad = 0;
    while ((rad + 1) * (rad + 1) <= soft2_) ++rad;
    for (int cy = rect_.min_cy; cy <= rect_.max_cy; ++cy) {
      for (int cx = rect_.min_cx; cx <= rect_.max_cx; ++cx) {
        if (cls_[index(cx, cy)] != kOcc) continue;
        for (int dy = -rad; dy <= rad; ++dy) {
          for (int dx = -rad; dx <= rad; ++dx) {
            const int d = dx * dx + dy * dy;
            if (d > soft2_) continue;
            if (!inside(cx + dx, cy + dy)) continue;
            std::uint16_t& m = d2_[index(cx + dx, cy + dy)];
            if (d < m) m = static_cast<std::uint16_t>(d);
          }
        }
      }
    }
    const int un2 = lim2(p_.unknown_near_m);
    int ur = 0;
    while ((ur + 1) * (ur + 1) <= un2) ++ur;
    for (int cy = rect_.min_cy; cy <= rect_.max_cy; ++cy) {
      for (int cx = rect_.min_cx; cx <= rect_.max_cx; ++cx) {
        bool near = false;
        for (int dy = -ur; dy <= ur && !near; ++dy) {
          for (int dx = -ur; dx <= ur; ++dx) {
            if (dx * dx + dy * dy > un2) continue;
            if (!inside(cx + dx, cy + dy) || cls_[index(cx + dx, cy + dy)] == kUnknown) {
              near = true;
              break;
            }
          }
        }
        near_unknown_[index(cx, cy)] = near ? 1 : 0;
      }
    }
  }

  // off_depth_: 0 for a cell more than body_radius + margin from every off-limits rectangle (set_off_limits; when there are none
  // nothing is marked), and inside that clearance the steps to the nearest cell outside it, counted over the cells the rover may
  // stand on (escape(): free floor clear of the occupied cells' own radius), so that a rover which starts inside one only moves
  // to a cell with fewer of them. A cell of the clearance that is not on such a way keeps kOffIn: never entered, and as deep as
  // it gets. The queue is off_queue_, which holds each cell of the clearance once.
  static constexpr std::uint16_t kOffIn = 0xffff;
  void off_zone() {
    const int n = w_ * h_;
    for (int i = 0; i < n; ++i) off_depth_[i] = 0;
    off_clear_ = std::fmax(p_.body_radius_m + p_.off_margin_m, 0.0);  // as OffLimits::near reads a margin: never below 0
    if (off_ == nullptr || off_->size() == 0) return;
    const double clear = off_clear_;
    std::size_t in_zone = 0;
    for (std::size_t k = 0; k < off_->size(); ++k) {
      const OffRect& r = off_->at(k);
      // Only the cells of the rectangle grown by the clearance can be in it (near() itself asks every rectangle).
      const int x0 = std::max(rect_.min_cx, TileGrid::cell_of(static_cast<float>(r.x0 - clear), cell_m_));
      const int x1 = std::min(rect_.max_cx, TileGrid::cell_of(static_cast<float>(r.x1 + clear), cell_m_));
      const int y0 = std::max(rect_.min_cy, TileGrid::cell_of(static_cast<float>(r.y0 - clear), cell_m_));
      const int y1 = std::min(rect_.max_cy, TileGrid::cell_of(static_cast<float>(r.y1 + clear), cell_m_));
      for (int cy = y0; cy <= y1; ++cy) {
        for (int cx = x0; cx <= x1; ++cx) {
          if (!off_->near((cx + 0.5) * cell_m_, (cy + 0.5) * cell_m_, clear)) continue;
          const std::int32_t c = index(cx, cy);
          if (off_depth_[c] != 0) continue;  // already listed (rectangles may overlap)
          off_depth_[c] = kOffIn;
          off_queue_[in_zone++] = c;
        }
      }
    }
    // The cells the rover may stand on, next to one outside the clearance it may also stand on, are one step from leaving. They
    // start the sweep, written over the start of the list (a cell is written at or before the place it was read from).
    std::size_t tail = 0;
    for (std::size_t i = 0; i < in_zone; ++i) {
      const std::int32_t c = off_queue_[i];
      const int cx = rect_.min_cx + c % w_, cy = rect_.min_cy + c / w_;
      if (!escape(c)) continue;
      for (int k = 0; k < 8; ++k) {
        const int nx = cx + kDx[k], ny = cy + kDy[k];
        if (nx < rect_.min_cx || nx > rect_.max_cx || ny < rect_.min_cy || ny > rect_.max_cy) continue;
        const std::int32_t nb = index(nx, ny);
        if (off_depth_[nb] == 0 && escape(nb)) {
          off_depth_[c] = 1;
          off_queue_[tail++] = c;
          break;
        }
      }
    }
    // Every other cell of the clearance the rover may stand on: one step more than the first around it that was set.
    for (std::size_t head = 0; head < tail; ++head) {
      const std::int32_t c = off_queue_[head];
      if (off_depth_[c] + 1 >= kOffIn) continue;
      const int cx = rect_.min_cx + c % w_, cy = rect_.min_cy + c / w_;
      for (int k = 0; k < 8; ++k) {
        const int nx = cx + kDx[k], ny = cy + kDy[k];
        if (nx < rect_.min_cx || nx > rect_.max_cx || ny < rect_.min_cy || ny > rect_.max_cy) continue;
        const std::int32_t nb = index(nx, ny);
        if (off_depth_[nb] != kOffIn || !escape(nb)) continue;
        off_depth_[nb] = static_cast<std::uint16_t>(off_depth_[c] + 1);
        off_queue_[tail++] = nb;
      }
    }
  }

  // passable(): a cell the rover may drive through. Inside the clearance of an off-limits rectangle (off_depth_ over 0) a cell
  // never is; escape(c) still holds there when the floor is free and clear of the occupied cells' own radius.
  bool passable(std::int32_t c) const { return cls_[c] == kFree && d2_[c] > hard2_ && near_unknown_[c] == 0 && off_depth_[c] == 0; }
  bool escape(std::int32_t c) const { return cls_[c] == kFree && d2_[c] > body2_; }

  // Whether the step a -> b (neighbours, b = a + (dx, dy)) is allowed.
  bool allowed(std::int32_t a, std::int32_t b, int dx, int dy) const {
    if (cls_[b] == kOcc) return false;
    // Into the clearance of an off-limits rectangle only from further inside it: a way out, never back in.
    if (off_depth_[b] > off_depth_[a]) return false;
    if (!(passable(b) || (escape(b) && (d2_[b] > d2_[a] || off_depth_[b] < off_depth_[a])))) return false;
    if (dx != 0 && dy != 0) {
      if (cls_[a + dx] == kOcc || cls_[a + dy * w_] == kOcc) return false;
    }
    return true;
  }

  // ---- Dijkstra over the cells, an indexed binary heap ----
  void heap_up(std::int32_t i) {
    const std::int32_t c = heap_[i];
    while (i > 0) {
      const std::int32_t up = (i - 1) / 2;
      if (cost_[heap_[up]] <= cost_[c]) break;
      heap_[i] = heap_[up];
      pos_[heap_[i]] = i;
      i = up;
    }
    heap_[i] = c;
    pos_[c] = i;
  }
  void heap_down(std::int32_t i) {
    const std::int32_t c = heap_[i];
    for (;;) {
      std::int32_t k = 2 * i + 1;
      if (k >= heap_n_) break;
      if (k + 1 < heap_n_ && cost_[heap_[k + 1]] < cost_[heap_[k]]) ++k;
      if (cost_[heap_[k]] >= cost_[c]) break;
      heap_[i] = heap_[k];
      pos_[heap_[i]] = i;
      i = k;
    }
    heap_[i] = c;
    pos_[c] = i;
  }

  void shortest_paths() {
    const int n = w_ * h_;
    for (int i = 0; i < n; ++i) {
      cost_[i] = kInf;
      parent_[i] = -1;
      pos_[i] = -1;
    }
    heap_n_ = 0;
    cost_[start_] = 0;
    heap_[heap_n_++] = start_;
    pos_[start_] = 0;
    while (heap_n_ > 0) {
      const std::int32_t a = heap_[0];
      pos_[a] = -2;  // settled
      heap_[0] = heap_[--heap_n_];
      if (heap_n_ > 0) {
        pos_[heap_[0]] = 0;
        heap_down(0);
      }
      ++reachable_;
      const int ax = a % w_, ay = a / w_;
      for (int k = 0; k < 8; ++k) {
        const int bx = ax + kDx[k], by = ay + kDy[k];
        if (bx < 0 || bx >= w_ || by < 0 || by >= h_) continue;
        const std::int32_t b = by * w_ + bx;
        if (pos_[b] == -2) continue;
        if (!allowed(a, b, kDx[k], kDy[k])) continue;
        std::int32_t step = (kDx[k] != 0 && kDy[k] != 0) ? 14 : 10;
        if (d2_[b] <= soft2_) step += p_.soft_penalty;
        if (layered_) step += extra_[b];
        const std::int32_t nc = cost_[a] + step;
        if (nc < cost_[b]) {
          cost_[b] = nc;
          parent_[b] = a;
          if (pos_[b] == -1) {
            heap_[heap_n_] = b;
            pos_[b] = heap_n_++;
          }
          heap_up(pos_[b]);
        }
      }
    }
  }

  // Whether the straight line between two cells passes only through driven-through cells (the cells a
  // Bresenham line visits, and the ones either side of a diagonal step).
  bool chord_passable(std::int32_t a, std::int32_t b) const {
    int x = a % w_, y = a / w_;
    const int x1 = b % w_, y1 = b / w_;
    const int dx = std::abs(x1 - x), dy = -std::abs(y1 - y);
    const int sx = x < x1 ? 1 : -1, sy = y < y1 ? 1 : -1;
    int err = dx + dy;
    std::uint16_t prev = d2_[a];  // the rover's own cell may be inside the cleared distance: it is left, never checked
    std::uint16_t prev_off = off_depth_[a];  // ... and inside the clearance of an off-limits rectangle: the line only leaves it
    for (;;) {
      if (x == x1 && y == y1) return true;
      const int e2 = 2 * err;
      int nx = x, ny = y;
      if (e2 >= dy) {
        err += dy;
        nx += sx;
      }
      if (e2 <= dx) {
        err += dx;
        ny += sy;
      }
      if (nx != x && ny != y && (cls_[y * w_ + nx] == kOcc || cls_[ny * w_ + x] == kOcc)) return false;
      const std::int32_t c = ny * w_ + nx;
      if (off_depth_[c] > prev_off) return false;
      if (!(passable(c) || (escape(c) && (d2_[c] >= prev || off_depth_[c] < prev_off)))) return false;
      prev = d2_[c];
      prev_off = off_depth_[c];
      x = nx;
      y = ny;
    }
  }

  std::size_t max_w_, max_h_, max_path_;
  FrontierFinder finder_;
  std::unique_ptr<std::uint8_t[]> cls_;
  std::unique_ptr<std::uint16_t[]> d2_;
  std::unique_ptr<std::uint8_t[]> near_unknown_;
  std::unique_ptr<std::uint8_t[]> extra_;
  const TileGrid* surface_ = nullptr;
  const TileGrid* stuck_ = nullptr;
  bool layered_ = false;
  const OffLimits* off_ = nullptr;
  double off_clear_ = 0.0;                     // the clearance the off-limits rectangles are grown by, of the last plan()
  std::unique_ptr<std::uint16_t[]> off_depth_;  // the off-limits clearance: 0 outside it, the steps to leave it inside (off_zone())
  std::unique_ptr<std::int32_t[]> off_queue_;   // its cells, once each: the queue of off_zone()'s sweep
  std::unique_ptr<std::int32_t[]> cost_, parent_, heap_, pos_, path_;
  std::unique_ptr<std::int32_t[]> fcell_;   // each frontier's own best cell to look at it from (-1: none), after plan()
  std::unique_ptr<std::int64_t[]> ftotal_;  // ... and the planner's total for it (path cost + the approach)

  CellRect rect_;
  int w_ = 0, h_ = 0;
  float cell_m_ = 0.05f;
  PlanParams p_;
  std::int32_t start_ = 0;
  int hard2_ = 0, soft2_ = 0, body2_ = 0;
  std::uint16_t cap_ = 0;
  std::int32_t heap_n_ = 0;
  std::size_t n_path_ = 0, reachable_ = 0;
  int frontiers_ = 0, frontiers_unreachable_ = 0;
  bool have_goal_ = false;
  std::int32_t goal_ = 0, goal_cost_ = kInf;
  std::int64_t goal_total_ = 0;
  int goal_frontier_ = 0;
};

}  // namespace slam
}  // namespace rover

#endif  // ROVER_SLAM_GRID_PLANNER_HPP
