// pi/slam/tof_map.hpp: what a time-of-flight frame (tof_frame.hpp) puts on the map and what it says straight ahead of the body
// (rover-bot#143, docs/2026-12-09-tof-slam-side.md). Plain C++, fixed storage, no allocation, no clock, no OpenCV: the Mapper owns a TofLayer
// and calls apply() with a function that writes a cell; the explorer reads the TofRangeIn that apply() leaves.
//
// ONE RAY A COLUMN, NOT SIXTY-FOUR. The map is flat. Each of the 8 columns of the sensor looks along one bearing; its 8 zones are 8 heights.
// tof_reduce() folds a column into what the flat map needs:
//   * the nearest OBSTACLE in it (a return that is nearer than the floor should be, or a level ray's return no higher than the rover): the
//     column is free up to it and its end is marked occupied (cone width at that range, the return's sigma as the thickness of the mark)
//   * with no obstacle, a DROP (the floor is farther than it should be, or below it): free only as far as the floor was seen where it should be
//     (the last "floor" zone), and the place the floor should have been marked occupied, lightly: a step down is a wall for the rover
//   * with neither, the column is free as far as the farthest floor zone saw, and at least no_target_clear_m for zones that report nothing
//     (below). Zones that look at the floor (kFloor) NEVER mark anything occupied: the end of a floor ray is the floor, not a wall.
//   * overhead returns (a desk's top, a shelf) say nothing about the floor level and are dropped.
// NO-TARGET ZONES clear only up to no_target_clear_m (0.30 m): nearer than that even a 3 % target (UM3109 calibrates on 1 % and 3 % at 0.6 m) gives
// a return, so "nothing" there is nothing; farther, an absorbing surface (black cloth, a dark screen, glass, a shiny panel at a slant, a window in
// 5 kLux of sun) answers exactly as empty air does, and the map must not take silence for free floor.
// WHAT THE ZONE'S CONE IS. A zone is 5.625 degrees wide: its return is the nearest target with enough signal anywhere in it, so a chair leg 3 cm
// wide at 1 m (a third of a zone) is the zone's range, and the map marks the whole cone's width at that range occupied: the cone is what the sensor
// knows, not the leg. The cell evidence is written on cells whose centre is inside the cone widened by 0.6 cell (so a ray 0.3 m out still has a cell).
#ifndef ROVER_SLAM_TOF_MAP_HPP
#define ROVER_SLAM_TOF_MAP_HPP

#include <algorithm>
#include <cmath>
#include <cstdint>

#include "tof_frame.hpp"
#include "tof_geometry.hpp"

namespace rover {
namespace slam {

struct TofMapConfig {  // NOLINT(clang-analyzer-optin.performance.Padding): grouped by meaning, one per run
  bool enabled = false;
  TofMount mount;
  TofRules rules;
  int free_delta = 3;                 // log-odds a frame frees a cell by (weight 1, pose sure): a cell at +100 needs about 33 frames to be free
  int hit_delta = 10;                 // log-odds a frame marks the end of an obstacle by
  double hit_min_band_m = 0.03;       // the mark is at least this thick each side of the range
  double min_range_m = 0.05;          // nothing nearer than this from the sensor is drawn (the sensor's own body and the head's)
  double reach_m = 4.0;               // free evidence stops here (the sensor's rated reach)
  double free_margin_m = 0.03;        // free stops this far short of an obstacle's mark (more for a noisy range: 2 sigma)
  double no_target_clear_m = 0.30;    // what a zone that reports nothing clears
  double free_cone_scale = 0.7;       // free evidence is written in this share of the cone's half width (the marks use all of it)
  double cone_extra_cells = 0.6;     // the cone is this many cells wider than the zone's angle at every range
  double drop_weight = 0.6;           // a drop's mark counts this much of an obstacle's
  double blind_share = 0.9;           // this share of the zones with no usable return: the sensor is blinded (sun, a mirror): only the near clear
  double hit_rate_max_dps = 60.0;     // the beam turns this fast at most for a mark (a frame is 67 ms: 4 degrees of smear at 60 degrees a second)
  double free_rate_max_dps = 150.0;   // ... and this fast at most for free evidence
  std::int64_t time_offset_ns = -33000000;  // a frame is stamped at the end of its read: its middle is half the 67 ms period earlier
  double corridor_half_m = 0.16;      // the body's half width and a margin (the camera's corridor, floor_layer.hpp)
  double corridor_centre_deg = 11.9;  // the columns whose rays certify the corridor: within this of the heading (atan(0.16 / 1 m) plus a zone's half width)
};

// One column of a frame, reduced (see the top). Distances are horizontal, from the sensor.
struct TofColumn {
  float az = 0;        // the column's bearing in the head's frame (left positive), rad
  float free_m = 0;    // certified free to here (0: nothing)
  float hit_m = 0;     // the end of the obstacle (or the drop's place); 0: none
  float hit_sd = 0;    // its sd (horizontal)
  float hit_w = 0;     // its weight: 1, 0.5 for a merged target or a drop's drop_weight
  bool drop = false;   // hit_m is where the floor should be, not a thing seen
};

struct TofFrameRead {
  TofColumn col[TofFrame::kMaxSide];
  int side = 8;
  int n_floor = 0, n_obstacle = 0, n_overhead = 0, n_drop = 0, n_none = 0, n_bad = 0;
  bool blind = false;
};

// Folds a frame into its columns.
inline void tof_reduce(const TofGeometry& g, const TofFrame& f, const TofMapConfig& c, TofFrameRead* out) {
  *out = TofFrameRead();
  const int side = g.side() == f.side ? f.side : g.side();
  out->side = side;
  if (f.side != g.side()) {  // a frame of the other size than the geometry was set for: nothing is read
    out->blind = true;
    return;
  }
  for (int j = 0; j < side; ++j) {
    TofColumn& col = out->col[j];
    col.az = g.column_az(j);
    double d_obst = 1e9, sd_obst = 0, w_obst = 0;
    double d_drop = 1e9;
    double d_floor = 0;
    bool any_silent = false;
    for (int i = 0; i < side; ++i) {
      const TofZoneRead z = g.classify(f, i, j, c.rules);
      switch (z.kind) {
        case TofKind::kFloor:
          ++out->n_floor;
          d_floor = std::max(d_floor, static_cast<double>(z.horiz_m));
          break;
        case TofKind::kObstacle:
          ++out->n_obstacle;
          if (z.horiz_m < d_obst) {
            d_obst = z.horiz_m;
            sd_obst = static_cast<double>(z.sigma_m) * g.zone(i, j).horiz;
            w_obst = z.weight;
          }
          break;
        case TofKind::kOverhead: ++out->n_overhead; break;
        case TofKind::kDrop:
          ++out->n_drop;
          d_drop = std::min(d_drop, static_cast<double>(z.horiz_m));
          break;
        case TofKind::kNone:
          ++out->n_none;
          any_silent = true;
          break;
        case TofKind::kBad:
          ++out->n_bad;
          any_silent = true;
          break;
      }
    }
    if (d_obst < 1e8 && d_obst <= d_drop) {
      col.hit_m = static_cast<float>(d_obst);
      col.hit_sd = static_cast<float>(sd_obst);
      col.hit_w = static_cast<float>(w_obst);
      col.free_m = static_cast<float>(d_obst);  // (the mapper stops the free evidence short of the mark)
    } else if (d_drop < 1e8) {
      col.drop = true;
      col.hit_m = static_cast<float>(d_drop);
      col.hit_sd = static_cast<float>(c.hit_min_band_m);
      col.hit_w = static_cast<float>(c.drop_weight);
      col.free_m = static_cast<float>(d_floor);  // free as far as the floor was seen where it should be
    } else {
      col.free_m = static_cast<float>(d_floor);
      if (any_silent && col.free_m < c.no_target_clear_m) col.free_m = static_cast<float>(c.no_target_clear_m);
    }
  }
  const int zones = side * side;
  out->blind = out->n_none + out->n_bad >= static_cast<int>(std::ceil(c.blind_share * zones));
}

// What the frame says straight ahead of the body (the explorer's input in tof mode).
struct TofRangeIn {
  std::uint64_t seq = 0;       // frames dealt with so far (0: none yet)
  std::int64_t t_ns = 0;       // the frame's time
  bool answered = false;       // a frame the mapper could place (pose, pan, not blinded)
  bool obstacle = false;       // an obstacle (or a drop) in the corridor: range_m is the nearest, along the heading, from the sensor
  bool drop = false;           // ... and it is a drop (the floor ends), not a thing
  double range_m = 0;
  double clear_to_m = 0;       // with no obstacle: how far the corridor's central columns are certified free (0: not certified)
  int n_floor = 0, n_valid = 0;  // zones that saw the floor where it should be, zones with a valid range
  double pan_rad = 0;
  const char* status = "";     // "used", or why the frame was not (blinded, turning, lost, no pose)
};

// The corridor's range from the reduced frame. `rel_rad` is the head's pan relative to the body's heading (left positive), added to the
// column's bearing; a column whose cone touches the corridor (|lateral| - cone half width <= half_m) counts.
inline TofRangeIn tof_corridor(const TofFrameRead& r, const TofGeometry& g, const TofMapConfig& c, double rel_rad) {
  TofRangeIn out;
  const double cr = std::cos(rel_rad), sr = std::sin(rel_rad);
  const double tan_half = std::tan(g.zone_half_rad());
  double best = 1e9;
  bool best_drop = false;
  double clear = 1e9;
  bool have_clear = false;
  const double cap = c.corridor_centre_deg * 3.14159265358979323846 / 180.0;
  for (int j = 0; j < r.side; ++j) {
    const TofColumn& col = r.col[j];
    const double ca = std::cos(static_cast<double>(col.az)), sa = std::sin(static_cast<double>(col.az));
    if (col.hit_m > 0) {
      const double px = col.hit_m * ca, py = col.hit_m * sa;
      const double ax = cr * px - sr * py, ay = sr * px + cr * py + g.mount().left_m;
      if (ax > 0 && std::fabs(ay) - px * tan_half <= c.corridor_half_m && ax < best) {
        best = ax;
        best_drop = col.drop;
      }
    }
    const double theta = std::fabs(static_cast<double>(col.az) + rel_rad);
    if (theta <= cap) {
      have_clear = true;
      clear = std::min(clear, static_cast<double>(col.free_m) * std::cos(theta));
    }
  }
  if (best < 1e8) {
    out.obstacle = true;
    out.drop = best_drop;
    out.range_m = best;
  }
  out.clear_to_m = have_clear ? clear : 0.0;
  return out;
}

// The cells of the wedge whose apex is (sx, sy), axis (c0, s0), from along-distance d0 to d1 (the cell's centre, along the axis), half width
// tan_half * along + min_half: fn(cx, cy, along, lateral) once for each. The wedge is cut into segments of 0.5 m along the axis, each with a box of its
// own, so a long ray at a diagonal visits about the wedge's own area in cells, not the area of its bounding box.
template <class Fn>
inline void tof_wedge(double sx, double sy, double c0, double s0, double d0, double d1, double tan_half, double min_half, double cell, Fn&& fn) {
  constexpr double kSeg = 0.5;
  const int n_seg = static_cast<int>(std::ceil((d1 - d0) / kSeg - 1e-9));
  for (int s = 0; s < n_seg; ++s) {
    const double a = d0 + s * kSeg;
    const double b = std::min(a + kSeg, d1);
    const double wa = a * tan_half + min_half, wb = b * tan_half + min_half;
    const double w = std::max(wa, wb);
    const double xs[4] = {sx + c0 * a - s0 * w, sx + c0 * a + s0 * w, sx + c0 * b - s0 * w, sx + c0 * b + s0 * w};
    const double ys[4] = {sy + s0 * a + c0 * w, sy + s0 * a - c0 * w, sy + s0 * b + c0 * w, sy + s0 * b - c0 * w};
    const double x0 = std::min(std::min(xs[0], xs[1]), std::min(xs[2], xs[3])), x1 = std::max(std::max(xs[0], xs[1]), std::max(xs[2], xs[3]));
    const double y0 = std::min(std::min(ys[0], ys[1]), std::min(ys[2], ys[3])), y1 = std::max(std::max(ys[0], ys[1]), std::max(ys[2], ys[3]));
    const int ix0 = static_cast<int>(std::floor(x0 / cell)), ix1 = static_cast<int>(std::floor(x1 / cell));
    const int iy0 = static_cast<int>(std::floor(y0 / cell)), iy1 = static_cast<int>(std::floor(y1 / cell));
    for (int cy = iy0; cy <= iy1; ++cy) {
      const double dy = (cy + 0.5) * cell - sy;
      for (int cx = ix0; cx <= ix1; ++cx) {
        const double dx = (cx + 0.5) * cell - sx;
        const double along = dx * c0 + dy * s0;
        if (along < a || along >= b) continue;
        const double lat = std::fabs(dx * s0 - dy * c0);
        if (lat > along * tan_half + min_half) continue;
        fn(cx, cy, along, lat);
      }
    }
  }
}

// Where the sensor was and how the beam moved, for one frame (the Mapper fills it from its poses and States).
struct TofContext {
  bool ok = false;               // a pose and a pan were found and the filter was not LOST
  double x = 0, y = 0, heading = 0;  // the axle's middle, map frame
  double head_ahead_m = 0.08;
  double pan_rad = 0;            // the head's pan (the sign applied), left positive
  double rate_dps = 0;           // the beam's turn: the body's and the head's together
  double wgt = 1.0;              // the pose's weight (1 below sigma0, 0 at sigma1), as the sonar's
};

struct TofStats {
  std::uint64_t frames = 0, used = 0, blind = 0, skip_no_pose = 0, skip_turn = 0, skip_uncertain = 0;
  std::uint64_t columns_hit = 0, columns_drop = 0, columns_free_only = 0;
  std::uint64_t zones_floor = 0, zones_obstacle = 0, zones_overhead = 0, zones_drop = 0, zones_none = 0, zones_bad = 0;
  std::uint64_t cells_written = 0;
  std::int64_t ns_sum = 0, ns_max = 0;
  std::uint64_t timed = 0;
};

class TofLayer {
 public:
  explicit TofLayer(const TofMapConfig& c, double cell_m) : cfg_(c), cell_(cell_m), geom_(c.mount, 8) {}

  const TofMapConfig& config() const { return cfg_; }
  const TofStats& stats() const { return stats_; }
  const TofRangeIn& range() const { return range_; }
  const TofGeometry& geometry() const { return geom_; }
  // The frame size the geometry was set for follows the frames (4 x 4 or 8 x 8).
  void set_side(int side) {
    if (geom_.side() != side) geom_.set(cfg_.mount, side);
  }

  // Puts one frame on the map. `put(cx, cy, delta)` adds a log-odds delta to a cell (the Mapper clamps and fuses). Always updates range().
  template <class Put>
  void apply(const TofFrame& f, const TofContext& ctx, Put&& put) {
    ++stats_.frames;
    set_side(f.side == 4 ? 4 : 8);
    TofRangeIn r;
    r.seq = range_.seq + 1;
    r.t_ns = static_cast<std::int64_t>(f.boot_ns);
    r.pan_rad = ctx.pan_rad;
    r.status = "no pose";
    if (!ctx.ok) {
      ++stats_.skip_no_pose;
      range_ = r;
      return;
    }
    TofFrameRead rd;
    tof_reduce(geom_, f, cfg_, &rd);
    stats_.zones_floor += static_cast<std::uint64_t>(rd.n_floor);
    stats_.zones_obstacle += static_cast<std::uint64_t>(rd.n_obstacle);
    stats_.zones_overhead += static_cast<std::uint64_t>(rd.n_overhead);
    stats_.zones_drop += static_cast<std::uint64_t>(rd.n_drop);
    stats_.zones_none += static_cast<std::uint64_t>(rd.n_none);
    stats_.zones_bad += static_cast<std::uint64_t>(rd.n_bad);
    for (int k = 0; k < f.side * f.side; ++k) r.n_valid += f.valid[static_cast<std::size_t>(k)] ? 1 : 0;
    r.n_floor = rd.n_floor;
    if (rd.blind) {
      // Blinded (or no zone answers: a hall farther than the range, a window in the sun): the near clear only, and the corridor is not answered.
      ++stats_.blind;
      r.status = "blinded";
    } else if (ctx.rate_dps > cfg_.free_rate_max_dps) {
      ++stats_.skip_turn;
      r.status = "turning";
      range_ = r;
      return;
    } else {
      const TofRangeIn c = tof_corridor(rd, geom_, cfg_, ctx.pan_rad);
      r.answered = true;
      r.obstacle = c.obstacle;
      r.drop = c.drop;
      r.range_m = c.range_m;
      r.clear_to_m = c.clear_to_m;
      r.status = "used";
    }
    range_ = r;
    if (ctx.wgt <= 0.0) {
      ++stats_.skip_uncertain;
      return;
    }
    ++stats_.used;
    const bool marks = ctx.rate_dps <= cfg_.hit_rate_max_dps;
    // the sensor: ahead of and beside the head's axis, turned with the pan
    const double hx = ctx.x + ctx.head_ahead_m * std::cos(ctx.heading);
    const double hy = ctx.y + ctx.head_ahead_m * std::sin(ctx.heading);
    const double pa = ctx.heading + ctx.pan_rad;
    const double sx = hx + cfg_.mount.ahead_m * std::cos(pa) - cfg_.mount.left_m * std::sin(pa);
    const double sy = hy + cfg_.mount.ahead_m * std::sin(pa) + cfg_.mount.left_m * std::cos(pa);
    const double tan_half = std::tan(geom_.zone_half_rad());
    const double min_half = cfg_.cone_extra_cells * cell_;
    const int fd = static_cast<int>(std::lround(cfg_.free_delta * ctx.wgt));
    for (int j = 0; j < rd.side; ++j) {
      const TofColumn& col = rd.col[j];
      const double b = pa + static_cast<double>(col.az);
      const double c0 = std::cos(b), s0 = std::sin(b);
      double free_end = std::min(static_cast<double>(col.free_m), cfg_.reach_m);
      double hit_d = 0, band = 0;
      int hd = 0;
      if (col.hit_m > 0) {
        hit_d = static_cast<double>(col.hit_m);
        band = std::max(cfg_.hit_min_band_m, static_cast<double>(col.hit_sd));
        hd = marks ? static_cast<int>(std::lround(cfg_.hit_delta * static_cast<double>(col.hit_w) * ctx.wgt)) : 0;
        if (!col.drop) free_end = std::min(free_end, hit_d - std::max(2.0 * static_cast<double>(col.hit_sd), cfg_.free_margin_m));
        if (col.drop) ++stats_.columns_drop;
        else ++stats_.columns_hit;
      } else if (free_end > 0) {
        ++stats_.columns_free_only;
      }
      if (rd.blind) free_end = std::min(free_end, cfg_.no_target_clear_m);
      if (rd.blind) hd = 0;
      const double end = std::max(free_end, hd != 0 ? hit_d + band : 0.0);
      if (!(end > cfg_.min_range_m)) continue;
      tof_wedge(sx, sy, c0, s0, cfg_.min_range_m, std::min(end, cfg_.reach_m + 0.5), tan_half, min_half, cell_, [&](int cx, int cy, double along, double lat) {
        int delta = 0;
        // free evidence only in the cone's core (a zone's edge is a mix of what is in it: a wall's corner, a leg beside the way)
        if (along < free_end) delta = lat <= along * tan_half * cfg_.free_cone_scale + 0.5 * min_half ? -fd : 0;
        else if (hd != 0 && along >= hit_d - band && along <= hit_d + band) delta = hd;
        if (delta != 0) {
          put(cx, cy, delta);
          ++stats_.cells_written;
        }
      });
    }
  }

  void note_time(std::int64_t ns) {
    stats_.ns_sum += ns;
    if (ns > stats_.ns_max) stats_.ns_max = ns;
    ++stats_.timed;
  }

 private:
  TofMapConfig cfg_;
  double cell_;
  TofGeometry geom_;
  TofRangeIn range_;
  TofStats stats_;
};

}  // namespace slam
}  // namespace rover

#endif  // ROVER_SLAM_TOF_MAP_HPP
