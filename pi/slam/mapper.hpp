// pi/slam/mapper.hpp: the map from the sonar at the odometry filter's pose (rover-bot#44, first slice).
// Plain C++ with fixed storage: the tile grid, the rings and every table are allocated in the constructor;
// on_pose(), on_state() and publish() allocate nothing, throw nothing and read no clock of their own.
//
// WHAT GOES IN. Two streams, each by its own boot-clock time: the filter's pose per camera frame
// (PoseIn, from OdomOut) and every State's sonar range and pan angle (on_state; State comes at 20 Hz).
// A reading is put on the map when a pose at or after its time has arrived: its pose is interpolated
// between the two frames around it (position and heading linearly, the heading the short way round). The
// map frame is the odometry frame (the first frame's axes); stations and corrections are #45.
//
// WHERE THE BEAM POINTS. The sonar's axis is the head's pan direction turned axis_offset_deg to the left
// (8 deg, measured 2026-12-04), and its beam reaches beam_half 30 deg to each side. State's pan is the
// firmware's applied angle and the head follows it pan_lag later (44 ms, measured; the camera frame at t
// shows State's pan from t - lag): the beam at time T points where State's pan was at T - pan_lag. The
// reading itself is taken at T, so the pose is the pose at T.
//
// THE EVIDENCE (docs/2026-12-06-sonar-map.md has the numbers). One reading says: nothing nearer than r
// anywhere in the cone, and something at r somewhere on the arc. A cell's log-odds (the grid's signed
// byte) gets, by its angle off the axis:
//   free   each reading, at once: the cells nearer than r - 1 cell, -2 between 18 and 30 deg off the axis,
//          -4 between 9 and 18, -6 within 9 (the table `layers`: nested cones, their deltas summed)
//   hit    on the arc at r, within half a cell: NOT at the reading's own axis. Every cell at distance r
//          from a sweep of readings is on some reading's arc, so arcs marked at every axis draw a circle
//          that leaves a flat wall by 13 % of the range at 30 deg off its normal (measured on the twin:
//          43 % of the occupied cells came out in free space). The sweep gives a window instead: while an
//          object is in the cone the reading holds its range, 60 deg of pan across, and the object's
//          nearest point is at the window's centre. So a reading's arc waits in a run of readings of one
//          range (see "WINDOWS" below); a run whose window can be placed marks one arc, +6 within 9 deg of
//          the window's centre and +24 more within 6; a run that cannot be (driving, a head that does not
//          sweep, no end of the window seen) marks each reading's own arc weakly (weak_hit: +1 and +2).
//   nothing beyond r, and nothing on the arc of a reading at the no-echo range (>= no_echo_m: it only
//          clears, up to clear_reach_m, where a sonar's "nothing" stops being believable)
// Cells are clamped to [clamp_lo, clamp_hi] = [-50, +100] after every update, not at the byte's +-127,
// so that evidence from somewhere else can carve a wrongly marked arc away again in a pass or two: a
// cell at the top needs about 17 free readings of the core to reach zero, and a sweep that passes over
// it gives about 20. (Repeated readings of one wall from one place saturate at +100; they do not keep
// growing, which would make a mistake permanent.)
//
// WHAT IT DOES NOT TRUST
//   LOST (or no valid pose)   the reading is dropped. Nothing is drawn while the filter says it does not know.
//   pose uncertainty          the pose's covariance only grows in the odometry frame, so the absolute number says
//                             nothing about whether this reading agrees with the map just built. What matters is
//                             the growth over the last rel_window_s (6 s): sigma_rel^2 = sigma_now^2 - sigma_6s_ago^2
//                             in position and in heading, and the beam's sideways uncertainty at range r is
//                             sqrt(sigma_pos^2 + (r sigma_heading)^2). All evidence of the reading is scaled by
//                             1 below sigma0 (3 cm), falling linearly to 0 at sigma1 (12 cm), then rounded to
//                             whole log-odds units, so a weak weight is dropped by the rounding.
//   a turning beam            the beam's angular rate is the body's turn plus the head's. Over hit_rate_max (90 deg/s)
//                             only free evidence is used (a reading is held 50 ms: 4.5 deg of smear at 90 deg/s, the
//                             size of the core), over free_rate_max (240 deg/s) the reading is dropped.
//   a jump between objects    a reading more than jump_m (15 cm) farther than the nearest one of the last 250 ms
//                             within 8 deg of pan is another object (the real sonar flips between two objects in the cone while
//                             nothing moves): it frees only up to the nearer reading's range, so the far reading cannot
//                             clear the near object. Its own arc is marked as usual.
//   a gap in the poses        no interpolation across more than 250 ms between two frames: the reading is dropped.
//   a far reading             beyond a cell the map holds as occupied on the axis the free evidence is scaled by shadow_scale (1/3), and no
//                             cell farther than free_trust_m (2 m) from the sonar is freed below far_floor (-6) by a reading alone (see
//                             MapConfig and docs/2026-12-07-sonar-no-echo.md). The firmware's 999 (no echo) never gets here: roverd
//                             turns it into "no range" on the bus, on_state() is told have_range = false, and nothing is drawn.
//
// WHAT IT SAYS ABOUT THE MAP. Every tile has a revision (the grid's): the map's revision is bumped by each
// reading that is applied, and the tiles it changed are stamped with it. publish() gives a MapSink the tiles
// changed since the last publish (their own revisions) and then the revision and the tile bounds; the
// caller decides how often (at most once a second on the bus, later). Nothing here sends anything.
#ifndef ROVER_SLAM_MAPPER_HPP
#define ROVER_SLAM_MAPPER_HPP

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <unordered_map>
#include <utility>
#include <vector>

#include "../vision/grid.hpp"
#include "body_inputs.hpp"
#include <memory>

#include "camera_range.hpp"
#include "camera_view.hpp"
#include "floor_layer.hpp"
#include "map_ledger.hpp"
#include "off_limits.hpp"
#include "odometry.hpp"
#include "surface_layer.hpp"
#include "tof_map.hpp"

namespace rover {
namespace slam {

// One beam layer: the cone of this half-width adds free_delta (subtracted) to the cells it holds that are
// freed by the reading, and hit_delta to the cells on the arc. Layers are nested and sum: list them widest first.
struct MapLayer {
  double half_deg;
  int free_delta;
  int hit_delta;
};

struct MapConfig {
  // Geometry (the twin's numbers where the rover's are not measured: the sonar's place on the head).
  double head_ahead_m = 0.08;    // the head's axis ahead of the axle (CoreConfig::odom.head_ahead_m)
  double sonar_ahead_m = 0.055;  // the sonar ahead of the head's axis, along the pan direction (the twin's; not measured on the rover)
  double pan_sign = 1.0;         // +1: a rising pan angle turns the head to the left
  double axis_offset_deg = 8.0;  // the sonar's axis left of the pan direction (measured 2026-12-04)

  // The beam: nested cones, widest first. The widest is the beam's reach (30 deg, measured on a 30 cm bin at 0.87 m).
  // free_delta is each reading's free evidence; hit_delta is the evidence of a window's arc (see "WINDOWS").
  static constexpr int kMaxLayers = 5;
  int n_layers = 5;
  MapLayer layers[kMaxLayers] = {{30.0, 2, 0}, {18.0, 2, 0}, {9.0, 2, 0}, {9.0, 0, 6}, {6.0, 0, 24}};
  // What a reading alone marks on its arc when it is not part of a window that can be placed (driving, a head
  // that does not sweep): per layer, added to the cells on the arc. Weak, because on a flat wall the arc of a
  // reading off the wall's normal is in front of the wall, not on it.
  int weak_hit[kMaxLayers] = {0, 0, 0, 1, 2};

  // Windows: a run of readings with one range as the beam sweeps across an object (docs/slam.md, "What is
  // around it: the map"). The run's ends are where the object enters and leaves the cone.
  std::int64_t run_gap_ns = 130000000;  // a longer silence between readings ends the run (a reading or two may be skipped)
  double run_step_m = 0.06;             // a change between consecutive readings above this is a jump
  double run_span_m = 0.30;             // a run does not wander more than this from its first range
  double run_flat_m = 0.015;            // the window is the part of a run within this of its nearest range (readings are whole cm)
  double run_min_width_deg = 35.0, run_max_width_deg = 100.0;  // both ends seen: the window across the beam is 60 deg, and the flat part of a wall's run reaches a few degrees past it
  double run_one_edge_min_deg = 8.0;    // one end seen: the run must cover this much, and the object sits half a beam in from that end
  double run_moved_m = 0.05;            // the sensor moved more than this over the run: no window, the readings count one by one
  double run_one_edge_scale = 0.5;      // a window placed from one end is half as sure

  // Time. The beam points where State's pan was this long before T (the head's lag, 44 ms measured); the
  // pose is looked up at T + pose_offset_ns (0).
  std::int64_t pan_lag_ns = 44000000;
  std::int64_t pose_offset_ns = 0;
  std::int64_t max_pose_gap_ns = 250000000;  // no interpolation across a longer gap between two frames

  // Range.
  double min_range_m = 0.04;     // nearer than this is the body, not the world
  double no_echo_m = 3.70;       // a reading at or beyond this is "no echo": it clears and marks nothing (real: 373 cm, 13 of 2094)
  double clear_reach_m = 3.00;   // free evidence stops here (the sensor's rated reach)
  // What a far reading may say (docs/2026-12-07-sonar-no-echo.md). The real sonar answers with one object of the cone and flips between
  // a near one and a far one (151 <-> 260 cm, 12.6 % of the readings, with nothing moving, 2026-12-07), and with no echo at all (the
  // firmware's 999, which roverd turns into "no range": the mapper never sees it) off a wall under a desk. A far reading therefore
  // says less than a near one:
  //   shadow      beyond a cell the map already holds as occupied (occupied_at) on the beam's axis, the free evidence is scaled by
  //               shadow_scale (a wall seen square-on is not carved away by the readings of the far wall that the sonar saw past it
  //               where it saw the near wall at a grazing angle or not at all; a wrong mark still goes, in about three times as many
  //               readings). 1 turns it off.
  //   far floor   a cell farther than free_trust_m from the sonar is not freed below far_floor (-6: not yet free for the planner, which
  //               wants -8) by a reading alone: it takes a reading from within free_trust_m of it, i.e. from another station nearer by,
  //               to make it floor the rover drives on. free_trust_m of 0 turns it off.
  double shadow_scale = 1.0 / 3.0;
  double free_trust_m = 2.0;
  int far_floor = -6;

  // Cells.
  float cell_m = 0.05f;
  std::size_t max_tiles = 256;
  int clamp_lo = -50, clamp_hi = 100;
  int occupied_at = 24;   // a cell at or above this counts as occupied in the maps' images and scores
  int free_at = -8;       // at or below: free

  // What it does not trust.
  double hit_rate_max_dps = 90.0, free_rate_max_dps = 240.0;
  double rel_window_s = 6.0;
  double sigma0_m = 0.03, sigma1_m = 0.12;
  double jump_m = 0.15;
  std::int64_t jump_dt_ns = 250000000;
  double jump_pan_deg = 8.0;

  // The camera's floor (floor_layer.hpp). Off unless asked: with it off the mapper is the sonar mapper, cell for cell.
  FloorConfig floor;

  // The time-of-flight sensor's depth grid (tof_map.hpp, rover-bot#143): off unless asked. Its evidence goes where the sonar's does (the sonar's
  // own grid with the camera on, so the camera's fusion applies to it as it does to the sonar's).
  TofMapConfig tof;

  // The surface and stuck layers (surface_layer.hpp, docs/2026-12-07-surfaces-and-breakaway.md): two more grids of the same cells,
  // beside the occupancy grid and never mixed into it.
  //   surface  the motor model's gain (mean of the two sides, m/s per volt), quantised from gain_lo -> 1 to gain_hi -> 127 and blended
  //            into the cells under the body by 1/2^surface_shift, but only from a HEALTHY frame: the pose valid, the wheels driven,
  //            the body moving (|v| over surface_min_v), not LOST, VISION_LOST, STUCK or SLIP, the heading's sigma under
  //            surface_max_sigma_h and the gains' sigma under surface_max_sigma_gain (the filter has learned them: its prior is 0.04)
  //   stuck    mark_stuck(): stuck_delta added in the strip stuck_depth_m ahead of the body; a healthy frame at speed over a marked cell
  //            takes stuck_clear off it (a mark fades when the rover has driven over it, and is halved when a saved map is loaded)
  bool surface_layers = true;
  BodyBox body;
  float gain_lo = 0.02f, gain_hi = 0.20f;
  int surface_shift = 3;
  double surface_min_v = 0.03;
  double surface_max_sigma_h = 0.15, surface_max_sigma_gain = 0.03;
  int stuck_delta = 40, stuck_clear = 6;
  float stuck_depth_m = 0.15f;

  // The ledger (map_ledger.hpp, rover-bot#45): what the occupancy grid and the camera's layer drew, epoch by epoch between stations, so that a correction
  // can move what was drawn with the stations it was drawn from (reanchor()). The cells it may keep in all (4 bytes each); 0: none, the mapper as it was.
  // The surface and stuck layers are not in it (they are not moved).
  std::size_t ledger_max_entries = 0;
};

// The filter's pose at one frame, the part the mapper needs.
struct PoseIn {
  std::int64_t t_ns = 0;
  bool valid = false;
  double x = 0, y = 0, heading = 0;  // the axle's middle, odometry frame, rad
  double w = 0;                      // turning speed, rad/s, left positive
  double var_x = 0, var_y = 0, var_h = 0;
  std::uint32_t flags = 0;           // OdomFlag
  // What the stations (station.hpp) take from the filter besides the pose: the forward speed, whether the
  // wheels are driven, and the whole 3 x 3 covariance of (x, y, heading), row-major (var_x, var_y and var_h
  // are its diagonal).
  double v = 0;
  bool driven = false;
  double cov[9] = {0, 0, 0, 0, 0, 0, 0, 0, 0};
  // The motor model's gains and their uncertainty, for the surface layer (0 gain: none; the stand-ins of the tests leave them 0).
  double gain_l = 0, gain_r = 0, sigma_gain = 0;
};

inline PoseIn pose_from(const OdomOut& o) {
  PoseIn p;
  p.t_ns = o.t_ns;
  p.valid = o.valid;
  p.x = o.x;
  p.y = o.y;
  p.heading = o.heading;
  p.w = o.w;
  p.var_x = o.pose_cov[0];
  p.var_y = o.pose_cov[4];
  p.var_h = o.pose_cov[8];
  p.flags = o.flags;
  p.v = o.v;
  p.driven = o.driven;
  for (int k = 0; k < 9; ++k) p.cov[k] = o.pose_cov[k];
  p.gain_l = o.gain_l;
  p.gain_r = o.gain_r;
  p.sigma_gain = std::fmax(o.sigma_gain_l, o.sigma_gain_r);
  return p;
}

// The tiles a map's change consists of: a revision, the tile, and the tile's 4096 cells.
struct MapBounds {
  bool empty = true;
  int tx0 = 0, ty0 = 0, tx1 = 0, ty1 = 0;  // inclusive, in tiles
};

class MapSink {
 public:
  virtual ~MapSink() = default;
  // A tile that changed since the last publish: its coordinates (tile units), its revision, its cells (4096
  // signed bytes, row-major, x fastest; valid for the call).
  virtual void on_tile(int tx, int ty, std::uint64_t revision, const std::int8_t* cells) = 0;
  // After the tiles of one publish: the map's revision and the extent of its tiles.
  virtual void on_published(std::uint64_t revision, const MapBounds& bounds) = 0;
  // A tile of the surface (layer 1), the stuck layer (layer 2) or the off-limits layer (layer 3) that changed since the last publish (all of them in the first),
  // with the layer grid's own tile revision; the cells are the saved bytes (docs/2026-12-07-layers-on-the-bus.md). A sink that does
  // not draw the layers ignores them. Called between on_tile and on_published, so `revision` there counts them.
  virtual void on_layer_tile(int layer, int tx, int ty, std::uint64_t revision, const std::int8_t* cells) {
    (void)layer;
    (void)tx;
    (void)ty;
    (void)revision;
    (void)cells;
  }
};

struct MapStats {
  std::uint64_t states = 0;          // State samples taken in
  std::uint64_t readings = 0;        // of them with a range
  std::uint64_t used = 0;            // readings put on the map
  std::uint64_t hits = 0;            // of those, with an arc marked
  std::uint64_t clear_only = 0;      // of those, at no-echo range
  std::uint64_t hits_dropped_turn = 0;  // used, but the beam turned too fast for an arc
  std::uint64_t jumps = 0;           // used, with free evidence cut at the nearer reading
  std::uint64_t weakened = 0;        // used, with its evidence scaled down by pose uncertainty
  std::uint64_t shadowed = 0;        // used, with free evidence scaled down beyond an occupied cell on its axis
  std::uint64_t far_limited = 0;     // used, with free evidence beyond free_trust_m held at far_floor
  std::uint64_t skip_no_pan = 0, skip_no_pose = 0, skip_pose_gap = 0, skip_lost = 0, skip_range = 0, skip_turn = 0,
                skip_uncertain = 0;
  std::uint64_t runs_two_edges = 0, runs_one_edge = 0, runs_unplaced = 0;  // windows put on the map as an arc (both ends seen, one end seen) and runs read reading by reading
  std::uint64_t dropped_pending = 0;   // readings lost because the pose never came and the ring wrapped
  std::uint64_t tiles_refused = 0;     // a tile was needed and max_tiles were in use
  std::uint64_t cells_changed = 0;
  std::uint64_t surface_stamps = 0, surface_skipped = 0, stuck_marks = 0;  // the surface layer: frames stamped and frames not healthy; stuck marks made
  std::int64_t ns_sum = 0, ns_max = 0;  // per applied reading, when a clock was given
  std::uint64_t timed = 0;
};

using MapClockFn = std::int64_t (*)();

class Mapper {
 public:
  explicit Mapper(const MapConfig& cfg = MapConfig())
      : cfg_(cfg), grid_(cfg.cell_m, cfg.max_tiles), poses_(128), states_(256) {
    if (cfg_.floor.enabled) {
      cfg_.floor.cell_m = static_cast<double>(cfg_.cell_m);
      cfg_.floor.lens_height_m = cfg_.floor.camera.height_m;
      sonar_.reset(new TileGrid(cfg_.cell_m, cfg_.max_tiles));
      floor_.reset(new FloorLayer(cfg_.floor));
      fp_.reset(new FloorPend[kFloorPending]);
    }
    if (cfg_.tof.enabled) {
      tof_.reset(new TofLayer(cfg_.tof, static_cast<double>(cfg_.cell_m)));
      tp_.reset(new TofPend[kTofPending]);
    }
    if (cfg_.surface_layers) {
      surface_.reset(new TileGrid(cfg_.cell_m, cfg_.max_tiles));
      stuck_.reset(new TileGrid(cfg_.cell_m, cfg_.max_tiles));
      off_.reset(new TileGrid(cfg_.cell_m, cfg_.max_tiles));
    }
    // Nested layers need to be widest first: sort by width (insertion, at most four).
    for (int i = 1; i < cfg_.n_layers; ++i)
      for (int j = i; j > 0 && cfg_.layers[j].half_deg > cfg_.layers[j - 1].half_deg; --j) std::swap(cfg_.layers[j], cfg_.layers[j - 1]);
    for (int k = 0; k < cfg_.n_layers; ++k) {
      const double h = cfg_.layers[k].half_deg * kPi / 180.0 + 1e-6;
      lsin_[k] = std::sin(h);
      lcos_[k] = std::cos(h);
    }
    if (cfg_.ledger_max_entries > 0) {
      const TileGrid* g[MapLedger::kMaxGrids] = {nullptr, nullptr};
      const int n = ledger_grids_const(g);
      ledger_.reset(new MapLedger(g, n, cfg_.ledger_max_entries));
    }
  }

  void set_sink(MapSink* s) { sink_ = s; }
  void set_clock(MapClockFn c) { clock_ = c; }

  // The filter's pose at a frame, in time order (an earlier time than the last is refused).
  void on_pose(const PoseIn& p) {
    if (surface_) stamp_layers(p);
    if (poses_.push(p.t_ns, p)) {
      drain(false);
      drain_tof(false);
    }
  }

  // ---- the time-of-flight sensor (tof_map.hpp) ----
  bool tof_on() const { return tof_ != nullptr; }
  // What the frame just dealt with says straight ahead of the body (seq 0 until there is one), and the layer's counts.
  const TofRangeIn& tof_range() const { return tof_range_; }
  const TofLayer* tof_layer() const { return tof_.get(); }
  // One frame, stamped at the end of its read on the boot clock. It is dealt with when its pose and the States around it have arrived; at
  // most kTofPending wait, and a newer frame pushes the oldest out (counted).
  void on_tof_frame(const TofFrame& f) {
    if (!tof_) return;
    if (tof_n_ >= kTofPending) {
      tof_head_ = (tof_head_ + 1) % kTofPending;
      --tof_n_;
      ++tof_dropped_;
    }
    TofPend& s = tp_[(tof_head_ + tof_n_) % kTofPending];
    s.t = static_cast<std::int64_t>(f.boot_ns) + cfg_.tof.time_offset_ns;
    s.f = f;
    ++tof_n_;
    drain_tof(false);
  }
  std::uint64_t tof_dropped() const { return tof_dropped_; }

  // ---- the surface and stuck layers ----
  // Both are the mapper's own grids (the same cell size as the occupancy grid; null with MapConfig::layers off). Written here, on the
  // thread that feeds the mapper; read by the explorer's planner on that thread, saved by the keeper on it, and (not yet) put on the bus.
  const TileGrid* surface_grid() const { return surface_.get(); }
  const TileGrid* stuck_grid() const { return stuck_.get(); }
  // A leg ended STUCK or blocked with the body's front at (x, y) facing `heading` (the map's frame): marks the strip ahead.
  void mark_stuck(double x, double y, double heading) {
    if (!stuck_) return;
    stuck_->begin_revision();  // the tiles it writes are stamped newer than the last publish (the bus sends what changed)
    if (stamp_stuck(*stuck_, x, y, heading, cfg_.body, cfg_.stuck_depth_m, cfg_.stuck_delta) > 0) ++stats_.stuck_marks;
  }
  // A saved map's layers (null: none): its cells become this run's; the stuck marks are halved (a mark is a guess about an obstacle
  // that may have moved, so a map that is loaded again trusts it half as much), the surface is taken as it was.
  bool load_layers(const TileGrid* surface, const TileGrid* stuck) {
    bool ok = true;
    if (surface_ && surface != nullptr && surface->cell_m() == surface_->cell_m() && surface_->tiles() == 0)
      surface->for_each_tile([&](int tx, int ty, const std::int8_t* cells) { ok = surface_->load_tile(tx, ty, cells, surface->tile_revision(tx, ty)) && ok; });
    if (stuck_ && stuck != nullptr && stuck->cell_m() == stuck_->cell_m() && stuck_->tiles() == 0)
      stuck->for_each_tile([&](int tx, int ty, const std::int8_t* cells) {
        std::int8_t half[TileGrid::kTileCells];
        for (std::size_t i = 0; i < TileGrid::kTileCells; ++i) half[i] = static_cast<std::int8_t>(cells[i] > 0 ? (cells[i] + 1) / 2 : 0);
        ok = stuck_->load_tile(tx, ty, half, stuck->tile_revision(tx, ty)) && ok;
      });
    // the loaded tiles carry the revisions of the run that made them: the counters go up to them, so a tile written now is newer
    if (surface_ && surface != nullptr) surface_->restore_revision(surface->revision());
    if (stuck_ && stuck != nullptr) stuck_->restore_revision(stuck->revision());
    return ok;
  }

  // ---- the off-limits layer ----
  // The rectangles the rover keeps out of (the configured list, a continued map's, or the console's SET_OFF_LIMITS: explore_service.hpp)
  // as a layer of their own: 1 in each cell whose centre a rectangle covers (OffLimits::for_each_cell's rule at the map's cell size),
  // 0 elsewhere, over the tiles the occupancy grid has; a tile the grid gains is drawn at the next publish (update_off_layer). Null with
  // MapConfig::surface_layers off. A tile whose cells change is stamped with a new revision of the layer's grid, so a change of the list
  // is a new map revision whose changed tiles carry it. On the mapper's thread, like the other layers.
  void set_off_limits(const OffLimits& list) {
    off_list_ = list;
    off_dirty_ = true;
    update_off_layer();
  }
  const OffLimits& off_limits() const { return off_list_; }
  const TileGrid* off_limits_grid() const { return off_.get(); }
  // Draws the layer again when the list changed or the occupancy grid has gained tiles since it was last drawn (cheap otherwise).
  void update_off_layer() {
    if (!off_ || (!off_dirty_ && grid_.tiles() == off_drawn_tiles_)) return;
    off_dirty_ = false;
    off_drawn_tiles_ = grid_.tiles();
    const double cell = static_cast<double>(grid_.cell_m());
    bool begun = false;
    std::int8_t want[TileGrid::kTileCells];
    grid_.for_each_tile([&](int tx, int ty, const std::int8_t*) {
      std::memset(want, 0, sizeof want);
      bool any = false;
      const int bx = tx * 64, by = ty * 64;
      for (std::size_t k = 0; k < off_list_.size(); ++k) {
        int cx0 = 0, cx1 = 0, cy0 = 0, cy1 = 0;
        if (!OffLimits::cell_range(off_list_.at(k), cell, &cx0, &cx1, &cy0, &cy1)) continue;
        cx0 = std::max(cx0, bx);
        cx1 = std::min(cx1, bx + 63);
        cy0 = std::max(cy0, by);
        cy1 = std::min(cy1, by + 63);
        for (int cy = cy0; cy <= cy1; ++cy)
          for (int cx = cx0; cx <= cx1; ++cx) {
            want[(cy - by) * 64 + (cx - bx)] = 1;
            any = true;
          }
      }
      const bool have = off_->tile_revision(tx, ty) != 0;  // (its tiles are made after a begin_revision: never at revision 0)
      if (!have && !any) return;
      if (have && std::memcmp(off_->tile_cells(tx, ty), want, sizeof want) == 0) return;
      if (!begun) {
        off_->begin_revision();
        begun = true;
      }
      std::int8_t* c = off_->tile_cells(tx, ty);
      if (c == nullptr) return;  // (as many tiles as the occupancy grid: never refused)
      std::memcpy(c, want, sizeof want);
      off_->mark_changed(tx, ty);
    });
  }

  // The map's revision as the bus has it: one counter for the occupancy grid and the layers (each only goes up, so the sum does, and
  // it rises with every change in any of them; with no layer written it is the occupancy grid's own revision).
  std::uint64_t map_revision() const {
    return grid_.revision() + (surface_ ? surface_->revision() : 0) + (stuck_ ? stuck_->revision() : 0) + (off_ ? off_->revision() : 0);
  }

  // State's pan angle at t_ns (the head's own: the caller subtracts the lag and applies the sign), from the States the mapper still holds.
  bool pan_at_time(std::int64_t t_ns, double* deg) const { return pan_at(t_ns, deg); }

  // One State: its time on the boot clock, and the pan angle and the range it carried (either may be absent).
  void on_state(std::int64_t t_ns, bool have_pan, double pan_deg, bool have_range, double range_cm) {
    ++stats_.states;
    Sample s;
    s.have_pan = have_pan;
    s.pan_deg = pan_deg;
    s.have_range = have_range;
    s.range_cm = range_cm;
    if (states_.push(t_ns, s)) ++pushed_;
    drain(false);
    drain_tof(false);
  }

  // The input has ended: puts on the map what the last pose allows and gives up on the rest.
  void finish() {
    drain(true);
    run_close(false);
    drain_floor(true);
    drain_tof(true);
  }

  // ---- the camera's floor ----
  // True when the camera layer is on (MapConfig::floor.enabled).
  bool floor_on() const { return floor_ != nullptr; }
  // The image's size, before the first frame; false when it does not fit (or the layer is off).
  bool floor_set_image(int w, int h) { return floor_ && floor_->set_image(w, h); }
  const FloorGeometry* floor_geometry() const { return floor_ ? &floor_->geometry() : nullptr; }
  const FloorLayer* floor() const { return floor_.get(); }
  // A continued map's saved floor model (floor_model_store.hpp), before the mapper's thread starts. False with no camera floor.
  bool load_floor_model(const FloorModel& m) {
    if (!floor_) return false;
    floor_->load_model(m);
    return true;
  }
  // What the camera said straight ahead of the body at the last frame dealt with (camera_range.hpp; seq 0 until there is one).
  const CameraRangeIn& camera_range() const { return cam_range_; }
  // What the same frame said band by band, for the console's overlay (camera_view.hpp): kept for each frame only when asked (slam_camera_view).
  void set_camera_view(bool on) { cam_view_on_ = on; }
  const CameraViewBands& camera_view() const { return cam_view_; }
  // The sonar's own grid (the published one is the fusion of it with the camera's): the same grid when the camera is off.
  const TileGrid& sonar_grid() const { return sonar_ ? *sonar_ : grid_; }
  void set_floor_observer(FloorObserver* o) { floor_observer_ = o; }
  FloorObserver* floor_observer() const { return floor_observer_; }

  // A frame's cells (floor_features), taken at the frame's time. It is dealt with when its pose and the States around it have
  // arrived. At most kFloorPending wait; a newer frame pushes the oldest out (counted).
  void on_floor_frame(std::int64_t t_ns, const FloorFeatures& f) {
    if (!floor_) return;
    if (fp_n_ >= kFloorPending) {
      fp_head_ = (fp_head_ + 1) % kFloorPending;
      --fp_n_;
      floor_->count_dropped();
    }
    FloorPend& s = fp_[(fp_head_ + fp_n_) % kFloorPending];
    s.t = t_ns;
    s.f = f;
    ++fp_n_;
    drain_floor(false);
  }

  // The tiles changed since the last publish go to the sink, then the revision and bounds.
  void publish() {
    if (sink_ == nullptr) return;
    const std::uint64_t since = published_rev_;
    grid_.for_each_changed_since(since, [&](int tx, int ty, const std::int8_t* cells) {
      sink_->on_tile(tx, ty, grid_.tile_revision(tx, ty), cells);
    });
    published_rev_ = grid_.revision();
    // The layers, the same way: every tile in the first publish (a loaded layer's tiles carry old revisions), then the changed ones.
    update_off_layer();
    for (int k = 0; k < 3; ++k) {
      const TileGrid* g = k == 0 ? surface_.get() : k == 1 ? stuck_.get() : off_.get();
      if (g == nullptr) continue;
      if (!layers_published_) {
        g->for_each_tile([&](int tx, int ty, const std::int8_t* cells) { sink_->on_layer_tile(k + 1, tx, ty, g->tile_revision(tx, ty), cells); });
      } else {
        g->for_each_changed_since(layer_published_rev_[k], [&](int tx, int ty, const std::int8_t* cells) {
          sink_->on_layer_tile(k + 1, tx, ty, g->tile_revision(tx, ty), cells);
        });
      }
      layer_published_rev_[k] = g->revision();
    }
    layers_published_ = true;
    published_wire_rev_ = map_revision();
    sink_->on_published(published_wire_rev_, bounds_);
  }

  // The map revision (map_revision()) the last publish() brought a sink up to (0 before the first).
  std::uint64_t published_revision() const { return published_wire_rev_; }

  const TileGrid& grid() const { return grid_; }
  const MapBounds& bounds() const { return bounds_; }

  // Starts from a saved map: its tiles (with their revisions) become this map's, before any reading. The first
  // publish() then sends every one of them. False when the cell size differs or the tiles do not fit.
  bool load_grid(const TileGrid& src) {
    if (src.cell_m() != grid_.cell_m() || grid_.tiles() != 0 || src.tiles() > cfg_.max_tiles) return false;
    bool ok = true;
    src.for_each_tile([&](int tx, int ty, const std::int8_t* cells) {
      ok = grid_.load_tile(tx, ty, cells, src.tile_revision(tx, ty)) && ok;
      if (sonar_) ok = sonar_->load_tile(tx, ty, cells, src.tile_revision(tx, ty)) && ok;  // a saved map is the sonar's to start from
      note_tile(tx, ty);
    });
    grid_.restore_revision(src.revision());
    if (ledger_) {  // the saved map is the ledger's base: never moved by a correction of this run's stations
      const TileGrid* g[MapLedger::kMaxGrids] = {nullptr, nullptr};
      ledger_grids_const(g);
      ledger_->close(g, EpochTag());
    }
    return ok;
  }

  // ---- the ledger (map_ledger.hpp, rover-bot#45, the re-anchor) ----
  // On with MapConfig::ledger_max_entries, until it is full.
  bool ledger_on() const { return ledger_ != nullptr && !ledger_->overflowed(); }
  const MapLedger* ledger() const { return ledger_.get(); }
  MapLedger* ledger_mut() { return ledger_.get(); }  // (measures: slam-live)
  // An epoch ends (a station's work, before its correction): what was drawn since the last one is kept with `tag`. False when the ledger is off or full.
  bool ledger_close(const EpochTag& tag) {
    if (!ledger_on()) return false;
    const TileGrid* g[MapLedger::kMaxGrids] = {nullptr, nullptr};
    ledger_grids_const(g);
    return ledger_->close(g, tag);
  }
  // THE RE-ANCHOR: the occupancy grid (with the camera: the sonar's grid and the camera's layer, then their fusion) made again from the ledger with each
  // epoch moved by `moves` (MapLedger::redraw), in one new revision with every tile stamped. What the live input had pending is dropped, as after a
  // redraw (it was in the old frame). The surface, stuck and off-limits layers stay. False, with nothing changed, when the ledger is off or full or
  // the moved map does not fit the tiles.
  template <class MoveFn>
  bool reanchor(MoveFn&& moves) {
    if (!ledger_on()) return false;
    TileGrid* g[MapLedger::kMaxGrids] = {nullptr, nullptr};
    int lo[MapLedger::kMaxGrids] = {cfg_.clamp_lo, cfg_.floor.cam_lo}, hi[MapLedger::kMaxGrids] = {cfg_.clamp_hi, cfg_.floor.cam_hi};
    g[0] = sonar_ ? sonar_.get() : &grid_;
    if (floor_) g[1] = floor_->camera_grid_mut();
    if (!ledger_->redraw(g, lo, hi, moves)) return false;
    if (floor_) fuse_all();
    else grid_.for_each_tile([&](int tx, int ty, const std::int8_t*) { note_tile(tx, ty); });
    drop_pending();
    ++redraws_;
    return true;
  }
  // A REDRAW (the stations' poses were corrected: corrector.hpp, live_correction.hpp). `fresh` is a mapper of the same
  // configuration (camera floor off) that was given the stations' sweeps at their corrected poses. Every cell this map has
  // becomes what `fresh` has, in ONE new revision: tiles `fresh` does not have are zeroed (kept, not dropped: the bus
  // consumers' copies are tiles that are never removed), tiles it has are copied, all stamped changed. What the live input had
  // pending (poses, States, the run being followed, frames waiting) is dropped: it was in the old frame. The camera layer's
  // own marks are not kept anywhere per station, so they are cleared with the rest (the layer's learned colour model stays).
  // False when `fresh` needs more tiles than are left.
  bool adopt_redraw(const Mapper& fresh) {
    if (fresh.grid_.cell_m() != grid_.cell_m()) return false;
    grid_.begin_revision();
    const auto zero_all = [](TileGrid* g) {
      std::vector<std::pair<int, int>> keys;
      g->for_each_tile([&](int tx, int ty, const std::int8_t*) { keys.emplace_back(tx, ty); });
      for (const auto& k : keys) {
        std::memset(g->tile_cells(k.first, k.second), 0, TileGrid::kTileCells);
        g->mark_changed(k.first, k.second);
      }
    };
    zero_all(&grid_);
    if (sonar_) zero_all(sonar_.get());
    bool ok = true;
    fresh.grid_.for_each_tile([&](int tx, int ty, const std::int8_t* cells) {
      std::int8_t* d = grid_.tile_cells(tx, ty);
      if (d == nullptr) {
        ok = false;
        return;
      }
      std::memcpy(d, cells, TileGrid::kTileCells);
      grid_.mark_changed(tx, ty);
      if (sonar_) {
        std::int8_t* s = sonar_->tile_cells(tx, ty);
        if (s != nullptr) {
          std::memcpy(s, cells, TileGrid::kTileCells);
          sonar_->mark_changed(tx, ty);
        }
      }
      note_tile(tx, ty);
    });
    drop_pending();
    ++redraws_;
    return ok;
  }
  std::uint64_t redraws() const { return redraws_; }

  const MapStats& stats() const { return stats_; }
  const MapConfig& config() const { return cfg_; }

 private:
  static constexpr double kPi = 3.14159265358979323846;

  // What the live input had pending (poses, States, the run being followed, frames waiting): dropped after a redraw or a re-anchor, being in the old frame.
  void drop_pending() {
    poses_.reset();
    states_.reset();
    done_ = pushed_;
    run_n_ = 0;
    run_dir_ = 0;
    run_start_real_ = false;
    have_prev_ = false;
    fp_n_ = 0;
    tof_n_ = 0;
  }
  // The grids the ledger keeps: the sonar's (the published one without the camera) and the camera's layer. Their number.
  int ledger_grids_const(const TileGrid** g) const {
    g[0] = sonar_ ? sonar_.get() : &grid_;
    if (!floor_) return 1;
    g[1] = &floor_->camera_grid();
    return 2;
  }
  // The published grid made again from the sonar's and the camera's, every tile (after a re-anchor), stamped in one revision.
  void fuse_all() {
    struct Src {
      int tx = 0, ty = 0;
      const std::int8_t* s = nullptr;
      const std::int8_t* c = nullptr;
    };
    std::unordered_map<std::uint64_t, Src> src;  // every tile of the three grids (a tile neither layer has is zeroed, and kept)
    const auto at = [&](int tx, int ty) -> Src& {
      Src& r = src[static_cast<std::uint64_t>(static_cast<std::uint32_t>(tx)) << 32 | static_cast<std::uint32_t>(ty)];
      r.tx = tx;
      r.ty = ty;
      return r;
    };
    sonar_->for_each_tile([&](int tx, int ty, const std::int8_t* c) { at(tx, ty).s = c; });  // (tile storage never moves)
    floor_->camera_grid().for_each_tile([&](int tx, int ty, const std::int8_t* c) { at(tx, ty).c = c; });
    grid_.for_each_tile([&](int tx, int ty, const std::int8_t*) { at(tx, ty); });
    grid_.begin_revision();
    for (const auto& kv : src) {
      const Src& r = kv.second;
      std::int8_t* f = grid_.tile_cells(r.tx, r.ty);
      if (f == nullptr) {
        ++stats_.tiles_refused;
        continue;
      }
      for (std::size_t i = 0; i < TileGrid::kTileCells; ++i)
        f[i] = static_cast<std::int8_t>(floor_fuse(r.s != nullptr ? r.s[i] : 0, r.c != nullptr ? r.c[i] : 0, cfg_.floor.hold_at));
      grid_.mark_changed(r.tx, r.ty);
      note_tile(r.tx, r.ty);
    }
  }

  // The body's grip into the cells under it, and the marks it has driven over out of the stuck layer, from a healthy frame only.
  void stamp_layers(const PoseIn& p) {
    const bool gains = p.gain_l > 0.0 && p.gain_r > 0.0;
    const bool healthy = p.valid && p.driven && gains && std::fabs(p.v) >= cfg_.surface_min_v &&
                         (p.flags & (kFlagLost | kFlagVisionLost | kFlagStuck | kFlagSlip)) == 0 &&
                         std::sqrt(std::fmax(p.var_h, 0.0)) <= cfg_.surface_max_sigma_h && p.sigma_gain <= cfg_.surface_max_sigma_gain;
    if (!healthy) {
      ++stats_.surface_skipped;
      return;
    }
    const std::int8_t q = quantise_gain(static_cast<float>(0.5 * (p.gain_l + p.gain_r)), cfg_.gain_lo, cfg_.gain_hi);
    if (q != 0) surface_->begin_revision();  // the bus sends the tiles stamped newer than its last publish
    if (stamp_surface(*surface_, p.x, p.y, p.heading, cfg_.body, q, cfg_.surface_shift) > 0) ++stats_.surface_stamps;
    if (stuck_ && p.v > 0 && stuck_->tiles() > 0) {
      stuck_->begin_revision();
      unstamp_stuck(*stuck_, p.x, p.y, p.heading, cfg_.body, cfg_.stuck_clear);
    }
  }

  static constexpr int kMaxRun = 160;  // 8 s of readings; a longer run is closed unplaced
  struct RunPt {
    std::int64_t t = 0, prev_t = 0;
    double sx = 0, sy = 0, bearing = 0, r = 0, wgt = 0;
    double hx = 0, hy = 0;  // the head's axis (the sonar's place turns with the pan; the body's motion is the head's)
    double prev_r = -1;     // the range of the reading just before this one (< 0: none)
  };

  struct Sample {
    bool have_pan = false;
    double pan_deg = 0;
    bool have_range = false;
    double range_cm = 0;
  };

  static double wrap(double a) {
    while (a > kPi) a -= 2 * kPi;
    while (a <= -kPi) a += 2 * kPi;
    return a;
  }

  // State's pan angle at t_ns, interpolated; the last is held for 150 ms. False when there is none.
  bool pan_at(std::int64_t t_ns, double* deg) const {
    long a = states_.at_or_before(t_ns);
    while (a >= 0 && !states_.value(static_cast<std::size_t>(a)).have_pan) --a;
    if (a < 0) return false;
    long b = a + 1;
    while (b < static_cast<long>(states_.size()) && !states_.value(static_cast<std::size_t>(b)).have_pan) ++b;
    const std::size_t ka = static_cast<std::size_t>(a);
    const double va = states_.value(ka).pan_deg;
    if (b >= static_cast<long>(states_.size())) {
      if (t_ns - states_.time(ka) > 150000000) return false;
      *deg = va;
      return true;
    }
    const std::size_t kb = static_cast<std::size_t>(b);
    const double span = static_cast<double>(states_.time(kb) - states_.time(ka));
    const double f = span > 0 ? static_cast<double>(t_ns - states_.time(ka)) / span : 0.0;
    *deg = va + (states_.value(kb).pan_deg - va) * f;
    return true;
  }

  void drain(bool final) {
    while (pushed_ > done_) {
      const std::uint64_t oldest = pushed_ - states_.size();
      if (done_ < oldest) {  // the ring wrapped over readings still waiting for a pose
        stats_.dropped_pending += oldest - done_;
        done_ = oldest;
        continue;
      }
      const std::size_t k = static_cast<std::size_t>(done_ - oldest);
      const std::int64_t tq = states_.time(k) + cfg_.pose_offset_ns;
      if (poses_.size() == 0 || tq > poses_.last_time()) {
        if (!final) return;  // the pose after it has not come yet
        if (states_.value(k).have_range) {
          ++stats_.readings;
          ++stats_.skip_no_pose;
        }
        ++done_;
        continue;
      }
      if (states_.value(k).have_range) apply(k, tq);
      ++done_;
    }
  }

  // Puts the reading at ring index k, whose pose time is tq, on the map.
  void apply(std::size_t k, std::int64_t tq) {
    ++stats_.readings;
    const std::int64_t t0 = clock_ != nullptr ? clock_() : 0;
    const std::int64_t tt = states_.time(k);
    const Sample& s = states_.value(k);
    const double r = s.range_cm * 0.01;
    if (!(r >= cfg_.min_range_m)) {
      ++stats_.skip_range;
      return;
    }

    // The pose at tq, between the frames around it.
    const long ia = poses_.at_or_before(tq);
    if (ia < 0) {
      ++stats_.skip_no_pose;
      return;
    }
    const PoseIn& a = poses_.value(static_cast<std::size_t>(ia));
    const std::int64_t ta = poses_.time(static_cast<std::size_t>(ia));
    PoseIn p = a;
    if (ta != tq) {
      if (static_cast<std::size_t>(ia) + 1 >= poses_.size()) {
        ++stats_.skip_no_pose;
        return;
      }
      const PoseIn& b = poses_.value(static_cast<std::size_t>(ia) + 1);
      const std::int64_t tb = poses_.time(static_cast<std::size_t>(ia) + 1);
      if (tb - ta > cfg_.max_pose_gap_ns) {
        ++stats_.skip_pose_gap;
        return;
      }
      if (!b.valid || (b.flags & kFlagLost)) {
        ++stats_.skip_lost;
        return;
      }
      const double f = static_cast<double>(tq - ta) / static_cast<double>(tb - ta);
      p.x = a.x + (b.x - a.x) * f;
      p.y = a.y + (b.y - a.y) * f;
      p.heading = wrap(a.heading + wrap(b.heading - a.heading) * f);
      p.w = a.w + (b.w - a.w) * f;
      p.var_x = std::max(a.var_x, b.var_x);
      p.var_y = std::max(a.var_y, b.var_y);
      p.var_h = std::max(a.var_h, b.var_h);
    }
    if (!a.valid || (a.flags & kFlagLost)) {
      ++stats_.skip_lost;
      return;
    }

    // The beam: where the head was, and how fast it turns.
    const std::int64_t tp = tt - cfg_.pan_lag_ns;
    double pan = 0, pan_a = 0, pan_b = 0;
    if (!pan_at(tp, &pan)) {
      ++stats_.skip_no_pan;
      return;
    }
    const double dt_rate = 0.05;
    const std::int64_t half = static_cast<std::int64_t>(dt_rate * 1e9);
    const bool ok_a = pan_at(tp - half, &pan_a), ok_b = pan_at(tp + half, &pan_b);
    double pan_rate = 0;  // deg/s
    if (ok_a && ok_b) pan_rate = (pan_b - pan_a) / (2 * dt_rate);
    else if (ok_a) pan_rate = (pan - pan_a) / dt_rate;
    else if (ok_b) pan_rate = (pan_b - pan) / dt_rate;
    const double rate_dps = std::fabs(p.w * 180.0 / kPi + cfg_.pan_sign * pan_rate);
    if (rate_dps > cfg_.free_rate_max_dps) {
      ++stats_.skip_turn;
      return;
    }
    const bool arc_ok = rate_dps <= cfg_.hit_rate_max_dps;

    const double pan_rad = cfg_.pan_sign * pan * kPi / 180.0;
    const double hx = p.x + cfg_.head_ahead_m * std::cos(p.heading);
    const double hy = p.y + cfg_.head_ahead_m * std::sin(p.heading);
    const double sx = hx + cfg_.sonar_ahead_m * std::cos(p.heading + pan_rad);
    const double sy = hy + cfg_.sonar_ahead_m * std::sin(p.heading + pan_rad);
    const double bearing = wrap(p.heading + pan_rad + cfg_.axis_offset_deg * kPi / 180.0);

    // The range's meaning.
    const bool no_echo = r >= cfg_.no_echo_m;
    double free_to = std::min(r, cfg_.clear_reach_m) - static_cast<double>(cfg_.cell_m);
    const double hit_r = no_echo ? 0.0 : r;
    bool jumped = false;
    // The nearest range of the last jump_dt at about this pan stands for the near object: every farther reading in
    // that time is cut at it, not only the first after the flip.
    if (have_prev_ && tt - near_t_ < cfg_.jump_dt_ns && std::fabs(pan - near_pan_) < cfg_.jump_pan_deg &&
        r - near_r_ > cfg_.jump_m) {
      jumped = true;
      free_to = std::min(free_to, near_r_ - static_cast<double>(cfg_.cell_m));
    } else if (!have_prev_ || r <= near_r_ + cfg_.jump_m || tt - near_t_ >= cfg_.jump_dt_ns ||
               std::fabs(pan - near_pan_) >= cfg_.jump_pan_deg) {
      near_r_ = r;
      near_t_ = tt;
      near_pan_ = pan;
    }
    const double before_r = have_prev_ ? prev_r_ : -1.0;
    const std::int64_t before_t = prev_t_;
    have_prev_ = true;
    prev_t_ = tt;
    prev_r_ = r;
    prev_pan_ = pan;

    // The pose's uncertainty grown over the last rel_window_s, at the beam's reach.
    const long io = poses_.at_or_before(tq - static_cast<std::int64_t>(cfg_.rel_window_s * 1e9));
    const PoseIn& o = poses_.value(static_cast<std::size_t>(io < 0 ? 0 : io));
    const double vpos = std::max(0.0, 0.5 * (p.var_x + p.var_y) - 0.5 * (o.var_x + o.var_y));
    const double vh = std::max(0.0, p.var_h - o.var_h);
    const double reach = std::min(r, cfg_.clear_reach_m);
    const double sigma = std::sqrt(vpos + reach * reach * vh);
    double wgt = 1.0;
    if (sigma > cfg_.sigma0_m) wgt = std::max(0.0, (cfg_.sigma1_m - sigma) / (cfg_.sigma1_m - cfg_.sigma0_m));
    if (wgt <= 0.0) {
      ++stats_.skip_uncertain;
      return;
    }

    // The reading's own evidence: the free cone now; its arc is the window's (below) or, when no window can be
    // placed, the weak one. The pose's weight is whole units, so a weak weight is dropped by the rounding.
    int fk[MapConfig::kMaxLayers] = {0, 0, 0, 0, 0};
    const int no_hit[MapConfig::kMaxLayers] = {0, 0, 0, 0, 0};
    bool any = false;
    for (int i = 0; i < cfg_.n_layers; ++i) {
      fk[i] = static_cast<int>(std::lround(cfg_.layers[i].free_delta * wgt));
      any = any || fk[i] != 0;
    }
    if (!any) {
      ++stats_.skip_uncertain;
      return;
    }
    ++stats_.used;
    const bool arc = hit_r > 0 && arc_ok;
    if (arc) ++stats_.hits;
    if (no_echo) ++stats_.clear_only;
    if (hit_r > 0 && !arc_ok) ++stats_.hits_dropped_turn;
    if (jumped) ++stats_.jumps;
    if (wgt < 1.0) ++stats_.weakened;

    // The far readings' rules (see MapConfig::shadow_scale, free_trust_m): where, along the axis, the map already holds a wall.
    if (cfg_.shadow_scale < 1.0 && free_to > 0.1) {
      const TileGrid& g = sonar_grid();
      const double step = 0.5 * static_cast<double>(cfg_.cell_m);
      const double ux = std::cos(bearing), uy = std::sin(bearing);
      const int steps = static_cast<int>(std::ceil((free_to - 0.10) / step));
      for (int si = 0; si < steps; ++si) {
        const double d = 0.10 + si * step;
        const int cx = TileGrid::cell_of(static_cast<float>(sx + ux * d), cfg_.cell_m);
        const int cy = TileGrid::cell_of(static_cast<float>(sy + uy * d), cfg_.cell_m);
        if (g.get(cx, cy) >= cfg_.occupied_at) {
          shadow2_ = d * d;
          shadow_k_ = cfg_.shadow_scale;
          ++stats_.shadowed;
          break;
        }
      }
    }
    if (cfg_.free_trust_m > 0.0 && free_to > cfg_.free_trust_m) {
      far2_ = cfg_.free_trust_m * cfg_.free_trust_m;
      ++stats_.far_limited;
    }
    cone_update(sx, sy, bearing, free_to, 0.0, fk, no_hit, 0);
    shadow2_ = far2_ = 1e30;
    shadow_k_ = 1.0;
    if (arc) {
      RunPt pt;
      pt.t = tt;
      pt.sx = sx;
      pt.sy = sy;
      pt.hx = hx;
      pt.hy = hy;
      pt.bearing = bearing;
      pt.r = hit_r;
      pt.wgt = wgt;
      pt.prev_r = before_r;
      pt.prev_t = before_t;
      run_add(pt);
    } else {
      run_close(no_echo);  // the range rose to nothing: the object left the cone; a turning head ends the run unseen
    }
    if (clock_ != nullptr) {
      const std::int64_t dt = clock_() - t0;
      stats_.ns_sum += dt;
      if (dt > stats_.ns_max) stats_.ns_max = dt;
      ++stats_.timed;
    }
  }

  // The cone: cells whose centre is nearer than free_to are freed, cells whose centre is within half a cell of
  // hit_r (when hit_r > 0) are marked, each by the layers whose cone holds the cell. Squared distances and a
  // dot and cross product against the bearing, as TileGrid::cone: no atan2 and no sqrt per cell, and the tile
  // table is consulted only when a row of cells enters another tile.
  // The layers from l0 on are the ones that count (the cone of layer l0 bounds the work: a hit-only update
  // passes the first layer that has a hit and visits only the arc of that width).
  void cone_update(double sx, double sy, double bearing, double free_to, double hit_r, const int* fk, const int* hk, int l0) {
    const double cell = static_cast<double>(cfg_.cell_m);
    const double half_cell = 0.5 * cell;
    const double free2 = free_to > 0 ? free_to * free_to : 0.0;
    const bool hit = hit_r > 0;
    const double hlo = hit_r - half_cell - 1e-5, hhi = hit_r + half_cell + 1e-5;
    const double hlo2 = hlo > 0 ? hlo * hlo : -1.0, hhi2 = hhi * hhi;
    const double outer2 = hit ? std::max(hhi2, free2) : free2;
    if (!(outer2 > 0)) return;
    const double reach = std::sqrt(outer2) + half_cell;
    const double c0 = std::cos(bearing), s0 = std::sin(bearing);
    const int nl = cfg_.n_layers;

    // The bounding box of the sector: the origin, the axis tip, both edge tips and the cardinal extremes inside the cone.
    const double hw = std::atan2(lsin_[l0], lcos_[l0]);
    double minx = sx, maxx = sx, miny = sy, maxy = sy;
    auto extend = [&](double ux, double uy) {
      const double px = sx + reach * ux, py = sy + reach * uy;
      minx = std::min(minx, px);
      maxx = std::max(maxx, px);
      miny = std::min(miny, py);
      maxy = std::max(maxy, py);
    };
    auto in_cone = [&](double ux, double uy) { return lsin_[l0] * (ux * c0 + uy * s0) - lcos_[l0] * std::fabs(ux * s0 - uy * c0) >= 0.0; };
    extend(c0, s0);
    extend(std::cos(bearing - hw), std::sin(bearing - hw));
    extend(std::cos(bearing + hw), std::sin(bearing + hw));
    if (in_cone(1, 0)) extend(1, 0);
    if (in_cone(-1, 0)) extend(-1, 0);
    if (in_cone(0, 1)) extend(0, 1);
    if (in_cone(0, -1)) extend(0, -1);
    const int ix0 = TileGrid::cell_of(static_cast<float>(minx), cfg_.cell_m) - 1, ix1 = TileGrid::cell_of(static_cast<float>(maxx), cfg_.cell_m) + 1;
    const int iy0 = TileGrid::cell_of(static_cast<float>(miny), cfg_.cell_m) - 1, iy1 = TileGrid::cell_of(static_cast<float>(maxy), cfg_.cell_m) + 1;

    grid_.begin_revision();
    TileGrid& son = sonar_ ? *sonar_ : grid_;  // where the sonar's evidence is kept: the published grid, or (camera on) the sonar's own
    std::int8_t* tile = nullptr;
    std::int8_t* ftile = nullptr;
    int tcx0 = 1, tcx1 = 0, tty = 0;  // the cells the current tile covers in x, its tile row: an empty range at first
    int cur_tx = 0;
    bool changed = false;
    auto flush = [&] {
      if (tile != nullptr && changed) {
        grid_.mark_changed(cur_tx, tty);
        note_tile(cur_tx, tty);
      }
      changed = false;
    };
    for (int cy = iy0; cy <= iy1; ++cy) {
      const double dy = (static_cast<double>(cy) + 0.5) * cell - sy;
      const double dy2 = dy * dy;
      if (dy2 > outer2) continue;
      for (int cx = ix0; cx <= ix1; ++cx) {
        const double dx = (static_cast<double>(cx) + 0.5) * cell - sx;
        const double d2 = dx * dx + dy2;
        if (d2 > outer2) continue;
        const bool is_free = d2 < free2;
        const bool is_hit = hit && d2 >= hlo2 && d2 <= hhi2;
        if (!is_free && !is_hit) continue;
        const double dot = dx * c0 + dy * s0;
        const double cr = std::fabs(dx * s0 - dy * c0);
        int delta = 0;
        for (int i = l0; i < nl; ++i) {
          if (lsin_[i] * dot - lcos_[i] * cr < 0.0) break;  // outside this layer, so outside the narrower ones
          delta += is_free ? -fk[i] : hk[i];
        }
        if (delta == 0) continue;
        if (is_free && d2 >= shadow2_) {
          delta = -static_cast<int>(std::lround(static_cast<double>(-delta) * shadow_k_));
          if (delta == 0) continue;
        }
        if (cx < tcx0 || cx > tcx1 || TileGrid::tile_of(cy) != tty) {
          flush();
          cur_tx = TileGrid::tile_of(cx);
          tty = TileGrid::tile_of(cy);
          tcx0 = cur_tx * TileGrid::kTileSide;
          tcx1 = tcx0 + TileGrid::kTileSide - 1;
          tile = son.tile_cells(cur_tx, tty);
          ftile = floor_ ? grid_.tile_cells(cur_tx, tty) : nullptr;  // with the camera the published grid is the fused one
          if (tile == nullptr || (floor_ && ftile == nullptr)) {
            tile = nullptr;
            ++stats_.tiles_refused;
          }
        }
        if (tile == nullptr) continue;
        const int k = TileGrid::in_tile(cy) * TileGrid::kTileSide + TileGrid::in_tile(cx);
        std::int8_t& c = tile[k];
        int v = static_cast<int>(c) + delta;
        if (is_free && d2 >= far2_) v = std::max(v, std::min(static_cast<int>(c), cfg_.far_floor));  // too far to make floor: no lower than far_floor
        v = std::min(cfg_.clamp_hi, std::max(cfg_.clamp_lo, v));
        if (v != static_cast<int>(c)) {
          c = static_cast<std::int8_t>(v);
          if (floor_) {
            const int fv = floor_->fused_of(cx, cy, v);
            if (fv != static_cast<int>(ftile[k])) {
              ftile[k] = static_cast<std::int8_t>(fv);
              changed = true;
              ++stats_.cells_changed;
            }
          } else {
            changed = true;
            ++stats_.cells_changed;
          }
        }
      }
    }
    flush();
  }

  // ---- windows ----
  // As the beam sweeps across one object, the reading holds the object's range for as long as the object is in the
  // cone: a window about 60 deg across, entered where the range DROPS onto it and left where it RISES off it. The
  // nearest point of the object is at the window's centre, whatever the object's width (a flat wall's foot, a pole),
  // so the arc is marked there and nowhere else: marking it at every reading's own axis would draw a circle of the
  // range's radius, which leaves a wall by 13 % of the range at 30 deg off its normal. A window whose far end is lost
  // (the head turned round, a reading missing) but whose near end was seen is placed half a beam in from that end;
  // a run with no end seen, or taken while the sensor moved, is not a window: its readings are marked one by one, weakly.
  static constexpr double kReverse = 0.5 * 3.14159265358979323846 / 180.0;  // bearing jitter that is not a turn back

  void run_add(const RunPt& pt) {
    if (run_n_ > 0) {
      const RunPt& l = run_[run_n_ - 1];
      const double dr = pt.r - l.r;
      const double db = wrap(pt.bearing - l.bearing);
      const bool gap = pt.t - l.t > cfg_.run_gap_ns;
      const bool wandered = std::fabs(pt.r - run_[0].r) > cfg_.run_span_m || run_n_ >= kMaxRun ||
                            (run_dir_ != 0 && db * run_dir_ < -kReverse);
      if (!gap && std::fabs(dr) > cfg_.run_step_m) {
        run_close(dr > 0);  // a rise: the object left the cone; a drop: something nearer came in, the end is not the object's own
      } else if (gap || wandered) {
        run_close(false);
      } else {
        if (run_dir_ == 0 && std::fabs(db) > kReverse) run_dir_ = db > 0 ? 1 : -1;
        run_[run_n_++] = pt;
        return;
      }
    }
    run_[0] = pt;
    run_n_ = 1;
    run_dir_ = 0;
    run_start_real_ = pt.prev_r >= 0 && pt.t - pt.prev_t <= cfg_.run_gap_ns && pt.prev_r - pt.r > cfg_.run_step_m;
  }

  // Ends the run. end_real: its last reading was followed by a rise (the object left the cone).
  void run_close(bool end_real) {
    const int n = run_n_;
    if (n == 0) return;
    run_n_ = 0;
    // The window is the flat part of the run: the readings within run_flat_m of its nearest range, around the
    // nearest. A flat wall's reading does not jump when the foot leaves the cone: it rises slowly (D / cos of the
    // angle beyond the edge), so the flat part reaches a few degrees past the true window on each side, and an end
    // inside the run (readings farther than the flat part before or after it) is an end seen.
    double rmin = run_[0].r;
    int m = 0;
    for (int i = 1; i < n; ++i)
      if (run_[i].r < rmin) {
        rmin = run_[i].r;
        m = i;
      }
    int i0 = m, i1 = m;
    while (i0 > 0 && run_[i0 - 1].r <= rmin + cfg_.run_flat_m) --i0;
    while (i1 < n - 1 && run_[i1 + 1].r <= rmin + cfg_.run_flat_m) ++i1;
    const bool start_gradual = i0 > 0, end_gradual = i1 < n - 1;
    const bool start_seen = start_gradual || run_start_real_, end_seen = end_gradual || end_real;
    const RunPt& first = run_[i0];
    const RunPt& last = run_[i1];
    const double span = wrap(last.bearing - first.bearing);
    const double extent = std::fabs(span) * 180.0 / kPi;
    const bool moved = std::hypot(last.hx - first.hx, last.hy - first.hy) > cfg_.run_moved_m;
    double centre = 0, scale = 1.0;
    bool placed = false;
    if (!moved) {
      if (start_seen && end_seen && extent >= cfg_.run_min_width_deg && extent <= cfg_.run_max_width_deg) {
        centre = first.bearing + 0.5 * span;
        placed = true;
        ++stats_.runs_two_edges;
      } else if (start_seen != end_seen && run_dir_ != 0 && extent >= cfg_.run_one_edge_min_deg && i1 - i0 + 1 >= 3) {
        // The object is half a beam in from the end that was seen (and, where the end is a slow rise, a little more:
        // the flat part reaches past the edge by the angle at which D / cos(x) is run_flat_m longer than D).
        const bool gradual = start_seen ? start_gradual : end_gradual;
        const double slack = gradual ? std::acos(rmin / (rmin + cfg_.run_flat_m)) : 0.0;
        const double half = cfg_.layers[0].half_deg * kPi / 180.0 + slack;
        centre = start_seen ? first.bearing + run_dir_ * half : last.bearing - run_dir_ * half;
        scale = cfg_.run_one_edge_scale;
        placed = true;
        ++stats_.runs_one_edge;
      }
    }
    int hk[MapConfig::kMaxLayers] = {0, 0, 0, 0, 0};
    const int no_free[MapConfig::kMaxLayers] = {0, 0, 0, 0, 0};
    if (placed) {
      int best = i0;  // the flat part's reading nearest the centre: the sensor's place; the flat part's median range
      double best_d = 1e9, rs[kMaxRun];
      for (int i = i0; i <= i1; ++i) {
        const double d = std::fabs(wrap(run_[i].bearing - centre));
        if (d < best_d) {
          best_d = d;
          best = i;
        }
        int j = i - i0;  // insertion sort of the ranges
        for (; j > 0 && rs[j - 1] > run_[i].r; --j) rs[j] = rs[j - 1];
        rs[j] = run_[i].r;
      }
      int l0 = cfg_.n_layers;
      for (int k = 0; k < cfg_.n_layers; ++k) {
        hk[k] = static_cast<int>(std::lround(cfg_.layers[k].hit_delta * run_[best].wgt * scale));
        if (hk[k] != 0 && l0 == cfg_.n_layers) l0 = k;
      }
      if (l0 < cfg_.n_layers) cone_update(run_[best].sx, run_[best].sy, centre, 0.0, rs[(i1 - i0 + 1) / 2], no_free, hk, l0);
      return;
    }
    ++stats_.runs_unplaced;
    for (int i = 0; i < n; ++i) {
      int l0 = cfg_.n_layers;
      for (int k = 0; k < cfg_.n_layers; ++k) {
        hk[k] = static_cast<int>(std::lround(cfg_.weak_hit[k] * run_[i].wgt));
        if (hk[k] != 0 && l0 == cfg_.n_layers) l0 = k;
      }
      if (l0 < cfg_.n_layers) cone_update(run_[i].sx, run_[i].sy, run_[i].bearing, 0.0, run_[i].r, no_free, hk, l0);
    }
  }

  void note_tile(int tx, int ty) {
    if (bounds_.empty) {
      bounds_.empty = false;
      bounds_.tx0 = bounds_.tx1 = tx;
      bounds_.ty0 = bounds_.ty1 = ty;
      return;
    }
    bounds_.tx0 = std::min(bounds_.tx0, tx);
    bounds_.tx1 = std::max(bounds_.tx1, tx);
    bounds_.ty0 = std::min(bounds_.ty0, ty);
    bounds_.ty1 = std::max(bounds_.ty1, ty);
  }

  // The camera's frames waiting for their pose, the layer, and the sonar's own grid (only with the camera: then grid_ is the fused one).
  static constexpr std::size_t kFloorPending = 3;
  struct FloorPend {
    std::int64_t t = 0;
    FloorFeatures f;
  };

  // Deals with the waiting frames whose pose is in and whose neighbouring States (for the pan's rate) have come.
  void drain_floor(bool final) {
    while (fp_n_ > 0) {
      FloorPend& s = fp_[fp_head_];
      const bool pose_in = poses_.size() > 0 && poses_.last_time() >= s.t;
      const bool states_in = states_.size() > 0 && states_.last_time() >= s.t + 100000000;
      if (!final && !(pose_in && states_in)) return;
      FloorContext c;
      if (pose_in) fill_floor_context(s.t, &c);
      floor_->process(s.f, c, sonar_.get(), &grid_, [&](int tx, int ty) { note_tile(tx, ty); }, clock_);
      make_camera_range(s.t, c);
      if (floor_observer_ != nullptr) floor_observer_->on_floor_context(s.t, c);
      if (floor_observer_ != nullptr)
        floor_observer_->on_floor_frame(s.t, floor_->last_status(), floor_->last_has_columns() ? &floor_->last_columns() : nullptr, floor_->geometry());
      fp_head_ = (fp_head_ + 1) % kFloorPending;
      --fp_n_;
    }
  }

  // ---- the time-of-flight frames waiting for their pose ----
  static constexpr std::size_t kTofPending = 16;  // 1 s of frames: the pose comes 100 to 250 ms after the frame (the camera's decode and the filter)
  struct TofPend {
    std::int64_t t = 0;
    TofFrame f;
  };

  // The pose, the pan and the beam's turn at a frame's time, and the pose's weight (as the sonar's: the growth of the uncertainty over
  // rel_window_s, at the sensor's reach).
  void fill_tof_context(std::int64_t t, TofContext* c) {
    const long ia = poses_.at_or_before(t);
    if (ia < 0) return;
    const PoseIn& a = poses_.value(static_cast<std::size_t>(ia));
    PoseIn p = a;
    if (poses_.time(static_cast<std::size_t>(ia)) != t) {
      if (static_cast<std::size_t>(ia) + 1 >= poses_.size()) return;
      const PoseIn& b = poses_.value(static_cast<std::size_t>(ia) + 1);
      const std::int64_t ta = poses_.time(static_cast<std::size_t>(ia)), tb = poses_.time(static_cast<std::size_t>(ia) + 1);
      if (tb - ta > cfg_.max_pose_gap_ns) return;
      if (!b.valid || (b.flags & kFlagLost)) return;
      const double f = static_cast<double>(t - ta) / static_cast<double>(tb - ta);
      p.x = a.x + (b.x - a.x) * f;
      p.y = a.y + (b.y - a.y) * f;
      p.heading = wrap(a.heading + wrap(b.heading - a.heading) * f);
      p.w = a.w + (b.w - a.w) * f;
      p.var_x = std::max(a.var_x, b.var_x);
      p.var_y = std::max(a.var_y, b.var_y);
      p.var_h = std::max(a.var_h, b.var_h);
    }
    if (!a.valid || (a.flags & kFlagLost)) return;
    const std::int64_t tp = t - cfg_.pan_lag_ns;
    double pan = 0, pa = 0, pb = 0, rate = 0;
    if (!pan_at(tp, &pan)) return;
    const std::int64_t half = 50000000;
    const bool oa = pan_at(tp - half, &pa), ob = pan_at(tp + half, &pb);
    if (oa && ob) rate = (pb - pa) / 0.1;
    else if (oa) rate = (pan - pa) / 0.05;
    else if (ob) rate = (pb - pan) / 0.05;
    c->ok = true;
    c->x = p.x;
    c->y = p.y;
    c->heading = p.heading;
    c->head_ahead_m = cfg_.head_ahead_m;
    c->pan_rad = cfg_.pan_sign * pan * kPi / 180.0;
    c->rate_dps = std::fabs(p.w * 180.0 / kPi + cfg_.pan_sign * rate);
    const long io = poses_.at_or_before(t - static_cast<std::int64_t>(cfg_.rel_window_s * 1e9));
    const PoseIn& o = poses_.value(static_cast<std::size_t>(io < 0 ? 0 : io));
    const double vpos = std::max(0.0, 0.5 * (p.var_x + p.var_y) - 0.5 * (o.var_x + o.var_y));
    const double vh = std::max(0.0, p.var_h - o.var_h);
    const double sigma = std::sqrt(vpos + 4.0 * vh);
    c->wgt = sigma > cfg_.sigma0_m ? std::max(0.0, (cfg_.sigma1_m - sigma) / (cfg_.sigma1_m - cfg_.sigma0_m)) : 1.0;
  }

  // Deals with the waiting frames whose pose is in and whose States (the pan around the frame) have come.
  void drain_tof(bool final) {
    while (tof_n_ > 0) {
      TofPend& s = tp_[tof_head_];
      const bool pose_in = poses_.size() > 0 && poses_.last_time() >= s.t;
      const bool states_in = states_.size() > 0 && states_.last_time() >= s.t + 60000000;
      if (!final && !(pose_in && states_in)) return;
      const std::int64_t t0 = clock_ != nullptr ? clock_() : 0;
      TofContext c;
      if (pose_in) fill_tof_context(s.t, &c);
      TileGrid& son = sonar_ ? *sonar_ : grid_;
      grid_.begin_revision();
      std::int8_t* tile = nullptr;
      std::int8_t* ftile = nullptr;
      int tcx0 = 1, tcx1 = 0, tty = 0, cur_tx = 0;
      bool changed = false;
      const auto flush = [&] {
        if (tile != nullptr && changed) {
          grid_.mark_changed(cur_tx, tty);
          note_tile(cur_tx, tty);
        }
        changed = false;
      };
      tof_->apply(s.f, c, [&](int cx, int cy, int delta) {
        if (cx < tcx0 || cx > tcx1 || TileGrid::tile_of(cy) != tty) {
          flush();
          cur_tx = TileGrid::tile_of(cx);
          tty = TileGrid::tile_of(cy);
          tcx0 = cur_tx * TileGrid::kTileSide;
          tcx1 = tcx0 + TileGrid::kTileSide - 1;
          tile = son.tile_cells(cur_tx, tty);
          ftile = floor_ ? grid_.tile_cells(cur_tx, tty) : nullptr;
          if (tile == nullptr || (floor_ && ftile == nullptr)) {
            tile = nullptr;
            ++stats_.tiles_refused;
          }
        }
        if (tile == nullptr) return;
        const int k = TileGrid::in_tile(cy) * TileGrid::kTileSide + TileGrid::in_tile(cx);
        std::int8_t& cell = tile[k];
        const int v = std::min(cfg_.clamp_hi, std::max(cfg_.clamp_lo, static_cast<int>(cell) + delta));
        if (v == static_cast<int>(cell)) return;
        cell = static_cast<std::int8_t>(v);
        if (floor_) {
          const int fv = floor_->fused_of(cx, cy, v);
          if (fv != static_cast<int>(ftile[k])) {
            ftile[k] = static_cast<std::int8_t>(fv);
            changed = true;
            ++stats_.cells_changed;
          }
        } else {
          changed = true;
          ++stats_.cells_changed;
        }
      });
      flush();
      tof_range_ = tof_->range();
      if (clock_ != nullptr) tof_->note_time(clock_() - t0);
      tof_head_ = (tof_head_ + 1) % kTofPending;
      --tof_n_;
    }
  }

  // What the frame just dealt with says straight ahead of the body (camera_range.hpp).
  void make_camera_range(std::int64_t t, const FloorContext& c) {
    CameraRangeIn r;
    r.seq = cam_range_.seq + 1;
    r.t_ns = t;
    r.pan_rad = c.pan_rad;
    r.status = floor_->last_status();
    const bool have_cols = floor_->last_has_columns();
    const bool used = have_cols && std::strcmp(r.status, "used") == 0;
    const FloorGeometry& g = floor_->geometry();
    const double rel = (g.cam.mounted() ? g.cam.config().mount.gain : 1.0) * c.pan_rad;
    BandPoint pts[kFloorBands];
    if (have_cols && (used || cam_view_on_)) camera_band_points(floor_->last_columns(), g, g.cam, pts);  // (the view's one use of the range layer's points)
    if (cam_view_on_) {
      camera_view_bands(have_cols ? &floor_->last_columns() : nullptr, pts, g, rel, c.pan_rad, cfg_.floor.corridor_half_m, used, r.status, r.seq, t,
                        floor_->model().size(), floor_->last_gain256(), &cam_view_);
    }
    if (used) {
      const CorridorRange cr = corridor_range(pts, floor_->last_columns().bands, rel, 0.0, cfg_.floor.corridor_half_m);
      r.answered = cr.bands_foot + cr.bands_clear > 0;
      r.foot = cr.foot;
      r.range_m = cr.range_m;
      r.clear_to_m = cr.clear_to_m;
      r.bands_foot = cr.bands_foot;
      r.bands_clear = cr.bands_clear;
      if (cr.foot) {
        r.foot_bearing_rad = std::atan2(cr.foot_ay, cr.range_m);
        r.foot_band = cr.foot_band;
      }
      for (int b = 0; b < floor_->last_columns().bands && b < kFloorBands; ++b) {
        if (pts[b].kind == kFloorFoot && (floor_->foot_up(b) || floor_->foot_tex(b) || pts[b].soft)) {
          const double ay = std::sin(rel) * pts[b].x + std::cos(rel) * pts[b].y;
          if (std::fabs(ay) <= cfg_.floor.corridor_half_m) {
            if (pts[b].soft) ++r.foot_soft_bands;
            if (floor_->foot_up(b)) ++r.foot_up_bands;
            if (floor_->foot_tex(b)) ++r.foot_tex_bands;
          }
        }
        if (floor_->seam_band(b) && pts[b].kind == kFloorClear && pts[b].x < 100.0f) {
          const double ax = std::cos(rel) * pts[b].x - std::sin(rel) * pts[b].y, ay = std::sin(rel) * pts[b].x + std::cos(rel) * pts[b].y;
          if (std::fabs(ay) <= cfg_.floor.corridor_half_m && (!r.seam || ax < r.seam_m)) {
            r.seam = true;
            r.seam_m = ax;
          }
        }
        if (pts[b].kind == kFloorFoot && pts[b].at_bottom) {
          const double ay = std::sin(rel) * pts[b].x + std::cos(rel) * pts[b].y;
          if (std::fabs(ay) <= cfg_.floor.corridor_half_m) r.at_bottom = true;
        }
      }
    }
    cam_range_ = r;
  }

  // The pose, the head and the sonar around a frame's time.
  void fill_floor_context(std::int64_t t, FloorContext* c) {
    const long ia = poses_.at_or_before(t);
    if (ia < 0) return;
    const PoseIn& a = poses_.value(static_cast<std::size_t>(ia));
    PoseIn p = a;
    if (poses_.time(static_cast<std::size_t>(ia)) != t) {
      if (static_cast<std::size_t>(ia) + 1 >= poses_.size()) return;
      const PoseIn& b = poses_.value(static_cast<std::size_t>(ia) + 1);
      const std::int64_t ta = poses_.time(static_cast<std::size_t>(ia)), tb = poses_.time(static_cast<std::size_t>(ia) + 1);
      if (tb - ta > cfg_.max_pose_gap_ns) return;
      const double f = static_cast<double>(t - ta) / static_cast<double>(tb - ta);
      p.x = a.x + (b.x - a.x) * f;
      p.y = a.y + (b.y - a.y) * f;
      p.heading = wrap(a.heading + wrap(b.heading - a.heading) * f);
      p.w = a.w + (b.w - a.w) * f;
      p.flags |= b.flags;
    }
    c->have_pose = true;
    c->lost = !a.valid || (p.flags & kFlagLost) != 0;
    c->stuck = (p.flags & kFlagStuck) != 0;
    c->x = p.x;
    c->y = p.y;
    c->heading = p.heading;
    c->head_ahead_m = cfg_.head_ahead_m;
    const std::int64_t tp = t - cfg_.pan_lag_ns;
    double pan = 0, pa = 0, pb = 0;
    double rate = 0;
    if (pan_at(tp, &pan)) {
      c->pan_rad = cfg_.pan_sign * pan * kPi / 180.0;
      const std::int64_t half = 50000000;
      const bool oa = pan_at(tp - half, &pa), ob = pan_at(tp + half, &pb);
      if (oa && ob) rate = (pb - pa) / 0.1;
      else if (oa) rate = (pan - pa) / 0.05;
      else if (ob) rate = (pb - pan) / 0.05;
    } else {
      c->have_pose = false;  // no pan angle: the camera's direction is unknown
      return;
    }
    c->turn_dps = std::fabs(p.w * 180.0 / kPi) + std::fabs(rate);
    // The sonar around the frame: at least two readings within 250 ms, all at or beyond the certifying range.
    int n = 0;
    bool clear = true;
    c->sonar_cm = 0;
    for (std::size_t k = 0; k < states_.size(); ++k) {
      const std::int64_t d = states_.time(k) - t;
      if (d < -250000000 || d > 250000000) continue;
      const Sample& s = states_.value(k);
      if (!s.have_range) continue;
      ++n;
      if (c->sonar_cm <= 0 || s.range_cm < c->sonar_cm) c->sonar_cm = s.range_cm;
      if (s.range_cm * 0.01 < cfg_.floor.cert_clear_m) clear = false;
    }
    c->sonar_clear = clear && n >= 2;
    c->sonar_n = n;
  }

  MapConfig cfg_;
  std::unique_ptr<TileGrid> sonar_;
  std::unique_ptr<MapLedger> ledger_;  // (MapConfig::ledger_max_entries)
  std::unique_ptr<TileGrid> surface_, stuck_;  // the layers (MapConfig::layers)
  std::unique_ptr<TileGrid> off_;              // the off-limits layer, drawn from off_list_ (set_off_limits)
  OffLimits off_list_;
  bool off_dirty_ = false;
  std::size_t off_drawn_tiles_ = 0;
  std::unique_ptr<FloorLayer> floor_;
  std::unique_ptr<FloorPend[]> fp_;
  FloorObserver* floor_observer_ = nullptr;
  CameraRangeIn cam_range_;
  CameraViewBands cam_view_;   // the same frame, band by band (set_camera_view)
  bool cam_view_on_ = false;
  std::size_t fp_head_ = 0, fp_n_ = 0;
  std::unique_ptr<TofLayer> tof_;
  std::unique_ptr<TofPend[]> tp_;
  TofRangeIn tof_range_;
  std::size_t tof_head_ = 0, tof_n_ = 0;
  std::uint64_t tof_dropped_ = 0;
  TileGrid grid_;
  TimeRing<PoseIn> poses_;
  TimeRing<Sample> states_;
  std::uint64_t redraws_ = 0;
  std::uint64_t pushed_ = 0, done_ = 0;  // States kept in the ring so far, and how many of them are dealt with
  double lsin_[MapConfig::kMaxLayers] = {0, 0, 0, 0, 0};
  double lcos_[MapConfig::kMaxLayers] = {1, 1, 1, 1, 1};

  // The run of readings now being followed (see "WINDOWS").
  RunPt run_[kMaxRun];
  int run_n_ = 0, run_dir_ = 0;  // readings in it; the way the beam turns over it (+1 left, -1 right, 0 not yet known)
  bool run_start_real_ = false;  // it began with the range dropping onto it: the object entered the cone there
  bool have_prev_ = false;
  std::int64_t prev_t_ = 0;
  double prev_r_ = 0, prev_pan_ = 0;
  double near_r_ = 0, near_pan_ = 0;  // the nearest range of the last jump_dt (the jump rule's near object)
  // Set by apply() for the free cone of one reading, and put back: the squared distances (from the sonar) beyond which the free evidence is
  // scaled (shadow) and held at far_floor (far), the scale as a number. Beyond everything when the rules are off.
  double shadow2_ = 1e30, far2_ = 1e30, shadow_k_ = 1.0;
  std::int64_t near_t_ = 0;
  MapBounds bounds_;
  std::uint64_t published_rev_ = 0;  // the occupancy grid's revision at the last publish
  std::uint64_t layer_published_rev_[3] = {0, 0, 0};
  std::uint64_t published_wire_rev_ = 0;
  bool layers_published_ = false;
  MapSink* sink_ = nullptr;
  MapClockFn clock_ = nullptr;
  MapStats stats_;
};

}  // namespace slam
}  // namespace rover

#endif  // ROVER_SLAM_MAPPER_HPP
