// pi/slam/floor_layer.hpp: the camera's floor in the map (rover-bot#44, step 4): what a frame's followed floor
// (floor_follower.hpp) says about the cells of the grid, the camera layer that keeps it, and how it combines with the sonar's.
// Plain C++, fixed storage after construction, no clock, no allocation, no OpenCV. The Mapper owns one (mapper.hpp) and gives it a
// frame's features once the frame's pose, the pan and the sonar around it are known.
//
// THREE GRIDS, ONE PUBLISHED. With the camera on, the mapper keeps
//   sonar   what the sonar's arcs and cones say (exactly the map of docs/2026-12-06-sonar-map.md),
//   camera  what the camera's floor says: negative where it saw free floor, positive at obstacle feet, clamped to
//           [cam_lo, cam_hi] = [-24, +12],
//   fused   what everything else reads (the published tiles, the saved map, the explorer's planner, the frontier finder):
//           fuse(sonar, camera) per cell, recomputed whenever either changes.
// WHY A LAYER OF ITS OWN, FUSED BY A RULE, and not both added into one byte. The planner drives only through cells at or below
// -8 and treats +8 and above as occupied (grid_planner.hpp), and what hurts is a cell called free that is not. Added into one
// byte, a camera that sees "floor" through a glass door, a chair's thin leg or something above its view would pay down the sonar's
// mark; kept apart, the rule says what the camera may and may not do:
//   * camera free (< 0) adds to a cell that is unknown, free or weakly marked by the sonar (< hold_at, 8): the sonar's wide arcs
//     are sharpened where the camera looked and saw floor, and only within max_mark_m (1 m) of the camera. The weak marks (a
//     reading's arc when no window could be placed: +1 or +2 a reading) are the rings and wedges of the real-floor maps.
//   * a cell the sonar holds at hold_at (8, the planner's occupied) or more is NEVER lowered by
//     the camera. Only the sonar's own later free readings carve it, as before.
//   * camera foot (> 0) adds to any cell: more occupied, never less. A false foot (a board's edge, a shadow) therefore costs
//     driving room, not safety; and a foot is weak (+3 a frame at best, up to +12), so one frame does not make an obstacle
//     (the planner's +8 takes three frames), and a board that is then driven over is learned by the model (the foot stops).
//   A cell is never made free by the camera beyond what it actually followed: nothing is marked past the foot, none beyond a
//   band's CLEAR limit, none for a band that is UNKNOWN, none where the image does not reach.
//
// FROM A BAND TO CELLS (inverse projection: every cell once, no ray tracing gaps or doubling at short range, where 40 bands are
// finer than the cells): for each cell centre in the camera's fan, its place on the floor in the camera's frame (ahead x,
// left y) gives its pixel, which gives its band and cell row. It is then
//   free   when its cell row is below the band's foot and its distance x <= foot distance - sigma(foot distance), with weight
//   foot   when x lies within one cell beyond the foot's distance, with the foot weight.
//   The distance error. A tilt error of epsilon moves a floor point at distance x by sigma(x) = x^2 epsilon / h (h the lens height, from the camera
//   model: 0.165 m on the old mast, 0.119 m on the new head, rover-bot#226): 1 degree at h = 0.165 m is 2.6 cm at 0.5 m, 11 cm at 1 m, 42 cm at 2 m, and 1.39
//   times that at 0.119 m (3.6, 15, 58 cm); the numbers below are the old mast's. epsilon is tilt_sigma_deg (1 degree, #39) and half a
//   cell row's quantisation (a cell row is 2 half-size pixels), added in quadrature. A weight is full while sigma is within one
//   cell (5 cm: x up to 0.7 m), then falls as cell / sigma, and is rounded to whole units: free (4 units) reaches zero at
//   about 1.7 m (sigma > 8 cells), a foot (3 units) at about 1.4 m, so the camera marks nothing where its range error is
//   larger than the cell grid can use. Cells farther than the foot minus sigma are left alone: a foot that is really 10 cm nearer
//   than it looks does not have its approach cells made free. (The frame is unusable for the free evidence nearer than the
//   nearest visible floor, 0.43 m: nothing is said there.)
//
// WHAT IT LEARNS FROM. Certified patches only: the sonar read clear (>= cert_clear_m) over the frame, or the rover has since driven
// over the place (a snapshot of the patch from earlier). A sonar-only certificate refreshes prototypes the model has (and makes
// the first ones when it has none); only a drive adds a prototype: a box 10 cm high that the sonar cannot see is never taught as floor
// by being in front of a standing rover; the rover drives onto a board and learns it only after it has been over it.
//
// WHAT IT DROPS (counted): no pose or LOST; a turning body or a panning head (blur: over blur_dps); a model that does not describe
// the floor under the camera (under mismatch_min of the bands' nearest rows in the model: new floor, no light); no model yet.
#ifndef ROVER_SLAM_FLOOR_LAYER_HPP
#define ROVER_SLAM_FLOOR_LAYER_HPP

#include <algorithm>
#include <cmath>
#include <cstdint>

#include "../vision/grid.hpp"
#include "camera_model.hpp"
#include "floor_follower.hpp"
#include "floor_seam.hpp"
#include "floor_start.hpp"

namespace rover {
namespace slam {

struct FloorConfig {
  bool enabled = false;
  CameraConfig camera;             // the lens' height and tilt: the follower's geometry (#39)
  FloorParams follower;
  // The lens ahead of the head's axis, along the pan direction. 0 although the pan mount says 27 mm (slam_mount_lens_ahead_mm; the old mast 50): every cell is
  // drawn that much nearer than the picture says. Set alone it makes cells of the walls free, because the foot is read late and drawn a cell deep behind its
  // row: correct the three together (docs/2026-12-23-frame-thickness.md).
  double camera_ahead_m = 0.0;
  double period_s = 0.25;          // the follower runs at most this often (the producer's rule; the layer keeps what it is given)
  double tilt_sigma_deg = 1.0;     // the tilt's uncertainty (rover-bot#39: "level by eye")
  double lens_height_m = 0.119;    // used for sigma(x); the camera model's height when the layer is made (the mapper sets it)
  int free_w0 = 4, foot_w0 = 3;    // a frame's evidence at full weight
  int cam_lo = -24, cam_hi = 12;
  int hold_at = 8;                 // a sonar cell at or above this is never lowered by the camera (8: what the planner already treats as occupied)
  // Nothing is marked beyond this distance (m): a 1 degree tilt error is 11 cm (two cells) here and 45 cm at 2 m, and a dark skirting or a
  // low base taken for floor moves the foot to about twice the wall's distance (the twin's exploration run, docs/2026-12-06-floor-follower.md).
  double max_mark_m = 1.0;
  double cell_m = 0.05;
  // What a frame has to be.
  double blur_dps = 30.0;          // the body's turn or the head's pan faster than this: no frame (smear of a pixel at half size at 15 fps)
  double mismatch_min = 0.4;       // the share of bands whose nearest cell row the model holds
  // What certifies a patch.
  double cert_clear_m = 0.8;       // the sonar read at least this over the frame (and the readings around it)
  double drive_along_m = 0.55;     // the rover has moved this far ahead of a snapshot (the patch's middle is 0.6 m from the axle, the body reaches 0.1 m ahead of it) ...
  double drive_lat_m = 0.15;       // ... within this sideways, turned by less than drive_turn_rad,
  double drive_turn_rad = 0.45;
  double snap_step_m = 0.08;       // a snapshot is kept when the rover has moved this far from the last (or snap_step_s passed)
  double snap_step_s = 1.0;
  double corridor_m = 0.10;        // the bands whose patch the rover's body covered: within this sideways of its path
  // With no range sensor (rover-bot#123) nothing certifies a patch by an echo: sonar_certifies = false turns the sonar certificate off, and the
  // model is started by DECLARATION instead: the patch of the first start_frames frames that have a pose is floor (the rover is put down facing
  // open floor, the assumption the sonar's 0.8 m certificate made with an echo), and from then on only driving over a patch certifies it.
  // In effect ONE frame on a new map (the model is not empty after it) and start_frames of them on a continued one (rover-bot#149, docs/2026-12-27-start-patch.md).
  bool sonar_certifies = true;
  int start_frames = 0;
  // start_floor_only (slam_start_learn = floor; rover-bot#149, docs/2026-12-27-start-patch.md): the declared patch is learned without the upright things in it
  // (floor_start.hpp). Off, all of it is floor, and a chair leg standing there gives the model its colour for good: nothing takes a prototype out again.
  bool start_floor_only = false;
  FloorStartParams start;
  // The range straight ahead (camera_range.hpp): the corridor is the body's half width plus a margin.
  double corridor_half_m = 0.16;
  // With no range sensor and a declared start (sonar_certifies false): while the rover has not moved 0.15 m from where its first followed frame
  // was taken, the blind strip in front of it (the lens to the nearest the picture shows, 0.55 m) is marked free where the nearest row of the band
  // it leads to is floor: it stands on the floor the model was declared from, and nothing earlier can have seen it. Later the strip is the floor
  // that was seen from farther back.
  bool declare_strip = false;
  // strip_seen (slam_start_strip = seen; rover-bot#149, docs/2026-12-27-thin-posts.md): the start's strip is declared by what the picture looked THROUGH. The rule
  // above takes a cell for floor when the band at the same sideways distance shows floor beyond the strip, whatever stands in the cell: a post 0.3 m from the
  // lens fills the bands along its own bearing (their nearest row is not floor), and its cells were made free from the bands beside it, and from every head
  // angle that had it out of the picture. On, a cell of the strip is free only when every band the cell spans, seen from the lens, has floor in its nearest row:
  // the camera then looked over the cell at the floor behind it, and nothing taller than h (1 - x / strip) stands there. A cell no frame looked over stays
  // unknown (it is not marked occupied), except within strip_near_m of where the axle was at the START (the first followed frame), where the old rule
  // holds: beside the lens no head angle looks, and without it a rover that has not turned is shut in by the unknown cells against its own body. Round
  // the start and not the rover: a circle that travels with the first leg frees ground no picture looked over, a post in it included.
  bool strip_seen = false;
  double strip_near_m = 0.25;
  // A seam (floor_seam.hpp): feet that are the boundary to floor of another kind. Off (seam.enabled false) the layer is exactly what it was.
  SeamParams seam;
  // seam_act (slam_floor_seam = cross): a confirmed seam is the end of certified floor and not an obstacle: its bands become CLEAR up to the line
  // (so no foot, no capsule, no give-up count), and the floor beyond it is drawn at far_floor (floor, unconfirmed kind) for seam_draw_rows rows.
  // Off (observe), the classifier only reports.
  bool seam_act = false;
  int seam_draw_rows = 6;
  // Vertical structure above a foot (the creeping probe's second test, seam_probe.hpp): a foot band has some when the cells above the foot (from
  // up_skip rows over it, up_span rows) hold up_rows in a row whose texture t is over up_t: an upright thing's own edges and detail (a leg, a bin's
  // face, a door panel's grain) as against a carpet continuing beyond a line (its t is the pile's, under up_t).
  int up_t = 60, up_rows = 6, up_skip = 2, up_span = 12;
  // ... and textured ground above it (the probe's third test: a plain wall's paint is not floor): tex_rows cells from up_skip over the foot, three quarters of them
  // with t of tex_t or more.
  int tex_t = 6, tex_rows = 4;
  // With no range sensor nothing contradicts a boundary that runs on (a dark skirting taken for floor paints free floor through a wall, the
  // twin's failure): free evidence from a cell farther than far_confirm_m from the lens is held at far_floor (-6: not yet free for the planner,
  // which needs -8), and only a view of the cell from within far_confirm_m (from a later station, nearer, or from another heading) makes it
  // free. 0 turns the rule off (the sonar's mapper: the sonar holds the walls).
  double far_confirm_m = 0.0;
  int far_floor = -6;
};

// What the mapper knows about the frame's time.
struct FloorContext {
  bool have_pose = false, lost = false, stuck = false;
  double x = 0, y = 0, heading = 0;    // the axle, the map's frame
  double head_ahead_m = 0.08;
  double pan_rad = 0;                  // the head's direction from the body's, left positive
  double turn_dps = 0;                 // the body's turn and the head's pan, summed, absolute (deg/s)
  bool sonar_clear = false;
  double sonar_cm = 0;                 // the nearest reading within 250 ms of the frame (0: none; a no-echo 999 is a reading), for the tools
  int sonar_n = 0;                     // how many readings that was
};

struct FloorStats {
  std::uint64_t frames = 0, used = 0;
  std::uint64_t skip_no_pose = 0, skip_lost = 0, skip_blur = 0, skip_no_model = 0, skip_mismatch = 0, skip_geometry = 0, dropped_pending = 0;
  std::uint64_t learned_sonar = 0, learned_drive = 0, learned_start = 0, exposure_comp = 0;
  std::uint64_t start_things = 0;  // start_floor_only: frames of the declared start that had something standing in the patch
  std::uint64_t bands_foot = 0, bands_clear = 0, bands_unknown = 0;
  std::uint64_t bands_soft = 0;  // model v2: foot bands that carry the soft state (unknown, floor-like: FloorColumns::soft)
  std::uint64_t cells_free = 0, cells_foot = 0, cells_contested = 0;  // contested: camera free over a sonar cell held at hold_at or more (not lowered)
  std::uint64_t cells_changed = 0;
  std::int64_t ns_sum = 0, ns_max = 0, ns_follow_sum = 0, ns_seam_sum = 0;
  std::uint64_t seam_frames = 0, seam_found = 0;  // frames the seam classifier ran on (enough feet), and those with a seam in them
  std::uint64_t timed = 0;
};

// Told of each frame the layer dealt with (a tool's hook: the overlays of slam-replay; the mapper calls it on rs-map or the replay's thread).
class FloorObserver {
 public:
  virtual ~FloorObserver() = default;
  // status: "used" or why not; cols is null when the frame was not followed.
  virtual void on_floor_frame(std::int64_t t_ns, const char* status, const FloorColumns* cols, const FloorGeometry& geom) = 0;
  // Before it, the context the frame was dealt with in (pose, pan, the sonar around it).
  virtual void on_floor_context(std::int64_t /*t_ns*/, const FloorContext& /*ctx*/) {}
};

// The fused value of a cell from the sonar's and the camera's.
inline int floor_fuse(int sonar, int cam, int hold_at) {
  if (cam < 0 && sonar >= hold_at) return sonar;  // the camera never lowers a sonar cell that is held
  return std::max(-127, std::min(127, sonar + cam));
}

class FloorLayer {
 public:
  explicit FloorLayer(const FloorConfig& c) : cfg_(c), cam_(static_cast<float>(c.cell_m), 256), comp_() {}

  const FloorConfig& config() const { return cfg_; }
  const FloorStats& stats() const { return stats_; }
  const FloorModel& model() const { return model_; }
  // A continued map's saved model (floor_model_store.hpp), before the first frame. The start's declaration (start_frames, with no range sensor)
  // still runs and adds the floor the rover stands on to it, as it makes the model from nothing on a new map.
  void load_model(const FloorModel& m) {
    model_ = m;
    model_loaded_ = !m.empty();
  }
  bool model_loaded() const { return model_loaded_; }
  // start_floor_only: how many frames the declared start has taken, and what was found standing in the last one's patch.
  int start_used() const { return start_used_; }
  const FloorStartPatch& start_patch() const { return start_patch_; }
  const FloorGeometry& geometry() const { return geom_; }
  const TileGrid& camera_grid() const { return cam_; }
  const FloorColumns& last_columns() const { return cols_; }
  // The cells of the last frame given to process() (at the exposure gain it was followed at); valid until the next frame. Null before the first.
  const FloorFeatures* last_features() const { return last_f_; }
  // What the seam classifier said of the last followed frame (all clear when it is off or did not run).
  const SeamResult& last_seam() const { return seam_; }
  // seam_act: this band's foot was a seam on the last frame (its column was made CLEAR up to the line).
  bool seam_band(int b) const { return b >= 0 && b < kFloorBands && seam_row_[b] >= 0; }
  // This band's foot has vertical structure above it on the last followed frame (FloorConfig::up_t).
  bool foot_up(int b) const { return b >= 0 && b < kFloorBands && foot_up_[b] != 0; }
  // ... and textured ground above it (FloorConfig::tex_t).
  bool foot_tex(int b) const { return b >= 0 && b < kFloorBands && foot_tex_[b] != 0; }

  // The image's size, once (the first frame): the geometry. False when it does not fit.
  bool set_image(int w, int h) {
    if (geom_.w == w && geom_.h == h) return true;
    CameraConfig cc = cfg_.camera;
    return geom_.set(CameraModel(cc, w, h), w, h, cfg_.follower);
  }

  // One frame, at its pose. `sonar` and `fused` are the mapper's grids (fused is the one it publishes). Returns true when the grids changed.
  // note(tx, ty) is told of every tile touched. now() is a clock or null.
  template <class Note>
  bool process(const FloorFeatures& f_in, const FloorContext& ctx, TileGrid* sonar, TileGrid* fused, Note&& note, std::int64_t (*now)() = nullptr) {
    const std::int64_t t0 = now != nullptr ? now() : 0;
    const FloorFeatures* fp = &f_in;
    last_gain256_ = 256;
    if (cfg_.follower.expose_pct > 0 && !model_.empty()) {  // the camera's exposure moved: the frame at the gain the model's floor is (off by default)
      const int g = floor_exposure_gain(f_in, model_, cfg_.follower);
      last_gain256_ = g;
      if (g != 256) {
        comp_ = f_in;
        floor_apply_gain(&comp_, g);
        fp = &comp_;
        ++stats_.exposure_comp;
      }
    }
    const FloorFeatures& f = *fp;
    last_f_ = fp;
    ++stats_.frames;
    last_status_ = "";
    has_columns_ = false;
    if (!ctx.have_pose) {
      ++stats_.skip_no_pose;
      last_status_ = "no pose";
      return false;
    }
    if (ctx.lost) {
      ++stats_.skip_lost;
      last_status_ = "LOST";
      return false;
    }
    if (ctx.turn_dps > cfg_.blur_dps) {
      ++stats_.skip_blur;
      last_status_ = "blur (turning)";
      return false;
    }
    if (geom_.rows == 0 || f.rows != geom_.rows || f.bands != geom_.bands) {
      ++stats_.skip_geometry;
      last_status_ = "geometry";
      return false;
    }
    geom_.set_pan(ctx.pan_rad);  // a mounted camera's distances at this pan (nothing for the level model)
    // Learn: a sonar-certified patch refreshes (and, from nothing, makes) prototypes; drives certified earlier add to them.
    if (ctx.sonar_clear && cfg_.sonar_certifies) {
      if (model_.learn(f, cfg_.follower, nullptr, 0, cfg_.follower.patch_rows, model_.empty()) > 0) ++stats_.learned_sonar;
    } else if (!cfg_.sonar_certifies && (model_.empty() || model_loaded_) && start_used_ < cfg_.start_frames && !ctx.stuck) {
      ++start_used_;
      if (cfg_.start_floor_only) {
        floor_start_things(f, cfg_.follower, cfg_.start, &start_patch_);
        if (start_patch_.cells > 0) ++stats_.start_things;
      }
      if (model_.learn(f, cfg_.follower, nullptr, 0, cfg_.follower.patch_rows, true, cfg_.start_floor_only ? start_patch_.skip : nullptr) > 0) ++stats_.learned_start;
    }
    certify_by_driving(ctx);
    if (!ctx.stuck) keep_snapshot(f, ctx);
    if (model_.empty()) {
      ++stats_.skip_no_model;
      last_status_ = "no floor model yet";
      return false;
    }
    const std::int64_t t1 = now != nullptr ? now() : 0;
    floor_follow(f, model_, cfg_.follower, &cols_);
    has_columns_ = true;
    if (now != nullptr) stats_.ns_follow_sum += now() - t1;
    {
      const int nr = std::min(f.rows, geom_.rows);
      for (int b = 0; b < kFloorBands; ++b) foot_up_[b] = foot_tex_[b] = 0;
      for (int b = 0; b < cols_.bands && b < kFloorBands; ++b) {
        if (cols_.state[b] != kFloorFoot || cols_.foot[b] < 1) continue;
        const int r0 = static_cast<unsigned char>(cols_.foot[b]) + cfg_.up_skip;
        int run = 0, best = 0;
        for (int r = r0; r < std::min(r0 + cfg_.up_span, nr); ++r) {
          run = f.t[r][b] > cfg_.up_t ? run + 1 : 0;
          best = std::max(best, run);
        }
        foot_up_[b] = best >= cfg_.up_rows ? 1 : 0;
        int tex = 0;  // the cells just above the foot are textured (carpet pile: t 6 and over; paint, a wall's plaster: under)
        for (int r = r0; r < std::min(r0 + cfg_.tex_rows, nr); ++r) tex += f.t[r][b] >= cfg_.tex_t ? 1 : 0;
        foot_tex_[b] = tex * 4 >= cfg_.tex_rows * 3 ? 1 : 0;
      }
    }
    seam_.clear();
    if (cfg_.seam.enabled && cols_.n_foot >= cfg_.seam.min_bands && static_cast<double>(cols_.near_match) >= cfg_.mismatch_min * static_cast<double>(cols_.bands)) {
      const std::int64_t ts = now != nullptr ? now() : 0;
      BandPoint pts[kFloorBands];
      camera_band_points(cols_, geom_, geom_.cam, pts);
      floor_seam_classify(f, cols_, model_, geom_, cfg_.follower, cfg_.seam, pts, &seam_);
      if (now != nullptr) stats_.ns_seam_sum += now() - ts;
      ++stats_.seam_frames;
      if (seam_.n_seam_bands > 0) ++stats_.seam_found;
    }
    for (int b = 0; b < kFloorBands; ++b) seam_row_[b] = -1;
    if (cfg_.seam_act && seam_.n_seam_bands > 0) {
      for (int b = 0; b < cols_.bands && b < kFloorBands; ++b) {
        if (!seam_.seam[b] || cols_.state[b] != kFloorFoot) continue;
        seam_row_[b] = static_cast<unsigned char>(cols_.foot[b]);  // (a FOOT's row is >= 0)
        cols_.state[b] = kFloorClear;
        cols_.reach[b] = cols_.foot[b];
        cols_.foot[b] = -1;
        --cols_.n_foot;
        ++cols_.n_clear;
      }
    }
    stats_.bands_foot += static_cast<std::uint64_t>(cols_.n_foot);
    stats_.bands_clear += static_cast<std::uint64_t>(cols_.n_clear);
    stats_.bands_unknown += static_cast<std::uint64_t>(cols_.n_unknown);
    stats_.bands_soft += static_cast<std::uint64_t>(cols_.n_soft);
    if (static_cast<double>(cols_.near_match) < cfg_.mismatch_min * static_cast<double>(cols_.bands)) {
      ++stats_.skip_mismatch;
      last_status_ = "model does not describe the floor";
      return false;
    }
    ++stats_.used;
    last_status_ = "used";
    const bool changed = apply(ctx, sonar, fused, note);
    if (now != nullptr) {
      const std::int64_t dt = now() - t0;
      stats_.ns_sum += dt;
      if (dt > stats_.ns_max) stats_.ns_max = dt;
      ++stats_.timed;
    }
    return changed;
  }

  // Puts a cell's fused value right after the sonar changed it (the mapper calls this from its own update loop).
  int fused_of(int cx, int cy, int sonar_value) const { return floor_fuse(sonar_value, cam_.get(cx, cy), cfg_.hold_at); }

  // The distance error (m) of a floor point at distance x for the tilt's uncertainty and the cell row's quantisation.
  double sigma(double x) const {
    const double eps = std::hypot(cfg_.tilt_sigma_deg * kPi / 180.0, 0.5 * static_cast<double>(cfg_.follower.cell_h) / (geom_.cam.focal() > 0 ? geom_.cam.focal() : 316.0));
    return x * x * eps / cfg_.lens_height_m;
  }
  // The weight of evidence at distance x: full while sigma is within a cell, then cell / sigma.
  double weight_at(double x) const {
    const double s = sigma(x);
    return s <= cfg_.cell_m ? 1.0 : cfg_.cell_m / s;
  }

  // What became of the last frame given to process(): "used" or the reason it was not, and whether last_columns() are this frame's.
  const char* last_status() const { return last_status_; }
  // The exposure gain (x256, 256 = none) the last frame was brought to the model's brightness by (the camera view says it).
  int last_gain256() const { return last_gain256_; }
  bool last_has_columns() const { return has_columns_; }
  TileGrid* camera_grid_mut() { return &cam_; }
  void count_dropped() { ++stats_.dropped_pending; }

 private:
  static constexpr int kPatchMax = 16;  // patch_rows is at most this
  struct Snap {
    bool live = false, used = false;
    std::int64_t order = 0;
    double x = 0, y = 0, h = 0;
    std::int16_t grey_u = 0, grey_v = 0;  // the frame's grey estimate (model v2: the prototypes learned from the patch carry it)
    std::int16_t y4[kPatchMax][kFloorBands];  // only the patch rows
    std::int16_t cu[kPatchMax][kFloorBands];
    std::int16_t cv[kPatchMax][kFloorBands];
    std::int16_t t[kPatchMax][kFloorBands];
  };
  static constexpr int kSnaps = 24;

  void keep_snapshot(const FloorFeatures& f, const FloorContext& c) {
    if (have_snap_) {
      const double d = std::hypot(c.x - last_snap_x_, c.y - last_snap_y_);
      if (d < cfg_.snap_step_m && static_cast<double>(frames_since_snap_) * cfg_.period_s < cfg_.snap_step_s) {
        ++frames_since_snap_;
        return;
      }
    }
    if (std::fabs(c.turn_dps) > 10.0) return;  // a turning body's patch is not under the path it will take
    // Not while the sonar says something is close: what is ahead is then not a path.
    Snap* s = &snaps_[snap_next_];
    snap_next_ = (snap_next_ + 1) % kSnaps;
    s->live = true;
    s->used = false;
    s->order = ++snap_order_;
    s->x = c.x;
    s->y = c.y;
    s->h = head_dir(c);  // the camera's direction: the patch lies along it
    s->grey_u = f.grey_u;
    s->grey_v = f.grey_v;
    const int pr = std::min(cfg_.follower.patch_rows, kPatchMax);
    for (int r = 0; r < pr; ++r)
      for (int b = 0; b < f.bands; ++b) {
        s->y4[r][b] = f.y[r][b];
        s->cu[r][b] = f.cu[r][b];
        s->cv[r][b] = f.cv[r][b];
        s->t[r][b] = f.t[r][b];
      }
    have_snap_ = true;
    last_snap_x_ = c.x;
    last_snap_y_ = c.y;
    frames_since_snap_ = 0;
  }

  // A snapshot's patch is certified when the rover has driven over it: it is now ahead of the snapshot's place by more than the
  // patch reached, within the path's width, and has not turned much. The bands whose ground the body's width covered are taught.
  void certify_by_driving(const FloorContext& c) {
    if (c.stuck) return;
    const double lens_ahead = c.head_ahead_m + cfg_.camera_ahead_m;
    for (int i = 0; i < kSnaps; ++i) {
      Snap& s = snaps_[i];
      if (!s.live || s.used) continue;
      const double ch = std::cos(s.h), sh = std::sin(s.h);
      const double dx = c.x - s.x, dy = c.y - s.y;
      const double along = dx * ch + dy * sh, lat = -dx * sh + dy * ch;
      double dh = head_dir(c) - s.h;
      while (dh > kPi) dh -= 2 * kPi;
      while (dh <= -kPi) dh += 2 * kPi;
      if (along < cfg_.drive_along_m + lens_ahead * 0.0 || along > 3.0) {
        continue;
      }
      if (std::fabs(lat) > cfg_.drive_lat_m || std::fabs(dh) > cfg_.drive_turn_rad) {
        s.used = true;  // it will not be better later
        continue;
      }
      // The bands covered: the ground at the patch's middle row, in the snapshot's camera frame, within the corridor of the path.
      const int pr = std::min(std::min(cfg_.follower.patch_rows, kPatchMax), geom_.rows);
      const double xm = 0.5 * (geom_.d_near[0] + geom_.d_far[pr - 1]);
      std::uint8_t mask[kFloorBands];
      int n = 0;
      for (int b = 0; b < geom_.bands; ++b) {
        const double yb = -(geom_.u_centre[b] - geom_.cam.cx()) / geom_.cam.focal() * xm;  // metres to the left of the camera axis at xm
        const bool covered = std::fabs(yb - lat) <= cfg_.corridor_m;
        mask[b] = covered ? 1 : 0;
        n += covered ? 1 : 0;
      }
      s.used = true;
      if (n == 0) continue;
      FloorFeatures tmp;
      tmp.rows = geom_.rows;
      tmp.bands = geom_.bands;
      tmp.grey_u = s.grey_u;
      tmp.grey_v = s.grey_v;
      for (int r = 0; r < pr; ++r)
        for (int b = 0; b < geom_.bands; ++b) {
          tmp.y[r][b] = s.y4[r][b];
          tmp.cu[r][b] = s.cu[r][b];
          tmp.cv[r][b] = s.cv[r][b];
          tmp.t[r][b] = s.t[r][b];
        }
      if (model_.learn(tmp, cfg_.follower, mask, 0, pr, true) > 0) ++stats_.learned_drive;
    }
  }

  struct Tiles {
    int tx = 0, ty = 0;
    bool have = false;
    std::int8_t *s = nullptr, *c = nullptr, *f = nullptr;
  };

  // The band's nearest cell row is floor (the floor was followed at least one row up it).
  bool near_row_floor(int b) const { return cols_.state[b] == kFloorClear || (cols_.state[b] == kFloorFoot && cols_.foot[b] > 0); }

  // strip_seen: what the last followed frame says of a cell of the blind strip, xa ahead of and yl left of the layer's camera place. The line from the lens over
  // the cell's middle meets the floor at the picture's nearest row in some band: kThrough when that band and every other the cell spans show floor there,
  // kBlocked when one does not (or is unknown), kNotSeen when the line is outside the picture. The lens is where the mount has it: the layer draws from
  // camera_ahead_m, short of it (FloorConfig), and at 0.3 m those 5 cm are 5 degrees.
  enum class StripView : std::uint8_t { kNotSeen, kThrough, kBlocked };
  StripView strip_view(double xa, double yl) const {
    const bool m = geom_.cam.mounted();
    const double x = xa - (m ? geom_.cam.pose().lens.x - cfg_.camera_ahead_m : 0.0), y = yl - (m ? geom_.cam.pose().lens.y : 0.0);
    if (x <= 0.0) return StripView::kNotSeen;
    const double d0 = geom_.d_near[0] + 1e-3;
    const auto band_at = [&](double left) {
      double u = 0, v = 0;
      return geom_.cam.floor_to_pixel(d0, left * d0 / x, &u, &v) ? static_cast<int>(std::floor((u - geom_.x0) / geom_.band_w)) : -1;
    };
    const int mid = band_at(y);
    if (mid < 0 || mid >= geom_.bands) return StripView::kNotSeen;
    const int b0 = std::max(0, std::min(mid, band_at(y + 0.5 * cfg_.cell_m))), b1 = std::min(geom_.bands - 1, std::max(mid, band_at(y - 0.5 * cfg_.cell_m)));
    for (int b = b0; b <= b1; ++b)
      if (!near_row_floor(b)) return StripView::kBlocked;
    return StripView::kThrough;
  }

  template <class Note>
  bool apply(const FloorContext& ctx, TileGrid* sonar, TileGrid* fused, Note&& note) {
    const double cell = cfg_.cell_m;
    const double ph = head_dir(ctx);
    double df_band[kFloorBands];  // the foot's distance in each band that has one (a mounted camera's differs by column)
    for (int b = 0; b < geom_.bands; ++b) df_band[b] = cols_.state[b] == kFloorFoot ? geom_.band_near(b, cols_.foot[b]) : 0.0;
    const double cph = std::cos(ph), sph = std::sin(ph);
    const double lens_ahead = ctx.head_ahead_m;
    const double cx0 = ctx.x + lens_ahead * std::cos(ctx.heading) + cfg_.camera_ahead_m * cph;
    const double cy0 = ctx.y + lens_ahead * std::sin(ctx.heading) + cfg_.camera_ahead_m * sph;
    if (!have_strip_) {
      have_strip_ = true;
      strip_x_ = ctx.x;
      strip_y_ = ctx.y;
    }
    const bool strip_on = cfg_.declare_strip && std::hypot(ctx.x - strip_x_, ctx.y - strip_y_) < 0.15;
    const double reach = geom_.d_far[geom_.rows - 1] + cell;
    // the fan's bounding box: the camera and the far corners
    const double half = std::atan((geom_.w * 0.5) / geom_.cam.focal());
    double minx = cx0, maxx = cx0, miny = cy0, maxy = cy0;
    for (int k = -1; k <= 1; k += 2) {
      const double a = ph + k * half;
      const double px = cx0 + reach * std::cos(a) / std::cos(half), py = cy0 + reach * std::sin(a) / std::cos(half);
      minx = std::min(minx, px);
      maxx = std::max(maxx, px);
      miny = std::min(miny, py);
      maxy = std::max(maxy, py);
    }
    const int ix0 = TileGrid::cell_of(static_cast<float>(minx), static_cast<float>(cell)) - 1;
    const int ix1 = TileGrid::cell_of(static_cast<float>(maxx), static_cast<float>(cell)) + 1;
    const int iy0 = TileGrid::cell_of(static_cast<float>(miny), static_cast<float>(cell)) - 1;
    const int iy1 = TileGrid::cell_of(static_cast<float>(maxy), static_cast<float>(cell)) + 1;
    fused->begin_revision();
    Tiles tl;
    bool any = false, tile_changed = false;
    auto flush = [&] {
      if (tl.have && tile_changed) {
        fused->mark_changed(tl.tx, tl.ty);
        note(tl.tx, tl.ty);
      }
      tile_changed = false;
    };
    const double e_free_nf = static_cast<double>(cfg_.free_w0), e_foot_nf = static_cast<double>(cfg_.foot_w0);
    for (int iy = iy0; iy <= iy1; ++iy) {
      for (int ix = ix0; ix <= ix1; ++ix) {
        const double dx = (static_cast<double>(ix) + 0.5) * cell - cx0, dy = (static_cast<double>(iy) + 0.5) * cell - cy0;
        const double xa = dx * cph + dy * sph, yl = -dx * sph + dy * cph;
        int delta = 0;
        bool beyond_seam = false;
        if (strip_on && xa > 0.0 && xa < geom_.d_near[0]) {
          // The blind strip at the start: the floor between the lens and the nearest the picture shows. The model was declared from the patch
          // in front of the rover, which is the floor there (FloorConfig::declare_strip). The strip's cells take the state of the nearest cell
          // row of the band straight beyond it (a strip as wide as the picture's bottom row: the floor runs straight down): a foot in that row, or a band that is unknown, leaves them unknown.
          const StripView seen = cfg_.strip_seen ? strip_view(xa, yl) : StripView::kNotSeen;
          if (seen == StripView::kBlocked) continue;
          if (seen == StripView::kNotSeen) {
            if (cfg_.strip_seen && std::hypot(dx + cx0 - strip_x_, dy + cy0 - strip_y_) > cfg_.strip_near_m) continue;
            double us = 0, vs = 0;
            const double d0 = geom_.d_near[0] + 1e-3;
            if (!geom_.cam.floor_to_pixel(d0, yl, &us, &vs)) continue;
            const int bs = static_cast<int>(std::floor((us - geom_.x0) / geom_.band_w));
            if (bs < 0 || bs >= geom_.bands) continue;
            if (!near_row_floor(bs)) continue;
          }
          delta = -static_cast<int>(std::lround(e_free_nf));
        } else {
          if (xa < geom_.d_near[0] || xa >= geom_.d_far[geom_.rows - 1] || xa > cfg_.max_mark_m) continue;
          double u = 0, v = 0;
          if (!geom_.cam.floor_to_pixel(xa, yl, &u, &v)) continue;
          const int band = static_cast<int>(std::floor((u - geom_.x0) / geom_.band_w));
          if (band < 0 || band >= geom_.bands) continue;
          const int row = static_cast<int>(std::floor((static_cast<double>(geom_.h) - v) / geom_.cell_h));
          if (row < 0 || row >= geom_.rows) continue;
          const std::uint8_t st = cols_.state[band];
          if (st == kFloorUnknown) continue;
          if (st == kFloorFoot) {
            const double df = df_band[band];
            if (xa >= df && xa < df + cell) {
              delta = static_cast<int>(std::lround(e_foot_nf * weight_at(df)));
            } else if (row < cols_.foot[band] && xa <= df - sigma(df)) {
              delta = -static_cast<int>(std::lround(e_free_nf * weight_at(xa)));
            }
          } else if (row < cols_.reach[band]) {
            delta = -static_cast<int>(std::lround(e_free_nf * weight_at(xa)));
          } else if (seam_row_[band] >= 0 && row < seam_row_[band] + cfg_.seam_draw_rows) {
            delta = -static_cast<int>(std::lround(e_free_nf * weight_at(xa)));  // beyond a seam: floor of an unconfirmed kind (held at far_floor below)
            beyond_seam = true;
          }
        }
        if (delta == 0) continue;
        if (!tl.have || ix < tl.tx * TileGrid::kTileSide || ix >= (tl.tx + 1) * TileGrid::kTileSide || TileGrid::tile_of(iy) != tl.ty) {
          flush();
          tl.tx = TileGrid::tile_of(ix);
          tl.ty = TileGrid::tile_of(iy);
          tl.s = sonar->tile_cells(tl.tx, tl.ty);
          tl.c = cam_.tile_cells(tl.tx, tl.ty);
          tl.f = fused->tile_cells(tl.tx, tl.ty);
          tl.have = tl.s != nullptr && tl.c != nullptr && tl.f != nullptr;
        }
        if (!tl.have) continue;
        const int k = TileGrid::in_tile(iy) * TileGrid::kTileSide + TileGrid::in_tile(ix);
        const int c0 = tl.c[k] + 0;  // (arithmetic promotes; a plain int = int8_t trips bugprone-signed-char-misuse)
        int c1 = std::max(cfg_.cam_lo, std::min(cfg_.cam_hi, c0 + delta));
        // A far view of a cell does not make it free: it is held at far_floor until a nearer view (or the stations' next) has seen it (the rule's
        // comment is on FloorConfig::far_confirm_m). A value already lower than that stays.
        if (delta < 0 && ((cfg_.far_confirm_m > 0 && xa > cfg_.far_confirm_m) || beyond_seam)) c1 = std::max(c1, std::min(c0, cfg_.far_floor));
        if (c1 == c0) continue;
        tl.c[k] = static_cast<std::int8_t>(c1);
        if (c1 < c0 && tl.s[k] >= cfg_.hold_at) ++stats_.cells_contested;
        if (delta < 0) ++stats_.cells_free;
        else ++stats_.cells_foot;
        const int fv = floor_fuse(tl.s[k], c1, cfg_.hold_at);
        if (fv != tl.f[k]) {
          tl.f[k] = static_cast<std::int8_t>(fv);
          tile_changed = true;
          any = true;
          ++stats_.cells_changed;
        }
      }
    }
    flush();
    return any;
  }

  FloorConfig cfg_;
  FloorGeometry geom_;
  // The camera's direction in the map: the body's heading and the head's turn (the mount's gain times State's pan for a mounted camera).
  double head_dir(const FloorContext& c) const {
    return c.heading + (geom_.cam.mounted() ? geom_.cam.config().mount.gain : 1.0) * c.pan_rad;
  }

  FloorModel model_;
  bool model_loaded_ = false;  // the model began as a continued map's saved one (load_model)
  FloorColumns cols_ = {};
  TileGrid cam_;
  FloorStats stats_;
  const char* last_status_ = "";
  int last_gain256_ = 256;
  bool has_columns_ = false;
  int start_used_ = 0;
  bool have_strip_ = false;  // declare_strip: where the first followed frame was taken
  double strip_x_ = 0, strip_y_ = 0;
  FloorStartPatch start_patch_;
  FloorFeatures comp_;  // the frame at the model's exposure, when the gain is not 1
  const FloorFeatures* last_f_ = nullptr;
  SeamResult seam_;
  std::uint8_t foot_up_[kFloorBands] = {}, foot_tex_[kFloorBands] = {};
  int seam_row_[kFloorBands] = {};  // seam_act: the band's seam foot row (-1: not a seam this frame)
  Snap snaps_[kSnaps] = {};
  int snap_next_ = 0;
  std::int64_t snap_order_ = 0;
  bool have_snap_ = false;
  double last_snap_x_ = 0, last_snap_y_ = 0;
  int frames_since_snap_ = 0;
};

}  // namespace slam
}  // namespace rover

#endif  // ROVER_SLAM_FLOOR_LAYER_HPP
