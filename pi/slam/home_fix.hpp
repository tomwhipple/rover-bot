// pi/slam/home_fix.hpp: the home marker as a pose fix (rover-bot#149, step 2; docs/2026-12-09-home-fix.md).
//
// A map begun at home has the yellow triangle at its origin, map +x along the triangle's centre line toward its point. The detector
// (home_marker.hpp) says where the triangle's centre is in the ROVER's frame, with a sigma, and when it can tell, which way the point lies. A find is
// therefore a measurement of the rover's own pose in the map frame: the triangle is at (0, 0). This file turns finds into a FIX, or refuses to.
//
//   1. WHAT COUNTS AS A FIND. Only finds taken while the rover's speed and turn rate are low (the frame is sharp: motion blur made false alarms).
//   2. THE AGREEMENT RULE. A single frame is never a fix (8 false alarms in 22,000 frames). At least `min_finds` sharp finds within `window_s`
//      whose implied place of the triangle in the map frame agree: each lies within agree_k x its own sigma (plus agree_floor_m) of the finds'
//      median. Of the agreeing finds, the place is their sigma-weighted mean and its sigma is the larger of the detector's own (the weights') and
//      the scatter's (spread / sqrt(n)), plus a floor.
//   3. THE POINT. When at least `min_point_finds` of those finds read the point direction, and the headings they imply agree within
//      `point_agree_rad`, the fix has a heading as well (map +x is the point's direction); less than that, the fix is a position only.
//   4. THE GATE. The fix's implied pose error E (how far the rover is from where the finds put it, in the map frame the finds were taken in) must
//      be inside
//          G = min( gate_cap_m,  gate_base_m + gate_sigma_k * sd_pos + gate_per_m * d_since )
//      sd_pos the filter's own position sd now (the larger of its x and y sd: how far its dead reckoning says it may be off), d_since the path the
//      rover has driven since the last applied fix (since the start of the run before one). The lab is small and a wrong fix is worse than none, so
//      G never passes gate_cap_m (2.0 m). The heading has its own gate: min(gate_head_cap_rad, gate_head_base_rad + gate_head_k * sd_heading).
//      A fix outside the position gate is refused whole; a heading outside its gate is dropped and the position is used alone.
//   5. WHEN. An accepted fix is a rigid transform of the map frame (HomeShift): the rover's pose goes where the finds put it, everything the
//      map frame is made of moves with it from then on, and what was drawn stays where it was drawn. A transform is held until the rover STANDS
//      (the odometry says speed and turn rate under still_* for still_s), the way a station's correction is applied (a leg in progress is never
//      moved under the explorer). A later accepted fix replaces a held one.
//
// Frames. The fixer works in the MAP frame as the caller has it NOW: poses given to it include every shift it has already asked for. A caller that
// shifts the frame (the map worker, the replay tool) says so with on_applied(); a change of frame from anywhere else (a graph correction) is
// frame_changed(): the held fix and the window are dropped.
//
// No allocation after construction (the row sink may allocate, it is the caller's).
#ifndef ROVER_SLAM_HOME_FIX_HPP
#define ROVER_SLAM_HOME_FIX_HPP

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <functional>

#include "home_marker.hpp"
#include "home_sighting.hpp"

namespace rover {
namespace slam {

struct HomeFixConfig {
  bool enabled = true;           // false: nothing is tracked
  bool act = true;               // false: SHADOW. Fixes are judged, counted and logged, none is applied
  // What a sharp frame is.
  double max_speed_mps = 0.10;   // the filter's forward speed and turn rate at the frame
  double max_turn_rad_s = 0.34907;  // (20 degrees a second: the real finds' scatter does not grow with the turn rate up to it; docs/2026-12-09-home-fix.md)
  // The agreement rule.
  int min_finds = 4;             // N
  double window_s = 1.5;         // T
  double agree_k = 2.5;          // a find agrees when within agree_k sigma (+ agree_floor_m) of the median
  double agree_floor_m = 0.03;
  double sigma_floor_m = 0.02;   // added in quadrature to the fix's place sigma (the tape, the camera's calibration)
  int min_point_finds = 3;       // K
  double point_agree_rad = 0.0524;  // 3 degrees (within a window the reads differ by 1 degree at the median, 2 to 4.5 at the worst)
  double min_turn_rad = 0.017;   // a heading smaller than 1 degree is not applied (the gyro is better than that)
  // The gate.
  double gate_base_m = 0.15, gate_sigma_k = 3.0, gate_per_m = 0.08, gate_cap_m = 2.0;
  // The guard (docs/2026-12-12-home-fix-guard.md): a fix larger than guard_base_m + guard_per_m * path_since_fix is refused whatever the filter's sd says
  // (the gate's 3 sd term grows with the doubt, and a find that is wrong by 0.3 m is allowed through exactly when the filter is least sure). Both 0: off.
  double guard_base_m = 0, guard_per_m = 0;
  double gate_head_base_rad = 0.05, gate_head_k = 3.0, gate_head_cap_rad = 0.45;
  double min_move_m = 0.02;      // a fix that moves the pose less than this agrees and changes nothing
  // Standing.
  double still_speed_mps = 0.015, still_turn_rad_s = 0.035, still_s = 0.5;
};

// The rover's pose in the map frame at a frame, as the caller has it. v and w are the filter's forward speed and turn rate. The variances are the
// filter's own for the pose at this frame.
struct HomePoseIn {
  std::int64_t t_ns = 0;
  double x = 0, y = 0, h = 0;
  double v = 0, w = 0;
  double var_x = 0, var_y = 0, var_h = 0;
};

// A rigid transform of the map frame: p' = R(turn) p + (tx, ty).
struct HomeShift {
  double turn = 0, tx = 0, ty = 0;
  void apply(double* x, double* y, double* h) const {
    const double c = std::cos(turn), s = std::sin(turn);
    const double nx = c * *x - s * *y + tx, ny = s * *x + c * *y + ty;
    *x = nx;
    *y = ny;
    if (h != nullptr) *h = std::remainder(*h + turn, 2.0 * 3.14159265358979323846);
  }
};

// What a find was, for the CSV.
struct HomeFindRow {  // NOLINT(clang-analyzer-optin.performance.Padding)
  std::int64_t t_ns = 0;
  double fwd_m = 0, left_m = 0, range_m = 0, sigma_m = 0;
  double point_rad = 0;       // the point's direction in the rover's frame; meaningful when point_known
  double pose_x = 0, pose_y = 0, pose_h = 0;
  double tri_x = 0, tri_y = 0;  // where this find puts the triangle in the map frame (it should be 0, 0)
  double implied_err_m = 0;     // the pose error this find alone implies: |tri|
  double speed_mps = 0, turn_rad_s = 0;
  std::uint32_t fix_id = 0;     // the fix this find went into (0: none)
  bool point_known = false, sharp = false, applied = false;
  const char* note = "";        // why not: "blurred", "alone", "in a fix", "disagrees", "outside the gate"
};

// What a fix was, for the CSV and the log.
struct HomeFixRow {  // NOLINT(clang-analyzer-optin.performance.Padding)
  std::int64_t t_ns = 0;          // the newest find of the fix
  std::int64_t t_applied_ns = 0;  // when it was applied (0: not applied)
  double err_m = 0;               // E: the pose error it corrected (the size of the move)
  double gate_m = 0;
  double dx = 0, dy = 0, dturn = 0;  // the move of the rover's pose in the map frame, and its turn (radians)
  double sigma_m = 0, sigma_turn = 0;
  double sd_pos = 0, d_since = 0;
  std::uint32_t id = 0;
  int n_finds = 0, n_point = 0;
  bool heading = false, applied = false;
  bool start = false;             // a fix of the start window (open_start): it was not held to the gate
};

struct HomeFixStats {
  std::uint64_t finds = 0, blurred = 0, clusters_disagree = 0;
  std::uint64_t fixes_accepted = 0, fixes_applied = 0, fixes_replaced = 0, fixes_shadow = 0, fixes_dropped = 0;
  std::uint64_t refused_gate = 0, refused_disagree = 0, heading_refused = 0, heading_applied = 0, too_small = 0;
  std::uint64_t start_no_point = 0;  // clusters of the start window that agree on the place and do not say which way the point lies: no start placement
  double last_err_m = 0, max_err_m = 0, applied_err_sum_m = 0;
};

class HomeFixer {
 public:
  explicit HomeFixer(const HomeFixConfig& c = HomeFixConfig()) : cfg_(c) {}
  const HomeFixConfig& config() const { return cfg_; }
  const HomeFixStats& stats() const { return stats_; }
  bool pending() const { return have_pending_; }

  // A row per find, and a row per fix, when it is decided. (A find's row waits for its fix to be applied or dropped.)
  void set_row_sinks(std::function<void(const HomeFindRow&)> find, std::function<void(const HomeFixRow&)> fix) {
    find_sink_ = std::move(find);
    fix_sink_ = std::move(fix);
  }

  // Go home (rover-bot#149): told each time the agreement rule holds (before the gate: whether or not a fix follows), with the cluster's place,
  // spread and, when read, the point's direction, in the map frame as the fixer has it now.
  void set_sighting_sink(std::function<void(const HomeSighting&)> sink) { sighting_sink_ = std::move(sink); }
  // A GLIMPSE: told of every find (sharp or blurred, agreeing or alone) with where the triangle is by that one frame (n 1, no spread): the detector's false
  // alarms are 8 in 22,000 frames, so a find within a couple of metres of where the map puts the marker is a reason to stop and look at it, where
  // the agreement rule (four sharp finds in 1.5 s) needs the rover standing to be met (docs/2026-12-10-go-home.md).
  void set_glimpse_sink(std::function<void(const HomeSighting&)> sink) { glimpse_sink_ = std::move(sink); }

  // The gate's G for these inputs (also for the tests and the docs).
  double gate_m(double sd_pos, double d_since) const {
    return std::min(cfg_.gate_cap_m, cfg_.gate_base_m + cfg_.gate_sigma_k * sd_pos + cfg_.gate_per_m * d_since);
  }
  double heading_gate_rad(double sd_head) const { return std::min(cfg_.gate_head_cap_rad, cfg_.gate_head_base_rad + cfg_.gate_head_k * sd_head); }

  // Every frame's pose (valid ones), in time order, before the finds of that frame. Tracks the path, stillness and the pose's uncertainty.
  void on_pose(const HomePoseIn& p) {
    if (start_open_) {
      if (start_deadline_ns_ == 0) start_deadline_ns_ = p.t_ns + start_window_ns_;
      else if (p.t_ns > start_deadline_ns_ && !(have_pending_ && pending_row_.start)) start_open_ = false;  // (a start fix held for the rover to stand is kept)
    }
    if (have_prev_ && !frame_moved_) path_since_ += std::hypot(p.x - prev_x_, p.y - prev_y_);
    prev_x_ = p.x;
    prev_y_ = p.y;
    have_prev_ = true;
    frame_moved_ = false;
    const bool still = std::fabs(p.v) <= cfg_.still_speed_mps && std::fabs(p.w) <= cfg_.still_turn_rad_s;
    if (!still) still_since_ = 0;
    else if (still_since_ == 0) still_since_ = p.t_ns;
    still_ns_ = still && still_since_ != 0 ? p.t_ns - still_since_ : 0;
  }

  // A find (res.found) for the frame whose pose is `at`. Never applies anything: poll() does that, when the rover stands.
  void on_find(const HomePoseIn& at, const HomeMarkerResult& res) {
    if (!cfg_.enabled || !res.found) return;
    ++stats_.finds;
    HomeFindRow row;
    row.t_ns = at.t_ns;
    row.fwd_m = res.fwd_m;
    row.left_m = res.left_m;
    row.range_m = res.range_m;
    row.sigma_m = res.sigma_m;
    row.point_known = res.point_known;
    row.point_rad = res.point_dir_rad;
    row.pose_x = at.x;
    row.pose_y = at.y;
    row.pose_h = at.h;
    const double c = std::cos(at.h), s = std::sin(at.h);
    row.tri_x = at.x + c * res.fwd_m - s * res.left_m;
    row.tri_y = at.y + s * res.fwd_m + c * res.left_m;
    row.implied_err_m = std::hypot(row.tri_x, row.tri_y);
    if (glimpse_sink_) {
      HomeSighting g;
      g.valid = true;
      g.t_ns = at.t_ns;
      g.x = row.tri_x;
      g.y = row.tri_y;
      g.sigma_m = res.sigma_m;
      g.spread_m = 0.0;
      g.n = 1;
      g.fwd_m = res.fwd_m;
      g.left_m = res.left_m;
      g.point_known = false;
      glimpse_sink_(g);
    }
    row.speed_mps = at.v;
    row.turn_rad_s = at.w;
    row.sharp = std::fabs(at.v) <= cfg_.max_speed_mps && std::fabs(at.w) <= cfg_.max_turn_rad_s;
    row.note = "alone";
    if (!row.sharp) {
      ++stats_.blurred;
      row.note = "blurred";
      emit_find(row);
      return;
    }
    // The window: sharp finds within window_s of this one.
    const std::int64_t horizon = at.t_ns - static_cast<std::int64_t>(cfg_.window_s * 1e9);
    int keep = 0;
    for (int i = 0; i < n_win_; ++i)
      if (win_[i].row.t_ns >= horizon) win_[keep++] = win_[i];
    for (int i = keep; i < n_win_; ++i) release(win_[i].row);  // aged out undecided
    n_win_ = keep;
    if (n_win_ == kWin) {  // full: the oldest goes
      release(win_[0].row);
      for (int i = 1; i < n_win_; ++i) win_[i - 1] = win_[i];
      --n_win_;
    }
    Entry& e = win_[n_win_++];
    e.row = row;
    e.sd_pos = std::sqrt(std::max(at.var_x, at.var_y));
    e.sd_head = std::sqrt(std::max(at.var_h, 0.0));
    e.d_since = path_since_;
    e.pose = at;
    e.var_x = at.var_x;
    e.var_y = at.var_y;
    evaluate();
  }

  // The rover stands and a fix is held: the transform to apply, with its row. The caller applies it to the map frame and says on_applied().
  bool poll(const HomePoseIn& now, HomeShift* shift, HomeFixRow* row) {
    if (!have_pending_ || !cfg_.act) return false;
    if (still_ns_ < static_cast<std::int64_t>(cfg_.still_s * 1e9)) return false;
    pending_row_.t_applied_ns = now.t_ns;
    pending_row_.applied = true;
    *shift = pending_shift_;
    *row = pending_row_;
    return true;
  }

  // The caller has shifted the map frame by what poll() gave (every pose from here on includes it).
  void on_applied() {
    if (!have_pending_) return;
    ++stats_.fixes_applied;
    stats_.last_err_m = pending_row_.err_m;
    stats_.max_err_m = std::max(stats_.max_err_m, pending_row_.err_m);
    stats_.applied_err_sum_m += pending_row_.err_m;
    if (pending_row_.heading) ++stats_.heading_applied;
    if (pending_row_.start) {
      start_applied_ = true;
      start_open_ = false;
    }
    if (fix_sink_) fix_sink_(pending_row_);
    for (int i = 0; i < n_pend_rows_; ++i) {
      pend_rows_[i].applied = true;
      emit_find(pend_rows_[i]);
    }
    n_pend_rows_ = 0;
    have_pending_ = false;
    for (int i = 0; i < n_win_; ++i) release(win_[i].row);  // (the finds that were not in the fix)
    n_win_ = 0;  // the finds were in the old frame
    path_since_ = 0;
    have_fix_ = true;
    frame_moved_ = true;
  }

  // The map frame changed under us (a graph correction): what was held and gathered is in the old frame.
  void frame_changed() {
    if (have_pending_) ++stats_.fixes_dropped;
    drop_pending(false);
    for (int i = 0; i < n_win_; ++i) release(win_[i].row);
    n_win_ = 0;
    frame_moved_ = true;
  }

  // The run ends (or the recording closes): the finds still waiting are written as not applied.
  void flush() {
    for (int i = 0; i < n_win_; ++i) release(win_[i].row);
    n_win_ = 0;
    if (have_pending_) drop_pending(true);
  }

  bool have_fix() const { return have_fix_; }
  double path_since_fix_m() const { return path_since_; }

  // THE START WINDOW (rover-bot#198, start_rule.hpp). A continued map whose origin is the marker, at a start that cannot trust the saved pose (a
  // power cut, a rover set down by hand): for `window_s` from the first pose after this call, a cluster of finds that agree AND read the point
  // places the rover whatever the saved pose said: neither the gate nor the guard holds it (they bound a fix against the filter's dead reckoning,
  // and at a start there is none), the heading is applied however large, and a fix that moves nothing still counts (it is the measurement). A
  // cluster without the point is judged as always (counted in start_no_point, and the log says so once). Several finds that agree are no check of the
  // point: a rover that stands sees the same picture each time, and one misread it the same way in 163 frames (docs/2026-12-29-centre-line.md). What
  // keeps a misread out is the detector's own word that it cannot tell (HomeMarkerParams::point_min_cover). The window closes at its end, or when its fix is applied.
  void open_start(double window_s) {
    start_window_ns_ = static_cast<std::int64_t>(window_s * 1e9);
    start_open_ = window_s > 0;
    start_deadline_ns_ = 0;
  }
  bool start_open() const { return start_open_; }
  // Whether a fix of the start window was applied (the rover was placed by the marker at the start).
  bool start_fix_applied() const { return start_applied_; }

 private:
  static constexpr int kWin = 64;
  static constexpr double kPi = 3.14159265358979323846;
  struct Entry {  // NOLINT(clang-analyzer-optin.performance.Padding)
    HomeFindRow row;
    HomePoseIn pose;
    double sd_pos = 0, sd_head = 0, d_since = 0, var_x = 0, var_y = 0;
  };

  void emit_find(const HomeFindRow& r) {
    if (find_sink_) find_sink_(r);
  }
  // A find leaves the window. One that went into a fix is written with that fix (applied or dropped), not here.
  void release(const HomeFindRow& r) {
    if (r.fix_id == 0) emit_find(r);
  }
  void drop_pending(bool write_rows) {
    if (have_pending_ && write_rows) {
      pending_row_.applied = false;
      if (fix_sink_) fix_sink_(pending_row_);
    }
    for (int i = 0; i < n_pend_rows_; ++i) {
      pend_rows_[i].note = "fix dropped";
      emit_find(pend_rows_[i]);
    }
    n_pend_rows_ = 0;
    have_pending_ = false;
  }
  void count_refusal(const std::int64_t t_ns, std::uint64_t* counter) {
    if (last_refusal_ns_ == 0 || t_ns - last_refusal_ns_ > static_cast<std::int64_t>(cfg_.window_s * 1e9)) ++*counter;
    last_refusal_ns_ = t_ns;
  }

  static double median(double* v, int n) {
    std::sort(v, v + n);
    return n % 2 != 0 ? v[n / 2] : 0.5 * (v[n / 2 - 1] + v[n / 2]);
  }

  // The window against the agreement rule and the gate (on every sharp find; the newest must be one of the agreeing).
  void evaluate() {
    if (n_win_ < cfg_.min_finds) return;
    double xs[kWin] = {}, ys[kWin] = {};
    for (int i = 0; i < n_win_; ++i) {
      xs[i] = win_[i].row.tri_x;
      ys[i] = win_[i].row.tri_y;
    }
    const double mx = median(xs, n_win_), my = median(ys, n_win_);
    int in[kWin], n = 0;
    for (int i = 0; i < n_win_; ++i) {
      const double d = std::hypot(win_[i].row.tri_x - mx, win_[i].row.tri_y - my);
      if (d <= cfg_.agree_k * win_[i].row.sigma_m + cfg_.agree_floor_m) in[n++] = i;
    }
    const Entry& newest = win_[n_win_ - 1];
    if (n < cfg_.min_finds || in[n - 1] != n_win_ - 1) {
      if (n < cfg_.min_finds) count_refusal(newest.row.t_ns, &stats_.refused_disagree);
      return;
    }
    // The place: weighted mean of the agreeing finds, its sigma from the weights and the scatter.
    double sw = 0, cx = 0, cy = 0;
    for (int k = 0; k < n; ++k) {
      const HomeFindRow& r = win_[in[k]].row;
      const double w = 1.0 / std::max(r.sigma_m * r.sigma_m, 1e-6);
      sw += w;
      cx += w * r.tri_x;
      cy += w * r.tri_y;
    }
    cx /= sw;
    cy /= sw;
    double scat = 0;
    for (int k = 0; k < n; ++k) {
      const HomeFindRow& r = win_[in[k]].row;
      scat += (r.tri_x - cx) * (r.tri_x - cx) + (r.tri_y - cy) * (r.tri_y - cy);
    }
    scat = scat / std::max(n - 1, 1) / n;  // the variance of the mean of the two coordinates together
    const double sigma = std::sqrt(std::max(1.0 / sw, scat) + cfg_.sigma_floor_m * cfg_.sigma_floor_m);

    // The point: finds that read it, and the headings they imply (the point's direction in the map frame should be 0).
    double sx = 0, sy = 0;
    int np = 0, pts[kWin];
    for (int k = 0; k < n; ++k) {
      const HomeFindRow& r = win_[in[k]].row;
      if (!r.point_known) continue;
      const double d = -(r.pose_h + r.point_rad);
      sx += std::cos(d);
      sy += std::sin(d);
      pts[np++] = in[k];
    }
    bool heading = false;
    double dturn = 0, sigma_turn = 0;
    if (np >= cfg_.min_point_finds) {
      dturn = std::atan2(sy, sx);
      double dev = 0;
      for (int k = 0; k < np; ++k) {
        const HomeFindRow& r = win_[pts[k]].row;
        dev = std::max(dev, std::fabs(std::remainder(-(r.pose_h + r.point_rad) - dturn, 2.0 * kPi)));
      }
      if (dev <= cfg_.point_agree_rad) {
        heading = true;
        sigma_turn = std::max(0.2 / std::sqrt(static_cast<double>(np)), dev);
      }
    }

    if (sighting_sink_) {  // the agreement, for the explorer's go home: where the triangle is NOW, in this frame, and which way its point lies
      HomeSighting sg;
      sg.valid = true;
      sg.t_ns = newest.row.t_ns;
      sg.x = cx;
      sg.y = cy;
      sg.sigma_m = sigma;
      sg.spread_m = std::sqrt(std::max(scat, 0.0) * n);  // (scat is the variance of the mean: the finds' own scatter is sqrt(n) times it)
      sg.n = n;
      sg.point_known = heading;
      sg.point_dir = heading ? -dturn : 0.0;
      sg.point_sigma = sigma_turn;
      sighting_sink_(sg);
    }

    // The implied pose: the newest frame's pose moved so that the triangle is at (0, 0) (and, with a heading, its point along +x).
    const double ph = newest.pose.h, px = newest.pose.x, py = newest.pose.y;
    const double rc = std::cos(ph), rs = std::sin(ph);
    const double ox = cx - px, oy = cy - py;
    const double fwd = rc * ox + rs * oy, left = -rs * ox + rc * oy;  // the triangle in the rover's frame (from the pose's own frame)
    // The start window (open_start): with the point read, the cluster places the rover outright.
    const bool start = start_open_ && heading && (start_deadline_ns_ == 0 || newest.row.t_ns <= start_deadline_ns_);
    if (start_open_ && !heading) ++stats_.start_no_point;
    double turn = 0;
    if (start || (heading && std::fabs(dturn) >= cfg_.min_turn_rad && std::fabs(dturn) <= heading_gate_rad(newest.sd_head))) turn = dturn;
    else if (heading && std::fabs(dturn) > heading_gate_rad(newest.sd_head)) {
      count_refusal(newest.row.t_ns, &stats_.heading_refused);
    }
    const double nh = ph + turn;
    const double nx = -(std::cos(nh) * fwd - std::sin(nh) * left), ny = -(std::sin(nh) * fwd + std::cos(nh) * left);
    const double err = std::hypot(nx - px, ny - py);
    const double gate = gate_m(newest.sd_pos, path_since_);
    HomeFixRow fx;
    fx.t_ns = newest.row.t_ns;
    fx.err_m = err;
    fx.gate_m = gate;
    fx.dx = nx - px;
    fx.dy = ny - py;
    fx.dturn = turn;
    fx.sigma_m = sigma;
    fx.sigma_turn = sigma_turn;
    fx.sd_pos = newest.sd_pos;
    fx.d_since = path_since_;
    fx.n_finds = n;
    fx.n_point = np;
    fx.heading = turn != 0;
    fx.start = start;
    const bool guarded = (cfg_.guard_base_m > 0 || cfg_.guard_per_m > 0) && err > cfg_.guard_base_m + cfg_.guard_per_m * path_since_;
    if (!start && (err > gate || guarded)) {
      count_refusal(newest.row.t_ns, &stats_.refused_gate);
      for (int k = 0; k < n; ++k) win_[in[k]].row.note = err > gate ? "outside the gate" : "outside the guard";
      return;
    }
    if (!start && err < cfg_.min_move_m && turn == 0) {
      count_refusal(newest.row.t_ns, &stats_.too_small);
      for (int k = 0; k < n; ++k) win_[in[k]].row.note = "agrees, no move";
      return;
    }
    // Accepted. The transform T, rotation `turn`, with T(pose) = implied pose.
    ++stats_.fixes_accepted;
    fx.id = ++fix_seq_;
    HomeFindRow fresh[kWin];
    int n_fresh = 0;
    for (int k = 0; k < n; ++k) {
      HomeFindRow r = win_[in[k]].row;
      r.fix_id = fx.id;
      r.note = "in a fix";
      fresh[n_fresh++] = r;
    }
    if (have_pending_) {  // a better fix of the same evidence plus the newest find: the held one is replaced, its other rows written
      ++stats_.fixes_replaced;
      for (int i = 0; i < n_pend_rows_; ++i) {
        bool again = false;
        for (int k = 0; k < n_fresh; ++k)
          if (fresh[k].t_ns == pend_rows_[i].t_ns) again = true;
        if (!again) {
          pend_rows_[i].note = "fix replaced";
          emit_find(pend_rows_[i]);
        }
      }
      n_pend_rows_ = 0;
    }
    pending_row_ = fx;
    const double c = std::cos(turn), s = std::sin(turn);
    pending_shift_.turn = turn;
    pending_shift_.tx = nx - (c * px - s * py);
    pending_shift_.ty = ny - (s * px + c * py);
    for (int k = 0; k < n_fresh; ++k) pend_rows_[k] = fresh[k];
    n_pend_rows_ = n_fresh;
    // (the rows of the finds that are now in a pending fix are written when it is applied or dropped; the others when they age out)
    int keep = 0;
    for (int i = 0; i < n_win_; ++i) {
      bool used = false;
      for (int k = 0; k < n; ++k)
        if (in[k] == i) used = true;
      if (used) {
        win_[i].row.fix_id = fx.id;  // stays in the window (it is still evidence for a better fix) but is not written twice
        win_[i].row.note = "in a fix";
      }
      win_[keep++] = win_[i];
    }
    n_win_ = keep;
    if (!cfg_.act) {  // shadow: counted and logged, never held
      ++stats_.fixes_shadow;
      pending_row_.applied = false;
      if (fix_sink_) fix_sink_(pending_row_);
      for (int i = 0; i < n_pend_rows_; ++i) emit_find(pend_rows_[i]);
      n_pend_rows_ = 0;
      for (int i = 0; i < n_win_; ++i) release(win_[i].row);
      n_win_ = 0;
      return;
    }
    have_pending_ = true;
  }

  HomeFixConfig cfg_;
  HomeFixStats stats_;
  std::function<void(const HomeFindRow&)> find_sink_;
  std::function<void(const HomeFixRow&)> fix_sink_;
  std::function<void(const HomeSighting&)> sighting_sink_;
  std::function<void(const HomeSighting&)> glimpse_sink_;
  Entry win_[kWin];
  int n_win_ = 0;
  HomeFindRow pend_rows_[kWin];
  int n_pend_rows_ = 0;
  HomeFixRow pending_row_;
  HomeShift pending_shift_;
  bool have_pending_ = false, have_fix_ = false, have_prev_ = false, frame_moved_ = false;
  double prev_x_ = 0, prev_y_ = 0, path_since_ = 0;
  std::int64_t still_since_ = 0, still_ns_ = 0, last_refusal_ns_ = 0;
  std::uint32_t fix_seq_ = 0;
  bool start_open_ = false, start_applied_ = false;  // the start window (open_start)
  std::int64_t start_window_ns_ = 0, start_deadline_ns_ = 0;
};

}  // namespace slam
}  // namespace rover

#endif  // ROVER_SLAM_HOME_FIX_HPP
