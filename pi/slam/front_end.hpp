// pi/slam/front_end.hpp: the camera front end of the odometry (rover-bot#42, docs/slam.md "From the
// camera"), the one part of roverslam's library that uses OpenCV (through pi/vision/cv.hpp only).
//
// Per frame, on the half-size grey image:
//   1. the pyramid (3 levels, 21 px windows, with the Scharr derivatives Lucas-Kanade wants), built
//      once and handed on to the next frame as "the frame before";
//   2. pyramidal Lucas-Kanade from the points of the frame before into this one, and back again; a
//      point is kept when the way back lands within fb_px of where it started and it is still inside
//      its band;
//   3. the far field (rows above the horizon): the median of the points' bearing changes is the
//      image's turn; the floor (rows below it): the points go through the camera model to metres and
//      a classic RANSAC fits the rover's motion (forward, sideways, turn); "no motion" is the median
//      shift of all kept points under still_px;
//   4. new corners: the two bands are cut into a grid of cells, and every cell with no point gets the
//      strongest Shi-Tomasi corner of its pixels, if it is strong enough (computed here from the pyramid's own
//      derivatives, so nothing is allocated for it and no second pass over the image is needed).
// The kept points of this frame, plus the new ones, are the points of the next frame.
//
// Allocation. The constructor allocates everything this file owns: the point sets (fixed capacity: one
// point a cell), the status and error arrays, the fits' scratch, both pyramids (by tracking a blank
// frame, so that OpenCV's buffers exist before the first real frame). Per frame this code allocates
// nothing. What still allocates is inside OpenCV: calcOpticalFlowPyrLK builds a std::vector<Mat> of
// the pyramids' headers on every call (two calls a frame) and a few small buffers of its own; the
// count per frame is measured and held by test_front_end_alloc, and reported in
// docs/2026-12-06-slam-front-end.md.
//
// The OpenCV thread count is the process's (cv::setNumThreads, set by whoever runs this); the results
// do not depend on it, and the replay test checks that.
#ifndef ROVER_SLAM_FRONT_END_HPP
#define ROVER_SLAM_FRONT_END_HPP

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <vector>

#include "../vision/cv.hpp"
#include "camera_model.hpp"
#include "frame_result.hpp"
#include "rigid_fit.hpp"
#include "slam_lib.hpp"

namespace rover {
namespace slam {

struct FrontEndParams {
  // Bands, in pixels of the half-size image. The far band runs from far_top to far_gap_px above the
  // horizon row; the floor band from floor_gap_px below the horizon (floor beyond about 2 m is too
  // far for a metre-accurate fit) to bottom_margin_px above the bottom.
  int far_top = 8;
  int far_gap_px = 12;
  int floor_gap_px = 44;
  // The mounted camera (CameraConfig::mounted) looks up 4.7 degrees, so its horizon is 26 rows lower and the same 44 rows under it leave a
  // floor band of 42 rows (the floor from 0.6 to 1.2 m) where the level model's had 68, and the carpet there has few corners above the
  // level model's threshold (6 points in the band a frame against 30: the fit then has fewer than its 8 pairs on two thirds of the driven frames).
  // The band is kept at the floor (not moved up the image, where it is objects' faces: docs/2026-12-07-measured-camera.md) and the floor
  // band's corners may be weaker (min-eigenvalue 0.3 against 5; the forward-backward check still has to pass).
  int floor_gap_mounted_px = 44;  double floor_corner_min_eig_mounted = 0.3;
  int bottom_margin_px = 10;
  int side_margin_px = 10;
  // The grid: one point a cell.
  int far_cell_w = 24, far_cell_h = 25;
  int floor_cell_w = 18, floor_cell_h = 11;
  // A corner needs this much min-eigenvalue of its 3 x 3 gradient tensor (mean squared gradient in
  // grey levels per pixel, squared); below it a cell stays empty (a blank wall gives no corner).
  // 5 keeps the bare carpet's faint texture (the bench scene: 100 of 160 cells have a corner); a blank wall still gives none.
  double corner_min_eig = 5.0;
  // The floor band's own threshold, when set (> 0: slam_floor_corner_min_eig_milli); 0 = floor_corner_min_eig_mounted on the pan-mounted camera, corner_min_eig on the level model.
  double floor_corner_min_eig = 0.0;
  // Lucas-Kanade.
  int lk_levels = 3;
  int lk_window = 21;
  double fb_px = 1.0;  // the forward-backward distance a point may have and be kept
  // The floor fit.
  double ransac_tol_px = 1.0;
  double floor_max_range_m = 4.0;
  // "No motion": the median shift of each band's tracks under still_px. On the bench the noise of a
  // still scene is 0.009 to 0.017 px (the largest median in 100 s, rec-b, and the same with the wheels
  // driven), so 0.05 px is three times the largest noise seen; it is about 1 cm/s of travel at 1 m.
  int min_kept = 20;
  double still_px = 0.05;
  // At least this many far points for a turn.
  int min_far_points = 8;
  // The head's pitch and roll taken out of the floor pairs before the fit (rover-bot#42): the gyro's rotation between the two
  // exposures of each point (a rolling shutter: a row is exposed shutter_t0_ms + readout_ms x row / height after the frame's
  // stamp; fitted to the far field's vertical shift against the gyro on the 2026-12-07 carpet recordings, docs/2026-12-07-
  // floor-tracking-carpet.md). Needs the gyro (ImageTracker::set_rotation, which Core does); without it the fit is as it was.
  bool derotate = true;
  double shutter_t0_ms = -14.0;  // the first row's exposure, from the frame's stamp
  double readout_ms = 16.0;      // from the first row's to the last row's
  double pitch_scale = 1.0;      // the gyro's pitch against the image's (f x angle): 1 when the sensor's axis is the camera's
  double roll_sign = 1.0;        // the gyro's y rate (about the optical axis) in the image's roll; 0 leaves the roll alone
  // The gyro's pitch against the far field's vertical shift: when they differ by more than this (pixels, at the far band) the gyro
  // is not believed for that frame (one frame of leg 5 had a 13 degree spike the picture did not show) and the far field's shift is the pitch.
  double far_check_px = 1.5;
  // Where the far field's shift is the pitch (no gyro, or the gyro not believed), it is the camera's rotation only: the parallax of the body's own
  // travel is taken out (rover-bot#226, docs/2026-12-14-new-head-benchmarks.md "2026-12-17"). Every far point is above the horizon, so driving
  // ahead moves each one up, away from the travel's vanishing point, by its distance from it over its depth: the median of the vertical shifts
  // read 0.008 degrees of "pitch" per mm driven on the twin, and the floor fit with that taken out over-read the travel by 0.19 to 0.26 (new head)
  // and 0.38 to 0.46 (old mast) with no gyro. With it the far points' shifts are fitted to a rotation (pitch and turn) plus a motion away from the
  // vanishing point, which no depth changes (mounted camera; the level model keeps the median). The check of the gyro and its window search
  // keep the median: the real rover's taped legs and its floor scale were fitted with it.
  bool far_pitch_parallax = true;
  double shutter_search_ms = 6.0;       // the frame-to-frame jitter of the camera's stamp against the gyro's clock that is searched for (0: none)
  double shutter_search_step_ms = 2.0;
};

class CvTracker : public ImageTracker {
 public:
  CvTracker(const CameraConfig& cam, const FrontEndParams& prm = FrontEndParams(), int width = 324, int height = 243)
      : cam_(cam), prm_(prm) {
    init(width, height);
  }

  void set_clock(ClockFn c) { clock_ = c; }
  void set_rotation(const RotationSource* rot) override { rot_ = rot; }

  // The floor fit that track() left waiting for the gyro (out->fit_pending): the pairs are put through the gyro's rotation over each
  // row's exposure and fitted. A ticket whose slot was reused (the result waited for more than 16 frames) is fitted without the gyro.
  void finish_fit(TrackerOut* out) override {
    if (!out->fit_pending) return;
    out->fit_pending = false;
    const std::int64_t t = now();
    Slot& s = slots_[static_cast<std::size_t>((out->fit_ticket - 1) % slots_.size())];
    if (s.ticket != out->fit_ticket) return;
    fit_floor(s.pairs.data(), s.n, s.t_prev, s.t_cur, s.pose_prev, s.pose_cur, s.cam_in_body, s.far_ok, s.far_dy, s.far_pitch, rot_ != nullptr, out);
    out->ns_fits += now() - t;
    out->ns_total += now() - t;
  }
  const CameraModel& model() const { return model_; }
  const FrontEndParams& params() const { return prm_; }
  int capacity() const { return static_cast<int>(pts_.capacity()); }
  int points() const { return static_cast<int>(pts_.size()); }
  std::uint64_t reinits() const { return reinits_; }

  void track(const FrameIn& f, TrackerOut* out) override {
    *out = TrackerOut();
    if (f.grey == nullptr || f.width <= 0 || f.height <= 0) return;
    if (f.width != w_ || f.height != h_) {  // warm-up again: new buffers, no frame before
      init(f.width, f.height);
      ++reinits_;
    }
    const std::int64_t t0 = now();
    if (model_.mounted()) {  // the camera's attitude at this frame's pan (once; the per-pixel work below has no trigonometry)
      pose_prev_ = pose_cur_;
      if (f.pan_valid) pan_last_ = f.pan_rad;  // none: the last one held
      pose_cur_ = model_.pose_at(pan_last_);
      if (!pose_cur_.ok) pose_cur_ = model_.pose_at(0.0);
      const PanPose pb = pan_pose(cam_.mount, pan_last_);  // the camera in the BODY frame, where the gyro's axes are
      cam_in_body_ = pb.ok ? pb.r : pan_pose(cam_.mount, 0.0).r;
      if (!have_prev_) pose_prev_ = pose_cur_;
      out->mounted = true;
      out->pan_known = f.pan_valid;
      out->pan_used_rad = pan_last_;
    }
    t_prev_ = t_cur_;
    t_cur_ = f.t_ns;
    const cv::Mat img(h_, w_, CV_8UC1, const_cast<unsigned char*>(f.grey));
    std::vector<cv::Mat>& cur = pyr_[cur_];
    std::vector<cv::Mat>& prev = pyr_[1 - cur_];

    std::int64_t t = now();
    cv::buildOpticalFlowPyramid(img, cur, win_, prm_.lk_levels, true);
    out->ns_pyramid = now() - t;

    if (have_prev_ && !pts_.empty()) {
      out->have_prev = true;
      follow(prev, cur, out);
    } else {
      pts_.clear();
    }

    t = now();
    out->ns_corners = 0;
    top_up(cur, out);
    out->ns_corners = now() - t;

    cur_ = 1 - cur_;  // this frame's pyramid is next frame's "frame before"
    have_prev_ = true;
    out->ns_total = now() - t0;
  }

 private:
  struct Cell {
    int x0, y0, x1, y1;  // pixels [x0, x1) x [y0, y1)
    std::uint8_t band;   // 0 far, 1 floor
  };

  // A tracked floor point, in pixels: where it was in the frame before (p) and where it is now (q).
  struct PxPair {
    float px, py, qx, qy;
  };
  // A frame's floor pairs kept until the gyro covers the time its rows were exposed (finish_fit).
  struct Slot {
    std::uint64_t ticket = 0;
    std::int64_t t_prev = 0, t_cur = 0;
    int n = 0;
    bool far_ok = false;
    float far_dy = 0;
    float far_pitch = 0;  // the far field's own pitch shift, the travel taken out (FrontEndParams::far_pitch_parallax)
    CameraModel::Pose pose_prev, pose_cur;
    Mat3 cam_in_body;  // mounted camera: the camera's forward frame to the body frame at this frame's pan
    std::vector<PxPair> pairs;
  };

  std::int64_t now() const { return clock_ != nullptr ? clock_() : 0; }

  void init(int width, int height) {
    w_ = width;
    h_ = height;
    model_.set(cam_, w_, h_);
    win_ = cv::Size(prm_.lk_window, prm_.lk_window);
    have_prev_ = false;
    cur_ = 0;
    pan_last_ = 0;
    pose_cur_ = pose_prev_ = model_.mounted() ? model_.pose_at(0.0) : CameraModel::Pose();
    cam_in_body_ = model_.mounted() ? pan_pose(cam_.mount, 0.0).r : Mat3();
    build_cells();
    const std::size_t cap = cells_.size();
    pts_.clear();
    pts_.reserve(cap);
    nxt_.assign(cap, cv::Point2f());
    back_.assign(cap, cv::Point2f());
    st_.assign(cap, 0);
    st2_.assign(cap, 0);
    err_.assign(cap, 0.f);
    pts_.reserve(cap);
    occupied_.assign(cells_.size(), 0);
    far_d_.assign(cap, 0.f);
    shift_far_.assign(cap, 0.f);
    shift_floor_.assign(cap, 0.f);
    pairs_.assign(cap, FloorPair{0, 0, 0, 0, 0});
    far_dy_.assign(cap, 0.f);
    far_px_.assign(cap, PxPair{0, 0, 0, 0});
    fpx_.assign(cap, PxPair{0, 0, 0, 0});
    slots_.assign(16, Slot());
    for (Slot& s : slots_) s.pairs.assign(cap, PxPair{0, 0, 0, 0});
    ticket_ = 0;
    t_prev_ = t_cur_ = 0;
    ransac_ = RigidRansac(cap);
    seed_ = 1;
    // Warm-up: let OpenCV make its buffers on a blank frame (two pyramids, and a tracking call), so
    // that the first real frame allocates no more than any other.
    blank_.assign(static_cast<std::size_t>(w_) * static_cast<std::size_t>(h_), 128);
    const cv::Mat b(h_, w_, CV_8UC1, blank_.data());
    for (int k = 0; k < 2; ++k) cv::buildOpticalFlowPyramid(b, pyr_[k], win_, prm_.lk_levels, true);
    pts_.assign(1, cv::Point2f(static_cast<float>(w_) / 2, static_cast<float>(h_) / 2));
    cv::calcOpticalFlowPyrLK(pyr_[0], pyr_[1], pts_, nxt_, st_, err_, win_, prm_.lk_levels);
    cv::calcOpticalFlowPyrLK(pyr_[1], pyr_[0], nxt_, back_, st2_, err_, win_, prm_.lk_levels);
    pts_.clear();
    nxt_.resize(cap);
    back_.resize(cap);
    st_.resize(cap);
    st2_.resize(cap);
    err_.resize(cap);
  }

  void build_cells() {
    cells_.clear();
    const double hr = model_.horizon_row();
    const int far_y0 = prm_.far_top;
    const int far_y1 = static_cast<int>(std::floor(hr)) - prm_.far_gap_px;
    const int fl_y0 = static_cast<int>(std::ceil(hr)) + (model_.mounted() ? prm_.floor_gap_mounted_px : prm_.floor_gap_px);
    const int fl_y1 = h_ - prm_.bottom_margin_px;
    far_y0_ = far_y0;
    far_y1_ = far_y1;
    floor_y0_ = fl_y0;
    floor_y1_ = fl_y1;
    const int x0 = prm_.side_margin_px, x1 = w_ - prm_.side_margin_px;
    far_first_ = 0;
    if (far_y1 - far_y0 >= prm_.far_cell_h) add_band(0, x0, x1, far_y0, far_y1, prm_.far_cell_w, prm_.far_cell_h, &far_cols_, &far_rows_);
    floor_first_ = cells_.size();
    if (fl_y1 - fl_y0 >= prm_.floor_cell_h) add_band(1, x0, x1, fl_y0, fl_y1, prm_.floor_cell_w, prm_.floor_cell_h, &floor_cols_, &floor_rows_);
  }

  void add_band(std::uint8_t band, int x0, int x1, int y0, int y1, int cw, int ch, int* cols, int* rows) {
    *cols = std::max(1, (x1 - x0) / cw);
    *rows = std::max(1, (y1 - y0) / ch);
    // The cells share the band's width and height evenly.
    for (int r = 0; r < *rows; ++r) {
      for (int c = 0; c < *cols; ++c) {
        Cell cell;
        cell.x0 = x0 + c * (x1 - x0) / *cols;
        cell.x1 = x0 + (c + 1) * (x1 - x0) / *cols;
        cell.y0 = y0 + r * (y1 - y0) / *rows;
        cell.y1 = y0 + (r + 1) * (y1 - y0) / *rows;
        cell.band = band;
        cells_.push_back(cell);
      }
    }
  }

  // The cell of a point, or -1 outside both bands.
  int cell_of(float x, float y) const {
    const int xi = static_cast<int>(std::floor(x)), yi = static_cast<int>(std::floor(y));
    const int x0 = prm_.side_margin_px, x1 = w_ - prm_.side_margin_px;
    if (xi < x0 || xi >= x1) return -1;
    if (far_cols_ > 0 && yi >= far_y0_ && yi < far_y1_) {
      const int c = std::min(far_cols_ - 1, (xi - x0) * far_cols_ / (x1 - x0));
      const int r = std::min(far_rows_ - 1, (yi - far_y0_) * far_rows_ / (far_y1_ - far_y0_));
      return r * far_cols_ + c;
    }
    if (floor_cols_ > 0 && yi >= floor_y0_ && yi < floor_y1_) {
      const int c = std::min(floor_cols_ - 1, (xi - x0) * floor_cols_ / (x1 - x0));
      const int r = std::min(floor_rows_ - 1, (yi - floor_y0_) * floor_rows_ / (floor_y1_ - floor_y0_));
      return static_cast<int>(floor_first_) + r * floor_cols_ + c;
    }
    return -1;
  }

  // Tracks pts_ (in the frame before) into this frame and back; keeps the good ones in pts_ (now in this
  // frame's coordinates), fills the per-band counts and the fits.
  void follow(const std::vector<cv::Mat>& prev, const std::vector<cv::Mat>& cur, TrackerOut* out) {
    const std::size_t n = pts_.size();
    nxt_.resize(n);
    back_.resize(n);
    st_.resize(n);
    st2_.resize(n);
    err_.resize(n);

    std::int64_t t = now();
    cv::calcOpticalFlowPyrLK(prev, cur, pts_, nxt_, st_, err_, win_, prm_.lk_levels);
    out->ns_lk_forward = now() - t;
    t = now();
    cv::calcOpticalFlowPyrLK(cur, prev, nxt_, back_, st2_, err_, win_, prm_.lk_levels);
    out->ns_lk_back = now() - t;

    t = now();
    const bool mounted = model_.mounted();
    std::fill(occupied_.begin(), occupied_.end(), std::uint8_t{0});
    int n_far = 0, n_fpx = 0, n_shift_far = 0, n_shift_floor = 0;
    std::size_t keep = 0;
    // pts_ is rewritten in place with this frame's positions, so the earlier positions needed for the
    // fits go into pairs_ and far_d_ first.
    for (std::size_t i = 0; i < n; ++i) {
      const cv::Point2f p = pts_[i];
      const int band_prev = band_of(p.y);
      BandCounts& bc = band_prev == 0 ? out->far : out->floor;
      ++bc.points;
      if (st_[i] == 0) continue;
      ++bc.tracked;
      if (st2_[i] == 0) continue;
      const cv::Point2f q = nxt_[i];
      const float fx = back_[i].x - p.x, fy = back_[i].y - p.y;
      if (fx * fx + fy * fy > static_cast<float>(prm_.fb_px * prm_.fb_px)) continue;
      const int cell = cell_of(q.x, q.y);
      if (cell < 0) continue;
      const int band_cur = cells_[static_cast<std::size_t>(cell)].band;
      if (band_cur != band_prev) continue;
      if (occupied_[static_cast<std::size_t>(cell)] != 0) continue;  // one point a cell: the spacing stays
      occupied_[static_cast<std::size_t>(cell)] = 1;
      ++bc.kept;
      const float dx = q.x - p.x, dy = q.y - p.y;
      const float shift = std::sqrt(dx * dx + dy * dy);
      if (band_prev == 0) shift_far_[static_cast<std::size_t>(n_shift_far++)] = shift;
      else shift_floor_[static_cast<std::size_t>(n_shift_floor++)] = shift;
      if (band_prev == 0) {
        far_px_[static_cast<std::size_t>(n_far)] = PxPair{p.x, p.y, q.x, q.y};
        far_dy_[static_cast<std::size_t>(n_far)] = q.y - p.y;
        far_d_[static_cast<std::size_t>(n_far++)] = static_cast<float>(
            mounted ? model_.turn_from_shift(pose_cur_, p.x, p.y, q.x, q.y) : model_.turn_from_shift(p.x, q.x));
      } else {
        fpx_[static_cast<std::size_t>(n_fpx++)] = PxPair{p.x, p.y, q.x, q.y};
      }
      pts_[keep++] = q;
    }
    pts_.resize(keep);

    out->kept_total = out->far.kept + out->floor.kept;
    // "No motion": every band that has tracks shows a median shift under still_px (the floor moves with
    // the rover's travel and the far field with its turn, so a still rover needs both still; the larger
    // of the two medians is reported).
    {
      constexpr int kMinBand = 5;
      const double med_far = n_shift_far >= kMinBand ? static_cast<double>(median_inplace(shift_far_.data(), n_shift_far)) : 0.0;
      const double med_floor = n_shift_floor >= kMinBand ? static_cast<double>(median_inplace(shift_floor_.data(), n_shift_floor)) : 0.0;
      out->median_shift_px = std::max(med_far, med_floor);
      out->no_motion = out->kept_total >= prm_.min_kept && (n_shift_far >= kMinBand || n_shift_floor >= kMinBand) &&
                       out->median_shift_px < prm_.still_px;
    }
    const bool far_dy_ok = n_far >= prm_.min_far_points;
    const float far_dy = far_dy_ok ? median_inplace(far_dy_.data(), n_far) : 0.0f;
    float far_pitch = far_dy;
    if (far_dy_ok && mounted && prm_.far_pitch_parallax) {
      double shift = 0;
      if (far_pitch_without_parallax(n_far, &shift)) far_pitch = static_cast<float>(shift);
    }
    if (n_far >= prm_.min_far_points) {
      const float med = median_inplace(far_d_.data(), n_far);
      for (int i = 0; i < n_far; ++i) far_d_[static_cast<std::size_t>(i)] = std::fabs(far_d_[static_cast<std::size_t>(i)] - med);
      out->far_valid = true;
      out->far_turn_rad = static_cast<double>(med);
      out->far_spread_rad = 1.4826 * static_cast<double>(median_inplace(far_d_.data(), n_far));
    }
    // The mounted camera (slam_cam_mount = pan) too: its gyro rates are turned into the camera's frame at the pan (fit_floor). Without that
    // turn, the gyro's x and y taken as the camera's pitch and roll at every pan, the stall clip's STUCK came at 2.6 s, not 1.67 s
    // (docs/2026-12-07-floor-tracking-carpet.md, "The measured camera"; docs/2026-12-09-measured-camera-adopted.md).
    if (rot_ != nullptr && prm_.derotate) {
      // The fit waits for the gyro to cover the rows' exposure (Core calls finish_fit): the pairs are kept in a slot.
      Slot& s = slots_[static_cast<std::size_t>(ticket_ % slots_.size())];
      s.ticket = ++ticket_;
      s.n = n_fpx;
      std::copy(fpx_.begin(), fpx_.begin() + n_fpx, s.pairs.begin());
      s.t_prev = t_prev_;
      s.t_cur = t_cur_;
      s.far_ok = far_dy_ok;
      s.far_dy = far_dy;
      s.far_pitch = far_pitch;
      s.pose_prev = pose_prev_;
      s.pose_cur = pose_cur_;
      s.cam_in_body = cam_in_body_;
      out->fit_pending = true;
      out->fit_ticket = s.ticket;
      out->fit_ahead_ns = static_cast<std::int64_t>((prm_.shutter_t0_ms + prm_.readout_ms + 2.0) * 1e6);
    } else {
      fit_floor(fpx_.data(), n_fpx, t_prev_, t_cur_, pose_prev_, pose_cur_, cam_in_body_, far_dy_ok, far_dy, far_pitch, false, out);
    }
    out->ns_fits = now() - t;
  }

  // The far field's pitch as a vertical shift (pixels at the image's centre, content down) with the body's travel taken out (FrontEndParams::
  // far_pitch_parallax): each far point's shift less a rotation's (pitch and turn, the small-angle image motion fit_floor takes out) must point
  // away from (or towards) the vanishing point of the body's forward direction, whatever the point's depth: (dx - rx) Y = (dy - ry) X, X and Y
  // the point's place from that vanishing point. Linear in the pitch and the turn; least squares with Huber weights over a few rounds, the
  // residuals as distances across the line to the vanishing point. False (the median is kept) when the head points too far from the travel or
  // the points do not tell a pitch from the travel (all of them in one column with the vanishing point).
  bool far_pitch_without_parallax(int n, double* shift_px) const {
    const double a = cam_.mount.gain * pan_last_;
    const double d0 = std::cos(a), d1 = -std::sin(a);  // the body's forward direction in the head's frame (pose_at: the head frame is the body's turned by a)
    double c[3];
    for (int k = 0; k < 3; ++k) c[k] = pose_cur_.r.m[0][k] * d0 + pose_cur_.r.m[1][k] * d1;  // in the camera's axes: along the optical axis, left, up
    if (c[0] < 0.2) return false;
    const double f = model_.focal(), cx = model_.cx(), cy = model_.cy();
    const double uf = cx - f * c[1] / c[0], vf = cy - f * c[2] / c[0];
    double w[kMaxFar], r[kMaxFar], aa[kMaxFar], bb[kMaxFar], zz[kMaxFar];
    const int m = std::min(n, kMaxFar);
    int used = 0;
    for (int i = 0; i < m; ++i) {
      const PxPair& pr = far_px_[static_cast<std::size_t>(i)];
      const double x = static_cast<double>(pr.px), y = static_cast<double>(pr.py);
      const double dx = static_cast<double>(pr.qx) - x, dy = static_cast<double>(pr.qy) - y;
      const double xn = (x - cx) / f, yn = (y - cy) / f;
      const double bx = x - uf, by = y - vf;
      const double len = std::sqrt(bx * bx + by * by);
      if (len < 4.0) continue;  // at the vanishing point a point says nothing of the direction
      zz[used] = (dx * by - dy * bx) / len;
      aa[used] = f * (xn * yn * by - (1.0 + yn * yn) * bx) / len;  // the pitch's coefficient
      bb[used] = f * ((1.0 + xn * xn) * by - xn * yn * bx) / len;  // the turn's
      w[used] = 1.0;
      ++used;
    }
    if (used < prm_.min_far_points) return false;
    double pitch = 0, turn = 0;
    for (int round = 0; round < 4; ++round) {
      double saa = 0, sab = 0, sbb = 0, sza = 0, szb = 0;
      for (int i = 0; i < used; ++i) {
        saa += w[i] * aa[i] * aa[i];
        sab += w[i] * aa[i] * bb[i];
        sbb += w[i] * bb[i] * bb[i];
        sza += w[i] * zz[i] * aa[i];
        szb += w[i] * zz[i] * bb[i];
      }
      const double det = saa * sbb - sab * sab;
      if (!(det > 1e-9 * (saa * sbb + 1e-12)) || saa < 1e-9) return false;
      pitch = (sza * sbb - szb * sab) / det;
      turn = (szb * saa - sza * sab) / det;
      // Huber weights from the residuals' spread (1.4826 x their median absolute value, not under 0.05 px)
      for (int i = 0; i < used; ++i) r[i] = std::fabs(zz[i] - aa[i] * pitch - bb[i] * turn);
      double tmp[kMaxFar];
      std::copy(r, r + used, tmp);
      std::nth_element(tmp, tmp + used / 2, tmp + used);
      const double k = 1.345 * std::max(0.05, 1.4826 * tmp[used / 2]);
      for (int i = 0; i < used; ++i) w[i] = r[i] <= k ? 1.0 : k / r[i];
    }
    *shift_px = f * pitch;
    return std::isfinite(*shift_px);
  }

  // The time after the frame's stamp that a row is exposed.
  std::int64_t row_offset_ns(double y) const {
    return static_cast<std::int64_t>((prm_.shutter_t0_ms + prm_.readout_ms * y / static_cast<double>(h_)) * 1e6);
  }

  // The gyro's rotation (about the IMU's x, y, z) as the camera's own small rotation, in its forward frame (x along the optical axis, y to the
  // image's left, z to its top), for the mounted camera: the body's pitch and roll only (the turn about the vertical is the fit's), the IMU's
  // axes being the body's as the level model reads them (x: nose up = the content down, y: about the axis ahead), turned into the camera's frame at
  // its pan (R^T, R the camera's forward frame to the body frame). With a level mount at pan 0 it is (roll, -pitch, 0): the level model's.
  void camera_rate(const Mat3& r, const double w[3], double oc[3]) const {
    const double bx = prm_.roll_sign * w[1], by = -prm_.pitch_scale * w[0];
    for (int k = 0; k < 3; ++k) oc[k] = r.m[0][k] * bx + r.m[1][k] * by;
  }

  // The floor pairs (pixels) to the rigid fit: through the camera model to metres, with the head's pitch and roll taken out first
  // when `use_rot` (the gyro between the two exposures of each point, or the far field's shift: see FrontEndParams).
  void fit_floor(const PxPair* v, int n, std::int64_t t_prev, std::int64_t t_cur, const CameraModel::Pose& pose_prev,
                 const CameraModel::Pose& pose_cur, const Mat3& cam_in_body, bool far_ok, float far_dy, float far_pitch, bool use_rot, TrackerOut* out) {
    const bool mounted = model_.mounted();
    const double f = model_.focal(), cx = model_.cx(), cy = model_.cy();
    // The image's vertical shift (pixels, content down) the gyro's rotation w makes at the image's centre column: the camera's pitch.
    auto pitch_px = [&](const double w[3]) {
      if (!mounted) return f * prm_.pitch_scale * w[0];
      double oc[3];
      camera_rate(cam_in_body, w, oc);
      return -f * oc[1];
    };
    int src = 0;
    std::int64_t shift_ns = 0;  // the gyro window's shift for this frame (src == 1)
    double pitch_far = 0;       // used when src == 2
    if (use_rot) {
      const double y_far = 0.5 * static_cast<double>(far_y0_ + far_y1_), y_fl = 0.5 * static_cast<double>(floor_y0_ + floor_y1_);
      const double y_chk = far_ok ? y_far : y_fl;
      double w[3];
      const std::int64_t off = row_offset_ns(y_chk);
      bool gyro_ok = rot_->rotation_between(t_prev + off, t_cur + off, w);
      double best = gyro_ok ? std::fabs(pitch_px(w) - static_cast<double>(far_dy)) : 1e9;
      // The clocks of the camera and the gyro differ by a few ms from frame to frame, and the head's pitch moves 10 to 30 degrees a
      // second: a shift of the gyro's window by up to search_ms that brings its pitch to the far field's is kept for the frame's rows.
      if (far_ok && gyro_ok && prm_.shutter_search_ms > 0) {
        const int steps = prm_.shutter_search_step_ms > 0 ? static_cast<int>(prm_.shutter_search_ms / prm_.shutter_search_step_ms + 1e-9) : 0;
        for (int k = -steps; k <= steps; ++k) {
          const double tau = k * prm_.shutter_search_step_ms;
          const std::int64_t d = static_cast<std::int64_t>(tau * 1e6);
          double w2[3];
          if (!rot_->rotation_between(t_prev + off + d, t_cur + off + d, w2)) continue;
          const double e = std::fabs(pitch_px(w2) - static_cast<double>(far_dy)) + 0.02 * std::fabs(tau);  // a small pull to no shift
          if (e < best - 1e-9) {
            best = e;
            shift_ns = d;
          }
        }
      }
      if (gyro_ok && (!far_ok || best <= prm_.far_check_px)) {
        src = 1;
      } else if (far_ok) {
        src = 2;
        pitch_far = static_cast<double>(far_pitch) / f;  // the far field's own pitch: its median shift less the travel's parallax
      }
    }
    int n_pairs = 0;
    double sum_pitch = 0, sum_roll = 0;
    for (int i = 0; i < n; ++i) {
      const PxPair& pr = v[i];
      double qx = pr.qx, qy = pr.qy;
      if (src != 0) {
        double pitch = pitch_far, roll = 0, yaw = 0;  // the camera's: content down, right side down, content right
        bool have = true;
        if (src == 1) {
          double w[3];
          have = rot_->rotation_between(t_prev + shift_ns + row_offset_ns(pr.py), t_cur + shift_ns + row_offset_ns(pr.qy), w);
          if (mounted) {
            double oc[3];
            camera_rate(cam_in_body, w, oc);
            roll = oc[0];
            pitch = -oc[1];
            yaw = oc[2];
          } else {
            pitch = prm_.pitch_scale * w[0];
            roll = prm_.roll_sign * w[1];
          }
        }
        if (have) {  // the image motion a rotation makes at q (small angles): pitch moves the content down, roll turns it about the axis,
                     // and (the mounted camera away from pan 0) the body's pitch and roll seen as the camera's turn move it sideways
          const double xn = (qx - cx) / f, yn = (qy - cy) / f;
          qx -= f * (roll * yn + pitch * xn * yn + yaw * (1.0 + xn * xn));
          qy -= f * (pitch * (1.0 + yn * yn) - roll * xn + yaw * xn * yn);
          sum_pitch += pitch;
          sum_roll += roll;
        }
      }
      double ax, ay, bx, by;  // now (q), before (p)
      const bool ok = mounted ? (model_.pixel_to_floor(pose_cur, qx, qy, &ax, &ay, prm_.floor_max_range_m) &&
                                 model_.pixel_to_floor(pose_prev, static_cast<double>(pr.px), static_cast<double>(pr.py), &bx, &by, prm_.floor_max_range_m))
                              : (model_.pixel_to_floor(qx, qy, &ax, &ay, prm_.floor_max_range_m) &&
                                 model_.pixel_to_floor(static_cast<double>(pr.px), static_cast<double>(pr.py), &bx, &by, prm_.floor_max_range_m));
      if (!ok) continue;
      FloorPair& fp = pairs_[static_cast<std::size_t>(n_pairs++)];
      fp.ax = static_cast<float>(ax);
      fp.ay = static_cast<float>(ay);
      fp.bx = static_cast<float>(bx);
      fp.by = static_cast<float>(by);
      fp.tol = static_cast<float>(prm_.ransac_tol_px * (mounted ? model_.metres_per_pixel(pose_prev, bx, by) : model_.metres_per_pixel(bx)));
    }
    out->rot_source = src;
    if (src != 0 && n > 0) {
      out->rot_pitch_rad = sum_pitch / n;
      out->rot_roll_rad = sum_roll / n;
    }
    out->floor_pairs = n_pairs;
    RigidFitParams fp;
    fp.tol_px = prm_.ransac_tol_px;
    const RigidFit fit = ransac_.fit(pairs_.data(), n_pairs, seed_++, fp);
    if (fit.ok) {
      out->floor_valid = true;
      out->floor_fwd_m = fit.tx * cam_.floor_scale;
      out->floor_left_m = fit.ty * cam_.floor_scale;
      out->floor_turn_rad = fit.psi;
      out->floor_inliers = fit.inliers;
      out->floor_quality = fit.quality;
      out->floor_rms_px = fit.rms_px;
    }
  }

  int band_of(float y) const {
    const int yi = static_cast<int>(std::floor(y));
    return (far_cols_ > 0 && yi >= far_y0_ && yi < far_y1_) ? 0 : 1;
  }

  // A corner in every empty cell that has one.
  void top_up(const std::vector<cv::Mat>& cur, TrackerOut* out) {
    std::fill(occupied_.begin(), occupied_.end(), std::uint8_t{0});
    for (const cv::Point2f& p : pts_) {
      const int c = cell_of(p.x, p.y);
      if (c >= 0) occupied_[static_cast<std::size_t>(c)] = 1;
    }
    const cv::Mat& d = cur[1];  // CV_16SC2: Scharr dx, dy of the image (a region of the padded buffer)
    if (d.empty() || d.type() != CV_16SC2 || d.rows < h_ || d.cols < w_) return;
    const float thresh_far = static_cast<float>(prm_.corner_min_eig) * 9.0f * 1024.0f;  // 3 x 3 sums, derivative scaled by 32
    const double floor_eig = prm_.floor_corner_min_eig > 0.0 ? prm_.floor_corner_min_eig : (model_.mounted() ? prm_.floor_corner_min_eig_mounted : prm_.corner_min_eig);
    const float thresh_floor = static_cast<float>(floor_eig) * 9.0f * 1024.0f;
    for (std::size_t ci = 0; ci < cells_.size(); ++ci) {
      if (occupied_[ci] != 0) continue;
      const Cell& c = cells_[ci];
      float best = c.band == 1 ? thresh_floor : thresh_far;
      int bx = -1, by = -1;
      const int xa = std::max(c.x0 + 2, 1), xb = std::min(c.x1 - 2, w_ - 1);
      const int ya = std::max(c.y0 + 2, 1), yb = std::min(c.y1 - 2, h_ - 1);
      for (int y = ya; y < yb; ++y) {
        for (int x = xa; x < xb; ++x) {
          std::int64_t sxx = 0, syy = 0, sxy = 0;
          for (int j = -1; j <= 1; ++j) {
            const cv::Vec2s* row = d.ptr<cv::Vec2s>(y + j);
            for (int i = -1; i <= 1; ++i) {
              const std::int64_t gx = row[x + i][0], gy = row[x + i][1];
              sxx += gx * gx;
              syy += gy * gy;
              sxy += gx * gy;
            }
          }
          const float a = static_cast<float>(sxx), b = static_cast<float>(sxy), cc = static_cast<float>(syy);
          const float lam = 0.5f * (a + cc - std::sqrt((a - cc) * (a - cc) + 4.0f * b * b));
          if (lam > best) {
            best = lam;
            bx = x;
            by = y;
          }
        }
      }
      if (bx >= 0 && pts_.size() < pts_.capacity()) {
        pts_.emplace_back(static_cast<float>(bx), static_cast<float>(by));
        if (c.band == 0) ++out->far.fresh;
        else ++out->floor.fresh;
      }
    }
  }

  CameraConfig cam_;
  FrontEndParams prm_;
  CameraModel model_;
  CameraModel::Pose pose_cur_, pose_prev_;  // mounted camera only: the attitude at this frame's pan and the frame before's
  Mat3 cam_in_body_;                         // mounted camera only: this frame's camera forward frame to the body frame (the gyro's)
  double pan_last_ = 0;
  ClockFn clock_ = nullptr;
  int w_ = 0, h_ = 0;
  cv::Size win_;

  std::vector<Cell> cells_;
  int far_cols_ = 0, far_rows_ = 0, floor_cols_ = 0, floor_rows_ = 0;
  int far_y0_ = 0, far_y1_ = 0, floor_y0_ = 0, floor_y1_ = 0;
  std::size_t far_first_ = 0, floor_first_ = 0;
  std::vector<std::uint8_t> occupied_;

  std::vector<cv::Mat> pyr_[2];
  int cur_ = 0;
  bool have_prev_ = false;
  std::vector<cv::Point2f> pts_, nxt_, back_;
  std::vector<std::uint8_t> st_, st2_;
  std::vector<float> err_;
  std::vector<float> far_d_, shift_far_, shift_floor_;
  std::vector<FloorPair> pairs_;
  std::vector<float> far_dy_;
  std::vector<PxPair> far_px_;  // the far points' pairs (far_pitch_without_parallax)
  static constexpr int kMaxFar = 128;  // the far points that fit uses, at most (the band has 48 to 60 cells at 324 x 243)
  std::vector<PxPair> fpx_;
  std::vector<Slot> slots_;
  std::uint64_t ticket_ = 0;
  std::int64_t t_prev_ = 0, t_cur_ = 0;
  const RotationSource* rot_ = nullptr;
  RigidRansac ransac_;
  std::uint32_t seed_ = 1;
  std::vector<unsigned char> blank_;
  std::uint64_t reinits_ = 0;
};

}  // namespace slam
}  // namespace rover

#endif  // ROVER_SLAM_FRONT_END_HPP
