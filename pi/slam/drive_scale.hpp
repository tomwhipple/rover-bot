// pi/slam/drive_scale.hpp: how far the camera says the rover has gone in THIS drive, from the camera alone, and how good that is
// (rover-bot#46, docs/2026-12-12-drive-scale.md).
//
// WHY. The wheel model's gains and deadband are learned, and they move with the floor and with the pivots before a drive; a drive's length is then set by
// where they were (a scale of 0.82 to 0.95 of the truth in the twin, +-0.1 from drive to drive). The floor fit is a measure of the drive's own speed that
// does not depend on them, but it fails on a third to two thirds of the frames of a real drive (3 to 30 inliers of 40) and the filter's gate for a forward
// measurement (20 inliers, quality 0.5, residual 0.45 px) lets through only a few of the rest, so most of a drive was the wheel model's.
//
// WHAT. One drive's robust forward speed: the median of the last `ring` speeds of the frames whose fit passes a weak gate (12 inliers, quality 0.3,
// residual 0.7 px, sideways motion small against the forward one), a speed too far from the median of the others (a Hampel test) left out. Its quality
// figure is the median's relative standard error (1.4826 x MAD / sqrt(n) over the median) and the share of the ring that is filled, and it is `good`
// when n >= min_frames and the relative error is at most max_rel_se; below that the filter keeps to the wheel model (nothing is said). A drive is
// the wheels driven and not turning: the ring is emptied when the wheels have been still for idle_s or a pivot begins.
//
// THE FILTER uses it (odometry.hpp, OdomConfig::drive_scale) as one more forward-displacement measurement, speed x dt with a standard deviation of at
// least sigma_rel of itself, on the frames of a good drive on which the regular floor forward measurement was NOT applied (the fit failed or was
// refused): the drive's length is then the camera's, the wheel model's only where the camera has said nothing, and the gains learn from it as from any
// forward measurement (their rules, odometry.hpp: a steady straight drive).
//
// COST. O(ring) per frame: a copy of at most 16 numbers and an insertion sort, three times. No allocation, no trigonometry.
#ifndef ROVER_SLAM_DRIVE_SCALE_HPP
#define ROVER_SLAM_DRIVE_SCALE_HPP

#include <algorithm>
#include <array>
#include <cmath>

namespace rover {
namespace slam {

struct DriveScaleConfig {
  bool enabled = false;
  int min_inliers = 12;
  double min_quality = 0.3;
  double max_rms_px = 0.7;
  double max_left_rel = 0.7;   // the fit's sideways motion over its forward one: a fit that says the rover went sideways is not a straight drive's
  int ring = 12;               // speeds kept (at most DriveScale::kMaxRing)
  int min_frames = 6;          // accepted speeds before the drive's speed is believed
  double hampel = 3.0;         // a speed this many robust sd (or a quarter of the median, or 1 cm/s) from the median is not a measurement
  double max_rel_se = 0.30;    // the median's relative standard error above which the drive says nothing
  double sigma_rel = 0.25;     // the least relative standard deviation the filter is told for one frame (the ring's frames are not independent)
  double min_speed = 0.03;     // m/s: a median under it is not a drive's speed (the breakaway, a stop)
  double idle_s = 0.4;         // the wheels still this long ends the drive
};

class DriveScale {
 public:
  static constexpr int kMaxRing = 16;

  void reset() {
    n_ = 0;
    head_ = 0;
    median_ = 0;
    sd_robust_ = 0;
    rel_se_ = 1e9;
    idle_s_ = 0;
    rejected_ = 0;
  }

  // One frame. `driven`: the wheels are driven and the body is not turning (a straight drive's frame); `pivot`: a pivot (ends the drive); dt the frame's
  // interval; the fit's numbers as the front end made them with the lever arm of the pan already taken out of the forward metres (speed = metres / dt).
  void frame(const DriveScaleConfig& c, bool driven, bool pivot, double dt, bool fit_valid, int inliers, double quality, double rms_px, double fwd_m,
             double left_m) {
    if (pivot) {
      reset();
      return;
    }
    if (!driven) {
      idle_s_ += dt;
      if (idle_s_ >= c.idle_s - 1e-9) reset();
      return;
    }
    idle_s_ = 0;
    if (!fit_valid || dt <= 0 || inliers < c.min_inliers || quality < c.min_quality || rms_px > c.max_rms_px) return;
    if (std::fabs(left_m) > c.max_left_rel * std::fabs(fwd_m) + 0.004) return;
    const double v = fwd_m / dt;
    if (n_ >= std::max(c.min_frames, 4)) {  // a Hampel test against the others (not before the spread is known: three equal speeds have none)
      const double m = median_, s = std::max({sd_robust_, 0.25 * std::fabs(m), 0.01});
      if (std::fabs(v - m) > c.hampel * s) {
        // A spike is one or two frames; four in a row are a new speed (the drive speeded up or slowed down, the breakaway is over): start the ring again from here.
        if (++rejected_ < kNewLevel) return;
        n_ = 0;
        head_ = 0;
      }
    }
    rejected_ = 0;
    const int ring = std::min(std::max(c.ring, 4), kMaxRing);
    if (n_ < ring) {
      v_[static_cast<std::size_t>((head_ + n_) % kMaxRing)] = v;
      ++n_;
    } else {
      v_[static_cast<std::size_t>(head_)] = v;
      head_ = (head_ + 1) % kMaxRing;
    }
    refresh();
  }

  // The drive's speed (m/s), or 0 before the ring has min_frames speeds.
  bool good(const DriveScaleConfig& c) const { return n_ >= c.min_frames && rel_se_ <= c.max_rel_se && median_ >= c.min_speed; }
  double speed() const { return median_; }
  int frames() const { return n_; }
  double rel_se() const { return n_ > 0 ? rel_se_ : 1.0; }
  // 0 to 1: how full the ring is, times how far under the limit the relative error is.
  double quality(const DriveScaleConfig& c) const {
    if (n_ == 0 || median_ < c.min_speed) return 0.0;
    const double fill = std::min(1.0, static_cast<double>(n_) / static_cast<double>(std::max(c.ring, 1)));
    return fill * std::max(0.0, 1.0 - rel_se_ / c.max_rel_se);
  }
  // The standard deviation the filter is told for one frame's speed.
  double sigma(const DriveScaleConfig& c) const { return std::max(rel_se_, c.sigma_rel) * median_; }

 private:
  void refresh() {
    std::array<double, kMaxRing> a{};
    for (int i = 0; i < n_; ++i) a[static_cast<std::size_t>(i)] = v_[static_cast<std::size_t>((head_ + i) % kMaxRing)];
    median_ = med(a.data(), n_);
    std::array<double, kMaxRing> d{};
    for (int i = 0; i < n_; ++i) d[static_cast<std::size_t>(i)] = std::fabs(a[static_cast<std::size_t>(i)] - median_);
    sd_robust_ = 1.4826 * med(d.data(), n_);
    rel_se_ = std::fabs(median_) > 1e-6 ? sd_robust_ / std::sqrt(static_cast<double>(n_)) / std::fabs(median_) : 1e9;
  }
  static double med(double* a, int n) {
    for (int i = 1; i < n; ++i) {  // insertion sort: n <= 16
      const double x = a[i];
      int j = i - 1;
      while (j >= 0 && a[j] > x) {
        a[j + 1] = a[j];
        --j;
      }
      a[j + 1] = x;
    }
    return n % 2 == 1 ? a[n / 2] : 0.5 * (a[n / 2 - 1] + a[n / 2]);
  }

  static constexpr int kNewLevel = 4;  // rejected speeds in a row that make a new level
  std::array<double, kMaxRing> v_{};
  int n_ = 0, head_ = 0, rejected_ = 0;
  double median_ = 0, sd_robust_ = 0, rel_se_ = 1e9, idle_s_ = 0;
};

}  // namespace slam
}  // namespace rover

#endif  // ROVER_SLAM_DRIVE_SCALE_HPP
