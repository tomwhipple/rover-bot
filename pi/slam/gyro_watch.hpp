// pi/slam/gyro_watch.hpp: how much of the time the wheels are driven the gyro is away (rover-bot#43, #46;
// docs/2026-12-07-explorer-gyro-dropouts.md).
//
// The real hub (a BNO085) restarts under motor power: in the five real floor recordings 52 gaps over 0.2 s in 15 minutes, none at rest
// (0 in 360 s) and about one a second from PWM 70 up, the gyro away for about half of the time the wheels were driven. So "away" is only
// counted while the wheels are driven (or asked to be): at rest the hub is fine and says nothing about the next drive.
//
// PLAIN LOGIC: no clock, no allocation. update() takes the seconds since the last call, whether the wheels are driven (or asked to be) and
// whether the gyro is there; the two sums decay with time constant window_s, so the share is over about the last window_s of driving.
#ifndef ROVER_SLAM_GYRO_WATCH_HPP
#define ROVER_SLAM_GYRO_WATCH_HPP

#include <algorithm>
#include <cmath>

namespace rover {
namespace slam {

class GyroWatch {
 public:
  explicit GyroWatch(double window_s = 30.0) : window_s_(std::max(window_s, 1.0)) {}

  void update(double dt_s, bool driven, bool gyro_ok) {
    if (gyro_ok) ever_ok_ = true;
    dt_s = std::min(std::max(dt_s, 0.0), 0.25);
    const double decay = std::exp(-dt_s / window_s_);
    driven_ = driven_ * decay + (driven ? dt_s : 0.0);
    away_ = away_ * decay + (driven && !gyro_ok ? dt_s : 0.0);
  }

  // Seconds of driving in the window (the decaying sum: a steady drive reads window_s).
  double driven_s() const { return driven_; }
  // The share of that driving the gyro was away, 0..1 (0 before there was any driving).
  double away_share() const { return driven_ > 1e-6 ? away_ / driven_ : 0.0; }
  // The share, once at least min_driven_s of driving has been seen; else 0 (nothing to judge by).
  // A gyro that was never there (no IMU: the filter runs without one, as it always could) is not "away": 0 until it has been seen once.
  double away_share_if(double min_driven_s) const { return ever_ok_ && driven_ >= min_driven_s ? away_share() : 0.0; }
  // Whether a pose frame has ever had the gyro.
  bool ever_ok() const { return ever_ok_; }
  // Carried in: the gyro was seen before this watch began (the service's earlier runs, rover-bot#240).
  void mark_seen() { ever_ok_ = true; }

 private:
  bool ever_ok_ = false;
  double window_s_;
  double driven_ = 0, away_ = 0;
};

}  // namespace slam
}  // namespace rover

#endif  // ROVER_SLAM_GYRO_WATCH_HPP
