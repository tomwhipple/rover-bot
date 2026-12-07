// pi/slam/attitude.hpp: the body's pitch and roll from the IMU's accelerometer (rover-bot#45, #39), for the
// keyframes: a station is at rest, so the accelerometer reads gravity and nothing else.
//
// AXES. The BNO085's z is up (the gyro's yaw is used that way, and agrees with the odometry: +0.93 correlation on
// floor-05); x is taken to point ahead and y to the left, which the recordings cannot confirm (the drives are too gentle
// to show a forward acceleration), so the pitch and roll signs below hold only if the board is mounted so, and the mount
// calibration (mount_calibration.hpp) absorbs a constant offset but not a wrong sign. Written down, not assumed silently.
//   pitch_down  positive when the nose is lower than the tail:   -atan2(ax, hypot(ay, az))
//   roll_right  positive when the right side is lower:            atan2(ay, az)
// The accelerometer's step is 1/256 g (0.22 degrees of pitch), so a single reading is quantised; the median of the
// samples round a keyframe's time is used, and refused when the board was shaken (motors) or the vector is not
// gravity.
//
// No allocation after construction (a fixed ring); not thread safe: one owner (the core's thread), and a reader
// that runs on the same thread (the station worker reads after the core stopped feeding it, or uses a copy).
#ifndef ROVER_SLAM_ATTITUDE_HPP
#define ROVER_SLAM_ATTITUDE_HPP

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>

namespace rover {
namespace slam {

struct Attitude {
  bool valid = false;
  double pitch_down_rad = 0;  // positive: nose down
  double roll_right_rad = 0;  // positive: right side down
  int n = 0;                  // samples used
  double spread_rad = 0;      // the larger of the two angles' spread (p84 - p16 over 2)
};

class AttitudeTrack {
 public:
  static constexpr std::size_t kRing = 4096;  // 41 s at the accelerometer's 100 Hz

  void add_accel(std::int64_t t_ns, double ax, double ay, double az) {
    Pt& p = ring_[head_ % kRing];
    p.t_ns = t_ns;
    p.ax = static_cast<float>(ax);
    p.ay = static_cast<float>(ay);
    p.az = static_cast<float>(az);
    ++head_;
  }

  std::size_t count() const { return head_; }

  // The attitude at time t_ns from the samples within +-half_window_ns. Valid when there are at least min_n samples,
  // their vector's length is within 0.6 m/s^2 of g, and the angles' spread is under max_spread_rad (0.8 degrees).
  Attitude at(std::int64_t t_ns, std::int64_t half_window_ns = 300000000LL, int min_n = 12, double max_spread_rad = 0.014) const {
    Attitude out;
    std::array<double, 256> pa, ra;  // at most 256 samples a window (a 0.6 s window at 100 Hz is 60)
    int n = 0;
    const std::size_t have = std::min<std::size_t>(head_, kRing);
    for (std::size_t k = 0; k < have && n < 256; ++k) {
      const Pt& p = ring_[(head_ - 1 - k) % kRing];
      if (p.t_ns < t_ns - half_window_ns) break;  // the ring is in time order, newest first
      if (p.t_ns > t_ns + half_window_ns) continue;
      const double ax = p.ax, ay = p.ay, az = p.az;
      const double norm = std::sqrt(ax * ax + ay * ay + az * az);
      if (std::fabs(norm - 9.80665) > 0.6) continue;
      pa[static_cast<std::size_t>(n)] = -std::atan2(ax, std::hypot(ay, az));
      ra[static_cast<std::size_t>(n)] = std::atan2(ay, az);
      ++n;
    }
    out.n = n;
    if (n < min_n) return out;
    const std::size_t un = static_cast<std::size_t>(n);
    std::sort(pa.begin(), pa.begin() + static_cast<long>(un));
    std::sort(ra.begin(), ra.begin() + static_cast<long>(un));
    out.pitch_down_rad = pa[un / 2];
    out.roll_right_rad = ra[un / 2];
    const double sp = 0.5 * (pa[un * 84 / 100] - pa[un * 16 / 100]);
    const double sr = 0.5 * (ra[un * 84 / 100] - ra[un * 16 / 100]);
    out.spread_rad = std::max(sp, sr);
    out.valid = out.spread_rad <= max_spread_rad;
    return out;
  }

 private:
  struct Pt {
    std::int64_t t_ns = 0;
    float ax = 0, ay = 0, az = 0;
  };
  std::array<Pt, kRing> ring_{};
  std::size_t head_ = 0;
};

}  // namespace slam
}  // namespace rover

#endif  // ROVER_SLAM_ATTITUDE_HPP
