// pi/slam/gyro_despike.hpp: a gyro sample that no body could have produced is dropped before anything integrates it.
//
// The IMU's bus flips bits (pi/imu/bno08x.hpp, "BUS CORRUPTION"); the reader's plausible() drops what is outside the sensor's range, but a flip
// in a high bit of a rate that lands inside +-2000 deg/s passes it: on 2026-12-09 two samples of 82,000 read -1872 deg/s (bit 14 of the raw
// integer) and -506 deg/s (bit 12) in the middle of a pivot at -40 deg/s, and each was integrated as if the body had turned at that rate for 10 ms:
// -18.3 and -4.6 degrees, 22.9 degrees of heading in one Explore (docs/2026-12-09-heading-drift-source.md). Over all four runs of that day (81,350
// samples) the largest change of the yaw rate between two consecutive samples that was not one of those was 17 deg/s (99.99th percentile 14).
//
// A sample is dropped when any axis differs from the last one kept by more than 1.2 rad/s (69 deg/s) plus 50 rad/s^2 over the time between them
// (the rover's own angular acceleration is under 30 rad/s^2: the 17 deg/s a sample at 10 ms is 30). Three samples dropped in a row mean the rate
// has really changed: the next one is kept (a step the body made is lost for 30 ms, not for good), and a restart of the hub or a stretch of more
// than 0.1 s without a sample starts over. A flip in a low bit (under about 70 deg/s, under 0.7 degrees a sample) is not caught.
#ifndef ROVER_SLAM_GYRO_DESPIKE_HPP
#define ROVER_SLAM_GYRO_DESPIKE_HPP

#include <cmath>
#include <cstdint>

namespace rover {
namespace slam {

class GyroDespike {
 public:
  // False when the sample is to be dropped.
  bool accept(std::int64_t t_ns, double wx, double wy, double wz) {
    const double w[3] = {wx, wy, wz};
    if (!std::isfinite(wx) || !std::isfinite(wy) || !std::isfinite(wz)) {
      ++dropped_;
      return false;
    }
    if (have_) {
      const double dt = static_cast<double>(t_ns - t_last_) * 1e-9;
      if (dt <= 0.1) {
        const double lim = kStep + kAccel * (dt > 0.0 ? dt : 0.0);
        bool spike = false;
        for (int k = 0; k < 3; ++k) spike = spike || std::fabs(w[k] - last_[k]) > lim;
        if (spike && run_ < kMaxRun) {
          ++run_;
          ++dropped_;
          return false;
        }
      }
    }
    for (int k = 0; k < 3; ++k) last_[k] = w[k];
    t_last_ = t_ns;
    have_ = true;
    run_ = 0;
    return true;
  }

  // The hub started over: its next sample is believed.
  void restart() {
    have_ = false;
    run_ = 0;
  }

  std::uint64_t dropped() const { return dropped_; }

 private:
  static constexpr double kStep = 1.2;    // rad/s: the change allowed between two samples, whatever the time between them
  static constexpr double kAccel = 50.0;  // rad/s^2: and this much more for every second between them
  static constexpr int kMaxRun = 3;       // dropped in a row before the change is believed

  double last_[3] = {0, 0, 0};
  std::int64_t t_last_ = 0;
  bool have_ = false;
  int run_ = 0;
  std::uint64_t dropped_ = 0;
};

}  // namespace slam
}  // namespace rover

#endif  // ROVER_SLAM_GYRO_DESPIKE_HPP
