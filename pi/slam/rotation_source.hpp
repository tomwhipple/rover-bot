// pi/slam/rotation_source.hpp: the camera's rotation between two times, as the gyro knows it (all three axes),
// for the front end's floor fit (rover-bot#42, docs/2026-12-07-floor-tracking-carpet.md). No OpenCV, no I/O,
// no allocation: an interface only (the implementation, GyroTrack3, is in body_inputs.hpp).
//
// The floor fit models the rover's motion over the floor (forward, sideways, turn). The head also pitches and
// rolls as the rover drives (0.6 degrees rms a frame on the carpet, 3 pixels of image motion), which the fit
// does not model and reads as forward motion of up to 50 mm a frame. The gyro measures it.
#ifndef ROVER_SLAM_ROTATION_SOURCE_HPP
#define ROVER_SLAM_ROTATION_SOURCE_HPP

#include <cstdint>

namespace rover {
namespace slam {

class RotationSource {
 public:
  virtual ~RotationSource() = default;
  // The rotation (radians about the IMU's x, y and z axes, as the sensor reports them) accumulated from t0_ns to t1_ns.
  // False when the gyro has no data for the whole stretch (a gap, a restart, or a time after its newest sample).
  virtual bool rotation_between(std::int64_t t0_ns, std::int64_t t1_ns, double out[3]) const = 0;
  // True when the gyro has a sample at or after t_ns (so that an answer for any time up to t_ns can be given).
  virtual bool covers(std::int64_t t_ns) const = 0;
  // True when the gyro has reported lately (a sample within the last 0.3 s before t_ns): false for a rover without one.
  virtual bool alive(std::int64_t t_ns) const = 0;
};

}  // namespace slam
}  // namespace rover

#endif  // ROVER_SLAM_ROTATION_SOURCE_HPP
