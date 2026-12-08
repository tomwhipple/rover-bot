// pi/slam/camera_stop.hpp: the stop rule for a rover with no range sensor but the camera (slam_range_sensor = none; rover-bot#123,
// docs/2026-12-07-camera-range.md). Pure functions of the numbers below and of what the camera said (camera_range.hpp): no clock, no
// allocation. The explorer drives with them and the tests (the twin's, the real clips') ask them the same questions.
//
// WHY THESE NUMBERS. The lens sees nothing nearer than 0.55 m (the blind strip); the foot of what is ahead is right to +-0.1 m inside
// 1 m and not beyond. So the stop is at 0.62 m (the strip's edge and a margin) PLUS the run-on: the rover goes on for about lead_s after
// the frame that should stop it (the layer's 10 frames a second, two frames in a row, the Intent period, the coast). The slow-down is
// earlier (0.90 m), still where the foot is good. A foot beyond trust_m is a floor-colour guess and is not used. The speed cap is 0.10 m/s:
// the run-on is then 4 cm, a contact is gentle, and it is above the hit rule's hit_fast_mps (0.07) so that rule still works.
// Nothing nearer than the strip, and nothing the camera cannot see (a thin leg, a pale object on a pale carpet), is stopped by this:
// that is the backstops' (the hit rule, STUCK, off-limits, the run's limits).
#ifndef ROVER_SLAM_CAMERA_STOP_HPP
#define ROVER_SLAM_CAMERA_STOP_HPP

#include <algorithm>

#include "camera_range.hpp"

namespace rover {
namespace slam {

struct CameraStopConfig {
  double stop_m = 0.62;          // stop when the nearest foot ahead (from the lens) is nearer than this plus the run-on
  double slow_m = 0.90;          // creep when it is nearer than this plus the run-on
  double trust_m = 1.0;          // a foot farther than this is not a range
  double cruise_cap_mps = 0.10;  // the fastest the rover drives on the camera alone
  double lead_s = 0.4;           // the run-on, in seconds of travel
  double blind_s = 0.8;          // no frame vouched for the way for this long (head centred): creep
  double blind_travel_m = 0.30;  // ... and a leg never goes farther than this since a frame last vouched for the way
  double fresh_s = 0.5;          // a frame older than this says nothing
};

inline double stop_range_m(const CameraStopConfig& c, double v) { return c.stop_m + c.lead_s * std::max(v, 0.0); }
inline double slow_range_m(const CameraStopConfig& c, double v) { return c.slow_m + c.lead_s * std::max(v, 0.0); }
inline double speed_cap(const CameraStopConfig& c, double cruise) { return std::min(cruise, c.cruise_cap_mps); }

// A foot the rule may act on: the camera answered, there is a foot in the corridor, and it is inside the range where feet are right.
inline bool foot_trusted(const CameraStopConfig& c, const CameraRangeIn& in) {
  return in.answered && in.foot && in.range_m <= c.trust_m;
}

}  // namespace slam
}  // namespace rover

#endif  // ROVER_SLAM_CAMERA_STOP_HPP
