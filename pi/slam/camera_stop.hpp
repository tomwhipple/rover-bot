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

// THE SPEED IS THE ONE THE ROVER REALLY DRIVES (rover-bot#123, third part). The cap is a request: the breakaway controller drives at the larger of the
// speed asked and the floor learned for the carpet, and the real rover's sustained speed was 0.14 to 0.3 m/s (0.2 to 0.3 on the taped legs; it cannot
// creep slower than its breakaway allows, docs/2026-12-07-sonar-no-echo.md). So every distance below is for effective_speed(): the filter's speed, but
// never less than speed_floor_mps (0.20, the slowest sustained speed measured), and the run-on is lead_s = 0.5 s of that: 0.13 s for the second of the
// two frames in a row (7.5 followed frames a second), 0.04 s from exposure to answer, 0.05 s of Intent period and 0.28 s of wheel run-on (the
// x-leg1 stop came 6 cm after the reading that should stop it at 0.2 m/s). The camera vouches for a way only as far as it is trusted (trust_m, 1.0
// m): when the stop distance at the speed, plus the foot's +-err_m, would pass that, a clear picture does not vouch for the way (vouches()), so the
// explorer's rule that a leg never goes over blind_travel_m (0.30 m) without a vouching frame turns the drive into short legs (pulses) that
// re-look from where they stand, instead of trusting a foot beyond 1 m. The table: docs/2026-12-07-camera-range.md, "At the speed it really drives".
struct CameraStopConfig {
  double stop_m = 0.62;          // stop when the nearest foot ahead (from the lens) is nearer than this plus the run-on
  double slow_m = 0.90;          // creep when it is nearer than this plus the run-on
  double trust_m = 1.0;          // a foot farther than this is not a range
  double cruise_cap_mps = 0.10;  // the fastest the rover is ASKED to drive on the camera alone (a request: see above)
  double lead_s = 0.5;           // the run-on, in seconds of travel at the speed it really drives
  double speed_floor_mps = 0.20; // the slowest sustained speed the rover drives (the breakaway floor on the carpet)
  double frame_s = 0.133;        // between two followed frames (7.5 a second): the second of the two in a row comes this much later
  double speed_ceiling_mps = 0.80;  // the filter's speed is noisy (0.01 to 0.39 on a steady 0.2 m/s): a spike above this is not believed
  double err_m = 0.10;           // the foot's error inside trust_m
  double blind_s = 0.8;          // no frame vouched for the way for this long (head centred): creep
  double blind_travel_m = 0.30;  // ... and a leg never goes farther than this since a frame last vouched for the way
  double fresh_s = 0.5;          // a frame older than this says nothing
};

// The speed the distances are for: the filter's, not under the slowest the rover sustains and not above the ceiling.
inline double effective_speed(const CameraStopConfig& c, double v_filter) { return std::min(c.speed_ceiling_mps, std::max(v_filter, c.speed_floor_mps)); }
inline double stop_range_m(const CameraStopConfig& c, double v) { return c.stop_m + c.lead_s * std::max(v, 0.0); }
inline double slow_range_m(const CameraStopConfig& c, double v) { return c.slow_m + c.lead_s * std::max(v, 0.0); }
inline double speed_cap(const CameraStopConfig& c, double cruise) { return std::min(cruise, c.cruise_cap_mps); }

// How far the camera must see the way clear for a frame to vouch for it at speed v: the stop distance, and the foot's error.
// The foot must be seen first from at least this far: the stop distance, the foot's error, and the second of the two frames in a row (frame_s on)
// travelled while it is waited for.
inline double vouch_need_m(const CameraStopConfig& c, double v) { return stop_range_m(c, v) + c.err_m + std::max(v, 0.0) * c.frame_s; }

// The margin (m) between the farthest the camera is trusted and that distance: what is left of trust_m. Negative: at this speed the camera cannot
// vouch for a stop, and the drive is in pulses.
inline double trust_margin_m(const CameraStopConfig& c, double v) { return c.trust_m - vouch_need_m(c, v); }

// A frame vouches for the way ahead when it answered and either shows a foot (the stop rule then judges it) or followed the floor clear in the
// corridor as far as a stop at speed v needs, no farther than trust_m (beyond it nothing is vouched for).
inline bool vouches(const CameraStopConfig& c, const CameraRangeIn& in, double v) {
  if (!in.answered) return false;
  if (in.foot && in.range_m <= c.trust_m) return true;  // a foot inside the trusted range: the stop rule judges it
  // (a foot beyond trust_m is a floor-colour guess: the floor was followed clear to it, so to trust_m at most)
  const double clear_to = in.foot ? in.range_m : in.clear_to_m;
  return std::min(clear_to, c.trust_m) >= vouch_need_m(c, v);
}

// A foot the rule may act on: the camera answered, there is a foot in the corridor, and it is inside the range where feet are right.
inline bool foot_trusted(const CameraStopConfig& c, const CameraRangeIn& in) {
  return in.answered && in.foot && in.range_m <= c.trust_m;
}

}  // namespace slam
}  // namespace rover

#endif  // ROVER_SLAM_CAMERA_STOP_HPP
