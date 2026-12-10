// pi/slam/tof_stop.hpp: the explorer's stop rules for a rover with a time-of-flight sensor (slam_range_sensor = tof; rover-bot#143,
// docs/2026-12-09-tof-slam-side.md). Pure functions of the numbers below and of what the sensor said (tof_map.hpp TofRangeIn): no clock, no
// allocation. The camera's rules (camera_stop.hpp) stay in force beside these; "Who certifies what" below says how the two combine.
//
// WHY THESE NUMBERS. The sensor ranges from 2 cm: it has no blind strip, so the stop is not the camera's 0.62 m (the camera's blind strip is
// 0.55 m) but the body's own geometry. The sensor is 0.135 m ahead of the axle (the head 0.08, the sensor 0.055 on it) and the body's front is
// about 0.10 m ahead of the axle, so the sensor is 0.035 m ahead of the body: a return at r is an obstacle r - 0.035 m from the bumper. The run-on
// is the camera's (0.5 s of the speed the rover really drives: frames at 15 a second, two in a row, the Intent period and the wheels' coast), 0.10 m
// at 0.20 m/s. The stop is commanded at rest gap 0.08 m + 0.035 m + the run-on (0.215 m at 0.20 m/s) from the sensor: the rover comes to rest
// about 0.08 m from the obstacle's face (the owner's rule: not over 0.10 m). The range's error near is +-11 mm and 5 % beyond (+-2.5 cm at 0.5 m).
// A DROP (the floor is farther than it should be: a step down) is seen first by the lowest row, which looks at the floor 0.46 m out, so the
// earliest a drop can be known is 0.43 m from the sensor: the rule stops at 0.50 m plus the run-on, and the stop is at 0.3 to 0.4 m from the edge.
//
// WHO CERTIFIES WHAT (the combination, in the explorer's drive()):
//   * An obstacle that stands above the floor (a wall, a leg, a box) and is in the sensor's zones is the SENSOR's: it stops at tof.stop_m plus
//     the run-on, and the camera's foot stop (0.62 m plus the run-on) is not applied to a foot that the sensor corroborates (a return in the
//     corridor no farther than the camera's foot plus corroborate_m): that is the same thing seen twice, and the nearer and surer instrument
//     decides how close the rover goes.
//   * What the sensor does not corroborate stays the camera's, at the camera's distance: a cable, a flat dark patch, a board's edge, a thin leg
//     below the lowest row's reach or between zones, the floor's end where the sensor had no target; and every time the sensor is silent
//     (blinded, no pose, turning), the camera's rules are the only rules, as before.
//   * The camera's "cannot vouch" rule (no frame vouched for the way for 0.8 s or 0.30 m of travel) is unchanged: the sensor does not see the
//     floor's texture and does not vouch for what only the camera can judge.
//   * A drop in the corridor is the sensor's: a stop and a mark, a no-go the planner keeps out of.
#ifndef ROVER_SLAM_TOF_STOP_HPP
#define ROVER_SLAM_TOF_STOP_HPP

#include "tof_map.hpp"

namespace rover {
namespace slam {

struct TofStopConfig {
  // The stop is built from the body, not a stand-off of its own (the owner's rule of 2026-12-09: the rest gap is at most 0.10 m): the rover
  // is to come to rest rest_gap_m from the obstacle's face, so the trigger is rest_gap_m + the sensor's lead over the bumper + the run-on.
  // main.cpp ties rest_gap_m, body_front_m and lead_s to the close approach's slam_rest_gap_mm, slam_body_front_mm and runon_s.
  double rest_gap_m = 0.08;       // where the bumper is to rest from the obstacle (refused above 0.10 m: tof_stop_m clamps it)
  double body_front_m = 0.10;     // the bumper ahead of the axle
  double drop_stop_m = 0.45;      // a drop in the corridor: stop when nearer than this plus the run-on (the lowest row first sees the floor at 0.46 m)
  double lead_s = 0.5;            // the run-on, in seconds of travel at the speed it really drives (camera_stop.hpp's)
  double sensor_ahead_m = 0.135;  // the sensor ahead of the axle (the head 0.08 m, the sensor 0.055 m on it)
  double fresh_s = 0.5;           // a frame older than this says nothing (frames come every 67 ms at 15 Hz, 100 ms at 10, 200 ms at 5)
  double corroborate_m = 0.20;    // the sensor's return counts as the camera's foot when it is no farther than the foot plus this (the foot's
                                  // own error inside 1 m is 0.10 m; a cable laid within 0.2 m of a wall is hidden by it: not established)
  int stop_frames = 2;            // frames in a row that must say stop
};

// The range (from the sensor) at which the stop is commanded at the speed v: the bumper's rest gap, the sensor's lead over the bumper, the run-on.
inline double tof_stop_range_m(const TofStopConfig& c, double v) {
  const double gap = c.rest_gap_m > 0.10 ? 0.10 : c.rest_gap_m;
  return gap + (c.sensor_ahead_m - c.body_front_m) + c.lead_s * (v > 0 ? v : 0);
}
inline double tof_drop_range_m(const TofStopConfig& c, double v) { return c.drop_stop_m + c.lead_s * (v > 0 ? v : 0); }

// A frame the explorer may act on: placed by the mapper, and not old.
inline bool tof_usable(const TofStopConfig& c, const TofRangeIn& in, double age_s) { return in.answered && age_s <= c.fresh_s; }

// The frame says stop: an obstacle nearer than the stop distance, or a drop nearer than the drop's.
// `period_s` is the frames' period as the explorer measures it: the numbers above are for 15 frames a second (67 ms); a slower sensor (8 x 8 at 5 Hz, 4 x 4 at
// 10 Hz: the shared bus's modes) adds to the run-on the extra period of each of the stop_frames frames and one more for the frame that was already old when it
// was read (it is stamped at the end of its integration), at the speed v.
inline double tof_slow_sensor_extra_m(const TofStopConfig& c, double v, double period_s) {
  const double extra = period_s - 0.067;
  return extra > 0 ? (c.stop_frames + 1) * extra * (v > 0 ? v : 0) : 0.0;
}
inline bool tof_says_stop(const TofStopConfig& c, const TofRangeIn& in, double v, double period_s = 0.067) {
  if (!in.answered || !in.obstacle) return false;
  const double more = tof_slow_sensor_extra_m(c, v, period_s);
  return in.drop ? in.range_m < tof_drop_range_m(c, v) + more : in.range_m < tof_stop_range_m(c, v) + more;
}

// The sensor sees the camera's foot (`foot_range_m`, from the lens, along the heading) as an obstacle of its own.
inline bool tof_corroborates(const TofStopConfig& c, const TofRangeIn& in, double foot_range_m) {
  return in.answered && in.obstacle && !in.drop && in.range_m <= foot_range_m + c.corroborate_m;
}

}  // namespace slam
}  // namespace rover

#endif  // ROVER_SLAM_TOF_STOP_HPP
