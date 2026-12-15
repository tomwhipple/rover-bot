// pi/slam/frame_result.hpp: the front end's interfaces and outputs, with no OpenCV in them: what the
// image tracker says about one frame (TrackerOut), what the library says about it once the gyro, the
// head's pan and the wheels are added (FrameResult), the tracker's interface (ImageTracker, which
// front_end.hpp implements with OpenCV and the tests can fake), and the library's settings
// (CoreConfig). Every angle is in radians and positive to the left (camera_model.hpp); every length in
// metres. All plain data: nothing here allocates.
#ifndef ROVER_SLAM_FRAME_RESULT_HPP
#define ROVER_SLAM_FRAME_RESULT_HPP

#include <cstdint>

#include "camera_model.hpp"
#include "odometry.hpp"
#include "rotation_source.hpp"

namespace rover {
namespace slam {

struct FrameIn;  // slam_lib.hpp

// A clock the front end may read for its stage times. The library has none of its own: whoever runs
// it may hand one over (the service gives the boot clock; the tests give none).
using ClockFn = std::int64_t (*)();

struct BandCounts {
  int points = 0;   // points followed from the frame before (before any check)
  int tracked = 0;  // the forward Lucas-Kanade found them
  int kept = 0;     // and the backward pass came back to within the check's distance, inside the band
  int fresh = 0;    // new corners found in this frame to follow into the next
};

// What the image alone says about one frame, compared with the frame before.
struct TrackerOut {  // NOLINT(clang-analyzer-optin.performance.Padding): grouped by meaning, one per frame
  bool have_prev = false;  // there was a frame before to track from (false for the first, and after a size change)
  // The camera was taken as mounted (CameraConfig::mounted): the floor fit and the far turn are in the head's frame, from the pan the
  // frame came with (FrameIn::pan_rad; 0 when it had none, pan_known false).
  bool mounted = false;
  bool pan_known = false;
  double pan_used_rad = 0;
  BandCounts far, floor;

  // The far field: the image's turn, from the horizontal shift of points above the horizon.
  bool far_valid = false;
  double far_turn_rad = 0;    // median over the kept far points, to the left
  double far_spread_rad = 0;  // 1.4826 x the median absolute deviation about it

  // The floor: the rover's motion over the ground, from a rigid RANSAC fit of the floor points.
  bool floor_valid = false;
  double floor_fwd_m = 0;    // metres ahead (earlier frame's axes)
  double floor_left_m = 0;   // metres to the left
  double floor_turn_rad = 0;
  int floor_pairs = 0;       // pairs given to the fit
  int floor_inliers = 0;
  double floor_quality = 0;  // 0..1: inlier share, with enough of them
  double floor_rms_px = 0;   // rms residual of the inliers, in pixels' worth

  // The rotation taken out of the floor pairs before the fit (the head's pitch and roll over the frame, from the gyro or, when the gyro
  // and the far field disagree or the gyro has no data, from the far field's vertical shift): the pitch (rad, positive when the image
  // content moves down) and the roll (rad about the optical axis), the means over the pairs. rot_source: 0 none, 1 gyro, 2 far field.
  int rot_source = 0;
  double rot_pitch_rad = 0;
  double rot_roll_rad = 0;
  // The floor fit is waiting for the gyro to cover fit_ahead_ns after the frame's time (the rows are exposed a little later than the
  // frame's stamp): the library calls ImageTracker::finish_fit with this ticket once it does, before the result is used.
  bool fit_pending = false;
  std::uint64_t fit_ticket = 0;
  std::int64_t fit_ahead_ns = 0;

  // "No motion seen": at least min_kept tracks over the whole image and their median shift under
  // still_px. Independent of the camera's height and tilt.
  bool no_motion = false;
  int kept_total = 0;
  double median_shift_px = 0;

  // Stage times in ns, zero without a clock.
  std::int64_t ns_total = 0, ns_pyramid = 0, ns_lk_forward = 0, ns_lk_back = 0, ns_fits = 0, ns_corners = 0;
};

class ImageTracker {
 public:
  virtual ~ImageTracker() = default;
  // One frame, in time order. Fills out completely.
  virtual void track(const FrameIn& f, TrackerOut* out) = 0;
  // The gyro, for a tracker that takes the head's pitch and roll out of its floor fit (not owned; null: none). Optional.
  virtual void set_rotation(const RotationSource* /*rot*/) {}
  // Completes a result that track() left with fit_pending (the fit that needs the gyro after the frame's time). Optional.
  virtual void finish_fit(TrackerOut* /*out*/) {}
};

// The library's output for one frame: the tracker's, and what the body was doing meanwhile. Complete
// when the data it interpolates have arrived (slam_lib.hpp, Core).
// The tilt watch's state when the result was made (tilt_watch.hpp): the IMU's own verdict that the body has left level.
struct TiltOut {
  bool on = false;        // the unit is running (slam_tilt_stop is not off) and has a verdict to give (both measures fresh)
  bool tilted = false;    // set at a trip, cleared when the body is back near level
  std::uint64_t trips = 0;  // how many trips this run of the core has seen
  double now_deg = 0;       // the departure from the reference now (the quaternion's), degrees
  double peak_deg = 0;      // while tilted: the largest departure since the trip
  std::int64_t trip_t_ns = 0;     // the last trip's time (the IMU sample's, boot clock)
  double trip_deg = 0, trip_pitch_down_deg = 0, trip_roll_right_deg = 0;  // and what it measured then
};

struct FrameResult {  // NOLINT(clang-analyzer-optin.performance.Padding): grouped by meaning, one per frame
  std::int64_t t_ns = 0;
  std::uint64_t index = 0;
  std::int64_t prev_t_ns = 0;  // the frame before it (0 for the first)
  TrackerOut cam;

  // The gyro, integrated from the previous frame's time to this one's.
  bool gyro_valid = false;
  double gyro_turn_rad = 0;
  double gyro_covered = 0;  // the share of the interval that had gyro data, 0..1

  // The head's pan from State, at the two frame times (interpolated, with the configured lag).
  bool pan_valid = false;
  double pan_deg = 0;         // at this frame
  double pan_change_rad = 0;  // since the previous frame, positive to the left (after the pan sign)
  // The camera's far-field turn less the head's: the rover's own turn, when both are valid.
  bool body_turn_valid = false;
  double cam_minus_head_rad = 0;

  // The body's drive, from the bus at the frame time.
  bool state_valid = false;
  double drive_pwm = 0;       // the larger of the two wheels' applied |PWM|
  double state_age_ms = 0;
  bool range_valid = false;
  double range_cm = 0;
  bool command_valid = false;
  double cmd_linear = 0, cmd_angular = 0;  // the newest Intent no older than half a second

  // The uncalibrated geometry flag: the floor numbers depend on a height and tilt not yet measured.
  bool floor_calibrated = false;

  // The odometry filter's estimate at this frame (odometry.hpp), with what it used and its flags (kFlagTilted is the tilt watch's, below).
  OdomOut odom;
  TiltOut tilt;
};

class ResultSink {
 public:
  virtual ~ResultSink() = default;
  virtual void on_result(const FrameResult& r) = 0;
  // A change of STUCK, SLIP or VISION_LOST, once, on the frame it happened on (OdomEvent bits); the
  // frame's result follows it.
  virtual void on_odom_event(const FrameResult&, std::uint32_t /*events*/) {}
};

// The library's settings. The defaults are the placeholders and provisional numbers of the first
// calibration (docs/2026-12-04-slam-measurements.md): see CameraConfig.
struct CoreConfig {
  CameraConfig camera;
  double gyro_sign = 1.0;               // multiplies the gyro's z rate; the right sign is read off a floor turn
  double pan_sign = 1.0;                // multiplies the pan angle's change: a positive pan is a turn to the left when +1
  std::int64_t gyro_gap_ns = 50000000;  // no integration across a gap longer than this between gyro samples
  bool gyro_despike = true;             // a gyro sample that jumps by more than a body can (a flipped bit on the bus) is dropped (gyro_despike.hpp); false = before 2026-12-09
  std::int64_t pan_lag_ns = 0;          // the image shows a pan angle this long after State reported it: the image at
                                        // time t is paired with the pan State gave at t - pan_lag (measured on a pan sweep)
  std::int64_t result_wait_ns = 60000000;  // a result is given up on waiting for the next State after this
  OdomConfig odom;                         // the odometry filter's (odometry.hpp)
  double pack_default_v = 9.0;             // the pack voltage when a State carries none
  // TWIN ONLY (--sim-sensors with --sim-true-pose, refused unless slam_odom_profile = twin): the pose the filter
  // reports is replaced by the twin's true pose, in the frame of its start, from the 0xF0 "truth" samples the twin
  // sends. It bounds what the explorer and the mapper can do with a perfect pose (docs/2026-12-06-explorer-twin.md).
  bool sim_true_pose = false;
  // slam_odom_profile = twin: the simulated rover (a camera that is true by construction, a gyro with no head pitch and no rolling shutter): the
  // front end does not take the head's rotation out of its floor fit there (FrontEndParams::derotate).
  bool twin_profile = false;
  // The front end's corner thresholds (slam_corner_min_eig_milli, slam_floor_corner_min_eig_milli): 0 = the front end's own (FrontEndParams).
  double corner_min_eig = 0.0;
  double floor_corner_min_eig = 0.0;
  // The tilt watch (tilt_watch.hpp, slam_tilt_stop): false = it does not run (no flag, no verdict).
  bool tilt_on = true;
  // false: the State's range (the removed Ping sonar's) is ignored: the filter does not fuse it, the mapper does not draw it. Set when the range sensor is
  // none or tof (rover-bot#240 gap 6); only the firmware's 999 kept it out before.
  bool use_state_range = true;
};

}  // namespace slam
}  // namespace rover

#endif  // ROVER_SLAM_FRAME_RESULT_HPP
