// pi/slam/odometry.hpp: where the rover is. The motor model and an extended Kalman filter over the
// camera front end's measurements, the gyro, the sonar and "no motion seen" (docs/slam.md, "Where the
// rover is: odometry" and "Surfaces"; rover-bot#42). Plain C++ with fixed-size arrays: no OpenCV, no
// bus, no clock, no allocation, no exceptions; one step() per camera frame: 2 microseconds on the lab
// server, 23 on the Pi's Cortex-A72 (docs/2026-12-06-slam-odometry-twin.md).
//
// THE STATE (9 numbers; units m, rad, s, V)
//   x, y, heading    the pose in the odometry frame (starts at the origin, heading 0, x ahead, y left,
//                    heading counter-clockwise), of the middle of the axle
//   v, w             forward speed and turning speed (left positive) of the body, at the frame's time
//   gl, gr           the motor model's gain per side, m/s per volt: the surface decides it
//   db               the deadband in volts, ONE for both sides (see below)
//   bias             the gyro's yaw bias, rad/s
//
// THE MOTOR MODEL. A wheel's target speed is  gain * (volts - deadband)  while volts exceed the
// deadband (0 below it), with  volts = (pack - 2.6) * |pwm| / 255  and the sign of the PWM, as in the
// design. The body's target is v* = (sL + sR)/2 and w* = (sR - sL)/track; the body follows it as a first
// order lag of time constant tau (the motors and the mass: the twin travels 0.04 to 0.17 m after a
// command ends). Each piece of a frame's interval that has its own State (PWM and pack) is advanced
// exactly (the lag's exponential), so the prediction does not depend on where the 20 Hz State samples
// fall. The PWM that acts at time t is the one State gave at t - wheel_lag (the camera's clock
// against the bus's: 44 ms measured on the pan, docs/2026-12-06-slam-front-end.md).
//
// ONE DEADBAND, TWO GAINS. Both wheels run on the same floor, so the deadband (the rolling and
// friction torque the motors must beat) is the floor's, not the wheel's; the wheels differ in their
// motors, which is a gain. Watching one PWM level, a gain and a deadband cannot be told apart (only
// gain * (volts - deadband) is seen), so a second deadband would be a state nothing measures. The
// deadband has a prior and moves slowly; the gains absorb a change of floor within seconds
// (OdomConfig::q_gain) and carry the wheel mismatch of #29 (a curve is gr != gl).
//
// THE UPDATE. Every measurement is a scalar with its own noise and a chi-square gate (innovation^2
// over its variance, OdomConfig::gate), applied one after another in the Joseph form, so the
// covariance stays symmetric and positive. A measurement may be absent. In order:
//   gyro         the turn over the frame (w + bias) * dt; noise 0.2 mrad + 2 % of the turn
//   far turn     the image's far-field turn less the head's: w * dt; noise 0.4 mrad, plus 0.1 rad per
//                metre driven and 1 times the turn itself (the camera is ahead of the axle: pivoting, the
//                far points' parallax costs the twin's far turn 7 to 28 % of the turn; straight, it is the
//                better of the two turns to 0.3 to 0.5 mrad a frame)
//   floor turn   the same from the floor fit, 2 mrad (scaled by the inliers, the fit's quality and its
//                residual) plus 10 % of the turn (the twin's fit: 1.4 to 2.4 mrad straight, 2.4 mrad or
//                more pivoting); with the head panning the head's turn is taken out first (see
//                OdomConfig::pan_turn_gain), with noise for the pan's timing; the real rover's far turn
//                and floor turn are 0.12 and 0.4 of the turn itself (twin(): 1.0 and 0.1)
//   floor left  the camera's sideways motion: not a state, a check of "no skid and the fit is sane":
//                it is the lever arm (the mast is ahead of the axle) times the turn, with 2 mm noise;
//                a floor fit that fails it is not used this frame
//   floor fwd    the camera's forward motion, metres a frame: 1.5 mm scaled by sqrt(40/inliers) and by
//                the fit's quality, plus 3 % (10 % while the camera height is not calibrated)
//   sonar        range-rate, as forward motion: only with the head at centre, the reading in range and
//                on one object (no jump) for a few frames, driving at it (no turning); 1.2 cm noise
//                plus 10 % (the cone sees a wall's nearest point, not the one ahead)
//   no motion    the front end says nothing moved: v and w are zero, noise 0.01; the pose does not
//                advance. While the wheels are driven this is the STUCK signature and the gains are
//                held (a consider update: the gains' covariance is used, their values do not move),
//                else a stuck wheel would teach the model a floor of zero grip.
// A measurement that fails its gate four frames in a row is let in with the noise raised until it just
// passes: the floor changed under the model (the gain's own step) and the model must follow.
//
// THE RULES THAT KEEP A POOR FLOOR FIT FROM WRECKING THE FILTER (docs/2026-12-07-false-stuck.md; the twin's
// profile turns them off, its fits being exact). On the real carpet the fit of a moving frame has 3 to 30
// inliers and reads +-25 mm a frame, and the filter once believed it:
//   * the gains and the deadband learn only while the wheels are driven the same way (no pivot, not within
//     gain_pivot_hold_s of one, the drive held for gain_settle_s), at most gain_step_per_s a second, and stay
//     within gain0 / gain_band_ratio .. gain0 * gain_band_ratio (the right wheel's prior is gain_right_ratio
//     of the left's); otherwise their Kalman rows are zero and their process noise is off;
//   * a floor forward measurement is used only from a good fit (fwd_min_inliers, fwd_min_quality,
//     fwd_max_rms_px), with the body not turning (fwd_max_turn_rad), and when the model says the rover moves
//     faster than fwd_sign_min_speed only with the model's sign unless the fit is strong (fwd_strong_*);
//     a refused fit is gated, not used; the prior's share of its gate is capped (fwd_prior_sigma_max_m), so
//     the gate does not open on the state's own uncertainty;
//   * SLIP is judged only on a good fit (slip_min_*).
//
// FLAGS. STUCK: wheels driven (volts over stuck_min_volts) for stuck_drive_s, with positive evidence that
// the body is still: the front end's no-motion flag, or good still fits (stuck_min_inliers,
// stuck_min_quality, stuck_max_rms_px) whose mean speed over the last stuck_mean_frames of them is under
// stuck_mean_speed (a noisy fit, or a creep a single frame calls rest, is not evidence), the head not turning,
// the gyro still and the sonar not changing, for stuck_time_s of such frames. While the head sweeps a frame is no evidence either way (the floor fit
// carries the head's rotation with a scatter of 6 mm a frame, more than a creep): the count holds, and the
// gyro and the sonar can still end it; the evidence is the quiet frames between sweep strokes. It ends when
// the camera sees motion on two frames or the wheels have been off for a second. The IMU's rest witness (the
// gyro's 1.5 to 6 Hz band quiet for imu_rest_quiet_s with the wheels driven for imu_rest_drive_s, OdomIn::imu_rms,
// docs/2026-12-07-imu-motion-witness.md) is a second way to raise it, for a camera that has nothing to say; what it
// raises is ended only by the band's return or by a good fit that reads motion. SLIP: the floor's forward motion under slip_ratio of
// what the model, before it learns from this frame, said, for three frames (not stuck); the noise on the
// speed and gains is raised while it lasts. VISION_LOST: no camera measurement for eight frames.
// LOST: the pose's standard deviation is over a metre or the heading's over 0.5 rad. Each change of
// STUCK, SLIP and VISION_LOST is an event for the frame it happened on.
#ifndef ROVER_SLAM_ODOMETRY_HPP
#define ROVER_SLAM_ODOMETRY_HPP

#include <cmath>
#include <cstdint>
#include <utility>

#include "drive_scale.hpp"

namespace rover {
namespace slam {

constexpr int kOdomN = 9;  // the state's size: OdometryFilter::OdomIndex names its entries

// Flags in OdomOut::flags, and the events (the same bits, `begin` and `end` of each) in OdomOut::events.
// kFlagUncertain: the position's or the heading's sd has passed the soft limit (the dead reckoning has drifted as far as it is allowed to without
// a witness, and the map is being drawn a little smeared: the beams are widened by that sd); kFlagLost: the hard limit (nothing drawn, no run starts).
// kFlagTilted: the body has left level (tilt_watch.hpp): set on the results by the core, never by the filter, and no event of its own.
enum OdomFlag : std::uint32_t { kFlagStuck = 1, kFlagSlip = 2, kFlagVisionLost = 4, kFlagLost = 8, kFlagUncertain = 16, kFlagTilted = 32 };
enum OdomEvent : std::uint32_t {
  kEventStuckBegin = 1,
  kEventStuckEnd = 2,
  kEventSlipBegin = 4,
  kEventSlipEnd = 8,
  kEventVisionLost = 16,
  kEventVisionRegained = 32,
};

// The measurements, as bits of OdomOut::used (applied) and OdomOut::gated (offered and refused).
enum OdomMeasurement : std::uint32_t {
  kMeasFloorFwd = 1,
  kMeasFloorLeft = 2,
  kMeasFloorTurn = 4,
  kMeasFarTurn = 8,
  kMeasGyro = 16,
  kMeasSonar = 32,
  kMeasNoMotion = 64,
  kMeasReacquired = 128,  // some measurement was let in with its noise raised after four refusals
  kMeasDriveScale = 256,  // the drive's own camera speed (drive_scale.hpp) was used (used) or refused by the gate (gated) in the place of a forward fit
};

// A POSE FIX (docs/2026-12-08-pose-corrections.md): what an accepted station match says about where the rover is, as up to three scalar rows on the
// pose (x, y, heading in the filter's own frame, which is the odometry frame the stations are in). Row k says  a . (x, y, h) = z_k  with variance var_k;
// `innov` is what the caller measured against the pose it believes (z_k - a . pose, in the same frame), so that the filter can gate the fix against its
// OWN covariance without knowing the map frame. The fix changes the filter's COVARIANCE and nothing else: the mean of the correction lives in the map
// frame's C (corrector.hpp), the filter's pose and the stations stay in one continuous frame (docs/slam.md, "Staying right: correction").
struct PoseFixRow {
  double ax = 0, ay = 0, ah = 0;  // the row's Jacobian on (x, y, heading)
  double innov = 0;
  double var = 0;                 // the measurement's own variance (the match's, plus the reference station's)
};

struct PoseFix {
  int n = 0;
  PoseFixRow rows[3];
  // The filter's own covariance of (x, y, heading) when the fix was measured (the station's, row-major): the pose has moved on since, and the
  // growth since then is added to the fix's variance (a fix of where the rover WAS says less about where it is).
  double cov_then[9] = {0, 0, 0, 0, 0, 0, 0, 0, 0};
  bool have_then = false;
  std::uint32_t station = 0, other = 0;  // for the trace
  // A DECLARED pose (rover-bot#46, a person's word that the pose is where the map says, or that the rover stands on the home marker): the pose's
  // covariance is SET to these sds (n and the rows are not looked at, nothing is gated), its correlations with the other states cleared. This is
  // how a LOST pose is found again without a restart. 0: not a declaration.
  double declare_sd_pos_m = 0, declare_sd_head_rad = 0;
  // A MEASURED fix that leaves the pose LOST (the heading's sd was never lowered by it): the larger of the two sds is then brought down to these,
  // as a floor of what the fix is worth. 0: off.
  double lost_floor_sd_pos_m = 0, lost_floor_sd_head_rad = 0;
};

enum FixWhy : int { kFixApplied = 0, kFixGated = 1, kFixDegenerate = 2, kFixNoRows = 3, kFixHeadingSkipped = 4 };

struct FixResult {
  bool applied = false;
  int why = kFixNoRows;            // FixWhy
  int rows_used = 0;
  bool heading_used = false;
  double nis = 0, gate = 0;
  double pos_sd_before = 0, pos_sd_after = 0, head_sd_before = 0, head_sd_after = 0;  // the larger of x and y; heading
  std::uint32_t flags_before = 0, flags_after = 0;
};

struct OdomConfig {  // NOLINT(clang-analyzer-optin.performance.Padding)
  // The motor model.
  double drop_v = 2.6;        // the driver's drop: volts = (pack - drop) * |pwm| / 255
  double track_m = 0.18;      // the wheels' separation (nominal, the twin's; not measured on the rover)
  double tau_s = 0.15;        // the body's speed follows the model's target with this time constant
  double wheel_lag_ns = 44e6; // the PWM acting at t is State's at t - this
  // Where the camera is, for the floor fit's sideways check and its turn's lever arm: the head's axis
  // ahead of the axle, and the camera ahead of the head's axis. The twin's; the rover's are not measured.
  double head_ahead_m = 0.08;
  double cam_ahead_of_head_m = 0.05;

  // The start: the prior of the states that are not the pose.
  double gain0 = 0.07, gain_sigma0 = 0.04;          // m/s per volt (the left's; the right's prior is gain_right_ratio times it)
  double gain_sigma_max = 0.04;                     // the gains' sd never grows past this (they are within the band): 0 = no cap; with the gain rules only
  double gain_right_ratio = 1.0;                   // the real rover's right motor is the draggy one: 0.86 of the left's (docs/2026-12-07-unequal-wheels.md)
  // The deadband, V at the motors. Real carpet (floor-04 and -05, four power levels each way): rolling starts at 1.7 to
  // 1.95 V, a right pivot at 1.8, a left pivot at 2.3 to 2.4 (PWM 52 = 2.0 V: a straight creeps, a right pivot turns 18 deg/s,
  // a left pivot does not move); with one or two power levels in use a gain and a deadband ride a ridge, so it is held near its
  // prior (sigma). The left pivot's extra is a constant, not a state: the data have one carpet and one pack voltage.
  double deadband0 = 1.7, deadband_sigma0 = 0.2;
  double left_pivot_extra_v = 0.6;                 // added to both wheels' deadband while the wheels pivot to the left
  double bias_sigma0 = 0.005;                      // rad/s (0.3 deg/s: a BNO085 after a restart, before it has calibrated)
  double v_sigma0 = 0.05, w_sigma0 = 0.1;
  double gain_min = 0.005, gain_max = 0.2, deadband_max = 2.6;
  // The gains are learned on a straight steady drive only, slowly, inside a band round the prior (the floor profile's, rover.conf
  // slam_wheel_gain_*; docs/2026-12-07-false-stuck.md). On 2026-12-07 the real rover's gains went from 0.07 to the clamp 0.005 in a
  // second (a pivot's stopping frame, then noise from the floor fit) and the explorer then judged the rover stuck.
  double gain_band_ratio = 1.45;   // the gains stay within gain0 / ratio .. gain0 * ratio (the real carpet's wheels fit 0.097 to 0.136 on the five taped drives; the explorer's own clamp is 1.5)
  double gain_step_per_s = 0.2;    // m/s/V per second: the most a measurement moves a gain (0 = no limit)
  double deadband_step_per_s = 0.5;  // V per second: the same for the deadband
  double gain_pivot_hold_s = 0.8;  // no learning while the wheels pivot (the gains' effect on the turn is the sum, on the speed the difference) and this long after (the caster swings round)
  double gain_settle_s = 0.5;      // nor until the commanded drive has held this long (a start or a stop is the lag's and the wheels' timing's, not the gain's)
  double gain_steady_rel = 0.3;    // "held": the model's target speed changed by less than this share from the frame before
  // Nor while the forward measurements say the body is held (rover-bot#149, docs/2026-12-21-final-leg-stall.md): over the last gain_stall_frames frames
  // with a forward measurement used (the floor's forward fit, the sonar's range-rate), none older than gain_stall_window_s, the measurements read under
  // gain_stall_share of the motor model's travel over the same frames, the model's being gain_stall_min_m or more (when it is seen, what the frames of
  // the window taught is undone). Rest the camera sees is STUCK, and the gains already stay; this is
  // the stall it does not see: on the twin the body stood 4.4 s on a final leg, shaking on the spot (fits that read no motion but were not counted
  // as rest), and the sonar and those fits took the gains to the bottom of their band (0.098 to 0.060). The pose then read its travel 1.2 to 1.6
  // times short for the rest of the leg and the blind part ran 0.2 to 0.7 m past the marker. A gain inside the band changes the reading by
  // at most a factor 1.45 squared (a measurement at 0.48 of the model at the least), so 0.3 refuses no grip the band allows. 0: off.
  double gain_stall_share = 0.3;
  double gain_stall_window_s = 1.5;
  double gain_stall_min_m = 0.04;

  // Process noise: standard deviation per square root of a second.
  double q_v = 0.35;        // m/s: what the model does not know of the speed
  double q_w = 0.6;         // rad/s
  // The motor model's change of the turn rate over a frame is good to this share of the change (a pivot's response is not the
  // model's: the twin's pivots turn at 0.6 of what the gains learned on straights predict). Without it the filter is sure of the
  // model at the start of a pivot, refuses the gyro there as an outlier and turns 3 to 13 degrees too far before the fourth
  // refusal lets it in (docs/2026-12-07-labeller-test-drift.md). 0 = off.
  double w_step_rel = 0.5;
  double q_gain = 0.025;    // m/s/V: how fast the floor may change the gain (tuned: docs/2026-12-06-slam-odometry-twin.md)
  double q_gain_diff = 0.004;  // m/s/V: how fast the two sides' gains may part (the motors', not the floor's)
  double q_deadband = 0.004;  // V
  double q_bias = 2e-5;     // rad/s
  double q_pose = 1e-4;     // m and rad, per sqrt(s): what the pose integration itself loses
  double slip_noise_factor = 3.0;  // the speed's and the gains' process noise are this times larger while SLIP
  double unknown_wheels_factor = 3.0;  // and while State is missing for part of the frame

  // The measurements' noise (see the header).
  double gyro_sigma = 2e-4, gyro_scale_sigma = 0.02;
  // THE GYRO FIRST (docs/2026-12-08-filter-heading.md). While the gyro delivers a frame, the heading advances by the gyro's turn less the
  // bias, whatever the motor model and the camera say (the gyro's noise and bias are far better than either; before, the heading was the
  // integral of the filter's turning rate, which the model and the camera held at their share of every frame: 5 to 20 % of the turn
  // lost per pivot, +18 % on floor-03, and 9 to 58 degrees in the lab rehearsals). The camera's turns are checked against the gyro's turn and
  // reported (OdomOut::far_dev_rad, floor_dev_rad); they and the model carry the heading only where the gyro does not deliver. The bias is learned only at rest (the camera and the model cannot move it while the rover moves). false = the filter as it was.
  // (the two flags are declared with the other bools, below, for the struct's padding)
  // With gyro_first, the camera's turns still go into the turning rate w (as before; the position's arcs, the speed's coupling to it and the carry
  // through a gap use w) but no longer into the heading, which is the gyro's, nor into the bias. false: they are only checked and reported (the
  // taped legs' distances then move by up to 30 mm either way, noise of the speed's coupling to w: docs/2026-12-08-filter-heading.md).
  // The twin's front end (docs/2026-12-06-slam-odometry-twin.md): on a straight drive the far turn is good to
  // 0.3-0.5 mrad a frame and the floor fit's turn to 1.4-2.4; pivoting, the far turn loses 7-28 % of the turn
  // (the camera is off the axis: parallax) and the floor fit's turn is good to 2.4 mrad or more.
  // Real floor (floor-04 pivots, floor-05 straights, tuned there): the far turn agrees with the gyro within 1 to 5 % (far_turn_rel 0.12
  // leaves it room), and the floor fit's turn is about 0.72 of it on a pivot (floor_turn_rel 0.4); the twin's values are in twin().
  double far_sigma = 4e-4, far_parallax_per_m = 0.1, far_turn_rel = 0.12;
  double floor_turn_sigma = 2e-3, floor_turn_rel = 0.4;
  double floor_rms_ok_px = 0.3;  // a fit's residual up to this is clean; above it the noise grows with the residual cubed (up to 30 times)
  double floor_fwd_sigma = 1.5e-3, floor_rel_sigma = 0.03, floor_rel_sigma_uncalibrated = 0.10;
  double floor_left_sigma = 2e-3, lever_arm_sigma_m = 0.03;
  double sonar_sigma_m = 0.012, sonar_rel_sigma = 0.10;
  double zero_v_sigma = 0.01, zero_w_sigma = 0.01;
  double stuck_v_sigma = 0.02, stuck_w_sigma = 0.03;  // while STUCK holds: v and w are zero to this (m/s, rad/s)
  double floor_min_quality = 0.3;
  int floor_min_inliers = 12;
  // The floor fit's forward motion on the real carpet while moving is mostly noise (3 to 30 inliers, 0.3 to 0.7 px residual, errors of 25 mm
  // a frame, either sign: docs/2026-12-07-tape-drive.md, -false-stuck.md). It is used only from a fit that is good by its own numbers
  // (the stills' are 55 inliers and 0.02 px), when the body is not turning (a pivot reads as forward motion), and when it agrees in sign with the
  // commanded direction unless the fit is very strong. 0 inliers = the rule is off (the twin's fits are exact).
  double fwd_min_quality = 0.5;
  double fwd_max_rms_px = 0.45;
  double fwd_strong_rms_px = 0.3;
  double fwd_strong_quality = 0.8;
  double fwd_max_turn_rad = 0.012;   // per frame (about 11 deg/s at 15 fps): a faster turn and the fit's forward motion is not used
  double fwd_sign_min_speed = 0.03;  // the model's target speed over this: the sign the measurement must agree with
  double fwd_prior_sigma_max_m = 0.008;  // the gate never opens wider than this much of the model's own uncertainty (metres a frame)
  bool drop_floor_on_pan = false;  // the filter's behaviour before the pan correction: no floor fit while the head turns (for comparison)
  // A fit whose sideways check fails still offers its forward motion (its turn is dropped). Off: in the twin the refused fits' forward motion is
  // right (0.95 of the truth, 1.8 mm a frame) and using it takes 8 to 9 points more frames, yet the end error grew (207 to 221 and 350 to 376 mm);
  // on the taped legs the check refuses nothing (docs/2026-12-14-floor-fit-gate.md). slam-replay --odom-param fwd_after_left_refusal=1.
  bool fwd_after_left_refusal = false;
  double pan_still_rad = 0.005;  // the head "pans" over a frame when it turned this much (0.3 deg): for the stuck test's evidence
  // The head's turn in the camera's motion. While the head pans, the image moves with it: the far field's turn is the
  // body's plus the head's (a gain of 1, to 2 % on a sweep: docs/2026-12-06-slam-front-end.md), and the floor fit's
  // turn, forward and sideways motion carry the head's rotation too, in the fit's own proportions: g (turn per unit of
  // head turn) and two lengths (metres of forward and of sideways "motion" per radian of head turn: the camera's lever
  // arm about the pan axis with the floor fit's response in it, not the camera's measured offset). Real rover, measured
  // on floor-02 with the wheels off and the head sweeping +-20 and scanning +-70 (check: floor-06, floor-03's stall):
  // 0.87, -0.15 m, +0.13 m. The twin's fit is exact: 1, 0, the camera's 0.05 m ahead of the pan axis (set by its tests).
  double pan_turn_gain = 0.87;
  double pan_lever_fwd_m = -0.15;
  double pan_lever_left_m = 0.13;
  // Their noise. The pan angle is State's (the firmware's), 20 Hz, mapped to the frame's time with a lag good to ~10 ms:
  // on constant-rate sweeps the far field minus the head is 0.3 to 0.4 deg rms a frame (9 % of the 4 deg turn), more at the
  // sweep's ends (0.5 to 0.57). pan_turn_rel is the first, pan_accel_rel is per change of the pan's rate from the frame before.
  double pan_turn_rel = 0.09;
  double pan_accel_rel = 0.05;
  double pan_gain_sigma = 0.04;       // g's uncertainty (0.87, 0.83 and 0.85 on three recordings)
  double pan_lever_sigma_m = 0.03;    // the two lengths' uncertainty
  double gate = 9.0;              // chi-square, one degree of freedom (3 sigma)
  int reacquire_after = 4;        // consecutive refusals of one measurement before it is let in with raised noise

  // The sonar's conditions.
  double sonar_pan_max_rad = 0.05;   // head within 3 deg of straight ahead
  double sonar_jump_m = 0.06;        // a reading that moved more than this in a frame is another object
  int sonar_steady_frames = 3;       // consecutive frames of readings without a jump
  double sonar_min_m = 0.2, sonar_max_m = 3.5;
  double sonar_min_speed = 0.04;     // driving, m/s
  double sonar_max_turn = 0.02;      // and not turning: rad per frame

  // The flags.
  double stuck_floor_speed = 0.04;   // m/s: a floor fit slower than this counts as not moving, for STUCK (real floor-03 stall, head just stopped: fits of 17 to 48 mm/s)
  double stuck_floor_turn = 0.03;    // rad/s
  // STUCK is positive evidence: a floor fit that is good by its own numbers (a still scene's: 55 inliers, 0.02 to 0.2 px) that shows no
  // motion, the mean over the last few such frames under stuck_mean_speed (a creep of 3 to 5 cm/s gives single frames under 3.6 mm that a
  // single-frame test cannot tell from rest), or the front end's own "nothing moved". A model that predicts nothing and a fit that is noise
  // say nothing. 0 stuck_min_inliers = the rule is off (the filter as it was).
  double stuck_max_rms_px = 0.35;    // (stuck_rms_unsure_px: above this a fit says nothing about the body)
  double stuck_min_quality = 0.7;
  double stuck_mean_speed = 0.02;    // m/s (in the level model's metres, like stuck_floor_speed)
  double stuck_mean_gap_s = 1.0;
  double rest_lock_s = 0.4;          // wheels undriven this long with the model at rest: the camera cannot move the body (0 = off)
  double rest_lock_v = 0.01, rest_lock_w = 0.05;  // m/s, rad/s: "at rest" for that
  // THE IMU'S WITNESS OF REST (docs/2026-12-11-pinned-drift.md). The rest lock above asks the model's own state to be at rest, and that state is
  // moved by the camera: a head sweep read as a drive lifts |v| over rest_lock_v and the lock lets go, after which the fits keep feeding the state
  // (real, 2026-12-11 afternoon: 2 810 of about 10 000 standing frames unlocked this way with a quiet band, 2.7 m of pose path and 0.19 m of net drift while the wheels
  // were not driven, no command was out and the gyro's band read under 0.004 rad/s: a rover at rest reads 0.000, one rolling 0.014 or more). The
  // wheels undriven and the band under imu_rest_rms, on every frame for this long (the band itself covers the half second before each frame),
  // lock the body too. A loud band, a turning gyro, a wheel driven or a window that is not whole end it at once. 0 = off (the filter as it
  // was); also off while imu_rest_rms is 0 (the twin: its gyro has no vibration to read).
  double imu_rest_lock_s = 0.5;
  double stuck_min_volts = 1.2;     // wheels driven: the larger side's volts over this (PWM about 40 at 11.8 V; the real rover drives at PWM 52)
  double stuck_rms_unsure_px = 0.35; // a floor fit with a residual over this says nothing about the body for STUCK
  double stuck_decay = 0.5;         // a frame that breaks the stuck conditions takes this many frames' time off the count (real floor: fits flicker)
  double stuck_min_speed = 0.04;     // the model's target speed over this: the speed the lag of speeding up is judged against
  double stuck_time_s = 0.13;       // quiet still frames needed (real floor-03: the head is quiet 0.2 to 0.3 s in each 0.7 s of sweeping)
  double stuck_drive_s = 0.6;       // and the wheels driven for this long without a break
  double stuck_gyro_still_rad = 0.004;   // per frame, 0.23 deg (3.4 deg/s at 15 Hz: a stuck real rover read 0.7 deg/s mean)
  double stuck_sonar_still_m = 0.02;
  double stuck_sonar_other_m = 0.08;     // a jump over this is another object, not a change the stuck rover would see
  double stuck_release_off_s = 1.0;
  // A FIT THAT READS ABOUT ZERO IS NOT ALWAYS REST (docs/2026-12-09-false-stuck.md). On the carpet a rover creeping at 3 to 5 cm/s moves 2 to 3 mm a
  // frame and the floor fit's noise is 2 to 3 mm a frame with a bias to zero: its good fits read 0.5 to 5 mm and their mean can sit under
  // stuck_mean_speed on a body that is moving (real, 2026-12-09: 0.85 s of creep after a leg's slowing, a mean of 0.025 m/s, the lab camera 0.05).
  // The fit cannot be asked for more; what can is a witness that does not share its noise. While the wheels have been driven for imu_rest_drive_s
  // and the head has been quiet for stuck_veto_head_quiet_s (the servo and the breakaway's strain are not motion) the gyro's band over the half second
  // reads at or over stuck_imu_veto_rms (0.016: twice the rest threshold; the creeps held out read 0.014 to 0.12 rad/s, every real stall on carpet
  // at most 0.014 and mostly 0.002 to 0.003), the body is vibrating as a rolling one does and the fit's "about zero" is not counted as evidence of rest.
  // The window is half a second long, so after a real collision at speed the band is loud for up to 0.5 s and the flag comes that much later.
  // 0 = off (the twin: no vibration).
  double stuck_imu_veto_rms = 0.016;
  double stuck_veto_head_quiet_s = 0.5;
  // A STUCK that the camera raised ends when the camera then reads the body moving, even from fits too poor to count as evidence of rest: the
  // last six frames, every one with a fit of stuck_loose_inliers or more (whatever the residual and quality), every one reading forward by over
  // stuck_floor_speed (the fit's own "not moving"), with a MEDIAN speed over stuck_loose_speed (2026-12-09: 14 poor fits in a row reading 3 to
  // 34 mm while the rover accelerated to 0.2 m/s, none of them good enough for the flag's "moving" count, which wants a clean residual). A stall's
  // noise (floor-03: bursts of 10 to 20 mm among fits of 0 to 3 mm) fails the minimum, and a wild fit moves a mean but not a median.
  double stuck_loose_speed = 0.08;
  // A STUCK that the camera raised also ends when the wheel model and the floor fit AGREE on sustained motion, in either direction (rover-bot#226,
  // docs/2026-12-14-new-head-benchmarks.md, the false pin of 2026-12-15): the last stuck_agree_frames frames each driven, each with a fit of
  // stuck_loose_inliers or more, each with the model's speed over stuck_min_speed the same way, and the MEDIAN of the fits' speeds the same way and
  // over stuck_agree_speed. The two rules above need a clean residual (over stuck_rms_unsure_px the head "moves": at the new head's lens every fit
  // of an acceleration or a back-off read 0.41 to 0.73 px, 66 frames of 66, while the rover truly moved 1.15 m) or six fits all forward (a back-off
  // reads backward, and its fits swing from -0.8 to +0.2 m/s). A stall's fits (floor-03: bursts of 10 to 20 mm among 0 to 3 mm) have a median
  // near zero. 0 stuck_agree_frames = off (at most kAgree = 8).
  double stuck_agree_speed = 0.08;
  // THE IMU'S REST WITNESS (docs/2026-12-07-imu-motion-witness.md, pi/slam/imu_witness.hpp): one more piece of positive evidence for STUCK, one that
  // does not depend on what the camera sees. The input is the gyro's 1.5 to 6 Hz band rms over the last 0.5 s (OdomIn::imu_rms). On the carpet a
  // rover that rolls rocks in that band: creep at 3 to 5 cm/s 0.014 to 0.12 rad/s (floor-02/03/05, x-a), cruise 0.06 to 0.25, pivots 0.015 to 0.25, and
  // not one of 330 valid moving windows (14 train and 36 held-out runs) was under 0.008; wheels driven against the carpet with nothing moving read 0.002 to
  // 0.003 once the first second of strain is over (floor-03, 10 s), wheels in the air the same, a rover at rest 0.000. STUCK from this needs the
  // wheels driven for imu_rest_drive_s (the breakaway's strain is not rest: carpet starts take up to a second, 0.8 s measured, and the onset's
  // own jolt keeps the band loud for 1.2 s on floor-03) and the band quiet on every window for imu_rest_quiet_s, with the gyro turn and the sonar
  // still; a window that is not whole (the IMU's dropouts) breaks the count. A good floor fit that says the body moves (over stuck_floor_speed)
  // outvotes it, and ends the IMU's STUCK on two frames; the band over imu_rest_release_rms (twice the threshold) on two frames ends it too. It
  // never moves the pose: it only raises the flag that zeroes v and w with stuck_v_sigma. 0 imu_rest_rms = off (the twin: its gyro has no
  // vibration, so a moving twin reads quiet; and every caller that gives no IMU window, which never has a valid one).
  double imu_rest_rms = 0.008;          // rad/s: the band is "quiet" under this (a quarter of the weakest creep window, 3 to 4 times the stall's floor)
  double imu_rest_release_rms = 0.016;
  double imu_rest_quiet_s = 1.0;        // quiet on every frame for this long
  double imu_rest_drive_s = 1.5;        // with the wheels driven for this long
  double slip_ratio = 0.6;
  int slip_frames = 3;
  double slip_release_ratio = 0.8;
  // SLIP ends only on slip_frames CONSECUTIVE driven frames whose comparable floor fit reads slip_release_ratio or more: a driven frame with no
  // such fit starts the count again. Where the fits stop (the twin's blind part of a final leg after a hold, docs/2026-12-24-gains-and-corridor.md)
  // SLIP set in the hold stayed set for the rest of the leg, 10 s of driving, and its process noise (slip_noise_factor) took the gains' sd from 0.03
  // to 0.11, so that every sonar frame moved them by the step limit. With this > 0 a frame without a fit neither counts nor starts the count again,
  // and SLIP ends once no comparable fit has come for this long (no evidence of slip is not slip). 0: as before.
  double slip_stale_s = 0;
  double slip_min_speed = 0.05;
  double slip_settle_s = 0.5;        // the model's target must have held this long (the lag of speeding up is not slip)
  double slip_min_quality = 0.5, slip_max_rms_px = 0.45;
  int vision_lost_frames = 8;
  // The drive's own camera speed as a forward measurement where the regular one is missing (drive_scale.hpp, rover.conf slam_drive_scale). Off by default.
  DriveScaleConfig drive_scale;
  // The counts of the rules that keep a poor floor fit from wrecking the filter (grouped here for the struct's padding; see the header's doc).
  int fwd_min_inliers = 20;          // a floor forward measurement needs a fit this good (0 = any)
  int fwd_strong_inliers = 35;       // a fit this good is believed whatever its sign
  int stuck_min_inliers = 25;        // STUCK's good still fit (0 = the old single-frame test)
  int stuck_mean_frames = 3;         // good frames in the mean, at least; they must be less than stuck_mean_gap_s apart
  int stuck_loose_inliers = 8;       // the loosest fit that may end a camera-raised STUCK (see stuck_loose_speed; 0 = that rule is off)
  int stuck_agree_frames = 8;      // the frames whose fits and model must agree on motion to end a camera-raised STUCK (see stuck_agree_speed; 0 = off)
  int slip_min_inliers = 20;         // and the fit good by its own numbers (0 = any fit that passed the filter's own gate)
  int gain_stall_frames = 6;         // the window of gain_stall_share (the twin's held body: a forward measurement in one frame of two to five, 1 cm of the model's travel each)
  bool gyro_first = true;            // the gyro carries the heading (see "THE GYRO FIRST" above)
  bool gyro_first_fuse = true;       // and the camera's turns still go into w (above)
  bool gain_turn_diff_only = true;   // a turn measurement (the gyro's, the camera's) teaches the gains' DIFFERENCE only, never their common part (the speed's scale)
  bool gain_rules = true;          // false: the filter as it was before (the gains learn in any frame, any size of step, inside gain_min..gain_max)
  // The sonar's range-rate teaches the gains only while the stall window (gain_stall_share) has enough of the model's travel to judge, and then not
  // in a stall (rover-bot#149, docs/2026-12-21-final-leg-stall.md). On a held body its reading was used in bursts of two or three frames two seconds
  // apart, each frame moving the gains by their step limit (0.103 to 0.067 in two bursts), too few for the window to judge. Driving at a surface it
  // is used frame after frame and teaches them as before. Without it (false) the twin's gains, which only the sonar taught while exploring, were
  // never learnt and their sd (and the pose's) grew to the soft limit: the pose read UNCERTAIN in most runs. false: it never teaches them.
  bool sonar_gains = true;
  // The floor's forward fit under the same rule as the sonar's (above): it teaches the gains only while the stall window can judge. Without it a held
  // body's sparse fits (one in ten frames, a window of 10 to 30 mm of the model's travel against gain_stall_min_m's 40) read no motion and each moved
  // the gains by the step limit: 0.088 to 0.061 in the twin's hold 0.2 05#0 (docs/2026-12-24-gains-and-corridor.md). Off by default: where the floor's
  // fits are sparse while driving the gains would learn less, which only a twin batch and a floor session can judge.
  bool gain_fwd_judged = false;
  // The cheap form of it: while the stall window cannot judge, only a fit that, with the window, reads under gain_stall_share of the model's travel does not
  // teach the gains; any other teaches as before. A held body's few fits are all of that kind (the twin's hold A 03#2 of 2026-12-24: five of them, a window
  // of 34 mm against gain_stall_min_m's 40, 0.088 to 0.061). On the real floor's recordings it holds back under 1 % of the frames that teach, where
  // gain_fwd_judged holds back a quarter: at the drive's usual level the window seldom has 40 mm (docs/2026-12-25-gains-in-a-hold-no-range.md). Off.
  bool gain_low_judged = false;
  bool gap_witness = true;          // in a gyro gap the heading advances by the best witness (the camera's far-field turn, else the gyro's last rate, else the model)
  double gap_far_scale = 0.94;       // the far field reads 1.03 to 1.10 (mean 1.06) of the gyro's turn in the 7 real pivots round the 2026-12-09 gaps: its turn is scaled back
  double gap_max_s = 0.5;            // a gyro gap is the gyro away for up to this long after it delivered (the hub's restarts: 0.27 to 0.33 s, every one of the 17 on 2026-12-09); longer: the model, as before
  // NO GYRO (a filter that has had no gyro frame at all: an IMU that is not there, rover-bot#240): the heading advances by the far field's turn (less the head's)
  // whenever it is valid, as in a gap, and not by the speed state's w (which lags the turn by a frame at each end of a pivot and left 5 degrees a pivot on the
  // real recordings, always the same way: docs/2026-12-15-sensor-presence.md). The scale is the far field's reading of the real pivots against their gyro.
  // Where it has no turn the model turns the heading, with nogyro_blind_rel of its turn as its sd (it was trusted at nothing before). Off: the filter as it was.
  bool nogyro_far_primary = true;
  double nogyro_after_s = 1.0;  // (no gyro frame in this long since the filter began)
  double nogyro_far_scale = 0.955;  // the far field's turn reads 1.047 of the gyro's over 608 real pivots (49,511 degrees): the camera sits 0.13 m ahead of the wheels and far points are 2 to 4 m off
  // Where the far field has none, the floor fit's turn (the fit that passes the filter's own gate and the sideways check) is the next witness: over the real
  // pivots it reads 0.94 to 0.98 of the gyro's at q >= 0.3 and 12 inliers, within 0.4 to 0.7 degrees a frame (a pivot turns 2 to 3 degrees a frame).
  double nogyro_floor_scale = 0.96;
  // And where neither has one, the wheels' model turns the heading and is wrong by 0.4 to 2.5 times the turn on the real recordings (rms 0.85): that share is its sd.
  double nogyro_blind_rel = 0.8;
  double gap_rate_hold_s = 0.0;     // the gyro's last rate is held this long into a gap where the camera has no turn (off: worse than the model on the twin's plant, no nearer the camera on the real gaps: see the doc)
  double lost_pos_sigma_m = 1.0, lost_heading_sigma_rad = 0.5;                 // the hard limit: LOST
  double uncertain_pos_sigma_m = 0.5, uncertain_heading_sigma_rad = 0.25;       // the soft one: UNCERTAIN (the filter's sd is the start's and the whole drift since)
  // THE START'S SD (not a setting: main.cpp sets it for each start). A start that places the rover in a saved map by a word that has an uncertainty
  // (`load --at-home`, a join's carried pose, a saved pose after a power cut: start_rule.hpp place_start) begins the pose's covariance at these sds
  // (round in x and y, uncorrelated) instead of at nothing, so that the pose published, the explorer and the flags have it from the first frame and
  // the fixes (a station's match, the home marker) bring it down as they do any drift. 0: a start that knows where it is (a new map's origin).
  double start_sd_pos_m = 0, start_sd_heading_rad = 0;
  double max_dt_s = 1.0;            // a frame interval longer than this has its process noise scaled by dt/max_dt (never less)
  // POSE FIXES (apply_fix): the gate on the fix's whole innovation, as a multiple of the chi-square 99.7 % point for its number of rows (9.0, 11.8, 14.2),
  // and the heading's rule: a fix's heading row is used only while the filter's own heading sd is over this (the gyro carries the heading, and its sd is
  // 0.2 degrees: a heading row of a picture's 2 degrees would only drag it; the sd grows past this when the gyro has been away).
  double fix_gate_scale = 1.0;
  double fix_heading_min_sd_rad = 0.02;

  // The simulated twin's values where they are not the real rover's (sim/rover.xml): its motors' deadband is 0.8 V and has no
  // left-pivot extra, and its floor fit is exact, so the head's turn comes through whole (gain 1, no forward response) with the
  // camera 0.05 m ahead of the pan axis. Selected by `slam_odom_profile = twin` and by the twin's tests.
  // The twin's motors, from its own truth log (docs/2026-12-11-twin-drive-scale.md: speed 0.273 and 0.138 m/s at 3.97 and 2.43 V): a gain of
  // 0.0877 m/s per V and a deadband of 0.86 V. The priors were 0.07 and 0.8 V and, with the learner on in every frame, the pivots (the
  // wheels turn at 0.57 of a straight's speed in one, from the caster's scrub) took the gain to 0.047 in the first one and the deadband to
  // its clamp by the fourth: the estimate's straight legs ran at 0.6 to 0.8 of the truth.
  static OdomConfig twin() {
    OdomConfig c;
    c.gain0 = 0.0877;
    c.gain_sigma0 = 0.02;  // the prior is the twin's own value, not a guess: with the rules on the gains learn only in a steady straight, and the
                           // surface layer (mapper.hpp surface_max_sigma_gain 0.03) stamps only from a frame whose gains' sd is under 0.03
    c.deadband0 = 0.86;
    c.deadband_sigma0 = 0.3;
    c.deadband_max = 1.3;
    c.left_pivot_extra_v = 0.0;
    c.far_turn_rel = 1.0;
    c.floor_turn_rel = 0.1;
    c.pan_turn_gain = 1.0;
    c.pan_lever_fwd_m = 0.0;
    c.pan_lever_left_m = 0.05;
    // The twin's pivots are not the straights' (the wheels turn slower in one): the gains must not learn in a pivot, nor from a turn
    // measurement's sum (the rover profile's rules). The floor fit is exact where the floor has texture, but the twin's carpet had none
    // and the few fits it gave read 2.3 to 3.6 times the truth.
    c.gain_rules = true;
    c.gain_turn_diff_only = true;
    c.gain_sigma_max = 0;
    c.fwd_min_inliers = 0;
    c.slip_min_inliers = 0;
    c.imu_rest_rms = 0.0;  // the twin's gyro has no vibration: a moving twin would read quiet
    c.stuck_imu_veto_rms = 0.0;
    // The twin profile is the old filter without a gyro (rover-bot#240): its scripted tours and clips (test_stations_bus, test_odometry_twin) are
    // bounds on it, and the twin's far field is a pure rotation of exact walls that the rover's no-gyro heading (calibrated on real
    // recordings) is not tuned for. The rover profile, and a rehearsal on it, get the far-field heading.
    c.nogyro_far_primary = false;
    return c;
  }

  // The twin's settings as twin() was before rover-bot#46: the gain rules off, the old priors (gain 0.07, deadband 0.8 V). For the host
  // tests' twin clips recorded WITHOUT the gyro (pi/slam/testdata/twin: imu_status=off), which test the learner where the wheels and the
  // camera are the only source of the heading. The gain rules assume the gyro carries the heading: a pivot then teaches the motor model
  // nothing, and a model that turns 1/0.57 too fast in a pivot (the twin's caster scrub; the model has no pivot scale) is corrected by the
  // gyro. Without the gyro the model's turn is the heading, and only a learner that learns in a pivot gets it right (corner clips: 0.07
  // and 2.7 degrees of end heading with it, 4.85 and 5.74 without). The live twin has the gyro and uses twin(), with the rules on.
  static OdomConfig twin_gyroless() {
    OdomConfig c = twin();
    c.gain0 = 0.07;
    c.gain_sigma0 = 0.04;
    c.deadband0 = 0.8;
    c.gain_rules = false;
    c.gain_turn_diff_only = false;
    c.nogyro_far_primary = false;  // "the filter as it was": these clips' bounds are the learner's, not the far-field heading's (rover-bot#240: test_odometry_twin)
    return c;
  }
};

// One piece of a frame's interval with one State: how long, the applied PWM (signed, 0..255 scale) of
// each wheel, the pack voltage.
struct WheelSeg {
  double dt_s = 0;
  double pwm_l = 0, pwm_r = 0;
  double pack_v = 0;
};
constexpr int kMaxWheelSegs = 24;

// Everything the filter takes for one frame (from the frame before to this one); the library builds it
// from the front end's output, the gyro, the pan and the bus (slam_lib.hpp).
struct OdomIn {  // NOLINT(clang-analyzer-optin.performance.Padding)
  std::int64_t t_ns = 0;
  double dt_s = 0;          // since the frame before; 0 on the first frame
  WheelSeg segs[kMaxWheelSegs];
  int n_segs = 0;
  bool wheels_known = false;  // State covered the whole interval (else the rest is taken as no drive)

  bool have_prev = false;   // the tracker had a frame before
  bool no_motion = false;
  bool floor_valid = false;
  double floor_fwd_m = 0, floor_left_m = 0, floor_turn_rad = 0;
  int floor_inliers = 0;
  double floor_quality = 0;
  double floor_rms_px = 0;       // the fit's rms residual: 0.1-0.25 on a clean fit on the twin, 0.5-0.7 at a texture boundary
  bool floor_calibrated = false;
  bool far_valid = false;
  double far_turn_rad = 0;
  bool pan_valid = false;
  double pan_rad = 0;         // the head's angle over the frame (mean), + to the left
  double pan_change_rad = 0;  // its change over the frame
  bool gyro_valid = false;
  double gyro_turn_rad = 0;
  bool range_valid = false;   // a reading at both ends of the interval
  double range_m = 0, range_prev_m = 0;
  bool imu_valid = false;     // the gyro's band rms over the half second up to this frame is whole (imu_witness.hpp); false: no evidence
  double imu_rms = 0;         // rad/s, 1.5 to 6 Hz, the three axes together
};

struct OdomOut {  // NOLINT(clang-analyzer-optin.performance.Padding)
  bool valid = false;       // the filter has an estimate for this frame
  std::int64_t t_ns = 0;
  double x = 0, y = 0, heading = 0;   // m, m, rad in (-pi, pi]
  double v = 0, w = 0;
  double gain_l = 0, gain_r = 0, deadband = 0, gyro_bias = 0;
  double pose_cov[9] = {0, 0, 0, 0, 0, 0, 0, 0, 0};  // x, y, heading, row-major
  double sigma_v = 0, sigma_w = 0, sigma_gain_l = 0, sigma_gain_r = 0, sigma_deadband = 0, sigma_bias = 0;
  double model_v = 0;       // the motor model's target forward speed over the frame, from the gains before this frame's updates
  double pred_v = 0;        // the speed the model expected (with the lag), before the measurements
  double meas_v = 0;        // the floor's forward motion over dt, when one was used
  double slip_ratio = 0;    // meas_v / pred_v while both are over slip_min_speed, else 0
  double stuck_s = 0;       // how long the stuck conditions have held
  // The camera's turn over the frame (less the head's) against the gyro's (less the bias), rad, for the frames on which the gyro carried the
  // heading and the camera offered a turn; *_dev_valid says which. Reported, not fused (OdomConfig::gyro_first).
  double far_dev_rad = 0, floor_dev_rad = 0;
  bool far_dev_valid = false, floor_dev_valid = false;
  bool gyro_heading = false;  // the heading advanced by the gyro's turn on this frame
  int gap_source = 0;         // no gyro this frame (body moving): the heading advanced by 1 the camera's far-field turn, 2 the gyro's last rate, 3 the motor model, 4 (no gyro at all) the floor fit's turn; 0 not a gap frame
  double imu_rms = 0;       // OdomIn::imu_rms when it was valid (else 0)
  double imu_quiet_s = 0;   // how long the IMU's band has been quiet with the wheels driven (the witness's count)
  std::uint32_t flags = 0, events = 0, used = 0, gated = 0;
  bool driven = false;
  bool imu_stuck = false;   // the STUCK flag was raised by the IMU's witness (and is held by it)
  bool gain_stall = false;  // the gains were held on this frame by the stall window (OdomConfig::gain_stall_share)
  bool gain_open = false;   // and but for that window this frame could have taught them (a straight drive that has settled, no other hold)
  int stall_n = 0;          // the window: its frames, the motor model's travel over them and the forward measurements', m (at the frame's start)
  double stall_model_m = 0, stall_meas_m = 0;
  double ds_speed = 0;      // the drive's own camera speed, m/s (drive_scale.hpp; 0 when the switch is off or the drive has none yet)
  double ds_quality = 0;    // its quality figure, 0 to 1 (the ring's fill times how far under the error limit it is)
  bool ds_good = false;     // the drive's speed is good enough to be used
};

class OdometryFilter {  // NOLINT(clang-analyzer-optin.performance.Padding)
 public:
  // The state's entries: the pose, the forward and turning speed, the gains of the two sides, the deadband, the gyro's bias.
  enum OdomIndex { kX = 0, kY, kTh, kV, kW, kGL, kGR, kDb, kBias };

  explicit OdometryFilter(const OdomConfig& c = OdomConfig()) : cfg_(c) { reset(); }

  const OdomConfig& config() const { return cfg_; }
  std::uint64_t resets() const { return resets_; }

  void reset() {
    for (int i = 0; i < kOdomN; ++i) {
      x_[i] = 0;
      for (int j = 0; j < kOdomN; ++j) p_[i][j] = 0;
    }
    x_[kGL] = cfg_.gain0;
    x_[kGR] = cfg_.gain0 * cfg_.gain_right_ratio;
    x_[kDb] = cfg_.deadband0;
    p_[kX][kX] = p_[kY][kY] = std::fmax(1e-8, cfg_.start_sd_pos_m * cfg_.start_sd_pos_m);  // (the start's sd, OdomConfig above)
    p_[kTh][kTh] = std::fmax(1e-8, cfg_.start_sd_heading_rad * cfg_.start_sd_heading_rad);
    p_[kV][kV] = cfg_.v_sigma0 * cfg_.v_sigma0;
    p_[kW][kW] = cfg_.w_sigma0 * cfg_.w_sigma0;
    p_[kGL][kGL] = p_[kGR][kGR] = cfg_.gain_sigma0 * cfg_.gain_sigma0;
    p_[kDb][kDb] = cfg_.deadband_sigma0 * cfg_.deadband_sigma0;
    p_[kBias][kBias] = cfg_.bias_sigma0 * cfg_.bias_sigma0;
    init_ = false;
    v_prev_ = w_prev_ = pv_prev_ = pw_prev_ = pc_prev_ = 0;
    flags_ = 0;
    stuck_s_ = off_s_ = steady_s_ = prev_model_v_ = drive_s_ = rest_s_ = imu_rest_s_ = 0;
    moving_frames_ = slip_frames_ = slip_ok_frames_ = vision_missing_ = steady_ = 0;
    ratio_t_ns_ = 0;
    imu_quiet_s_ = 0;
    strong_frames_ = loud_frames_ = 0;
    strong_motion_ = imu_stuck_ = false;
    for (int i = 0; i < kMeasCount; ++i) refused_[i] = 0;
    ds_.reset();
    learn_s_ = 0;
    pivot_s_ = 1e9;
    pivoting_ = learn_ok_ = false;
    n_good_ = good_head_ = 0;
    good_age_s_ = 0;
    for (int i = 0; i < kLoose; ++i) loose_fwd_[i] = loose_dt_[i] = 0, loose_ok_[i] = false;
    loose_head_ = n_loose_ = 0;
    for (int i = 0; i < kStallWin; ++i) stall_win_[i] = StallEntry();
    stall_head_ = n_stall_ = fwd_meas_n_ = 0;
    fwd_meas_m_ = 0;
    stall_hold_ = false;
    stall_judged_ = false;
    gain_open_ = false;
    stall_n_ = 0;
    stall_model_m_ = stall_meas_m_ = 0;
    for (int i = 0; i < kAgree; ++i) agree_fit_[i] = agree_model_[i] = 0, agree_ok_[i] = false;
    agree_head_ = n_agree_ = 0;
    agree_motion_ = false;
    pan_quiet_s_ = 0;
    imu_moving_ = loose_motion_ = false;
    dt_ = 0;
    sd_flags();  // (a start's sd past the soft limit is UNCERTAIN from the first frame)
  }

  // Sets the start values of the gains (e.g. from the map's surface layer); keeps their prior sigma.
  void set_gains(double gl, double gr) {
    x_[kGL] = gl;
    x_[kGR] = gr;
  }

  // This frame's gains were held for a stall the forward measurements showed (OdomConfig::gain_stall_share).
  bool gain_stall_hold() const { return stall_hold_; }

  // One frame. The first call (dt_s == 0) starts the filter at the origin.
  void step(const OdomIn& in, OdomOut* out) {
    used_ = gated_ = events_ = 0;
    driven_ = false;
    pred_v_ = model_v_ = meas_v_ = ratio_ = 0;
    if (!init_) {
      init_ = true;
      last_t_ = in.t_ns;
      fill(in, out);
      return;
    }
    const double dt = in.dt_s;
    if (!(dt > 1e-4)) {  // time did not advance: nothing to do
      fill(in, out);
      return;
    }
    last_t_ = in.t_ns;
    dt_ = dt;
    predict(in, dt);

    const bool turning_gyro = in.gyro_valid && std::fabs(in.gyro_turn_rad - x_[kBias] * dt) > 0.004;
    turning_gyro_ = turning_gyro;
    // A body whose wheels have not been driven for rest_lock_s and which the model has at rest does not move: the camera's evidence
    // (the head's pan reads as a turn and a drive in the floor fit and the far field, whatever the pan constants) is not let move it
    // (the twin's tour_a without the gyro: 8 to 12 degrees of heading in a second at a stop; docs/2026-12-06-rest-lock.md). The gyro,
    // when it has one, still ends it: a push or a turn it feels is not locked out.
    const bool model_at_rest = !driven_ && std::fabs(x_[kV]) < cfg_.rest_lock_v && std::fabs(x_[kW]) < cfg_.rest_lock_w;
    rest_s_ = model_at_rest ? rest_s_ + dt : 0.0;
    const bool imu_rest_frame = cfg_.imu_rest_lock_s > 0 && cfg_.imu_rest_rms > 0 && !driven_ && in.imu_valid && in.imu_rms < cfg_.imu_rest_rms && !turning_gyro;
    imu_rest_s_ = imu_rest_frame ? imu_rest_s_ + dt : 0.0;
    const bool rest_locked = (cfg_.rest_lock_s > 0 && rest_s_ >= cfg_.rest_lock_s && !turning_gyro) ||
                             (cfg_.imu_rest_lock_s > 0 && imu_rest_s_ >= cfg_.imu_rest_lock_s);
    still_ = (in.have_prev && in.no_motion && !turning_gyro) || rest_locked;
    // The gyro first: it carries the heading when it delivers the frame, and the bias is learned only where the body is known to be at rest.
    gyro_heading_ = cfg_.gyro_first && in.gyro_valid && !still_;
    bias_ok_ = !cfg_.gyro_first || (still_ && !driven_);
    gturn_ = in.gyro_valid ? in.gyro_turn_rad : 0.0;
    far_dev_valid_ = floor_dev_valid_ = false;
    far_dev_ = floor_dev_ = 0;
    far_gap_ok_ = false;
    floor_gap_ok_ = false;
    far_gap_turn_ = 0;
    // A gap is the gyro going away after it was delivering (the hub's restarts: 0.3 s); a rover without a gyro is not in one, and keeps the model.
    if (!in.gyro_valid) since_gyro_s_ += dt;
    else since_gyro_s_ = 0;
    gap_frame_ = !in.gyro_valid && since_gyro_s_ <= cfg_.gap_max_s;
    if (in.gyro_valid) gyro_seen_ = true;
    else if (!gyro_seen_) blind_s_ += dt;
    // a filter that has had no gyro frame at all for nogyro_after_s (the real IMU's first valid frame comes 0.13 to 0.2 s in): the declared no-gyro mode
    // (a gyro that went away is a gap, above)
    nogyro_ = cfg_.nogyro_far_primary && !gyro_seen_ && blind_s_ >= cfg_.nogyro_after_s;
    if (in.gyro_valid) held_rate_ = still_ || dt <= 1e-4 ? 0.0 : (in.gyro_turn_rad - x_[kBias] * dt) / dt;  // the rate the gyro last carried a moving body at (held into a gap)
    // "Nearly still": the front end's still flag flickers at the noise floor when the body is held (sub-mm
    // fits); a fit of under stuck_floor_speed, turning less than stuck_floor_turn, counts for the stuck test.
    // While the head pans, the floor fit (taken out of the head's turn, camera_updates) is a body measurement
    // good to ~6 mm a frame: far too coarse to tell a stuck rover from one creeping at 4 cm/s (2.7 mm a frame),
    // so such a frame is no evidence for or against stillness for STUCK: the count keeps its value and the gyro
    // and the sonar can still end it. The evidence is the frames in which the head is quiet (the sweep's ends,
    // 0.2 to 0.3 s in each 0.7 s). A fit with a poor residual (real floor-03: the first frames after a sweep, 0.4
    // to 0.6 px against 0.05 to 0.2 for a still body) is no evidence either way.
    const bool pan_moving = in.pan_valid && std::fabs(in.pan_change_rad) >= cfg_.pan_still_rad;
    head_moving_ = pan_moving || (in.floor_valid && in.floor_rms_px > cfg_.stuck_rms_unsure_px && !still_);
    fit_still_ = still_ || (in.have_prev && !turning_gyro && !head_moving_ && in.floor_valid &&
                            std::fabs(in.floor_fwd_m) < cfg_.stuck_floor_speed * dt &&
                            std::fabs(in.floor_turn_rad) < cfg_.stuck_floor_turn * dt);
    nearly_still_ = fit_still_;
    strong_motion_ = false;
    // The gyro band's say on the fit's "about zero" (OdomConfig::stuck_imu_veto_rms), and the loose fits' (stuck_loose_speed).
    pan_quiet_s_ = pan_moving ? 0.0 : pan_quiet_s_ + dt;
    imu_moving_ = cfg_.stuck_imu_veto_rms > 0 && in.imu_valid && in.imu_rms >= cfg_.stuck_imu_veto_rms && drive_s_ >= cfg_.imu_rest_drive_s &&
                  pan_quiet_s_ >= cfg_.stuck_veto_head_quiet_s;
    loose_fwd_[loose_head_] = in.floor_fwd_m;
    loose_dt_[loose_head_] = dt;
    loose_ok_[loose_head_] = cfg_.stuck_loose_inliers > 0 && in.have_prev && in.floor_valid && in.floor_inliers >= cfg_.stuck_loose_inliers && !turning_gyro;
    loose_head_ = (loose_head_ + 1) % kLoose;
    if (n_loose_ < kLoose) ++n_loose_;
    loose_motion_ = false;
    if (n_loose_ >= kLoose) {
      // The MEDIAN speed of the usable frames (one wild fit, which a stall's noise has, moves a mean but not a median).
      int ok = 0, fwd = 0;
      double sp[kLoose], sp_min = 1e9;
      for (int i = 0; i < kLoose; ++i) {
        if (!loose_ok_[i]) continue;
        if (loose_fwd_[i] > 0) ++fwd;
        sp[ok++] = loose_fwd_[i] / loose_dt_[i];
        sp_min = std::fmin(sp_min, sp[ok - 1]);
      }
      if (ok == kLoose && fwd == ok && sp_min > cfg_.stuck_floor_speed) {
        for (int a = 1; a < ok; ++a) {  // insertion sort of at most six
          const double s = sp[a];
          int b = a;
          for (; b > 0 && sp[b - 1] > s; --b) sp[b] = sp[b - 1];
          sp[b] = s;
        }
        loose_motion_ = sp[ok / 2] > cfg_.stuck_loose_speed;
      }
    }
    // The model and the fit agree on sustained motion (OdomConfig::stuck_agree_frames): a ring of the last frames' fit speed and model speed.
    agree_motion_ = false;
    if (cfg_.stuck_agree_frames > 0) {
      agree_ok_[agree_head_] = driven_ && in.have_prev && in.floor_valid && cfg_.stuck_loose_inliers > 0 && in.floor_inliers >= cfg_.stuck_loose_inliers &&
                               !turning_gyro && std::fabs(model_v_) > cfg_.stuck_min_speed;
      agree_fit_[agree_head_] = in.floor_fwd_m / dt;
      agree_model_[agree_head_] = model_v_;
      agree_head_ = (agree_head_ + 1) % kAgree;
      if (n_agree_ < kAgree) ++n_agree_;
      const int n = cfg_.stuck_agree_frames < kAgree ? cfg_.stuck_agree_frames : kAgree;
      if (n_agree_ >= n) {
        double sp[kAgree];
        bool all = true;
        const double sign = model_v_ > 0 ? 1.0 : -1.0;
        for (int i = 0; i < n; ++i) {
          const int k = (agree_head_ - 1 - i + kAgree) % kAgree;  // the newest n frames
          if (!agree_ok_[k] || agree_model_[k] * sign <= 0) all = false;
          sp[i] = agree_fit_[k] * sign;
        }
        if (all) {
          for (int a = 1; a < n; ++a) {  // insertion sort of at most kAgree
            const double s = sp[a];
            int b = a;
            for (; b > 0 && sp[b - 1] > s; --b) sp[b] = sp[b - 1];
            sp[b] = s;
          }
          agree_motion_ = sp[n / 2] > cfg_.stuck_agree_speed;
        }
      }
    }
    if (cfg_.stuck_min_inliers > 0) {
      // Positive evidence only: the front end's "nothing moved", or good fits (with the head quiet) whose mean motion is nil.
      good_age_s_ += dt;
      if (good_age_s_ > cfg_.stuck_mean_gap_s) n_good_ = 0;
      bool mean_still = false;
      if (in.have_prev && in.floor_valid && !pan_moving && in.floor_inliers >= cfg_.stuck_min_inliers && in.floor_rms_px <= cfg_.stuck_max_rms_px &&
          in.floor_quality >= cfg_.stuck_min_quality) {
        good_fwd_[good_head_] = in.floor_fwd_m;
        good_dt_[good_head_] = dt;
        good_head_ = (good_head_ + 1) % kGoodMax;
        if (n_good_ < kGoodMax) ++n_good_;
        good_age_s_ = 0;
        // A good fit that reads the body moving: the camera's say outranks the IMU's quiet (the witness only adds to the evidence of rest).
        strong_motion_ = !turning_gyro && std::fabs(in.floor_fwd_m) > cfg_.stuck_floor_speed * dt;
        if (n_good_ >= cfg_.stuck_mean_frames) {
          double sf = 0, st = 0;
          for (int i = 0; i < n_good_; ++i) sf += good_fwd_[i], st += good_dt_[i];
          mean_still = st > 0 && std::fabs(sf / st) < cfg_.stuck_mean_speed;
        }
      }
      // (the fit's "about zero" does not count while the gyro band says the body is rolling: stuck_imu_veto_rms)
      nearly_still_ = still_ || (fit_still_ && mean_still && !imu_moving_);
    }
    // Wheels driven and nothing moving: the gains must not learn zero grip from it (a consider update). While STUCK
    // holds, that is every frame, panning or not.
    // A poor fit with the head still (a texture boundary: the twin's carpet edge) teaches nothing either.
    hold_ = driven_ && (fit_still_ || (head_moving_ && !pan_moving) || (flags_ & kFlagStuck) != 0);
    // A stall the camera's rest does not show: the forward measurements of the last frames read far under the model (OdomConfig::gain_stall_share).
    // The window sees it only once it holds more of the stall than of the driving before: what the stall's first frames taught is undone then.
    // Once seen it holds until the measurements read the body moving again (1.5 times the share, 0.45: still under the band's least grip, 0.48): a
    // window that dips back over the share for a frame or two of the stall, or has too few frames to say, would let the gains learn between holds.
    const bool was_held = stall_hold_;
    stall_hold_ = driven_ && stall_window_held(was_held, &stall_judged_);
    if (stall_hold_ && !was_held) stall_window_restore();
    gain_open_ = learn_ok_ && !hold_;
    hold_ = hold_ || stall_hold_;
    fwd_meas_m_ = 0;
    fwd_meas_n_ = 0;
    pre_gl_ = x_[kGL];
    pre_gr_ = x_[kGR];
    pre_db_ = x_[kDb];
    bool camera_used = false;
    if (still_) {
      // Nothing moved: v and w are zero. With the wheels driven that is STUCK, and the gains stay.
      const bool hold = driven_;
      zero_update(kV, cfg_.zero_v_sigma, hold);
      zero_update(kW, cfg_.zero_w_sigma, hold);
      used_ |= kMeasNoMotion;
      camera_used = true;
      ds_.reset();
      if (in.gyro_valid) {
        if (bias_ok_) rest_bias_update(in, dt);  // at rest the gyro's whole reading is its bias (the body's turn is nil: the zero update above)
        else gyro_update(in, dt);
      }
    } else {
      if (in.gyro_valid) gyro_update(in, dt);
      if (in.have_prev) camera_used = camera_updates(in, dt);
      if (cfg_.drive_scale.enabled && in.have_prev) drive_scale_step(in, dt);
      sonar_update(in, dt);
      // STUCK says the body is not moving, whatever the (panning, coarse) floor fit makes of this frame.
      if (flags_ & kFlagStuck) {
        zero_update(kV, cfg_.stuck_v_sigma, true);
        zero_update(kW, cfg_.stuck_w_sigma, true);
      }
    }
    if (still_) fwd_meas_n_ = 1;  // (the front end's "nothing moved" is a forward measurement of none)
    stall_window_push(dt);
    integrate_pose(dt);
    sanitize();
    update_flags(in, dt, camera_used);
    v_prev_ = still_ ? 0.0 : x_[kV];
    w_prev_ = still_ ? 0.0 : x_[kW];
    pc_prev_ = in.pan_valid ? in.pan_change_rad : 0.0;
    fill(in, out);
  }

  // A POSE FIX (PoseFix above), between two frames, on the thread that owns the filter. The covariance of the pose (and its correlations with the other
  // states) falls by what the fix supports, by the Joseph form with a gain on the pose only (a "consider" update: the speeds, the gains, the deadband
  // and the bias are not changed, and the pose's own mean is not either: that correction lives in the map frame's C, corrector.hpp). The fix is
  // gated against the filter's own covariance: a fix whose innovation is past the gate, or whose rows are degenerate, changes NOTHING. The heading
  // row is used only while the filter's heading sd is over cfg.fix_heading_min_sd_rad (the gyro had gaps), so a picture's heading never drags the
  // gyro's. LOST and UNCERTAIN are read off the new covariance at once (a station is where a LOST pose can be found again).
  FixResult apply_fix(const PoseFix& f) {
    FixResult r;
    r.flags_before = r.flags_after = flags_;
    r.pos_sd_before = r.pos_sd_after = std::sqrt(std::fmax(p_[kX][kX], p_[kY][kY]));
    r.head_sd_before = r.head_sd_after = std::sqrt(p_[kTh][kTh]);
    if (!init_) {
      r.why = kFixDegenerate;
      return r;
    }
    if (f.declare_sd_pos_m > 0 && f.declare_sd_head_rad > 0) {  // a person's word: the covariance is set, the pose's mean stays
      set_pose_cov(f.declare_sd_pos_m, f.declare_sd_head_rad, false);
      sd_flags();
      r.applied = true;
      r.why = kFixApplied;
      r.flags_after = flags_;
      r.pos_sd_after = std::sqrt(std::fmax(p_[kX][kX], p_[kY][kY]));
      r.head_sd_after = std::sqrt(p_[kTh][kTh]);
      return r;
    }
    const bool head_ok = r.head_sd_before >= cfg_.fix_heading_min_sd_rad;
    double H[3][3], iv[3], R[3];
    int m = 0;
    for (int k = 0; k < f.n && k < 3; ++k) {
      const PoseFixRow& w = f.rows[k];
      if (!(w.var > 0) || !std::isfinite(w.var) || !std::isfinite(w.innov)) continue;
      if (w.ah != 0 && !head_ok) {
        r.why = kFixHeadingSkipped;
        continue;
      }
      H[m][0] = w.ax;
      H[m][1] = w.ay;
      H[m][2] = w.ah;
      iv[m] = w.innov;
      double extra = 0;  // the pose's growth since the fix was measured
      if (f.have_then)
        for (int i = 0; i < 3; ++i) extra += H[m][i] * H[m][i] * std::fmax(p_[i][i] - f.cov_then[i * 3 + i], 0.0);
      R[m] = w.var + extra;
      ++m;
    }
    if (m == 0) {
      if (r.why != kFixHeadingSkipped) r.why = kFixNoRows;
      return r;
    }
    double A[3][kOdomN], S[3][3];
    for (int k = 0; k < m; ++k)
      for (int j = 0; j < kOdomN; ++j) A[k][j] = H[k][0] * p_[0][j] + H[k][1] * p_[1][j] + H[k][2] * p_[2][j];
    for (int k = 0; k < m; ++k)
      for (int l = 0; l < m; ++l) S[k][l] = H[l][0] * A[k][0] + H[l][1] * A[k][1] + H[l][2] * A[k][2] + (k == l ? R[k] : 0.0);
    double Si[3][3];
    if (!invert_small(S, m, Si)) {
      r.why = kFixDegenerate;
      return r;
    }
    double nis = 0;
    for (int k = 0; k < m; ++k)
      for (int l = 0; l < m; ++l) nis += iv[k] * Si[k][l] * iv[l];
    static const double kChi[3] = {9.0, 11.8, 14.2};
    r.nis = nis;
    r.gate = kChi[m - 1] * cfg_.fix_gate_scale;
    r.rows_used = m;
    for (int k = 0; k < m; ++k)
      if (H[k][2] != 0) r.heading_used = true;
    if (!(nis <= r.gate)) {
      r.why = kFixGated;
      return r;
    }
    double K[3][3];  // pose rows only
    for (int i = 0; i < 3; ++i)
      for (int l = 0; l < m; ++l) {
        double t = 0;
        for (int k = 0; k < m; ++k) t += (H[k][0] * p_[i][0] + H[k][1] * p_[i][1] + H[k][2] * p_[i][2]) * Si[k][l];
        K[i][l] = t;
      }
    double np[kOdomN][kOdomN];
    for (int i = 0; i < kOdomN; ++i)
      for (int j = 0; j < kOdomN; ++j) {
        double v = p_[i][j];
        for (int k = 0; k < m; ++k) {
          if (i < 3) v -= K[i][k] * A[k][j];
          if (j < 3) v -= A[k][i] * K[j][k];
        }
        if (i < 3 && j < 3)
          for (int k = 0; k < m; ++k)
            for (int l = 0; l < m; ++l) v += K[i][k] * S[k][l] * K[j][l];
        np[i][j] = v;
      }
    for (int i = 0; i < kOdomN; ++i)
      for (int j = 0; j <= i; ++j) p_[i][j] = p_[j][i] = 0.5 * (np[i][j] + np[j][i]);
    for (int i = 0; i < kOdomN; ++i)
      if (p_[i][i] < 1e-14) p_[i][i] = 1e-14;
    sd_flags();
    if ((flags_ & kFlagLost) && f.lost_floor_sd_pos_m > 0 && f.lost_floor_sd_head_rad > 0) {
      set_pose_cov(f.lost_floor_sd_pos_m, f.lost_floor_sd_head_rad, true);
      sd_flags();
    }
    r.applied = true;
    r.why = kFixApplied;
    r.flags_after = flags_;
    r.pos_sd_after = std::sqrt(std::fmax(p_[kX][kX], p_[kY][kY]));
    r.head_sd_after = std::sqrt(p_[kTh][kTh]);
    return r;
  }

  // For the tests: the state and covariance.
  const double* state() const { return x_; }
  double cov(int i, int j) const { return p_[i][j]; }

 private:
  static constexpr int kMeasCount = 7;
  static double wrap(double a) {
    const double two_pi = 6.283185307179586;
    a = std::fmod(a + 3.141592653589793, two_pi);
    if (a < 0) a += two_pi;
    return a - 3.141592653589793;
  }

  // ---- prediction ----
  void predict(const OdomIn& in, double dt) {
    double dv_dv0 = 1, dw_dw0 = 1;
    double dv_g[3] = {0, 0, 0}, dw_g[3] = {0, 0, 0};  // wrt gl, gr, db
    double v = x_[kV], w = x_[kW];
    const double gl = x_[kGL], gr = x_[kGR], db = x_[kDb];
    double covered = 0, tv = 0, max_target = 0;
    bool any_driven = false;
    for (int s = 0; s < in.n_segs && s < kMaxWheelSegs; ++s) {
      const WheelSeg& g = in.segs[s];
      if (g.dt_s <= 0) continue;
      advance(g.dt_s, g.pwm_l, g.pwm_r, g.pack_v, gl, gr, db, &v, &w, &dv_dv0, &dw_dw0, dv_g, dw_g, &tv, &max_target);
      covered += g.dt_s;
    }
    if (covered < dt - 1e-6) {  // State did not cover the interval: no drive for the rest
      advance(dt - covered, 0, 0, 0, gl, gr, db, &v, &w, &dv_dv0, &dw_dw0, dv_g, dw_g, &tv, &max_target);
    }
    // "Driven" is the wheels' voltage, not the model's speed: a stuck rover teaches the gains toward zero
    // grip, and its model speed would then say it was never driven.
    double max_volts = 0;
    bool pivot = false;
    for (int s = 0; s < in.n_segs && s < kMaxWheelSegs; ++s) {
      const WheelSeg& g = in.segs[s];
      if (g.dt_s <= 0) continue;
      const double pw = std::fmax(std::fabs(g.pwm_l), std::fabs(g.pwm_r));
      max_volts = std::fmax(max_volts, (g.pack_v - cfg_.drop_v) * pw / 255.0);
      if (g.pwm_l * g.pwm_r < 0 && std::fmin(std::fabs(g.pwm_l), std::fabs(g.pwm_r)) > 1.0) pivot = true;
    }
    any_driven = max_volts > cfg_.stuck_min_volts;
    driven_ = any_driven;
    model_v_ = tv / dt;
    pred_v_ = 0.5 * (v_prev_ + v);
    const bool held_rel = std::fabs(model_v_ - prev_model_v_) <= cfg_.gain_steady_rel * std::fmax(std::fabs(model_v_), 0.05);
    if (max_target > cfg_.stuck_min_speed && std::fabs(model_v_ - prev_model_v_) <= 0.15 * std::fmax(std::fabs(model_v_), 0.05)) steady_s_ += dt;
    else steady_s_ = 0;
    // The gains learn only on a straight drive that has held for a while and has not followed a pivot.
    pivoting_ = pivot;
    pivot_s_ = pivot ? 0.0 : pivot_s_ + dt;
    if (max_target > cfg_.stuck_min_speed && held_rel && !pivot) learn_s_ += dt;
    else learn_s_ = 0;
    learn_ok_ = !cfg_.gain_rules || (driven_ && !pivot && pivot_s_ >= cfg_.gain_pivot_hold_s && learn_s_ >= cfg_.gain_settle_s);
    prev_model_v_ = model_v_;

    // F: the identity but for the rows of v and w.
    double f[kOdomN][kOdomN];
    for (int i = 0; i < kOdomN; ++i)
      for (int j = 0; j < kOdomN; ++j) f[i][j] = i == j ? 1.0 : 0.0;
    f[kV][kV] = dv_dv0;
    f[kV][kGL] = dv_g[0];
    f[kV][kGR] = dv_g[1];
    f[kV][kDb] = dv_g[2];
    f[kW][kW] = dw_dw0;
    f[kW][kGL] = dw_g[0];
    f[kW][kGR] = dw_g[1];
    f[kW][kDb] = dw_g[2];
    double fp[kOdomN][kOdomN];
    for (int i = 0; i < kOdomN; ++i)
      for (int j = 0; j < kOdomN; ++j) {
        double a = 0;
        for (int k = 0; k < kOdomN; ++k) a += f[i][k] * p_[k][j];
        fp[i][j] = a;
      }
    for (int i = 0; i < kOdomN; ++i)
      for (int j = 0; j < kOdomN; ++j) {
        double a = 0;
        for (int k = 0; k < kOdomN; ++k) a += fp[i][k] * f[j][k];
        p_[i][j] = a;
      }
    p_[kW][kW] += sq(cfg_.w_step_rel * (w - x_[kW]));
    x_[kV] = v;
    x_[kW] = w;

    double infl = 1.0;
    if (flags_ & kFlagSlip) infl = cfg_.slip_noise_factor;
    if (in.n_segs == 0 || !in.wheels_known) infl *= cfg_.unknown_wheels_factor;
    const double tscale = dt > cfg_.max_dt_s ? dt / cfg_.max_dt_s : 1.0;
    const double q = dt * tscale;
    p_[kV][kV] += cfg_.q_v * cfg_.q_v * q * infl;
    p_[kW][kW] += cfg_.q_w * cfg_.q_w * q * infl;
    // The gains move together with the floor (q_gain, fast) and apart only as the motors do (q_gain_diff, slow):
    // process noise of a common part c on both and a differential part d of opposite sign.
    // (Frozen while nothing may teach them: their uncertainty does not grow in the pivots and the stops, to be spent at once in the next frame.)
    const double qg = learn_ok_ ? 1.0 : 0.0;
    const double qc = qg * cfg_.q_gain * cfg_.q_gain * q * infl, qd = qg * cfg_.q_gain_diff * cfg_.q_gain_diff * q * infl;
    p_[kGL][kGL] += qc + qd;
    p_[kGR][kGR] += qc + qd;
    p_[kGL][kGR] += qc - qd;
    p_[kGR][kGL] += qc - qd;
    p_[kDb][kDb] += cfg_.q_deadband * cfg_.q_deadband * q;
    p_[kBias][kBias] += cfg_.q_bias * cfg_.q_bias * q;
    p_[kX][kX] += cfg_.q_pose * cfg_.q_pose * q;
    p_[kY][kY] += cfg_.q_pose * cfg_.q_pose * q;
    p_[kTh][kTh] += cfg_.q_pose * cfg_.q_pose * q;
    // The previous speed enters the pose through the mean speed; its own variance is not in the state any more.
    const double sv2 = pv_prev_ * 0.25 * dt * dt;
    p_[kX][kX] += sv2;
    p_[kY][kY] += sv2;
  }

  // Advances v and w over one piece of constant PWM, and their derivatives wrt the previous v and w and
  // the parameters; adds the model's target forward speed times the time to *tv.
  void advance(double dt, double pwm_l, double pwm_r, double pack, double gl, double gr, double db, double* v, double* w,
               double* dv_dv0, double* dw_dw0, double* dv_g, double* dw_g, double* tv, double* max_target) const {
    const double volts = (pack > cfg_.drop_v ? pack - cfg_.drop_v : 0.0) / 255.0;
    if (pwm_l < 0 && pwm_r > 0) db += cfg_.left_pivot_extra_v;  // a left pivot: the right wheel forward, the left back
    const double ol = volts * std::fabs(pwm_l) - db, or_ = volts * std::fabs(pwm_r) - db;
    const double sl = pwm_l < 0 ? -1.0 : 1.0, sr = pwm_r < 0 ? -1.0 : 1.0;
    const bool on_l = ol > 0, on_r = or_ > 0;
    const double ul = on_l ? sl * gl * ol : 0.0, ur = on_r ? sr * gr * or_ : 0.0;
    const double dul_dg = on_l ? sl * ol : 0.0, dur_dg = on_r ? sr * or_ : 0.0;
    const double dul_dd = on_l ? -sl * gl : 0.0, dur_dd = on_r ? -sr * gr : 0.0;
    const double uv = 0.5 * (ul + ur), uw = (ur - ul) / cfg_.track_m;
    const double a = std::exp(-dt / cfg_.tau_s), b = 1.0 - a;
    *v = a * *v + b * uv;
    *w = a * *w + b * uw;
    *dv_dv0 *= a;
    *dw_dw0 *= a;
    dv_g[0] = a * dv_g[0] + b * 0.5 * dul_dg;
    dv_g[1] = a * dv_g[1] + b * 0.5 * dur_dg;
    dv_g[2] = a * dv_g[2] + b * 0.5 * (dul_dd + dur_dd);
    dw_g[0] = a * dw_g[0] - b * dul_dg / cfg_.track_m;
    dw_g[1] = a * dw_g[1] + b * dur_dg / cfg_.track_m;
    dw_g[2] = a * dw_g[2] + b * (dur_dd - dul_dd) / cfg_.track_m;
    *tv += uv * dt;
    const double m = std::fmax(std::fabs(ul), std::fabs(ur));
    if (m > *max_target) *max_target = m;
  }

  // ---- the camera's motion model ----
  // The camera's motion over a frame in its own axes at the start, for the body's mean speed over the
  // frame: s metres along the heading and dth radians of turn; pan the head's angle. fwd and left, and
  // their derivatives wrt s and dth.
  struct CamMotion {
    double fwd, left, dfwd_ds, dfwd_dth, dleft_ds, dleft_dth;
  };
  CamMotion cam_motion(double s, double dth, double pan) const {
    const double px = cfg_.head_ahead_m + cfg_.cam_ahead_of_head_m * std::cos(pan);
    const double py = cfg_.cam_ahead_of_head_m * std::sin(pan);
    const double ch = std::cos(0.5 * dth), sh = std::sin(0.5 * dth);
    const double dx = s * ch - dth * py - 0.5 * dth * dth * px;
    const double dy = s * sh + dth * px - 0.5 * dth * dth * py;
    const double ddx_ds = ch, ddy_ds = sh;
    const double ddx_dth = -0.5 * s * sh - py - dth * px, ddy_dth = 0.5 * s * ch + px - dth * py;
    const double cp = std::cos(pan), sp = std::sin(pan);
    CamMotion m;
    m.fwd = dx * cp + dy * sp;
    m.left = -dx * sp + dy * cp;
    m.dfwd_ds = ddx_ds * cp + ddy_ds * sp;
    m.dfwd_dth = ddx_dth * cp + ddy_dth * sp;
    m.dleft_ds = -ddx_ds * sp + ddy_ds * cp;
    m.dleft_dth = -ddx_dth * sp + ddy_dth * cp;
    return m;
  }

  // ---- updates ----
  // A scalar update: h the row of the measurement's Jacobian, innov = z - h(x), r its variance. consider
  // keeps the gains' and the deadband's values (their covariance is still used). kind indexes the refusal
  // count (-1: none); gate_it false takes the measurement whatever the innovation. Returns whether it was applied.
  // prior_cap_var >= 0: the gate sees at most that much of the state's own uncertainty (s - r_pure, r_pure being the measurement's
  // noise without the state's own variance that r may carry), so that it does not open wider as the state's uncertainty grows on
  // garbage (the weight the measurement gets is the full s's).
  bool update(const double (&h)[kOdomN], double innov, double r, int kind, bool gate_it, bool consider, double* nis_out = nullptr,
              double prior_cap_var = -1.0, double r_pure = 0.0) {
    double a[kOdomN];
    double s = r;
    for (int i = 0; i < kOdomN; ++i) {
      double t = 0;
      for (int j = 0; j < kOdomN; ++j) t += p_[i][j] * h[j];
      a[i] = t;
      s += h[i] * t;
    }
    if (!(s > 1e-18) || !std::isfinite(s) || !std::isfinite(innov)) return false;
    const double s_gate = (prior_cap_var >= 0 && s - r_pure > prior_cap_var) ? r_pure + prior_cap_var : s;
    double nis = innov * innov / s_gate;
    if (nis_out != nullptr) *nis_out = nis;
    if (gate_it && nis > cfg_.gate) {
      if (kind >= 0 && ++refused_[kind] >= cfg_.reacquire_after) {
        // Let it in, with the noise raised until it just passes.
        const double r2 = innov * innov / cfg_.gate - (s - r);
        if (r2 > r) {
          s = s - r + r2;
          used_ |= kMeasReacquired;
        } else {
          return false;
        }
      } else {
        return false;
      }
    }
    if (kind >= 0) refused_[kind] = 0;
    double k[kOdomN];
    for (int i = 0; i < kOdomN; ++i) k[i] = a[i] / s;
    if (consider || hold_ || !learn_ok_) k[kGL] = k[kGR] = k[kDb] = 0;
    if (!bias_ok_) k[kBias] = 0;  // the gyro's bias is learned at rest only (a moving rover's turn is not known well enough to say it)
    if (cfg_.gain_rules && cfg_.gain_turn_diff_only && h[kV] == 0 && (h[kW] != 0 || h[kBias] != 0)) {
      // A turn is the wheels' difference. What a turn measurement can say of their sum (the speed) is the model's error in the turn (the caster, the
      // scrub, a curve the gains do not make), and it ran both gains, and the deadband, to the edge of their band while the rover drove straight.
      const double m = 0.5 * (k[kGL] + k[kGR]);
      k[kGL] -= m;
      k[kGR] -= m;
      k[kDb] = 0;
    }
    if (cfg_.gain_rules && dt_ > 0) {
      // Slowly: a measurement moves a gain by at most gain_step_per_s of a second, the deadband by its own.
      if (cfg_.gain_step_per_s > 0) {
        const double m = std::fmax(std::fabs(k[kGL] * innov), std::fabs(k[kGR] * innov));
        const double lim = cfg_.gain_step_per_s * dt_;
        if (m > lim) k[kGL] *= lim / m, k[kGR] *= lim / m;
      }
      if (cfg_.deadband_step_per_s > 0) {
        const double m = std::fabs(k[kDb] * innov), lim = cfg_.deadband_step_per_s * dt_;
        if (m > lim) k[kDb] *= lim / m;
      }
    }
    // The pose is only dead-reckoned from the speeds: a measurement of this frame's speed must not reach back
    // into the pose of the frames before (their speeds were integrated as if known). Its covariance is still used.
    k[kX] = k[kY] = k[kTh] = 0;
    for (int i = 0; i < kOdomN; ++i) x_[i] += k[i] * innov;
    // Joseph form for any gain K: P - K a' - a K' + s K K'
    double np[kOdomN][kOdomN];
    for (int i = 0; i < kOdomN; ++i)
      for (int j = 0; j < kOdomN; ++j) np[i][j] = p_[i][j] - k[i] * a[j] - a[i] * k[j] + s * k[i] * k[j];
    for (int i = 0; i < kOdomN; ++i)
      for (int j = 0; j <= i; ++j) {
        const double m = 0.5 * (np[i][j] + np[j][i]);
        p_[i][j] = p_[j][i] = m;
      }
    return true;
  }

  void zero_update(int idx, double sigma, bool consider) {
    double h[kOdomN] = {0, 0, 0, 0, 0, 0, 0, 0, 0};
    h[idx] = 1;
    update(h, 0.0 - x_[idx], sigma * sigma, -1, false, consider);
  }

  void gyro_update(const OdomIn& in, double dt) {
    double h[kOdomN] = {0, 0, 0, 0, 0, 0, 0, 0, 0};
    h[kW] = 0.5 * dt;
    h[kBias] = dt;
    const double pred = 0.5 * dt * (w_prev_ + x_[kW]) + dt * x_[kBias];
    const double sig = cfg_.gyro_sigma;
    const double r = sig * sig + sq(cfg_.gyro_scale_sigma * in.gyro_turn_rad) + 0.25 * dt * dt * pw_prev_;
    mark(kMeasGyro, update(h, in.gyro_turn_rad - pred, r, 4, true, false));
  }

  static double sq(double v) { return v * v; }

  // The inverse of the m x m (m <= 3) symmetric positive matrix s by Gauss-Jordan; false when it is singular or not finite.
  static bool invert_small(const double (&s)[3][3], int m, double (&out)[3][3]) {
    double a[3][6];
    for (int i = 0; i < m; ++i)
      for (int j = 0; j < 2 * m; ++j) a[i][j] = j < m ? s[i][j] : (j - m == i ? 1.0 : 0.0);
    for (int c = 0; c < m; ++c) {
      int piv = c;
      for (int i = c + 1; i < m; ++i)
        if (std::fabs(a[i][c]) > std::fabs(a[piv][c])) piv = i;
      if (!(std::fabs(a[piv][c]) > 1e-18) || !std::isfinite(a[piv][c])) return false;
      if (piv != c)
        for (int j = 0; j < 2 * m; ++j) std::swap(a[c][j], a[piv][j]);
      const double d = a[c][c];
      for (int j = 0; j < 2 * m; ++j) a[c][j] /= d;
      for (int i = 0; i < m; ++i) {
        if (i == c) continue;
        const double f = a[i][c];
        for (int j = 0; j < 2 * m; ++j) a[i][j] -= f * a[c][j];
      }
    }
    for (int i = 0; i < m; ++i)
      for (int j = 0; j < m; ++j) out[i][j] = a[i][m + j];
    return true;
  }

  // The body is at rest (still_, the wheels not driven): its turn over the frame is nil, so the gyro's reading is the bias. The zero update on w
  // alone (0.01 rad/s) is three times looser than the gyro's own noise, which is why the bias is measured here and not through w.
  void rest_bias_update(const OdomIn& in, double dt) {
    double h[kOdomN] = {0, 0, 0, 0, 0, 0, 0, 0, 0};
    h[kBias] = dt;
    mark(kMeasGyro, update(h, in.gyro_turn_rad - x_[kBias] * dt, sq(cfg_.gyro_sigma), -1, false, false));
  }

  // A camera turn (less the head's) against the gyro's, when the gyro carries the heading: not fused, reported. True when it agrees within the
  // gate (it counts as the camera being heard from, for VISION_LOST), else it is counted as refused.
  bool turn_check(double cam_turn_rad, double r, double* dev, bool* valid) const {
    *dev = cam_turn_rad - (gturn_ - x_[kBias] * dt_);
    *valid = true;
    return *dev * *dev <= cfg_.gate * r;
  }

  // Marks a measurement used or gated (not both).
  void mark(int bit, bool applied) {
    if (applied) used_ |= static_cast<std::uint32_t>(bit);
    else gated_ |= static_cast<std::uint32_t>(bit);
  }

  // The drive's own camera speed (drive_scale.hpp): this frame's fit goes to the ring if it passes the weak gate, and on a frame of a good straight drive
  // on which the regular forward measurement was not applied the drive's speed is the forward measurement (its sd at least sigma_rel of itself).
  void drive_scale_step(const OdomIn& in, double dt) {
    const DriveScaleConfig& c = cfg_.drive_scale;
    const double pc = in.pan_valid ? in.pan_change_rad : 0.0;
    const double dth = dt * 0.5 * (w_prev_ + x_[kW]);
    const double body_turn = in.gyro_valid ? in.gyro_turn_rad - x_[kBias] * dt : dth;
    const bool straight = driven_ && !pivoting_ && std::fabs(body_turn) <= cfg_.fwd_max_turn_rad && std::fabs(pc) < cfg_.pan_still_rad &&
                          (flags_ & kFlagStuck) == 0;
    ds_.frame(c, straight, pivoting_, dt, in.floor_valid, in.floor_inliers, in.floor_quality, in.floor_rms_px, in.floor_fwd_m - cfg_.pan_lever_fwd_m * pc,
              in.floor_left_m);
    if (!straight || (used_ & kMeasFloorFwd) != 0 || !ds_.good(c)) return;
    const double pan = in.pan_valid ? in.pan_rad : 0.0;
    const double s = dt * 0.5 * (v_prev_ + x_[kV]);
    const CamMotion m = cam_motion(s, dth, pan);
    double h[kOdomN] = {0, 0, 0, 0, 0, 0, 0, 0, 0};
    h[kV] = m.dfwd_ds * 0.5 * dt;
    h[kW] = m.dfwd_dth * 0.5 * dt;
    const double r = sq(ds_.sigma(c) * dt) + 0.25 * dt * dt * pv_prev_;
    const bool ok = update(h, ds_.speed() * dt - m.fwd, r, -1, true, false);
    if (ok) used_ |= kMeasDriveScale;
    else gated_ |= kMeasDriveScale;
  }

  bool camera_updates(const OdomIn& in, double dt) {
    bool used_any = false;
    const double pan = in.pan_valid ? in.pan_rad : 0.0;
    // The head's turn over the frame, taken out of every camera measurement below. Its noise: a share of the turn
    // itself and of the change of its rate since the frame before (where the pan's timing matters).
    const double pc = in.pan_valid ? in.pan_change_rad : 0.0;
    const double pan_var = sq(cfg_.pan_turn_rel * pc) + sq(cfg_.pan_accel_rel * (pc - pc_prev_));

    // The turn from the far field (the better source standing still)...
    if (in.far_valid) {
      const double s_pred = dt * 0.5 * (v_prev_ + x_[kV]);
      double h[kOdomN] = {0, 0, 0, 0, 0, 0, 0, 0, 0};
      h[kW] = 0.5 * dt;
      const double pred = 0.5 * dt * (w_prev_ + x_[kW]);
      const double turn_mag = std::fmax(std::fabs(0.5 * dt * (w_prev_ + x_[kW])), std::fabs(in.floor_turn_rad));
      const double r = sq(cfg_.far_sigma) + sq(cfg_.far_parallax_per_m * std::fabs(s_pred)) +
                       sq(cfg_.far_turn_rel * turn_mag) + 0.25 * dt * dt * pw_prev_ + pan_var;
      bool ok;
      if (!in.gyro_valid && std::fabs(in.far_turn_rad - pc) < 0.5) {  // no gyro: the far field's turn is the heading's witness (integrate_pose)
        far_gap_ok_ = true;
        far_gap_turn_ = in.far_turn_rad - pc;
        far_gap_var_ = r - 0.25 * dt * dt * pw_prev_;  // its own noise, without the model's
      }
      if (gyro_heading_) {
        const bool agrees = turn_check(in.far_turn_rad - pc, r, &far_dev_, &far_dev_valid_);
        ok = cfg_.gyro_first_fuse ? update(h, in.far_turn_rad - pc - pred, r, 3, true, false) : agrees;
      } else {
        ok = update(h, in.far_turn_rad - pc - pred, r, 3, true, false);
      }
      mark(kMeasFarTurn, ok);
      used_any = used_any || ok;
    }
    // ...then the floor fit: its sideways motion must be what the turn and the lever arm say, or the fit
    // is not trusted this frame; if it passes, its turn (when the far field gave none) and its forward motion.
    // With the head panning the fit carries the head's rotation (pan_turn_gain, pan_lever_*): it is taken out.
    const bool floor_ok = in.floor_valid && in.floor_inliers >= cfg_.floor_min_inliers &&
                          in.floor_quality >= cfg_.floor_min_quality;
    if (!floor_ok) return used_any;
    if (cfg_.drop_floor_on_pan && std::fabs(pc) >= cfg_.pan_still_rad) return used_any;  // before 2026-12-06: the fit read the head as the body
    const double inl = 40.0 / static_cast<double>(in.floor_inliers > 0 ? in.floor_inliers : 1);
    // A fit whose residual is far above a clean one's is a poor fit whatever its inlier count: at the twin's
    // patch edge the residual was 0.5-0.7 px (clean: 0.1-0.25) while the speed read 2-3 times the true one.
    const double rms_f = in.floor_rms_px > cfg_.floor_rms_ok_px ? in.floor_rms_px / cfg_.floor_rms_ok_px : 1.0;
    const double scale = std::sqrt(inl > 1.0 ? inl : 1.0) * (1.0 + 2.0 * (1.0 - in.floor_quality)) *
                         (rms_f * rms_f * rms_f < 30.0 ? rms_f * rms_f * rms_f : 30.0);
    bool left_ok = true;
    {
      const double dth = dt * 0.5 * (w_prev_ + x_[kW]);
      const double s = dt * 0.5 * (v_prev_ + x_[kV]);
      const CamMotion m = cam_motion(s, dth, pan);
      double h[kOdomN] = {0, 0, 0, 0, 0, 0, 0, 0, 0};
      h[kV] = m.dleft_ds * 0.5 * dt;
      h[kW] = m.dleft_dth * 0.5 * dt;
      const double r = sq(cfg_.floor_left_sigma * scale) + sq(cfg_.lever_arm_sigma_m * dth) + sq(cfg_.pan_lever_sigma_m * pc) +
                       sq(cfg_.pan_lever_left_m * cfg_.pan_turn_rel * pc) + sq(cfg_.pan_lever_left_m * cfg_.pan_accel_rel * (pc - pc_prev_));
      // gated, never let in after refusals: a fit that fails the check is dropped
      const bool ok = update(h, in.floor_left_m - m.left - cfg_.pan_lever_left_m * pc, r, -1, true, false);
      mark(kMeasFloorLeft, ok);
      left_ok = ok;
      if (!ok && !cfg_.fwd_after_left_refusal) return used_any;
    }
    if (left_ok) {
      double h[kOdomN] = {0, 0, 0, 0, 0, 0, 0, 0, 0};
      h[kW] = 0.5 * dt;
      const double pred = 0.5 * dt * (w_prev_ + x_[kW]);
      const double turn_mag = std::fmax(std::fabs(pred), std::fabs(in.floor_turn_rad));
      const double r = sq(cfg_.floor_turn_sigma * scale) + sq(cfg_.floor_turn_rel * turn_mag) + 0.25 * dt * dt * pw_prev_ +
                       sq(cfg_.pan_turn_gain) * pan_var + sq(cfg_.pan_gain_sigma * pc);
      bool ok;
      if (nogyro_ && !far_gap_ok_) {  // no gyro and no far turn: this fit's turn is the heading's witness (integrate_pose)
        floor_gap_ok_ = true;
        floor_gap_turn_ = in.floor_turn_rad - cfg_.pan_turn_gain * pc;
        floor_gap_var_ = r - 0.25 * dt * dt * pw_prev_;
      }
      if (gyro_heading_) {
        const bool agrees = turn_check(in.floor_turn_rad - cfg_.pan_turn_gain * pc, r, &floor_dev_, &floor_dev_valid_);
        ok = cfg_.gyro_first_fuse ? update(h, in.floor_turn_rad - cfg_.pan_turn_gain * pc - pred, r, 2, true, false) : agrees;
      } else {
        ok = update(h, in.floor_turn_rad - cfg_.pan_turn_gain * pc - pred, r, 2, true, false);
      }
      mark(kMeasFloorTurn, ok);
      used_any = used_any || ok;
    }
    {
      const double dth = dt * 0.5 * (w_prev_ + x_[kW]);
      const double s = dt * 0.5 * (v_prev_ + x_[kV]);
      const CamMotion m = cam_motion(s, dth, pan);
      double h[kOdomN] = {0, 0, 0, 0, 0, 0, 0, 0, 0};
      h[kV] = m.dfwd_ds * 0.5 * dt;
      h[kW] = m.dfwd_dth * 0.5 * dt;
      const double rel = in.floor_calibrated ? cfg_.floor_rel_sigma : cfg_.floor_rel_sigma_uncalibrated;
      const double r_pure = sq(cfg_.floor_fwd_sigma * scale) + sq(rel * std::fabs(in.floor_fwd_m)) + sq(cfg_.pan_lever_sigma_m * pc) +
                            sq(cfg_.pan_lever_fwd_m * cfg_.pan_turn_rel * pc) + sq(cfg_.pan_lever_fwd_m * cfg_.pan_accel_rel * (pc - pc_prev_));
      const double r = r_pure + 0.25 * dt * dt * pv_prev_;
      meas_v_ = (in.floor_fwd_m - cfg_.pan_lever_fwd_m * pc) / dt;
      // Against the model's target speed, once the target has held for a while (the lag of the speeding up
      // is not slip); the gains in it are the ones learned before this frame.
      // SLIP is judged on good fits only, like the rest: a noisy fit reading under the model is not evidence of slip.
      const bool comparable = steady_s_ >= cfg_.slip_settle_s && std::fabs(model_v_) > cfg_.slip_min_speed &&
                              (cfg_.slip_min_inliers <= 0 || (in.floor_inliers >= cfg_.slip_min_inliers && in.floor_quality >= cfg_.slip_min_quality &&
                                                              in.floor_rms_px <= cfg_.slip_max_rms_px));
      if (comparable) {
        ratio_ = meas_v_ / model_v_;
        ratio_t_ns_ = last_t_;
      }
      // Whether the fit may speak about the forward motion at all (see OdomConfig::fwd_min_inliers).
      bool strong = true, usable = true;
      if (cfg_.fwd_min_inliers > 0) {
        strong = in.floor_inliers >= cfg_.fwd_strong_inliers && in.floor_rms_px <= cfg_.fwd_strong_rms_px && in.floor_quality >= cfg_.fwd_strong_quality;
        const bool good = in.floor_inliers >= cfg_.fwd_min_inliers && in.floor_quality >= cfg_.fwd_min_quality && in.floor_rms_px <= cfg_.fwd_max_rms_px;
        const double body_turn = in.gyro_valid ? in.gyro_turn_rad - x_[kBias] * dt : dth;
        const bool turning = std::fabs(body_turn) > cfg_.fwd_max_turn_rad || pivoting_;
        const bool commanded = std::fabs(model_v_) > cfg_.fwd_sign_min_speed;
        const bool sign_ok = !commanded || meas_v_ * model_v_ >= 0;
        usable = good && !turning && (sign_ok || strong);
      }
      if (usable) {
        // (With the rules on a refusal is never let in after a few: the garbage that fails the gate is not a changed floor.)
        const bool low = cfg_.gain_low_judged && reads_held(in.floor_fwd_m - cfg_.pan_lever_fwd_m * pc, dt);
        const bool ok = update(h, in.floor_fwd_m - m.fwd - cfg_.pan_lever_fwd_m * pc, r, (strong && !cfg_.gain_rules) ? 0 : -1, true,
                               (cfg_.gain_fwd_judged || low) && !stall_judged_, nullptr, cfg_.gain_rules ? sq(cfg_.fwd_prior_sigma_max_m) : -1.0, r_pure);
        mark(kMeasFloorFwd, ok);
        used_any = used_any || ok;
        if (ok) {
          fwd_meas_m_ += in.floor_fwd_m - cfg_.pan_lever_fwd_m * pc;
          ++fwd_meas_n_;
        }
      } else {
        gated_ |= kMeasFloorFwd;  // offered and not believed
      }
    }
    return used_any;
  }

  void sonar_update(const OdomIn& in, double dt) {
    // Conditions (docs/slam.md): head at centre, a reading on one object (no jump for a few frames),
    // driving roughly at it.
    bool ok = in.range_valid && (!in.pan_valid || std::fabs(in.pan_rad) < cfg_.sonar_pan_max_rad) &&
              in.range_m > cfg_.sonar_min_m && in.range_m < cfg_.sonar_max_m;
    if (ok) {
      const double d = in.range_m - in.range_prev_m;
      if (std::fabs(d) > cfg_.sonar_jump_m) {
        steady_ = 0;
        ok = false;
      } else {
        ++steady_;
      }
    } else {
      steady_ = 0;
    }
    if (!ok || steady_ < cfg_.sonar_steady_frames) return;
    const double dth = dt * 0.5 * (w_prev_ + x_[kW]);
    const double s = dt * 0.5 * (v_prev_ + x_[kV]);
    if (std::fabs(s / dt) < cfg_.sonar_min_speed || std::fabs(dth) > cfg_.sonar_max_turn) return;
    // Driving at the surface: the range falls by the distance driven. Backing away, it grows.
    const double z = in.range_prev_m - in.range_m;
    double h[kOdomN] = {0, 0, 0, 0, 0, 0, 0, 0, 0};
    h[kV] = 0.5 * dt;
    const double r = sq(cfg_.sonar_sigma_m) + sq(cfg_.sonar_rel_sigma * s) + 0.25 * dt * dt * pv_prev_;
    const bool used = update(h, z - s, r, 5, true, !cfg_.sonar_gains || !stall_judged_);
    mark(kMeasSonar, used);
    if (used) {
      fwd_meas_m_ += z;
      ++fwd_meas_n_;
    }
  }

  struct StallEntry {  // (one frame of the window)
    std::int64_t t_ns = 0;
    double model_m = 0, meas_m = 0;
    double gl = 0, gr = 0, db = 0;  // the gains and the deadband before the frame's measurements
  };
  // The window of OdomConfig::gain_stall_share: one entry for each frame with a forward measurement used, the model's travel and the measurements'
  // (their mean), and the gains before the frame.
  void stall_window_push(double dt) {
    if (cfg_.gain_stall_share <= 0 || fwd_meas_n_ == 0) return;
    StallEntry& e = stall_win_[stall_head_];
    e.t_ns = last_t_;
    e.model_m = model_v_ * dt;
    e.meas_m = fwd_meas_m_ / fwd_meas_n_;
    e.gl = pre_gl_;
    e.gr = pre_gr_;
    e.db = pre_db_;
    stall_head_ = (stall_head_ + 1) % kStallWin;
    if (n_stall_ < kStallWin) ++n_stall_;
  }
  // The window: the last gain_stall_frames entries, none older than gain_stall_window_s (fewer when there are fewer). Returns how many, and the oldest.
  int stall_window(const StallEntry** oldest) const {
    int n = 0;
    *oldest = nullptr;
    for (int k = 1; k <= n_stall_ && n < cfg_.gain_stall_frames && n < kStallWin; ++k) {
      const StallEntry& e = stall_win_[(stall_head_ - k + kStallWin) % kStallWin];
      if (static_cast<double>(last_t_ - e.t_ns) > cfg_.gain_stall_window_s * 1e9) break;
      *oldest = &e;
      ++n;
    }
    return n;
  }
  // The measurements' travel over the window, along the model's, under gain_stall_share of it (under 1.5 times that to stay held).
  // *judged: the window holds enough of the model's travel to say (gain_stall_min_m; always, with the window off).
  bool stall_window_held(bool was_held, bool* judged) {
    *judged = cfg_.gain_stall_share <= 0;
    stall_n_ = 0;
    stall_model_m_ = stall_meas_m_ = 0;
    if (cfg_.gain_stall_share <= 0) return false;
    const StallEntry* oldest = nullptr;
    const int n = stall_window(&oldest);
    double model = 0, meas = 0;
    for (int k = 1; k <= n; ++k) {
      const StallEntry& e = stall_win_[(stall_head_ - k + kStallWin) % kStallWin];
      model += std::fabs(e.model_m);
      meas += (e.model_m >= 0 ? 1.0 : -1.0) * e.meas_m;
    }
    stall_n_ = n;
    stall_model_m_ = model;
    stall_meas_m_ = meas;
    if (n == 0) return false;
    if (model < cfg_.gain_stall_min_m) return was_held;  // (too little to say: as it was)
    *judged = true;
    return meas < (was_held ? 1.5 : 1.0) * cfg_.gain_stall_share * model;
  }
  // The window with this frame's forward measurement added reads under gain_stall_share of the model's travel (OdomConfig::gain_low_judged).
  bool reads_held(double meas_m, double dt) const {
    const double z = (model_v_ >= 0 ? 1.0 : -1.0) * meas_m;
    return stall_meas_m_ + z < cfg_.gain_stall_share * (stall_model_m_ + std::fabs(model_v_) * dt);
  }
  // The gains and the deadband back to what they were before the oldest frame of the window (the stall's first frames, before it was seen).
  void stall_window_restore() {
    const StallEntry* oldest = nullptr;
    if (stall_window(&oldest) == 0 || oldest == nullptr) return;
    x_[kGL] = oldest->gl;
    x_[kGR] = oldest->gr;
    x_[kDb] = oldest->db;
  }

  // ---- the pose ----
  void integrate_pose(double dt) {
    double vbar, wbar;
    double half = 0.5 * dt;  // d(vbar)/d(v), d(wbar)/d(w): the average of the speeds before and after
    if (still_) {
      vbar = wbar = 0;
      half = 0;
    } else {
      vbar = 0.5 * (v_prev_ + x_[kV]);
      wbar = 0.5 * (w_prev_ + x_[kW]);
    }
    const double s = vbar * dt;
    // The gyro first: the heading advances by what the gyro measured (less its bias), not by the filter's turning rate.
    const bool gh = gyro_heading_ && !still_;
    double dth = gh ? gturn_ - x_[kBias] * dt : wbar * dt;
    // A gyro gap with the body moving (the hub restarts: 0.3 s, inside a pivot 20 degrees): the heading takes the best witness there is, not the
    // motor model's pivot rate (which ran 2 to 20 degrees a gap past what the camera saw: docs/2026-12-09-heading-across-gyro-gaps.md).
    gap_source_ = 0;
    double gap_var = 0;
    if (nogyro_ && !still_) {
      if (far_gap_ok_) {
        dth = cfg_.nogyro_far_scale * far_gap_turn_;
        gap_source_ = 1;
        gap_var = far_gap_var_;
      } else if (floor_gap_ok_) {
        dth = cfg_.nogyro_floor_scale * floor_gap_turn_;
        gap_source_ = 4;
        gap_var = floor_gap_var_;
      } else {
        gap_source_ = 3;
        gap_var = sq(cfg_.nogyro_blind_rel * dth);  // the wheels' open-loop turn, honestly uncertain
      }
    } else if (cfg_.gap_witness && cfg_.gyro_first && !gh && !still_ && gap_frame_) {
      if (far_gap_ok_) {
        dth = cfg_.gap_far_scale * far_gap_turn_;
        gap_source_ = 1;
        gap_var = far_gap_var_;
      } else if (since_gyro_s_ <= cfg_.gap_rate_hold_s && held_rate_ * wbar >= 0) {
        const double hold = held_rate_ * dt;
        if (std::fabs(hold) < std::fabs(dth)) dth = hold;  // never faster than the gyro was
        gap_source_ = 2;
        gap_var = sq(0.3 * dth);
      } else {
        gap_source_ = 3;
      }
    }
    const double thm = x_[kTh] + 0.5 * dth;
    const double c = std::cos(thm), sn = std::sin(thm);
    x_[kX] += s * c;
    x_[kY] += s * sn;
    x_[kTh] = wrap(x_[kTh] + dth);
    double f[kOdomN][kOdomN];
    for (int i = 0; i < kOdomN; ++i)
      for (int j = 0; j < kOdomN; ++j) f[i][j] = i == j ? 1.0 : 0.0;
    f[kX][kTh] = -s * sn;
    f[kX][kV] = half * c;
    f[kX][kW] = -s * sn * 0.25 * dt * (half > 0 ? 1.0 : 0.0);
    f[kY][kTh] = s * c;
    f[kY][kV] = half * sn;
    f[kY][kW] = s * c * 0.25 * dt * (half > 0 ? 1.0 : 0.0);
    f[kTh][kW] = half;
    if (gap_source_ == 1 || gap_source_ == 2 || gap_source_ == 4) f[kX][kW] = f[kY][kW] = f[kTh][kW] = 0.0;  // the heading is the witness's, not w
    if (gh) {  // the heading depends on the gyro and its bias, not on w
      f[kX][kW] = f[kY][kW] = f[kTh][kW] = 0.0;
      f[kTh][kBias] = -dt;
      f[kX][kBias] = 0.5 * s * sn * dt;
      f[kY][kBias] = -0.5 * s * c * dt;
    }
    double fp[kOdomN][kOdomN];
    for (int i = 0; i < kOdomN; ++i)
      for (int j = 0; j < kOdomN; ++j) {
        double a = 0;
        for (int k = 0; k < kOdomN; ++k) a += f[i][k] * p_[k][j];
        fp[i][j] = a;
      }
    for (int i = 0; i < kOdomN; ++i)
      for (int j = 0; j <= i; ++j) {
        double a = 0;
        for (int k = 0; k < kOdomN; ++k) a += fp[i][k] * f[j][k];
        p_[i][j] = p_[j][i] = a;
      }
    if (gh) p_[kTh][kTh] += sq(cfg_.gyro_sigma) + sq(cfg_.gyro_scale_sigma * gturn_);  // what the gyro's own noise adds to the heading
    if (gap_source_ == 1 || gap_source_ == 2 || gap_source_ == 4 || (gap_source_ == 3 && nogyro_)) p_[kTh][kTh] += gap_var;                  // and the witness's in a gap
    // the speed's variance, kept for the next frame's mean of the two speeds
    pv_prev_ = p_[kV][kV];
    pw_prev_ = p_[kW][kW];
    if (still_) {
      x_[kV] = x_[kW] = 0;
    }
  }

  void sanitize() {
    bool bad = false;
    for (int i = 0; i < kOdomN; ++i) {
      if (!std::isfinite(x_[i])) bad = true;
      for (int j = 0; j < kOdomN; ++j)
        if (!std::isfinite(p_[i][j])) bad = true;
    }
    if (bad) {
      const std::uint64_t n = resets_ + 1;
      reset();
      resets_ = n;
      init_ = true;
      return;
    }
    for (int i = 0; i < kOdomN; ++i)
      if (p_[i][i] < 1e-14) p_[i][i] = 1e-14;
    double lo[2] = {cfg_.gain_min, cfg_.gain_min}, hi[2] = {cfg_.gain_max, cfg_.gain_max};
    if (cfg_.gain_rules && cfg_.gain_band_ratio >= 1.0) {  // each side within the band round its own prior
      for (int k = 0; k < 2; ++k) {
        const double g0 = cfg_.gain0 * (k == 1 ? cfg_.gain_right_ratio : 1.0);
        lo[k] = std::fmax(lo[k], g0 / cfg_.gain_band_ratio);
        hi[k] = std::fmin(hi[k], g0 * cfg_.gain_band_ratio);
      }
    }
    const double cap2 = cfg_.gain_rules && cfg_.gain_sigma_max > 0 ? cfg_.gain_sigma_max * cfg_.gain_sigma_max : 0.0;
    for (int k = 0; k < 2; ++k) {
      const int gi = k == 0 ? kGL : kGR;
      double& g = x_[gi];
      const bool clipped = g < lo[k] || g > hi[k];
      if (g < lo[k]) g = lo[k];
      if (g > hi[k]) g = hi[k];
      if (cap2 > 0) {
        // The gain is within its band (above), so it is never less known than the band says: its variance does not grow past the prior's (nothing
        // measures it for a long drive on a floor the fit cannot read, and a random walk of 0.025 m/s/V per second made it 170 % of itself in two
        // minutes), and a gain the clamp had to pin has a variance of at least that (it is not known better for being at the edge).
        if (clipped && p_[gi][gi] < cap2) p_[gi][gi] = cap2;
        if (p_[gi][gi] > cap2) {
          const double f = std::sqrt(cap2 / p_[gi][gi]);
          for (int j = 0; j < kOdomN; ++j) {
            p_[gi][j] *= f;
            if (j != gi) p_[j][gi] = p_[gi][j];
          }
          p_[gi][gi] = cap2;
        }
      }
    }
    if (x_[kDb] < 0) x_[kDb] = 0;
    if (x_[kDb] > cfg_.deadband_max) x_[kDb] = cfg_.deadband_max;
  }

  // ---- the flags ----
  // LOST and UNCERTAIN are read off the covariance every frame (and after a fix): nothing in the filter latches them.
  // The pose's variances set to these sds (x and y to the position's, the heading to the heading's), their correlations with every other state
  // cleared. only_larger: a variance already under the sd stays (and keeps its correlations).
  void set_pose_cov(double sd_pos, double sd_head, bool only_larger) {
    const double want[3] = {sd_pos * sd_pos, sd_pos * sd_pos, sd_head * sd_head};
    for (int i = 0; i < 3; ++i) {
      if (only_larger && !(p_[i][i] > want[i])) continue;
      for (int j = 0; j < kOdomN; ++j) p_[i][j] = p_[j][i] = 0;
      p_[i][i] = want[i];
    }
  }

  void sd_flags() {
    const double ps = std::sqrt(std::fmax(p_[kX][kX], p_[kY][kY]));
    const double hs = std::sqrt(p_[kTh][kTh]);
    if (ps > cfg_.lost_pos_sigma_m || hs > cfg_.lost_heading_sigma_rad) flags_ |= kFlagLost;
    else flags_ &= ~kFlagLost;
    if (ps > cfg_.uncertain_pos_sigma_m || hs > cfg_.uncertain_heading_sigma_rad) flags_ |= kFlagUncertain;
    else flags_ &= ~kFlagUncertain;
  }

  void update_flags(const OdomIn& in, double dt, bool camera_used) {
    const std::uint32_t before = flags_;
    // STUCK
    const bool gyro_still = !in.gyro_valid || std::fabs(in.gyro_turn_rad - x_[kBias] * dt) < cfg_.stuck_gyro_still_rad;
    bool sonar_still = true;
    // Only a reading inside the sonar's window can testify (the veto of a changing range): the firmware's 999 (no echo, and the whole run of a rover
    // with no range sensor) and anything else out of window say nothing, and an unchanging range is never evidence of rest in any case: STUCK needs
    // the camera's or the IMU's positive evidence, the range only ends it.
    if (in.range_valid && in.range_m > cfg_.sonar_min_m && in.range_m < cfg_.sonar_max_m && in.range_prev_m > cfg_.sonar_min_m &&
        in.range_prev_m < cfg_.sonar_max_m) {
      const double d = std::fabs(in.range_m - in.range_prev_m);
      sonar_still = d < cfg_.stuck_sonar_still_m || d > cfg_.stuck_sonar_other_m;
    }
    // A frame with the head panning is no evidence for or against stillness (see step()): the count keeps its
    // value; only the gyro and the sonar can end it. The evidence is the quiet frames (a still or sub-2 cm/s fit with
    // the head quiet) that the wheels were driven through, for stuck_drive_s at least: a rover that has just been
    // told to go has not started yet.
    drive_s_ = driven_ ? drive_s_ + dt : 0.0;
    if (driven_ && gyro_still && sonar_still && nearly_still_) {
      stuck_s_ += dt;
    } else if (driven_ && gyro_still && sonar_still && head_moving_ && !turning_gyro_) {
      if (flags_ & kFlagStuck) stuck_s_ += dt;
    } else if (!(flags_ & kFlagStuck)) stuck_s_ = driven_ ? std::fmax(0.0, stuck_s_ - cfg_.stuck_decay * dt) : 0.0;
    // The IMU's witness: the gyro's band quiet on every frame (the window whole), the wheels driven, the gyro turn and the sonar still, no good
    // fit reading the body moving. A frame that breaks any of that restarts the count; the count is not touched when the witness is off.
    const bool imu_on = cfg_.imu_rest_rms > 0;
    if (imu_on) {
      const bool quiet = driven_ && in.imu_valid && in.imu_rms < cfg_.imu_rest_rms && gyro_still && sonar_still && !strong_motion_;
      imu_quiet_s_ = quiet ? imu_quiet_s_ + dt : 0.0;
    }
    if (!(flags_ & kFlagStuck)) {
      if (stuck_s_ >= cfg_.stuck_time_s && drive_s_ >= cfg_.stuck_drive_s) {
        flags_ |= kFlagStuck;
        imu_stuck_ = false;
      } else if (imu_on && imu_quiet_s_ >= cfg_.imu_rest_quiet_s && drive_s_ >= cfg_.imu_rest_drive_s) {
        flags_ |= kFlagStuck;
        imu_stuck_ = true;
      }
    } else {
      const bool moving = in.have_prev && !fit_still_ && !head_moving_ && (in.floor_valid || in.far_valid);
      moving_frames_ = moving ? moving_frames_ + 1 : 0;
      strong_frames_ = strong_motion_ ? strong_frames_ + 1 : 0;
      loud_frames_ = (imu_on && in.imu_valid && in.imu_rms >= cfg_.imu_rest_release_rms) ? loud_frames_ + 1 : 0;
      off_s_ = driven_ ? 0.0 : off_s_ + dt;
      // What the IMU raised only the IMU or a good fit can end: the camera's scattered frames (the noise that this witness is for) cannot.
      const bool camera_ends = imu_stuck_ ? strong_frames_ >= 2 : (moving_frames_ >= 2 || loose_motion_ || agree_motion_);
      if (camera_ends || (imu_stuck_ && loud_frames_ >= 2) || off_s_ >= cfg_.stuck_release_off_s) {
        flags_ &= ~kFlagStuck;
        stuck_s_ = 0;
        off_s_ = 0;
        moving_frames_ = strong_frames_ = loud_frames_ = 0;
        imu_stuck_ = false;
        imu_quiet_s_ = 0;
      }
    }
    // SLIP: the floor moved less than the model expected, over a few frames, but it moved
    const bool low = ratio_ != 0 && ratio_ < cfg_.slip_ratio && !(flags_ & kFlagStuck) && !still_;
    if (low) {
      ++slip_frames_;
      slip_ok_frames_ = 0;
      if (slip_frames_ >= cfg_.slip_frames) flags_ |= kFlagSlip;
    } else {
      slip_frames_ = 0;
      const bool fine = ratio_ >= cfg_.slip_release_ratio || !driven_ || still_;
      const bool no_fit = cfg_.slip_stale_s > 0 && ratio_ == 0;  // (slip_stale_s: a frame without a comparable fit says nothing either way)
      if (!no_fit || fine) slip_ok_frames_ = fine ? slip_ok_frames_ + 1 : 0;
      if ((flags_ & kFlagSlip) && slip_ok_frames_ >= cfg_.slip_frames) flags_ &= ~kFlagSlip;
      if ((flags_ & kFlagSlip) && cfg_.slip_stale_s > 0 && static_cast<double>(last_t_ - ratio_t_ns_) > cfg_.slip_stale_s * 1e9) flags_ &= ~kFlagSlip;
    }
    // VISION_LOST
    vision_missing_ = camera_used ? 0 : vision_missing_ + 1;
    if (vision_missing_ >= cfg_.vision_lost_frames) flags_ |= kFlagVisionLost;
    else if (camera_used) flags_ &= ~kFlagVisionLost;
    sd_flags();
    const std::uint32_t d = before ^ flags_;
    if (d & kFlagStuck) events_ |= (flags_ & kFlagStuck) ? kEventStuckBegin : kEventStuckEnd;
    if (d & kFlagSlip) events_ |= (flags_ & kFlagSlip) ? kEventSlipBegin : kEventSlipEnd;
    if (d & kFlagVisionLost) events_ |= (flags_ & kFlagVisionLost) ? kEventVisionLost : kEventVisionRegained;
  }

  void fill(const OdomIn& in, OdomOut* o) const {
    o->valid = init_;
    o->t_ns = in.t_ns;
    o->x = x_[kX];
    o->y = x_[kY];
    o->heading = x_[kTh];
    o->v = x_[kV];
    o->w = x_[kW];
    o->gain_l = x_[kGL];
    o->gain_r = x_[kGR];
    o->deadband = x_[kDb];
    o->gyro_bias = x_[kBias];
    for (int i = 0; i < 3; ++i)
      for (int j = 0; j < 3; ++j) o->pose_cov[i * 3 + j] = p_[i][j];
    o->sigma_v = std::sqrt(p_[kV][kV]);
    o->sigma_w = std::sqrt(p_[kW][kW]);
    o->sigma_gain_l = std::sqrt(p_[kGL][kGL]);
    o->sigma_gain_r = std::sqrt(p_[kGR][kGR]);
    o->sigma_deadband = std::sqrt(p_[kDb][kDb]);
    o->sigma_bias = std::sqrt(p_[kBias][kBias]);
    o->model_v = model_v_;
    o->pred_v = pred_v_;
    o->meas_v = meas_v_;
    if (cfg_.drive_scale.enabled) {
      o->ds_good = ds_.good(cfg_.drive_scale);
      o->ds_speed = o->ds_good ? ds_.speed() : 0.0;
      o->ds_quality = ds_.quality(cfg_.drive_scale);
    }
    o->slip_ratio = ratio_;
    o->stuck_s = stuck_s_;
    o->far_dev_rad = far_dev_;
    o->floor_dev_rad = floor_dev_;
    o->far_dev_valid = far_dev_valid_;
    o->floor_dev_valid = floor_dev_valid_;
    o->gyro_heading = gyro_heading_ && !still_;
    o->gap_source = gap_source_;
    o->imu_rms = in.imu_valid ? in.imu_rms : 0.0;
    o->imu_quiet_s = imu_quiet_s_;
    o->imu_stuck = imu_stuck_ && (flags_ & kFlagStuck) != 0;
    o->gain_stall = stall_hold_;
    o->gain_open = gain_open_;
    o->stall_n = stall_n_;
    o->stall_model_m = stall_model_m_;
    o->stall_meas_m = stall_meas_m_;
    o->flags = flags_;
    o->events = events_;
    o->used = used_;
    o->gated = gated_;
    o->driven = driven_;
  }

  OdomConfig cfg_;
  double x_[kOdomN];
  double p_[kOdomN][kOdomN];
  bool init_ = false;
  std::int64_t last_t_ = 0;
  double v_prev_ = 0, w_prev_ = 0;
  double pv_prev_ = 0, pw_prev_ = 0;  // their variances after the last frame
  double pc_prev_ = 0;                // the head's turn over the frame before
  std::uint32_t flags_ = 0, events_ = 0, used_ = 0, gated_ = 0;
  double rest_s_ = 0;
  double imu_rest_s_ = 0;  // how long the wheels have been undriven with the IMU's band quiet (OdomConfig::imu_rest_lock_s)
  // The gyro first (OdomConfig::gyro_first): this frame's state of it.
  double gturn_ = 0, far_dev_ = 0, floor_dev_ = 0;
  double floor_gap_turn_ = 0, floor_gap_var_ = 0;  // (no gyro, no far turn: the floor fit's)
  double blind_s_ = 0;                             // how long the filter has run without a single gyro frame
  double far_gap_turn_ = 0, far_gap_var_ = 0, held_rate_ = 0, since_gyro_s_ = 1e9;  // the witnesses of a gap: the far field's turn and its variance; the gyro's last rate and its age
  int gap_source_ = 0;
  bool gyro_heading_ = false, bias_ok_ = true, far_dev_valid_ = false, floor_dev_valid_ = false;
  bool gap_frame_ = false, far_gap_ok_ = false, floor_gap_ok_ = false, nogyro_ = false, gyro_seen_ = false;  // a gyro gap (no gyro this frame); the far field's turn is a witness for it
  bool driven_ = false, still_ = false, nearly_still_ = false, fit_still_ = false, hold_ = false, head_moving_ = false, turning_gyro_ = false;
  double drive_s_ = 0;                // how long the wheels have been driven without a break
  double pred_v_ = 0, model_v_ = 0, meas_v_ = 0, ratio_ = 0;
  std::int64_t ratio_t_ns_ = 0;  // the frame of the last comparable floor fit (OdomConfig::slip_stale_s)
  double stuck_s_ = 0, off_s_ = 0, steady_s_ = 0, prev_model_v_ = 0;
  int moving_frames_ = 0, slip_frames_ = 0, slip_ok_frames_ = 0, vision_missing_ = 0, steady_ = 0;
  // The IMU's rest witness (see OdomConfig::imu_rest_rms).
  double imu_quiet_s_ = 0;
  int strong_frames_ = 0, loud_frames_ = 0;
  bool strong_motion_ = false, imu_stuck_ = false;
  int refused_[kMeasCount];
  DriveScale ds_;
  std::uint64_t resets_ = 0;
  // The gains' learning rule and STUCK's evidence.
  double dt_ = 0;                      // this frame's interval
  double learn_s_ = 0, pivot_s_ = 1e9; // how long the drive has been held (straight); how long since the wheels last pivoted
  bool pivoting_ = false, learn_ok_ = false;
  static constexpr int kGoodMax = 8;
  double good_fwd_[kGoodMax] = {0, 0, 0, 0, 0, 0, 0, 0}, good_dt_[kGoodMax] = {0, 0, 0, 0, 0, 0, 0, 0};  // the last good still-head fits (ring)
  int n_good_ = 0, good_head_ = 0;
  double good_age_s_ = 0;              // since the last one went in
  // The gyro band's veto of the fit's "about zero", and the loose fits that end a camera-raised STUCK (OdomConfig::stuck_imu_veto_rms, stuck_loose_speed).
  // The stall the camera's rest does not show (OdomConfig::gain_stall_share): this frame's forward measurements, and the window of the last frames'.
  static constexpr int kStallWin = 16;  // (at most: OdomConfig::gain_stall_frames)
  StallEntry stall_win_[kStallWin];
  int stall_head_ = 0, n_stall_ = 0, fwd_meas_n_ = 0;
  double fwd_meas_m_ = 0, pre_gl_ = 0, pre_gr_ = 0, pre_db_ = 0;
  bool stall_hold_ = false;
  bool gain_open_ = false;  // (reported: OdomOut::gain_open, stall_*)
  int stall_n_ = 0;
  double stall_model_m_ = 0, stall_meas_m_ = 0;
  bool stall_judged_ = false;  // the window had enough of the model's travel to say, at this frame's start (the sonar teaches the gains only then)
  static constexpr int kLoose = 6;
  double loose_fwd_[kLoose] = {0, 0, 0, 0, 0, 0}, loose_dt_[kLoose] = {0, 0, 0, 0, 0, 0};  // the last kLoose frames' fits (ring)
  bool loose_ok_[kLoose] = {false, false, false, false, false, false};
  int loose_head_ = 0, n_loose_ = 0;
  double pan_quiet_s_ = 0;             // how long the head has been still
  bool imu_moving_ = false;            // the gyro band says the body is rolling (this frame)
  bool loose_motion_ = false;          // the last kLoose fits, poor as some are, read the body moving
  // The wheel model and the floor fit agree on motion (OdomConfig::stuck_agree_frames): the last kAgree frames' fit speed and model speed (ring).
  static constexpr int kAgree = 8;
  double agree_fit_[kAgree] = {0, 0, 0, 0, 0, 0, 0, 0}, agree_model_[kAgree] = {0, 0, 0, 0, 0, 0, 0, 0};
  bool agree_ok_[kAgree] = {false, false, false, false, false, false, false, false};
  int agree_head_ = 0, n_agree_ = 0;
  bool agree_motion_ = false;
};

}  // namespace slam
}  // namespace rover

#endif  // ROVER_SLAM_ODOMETRY_HPP
