# The false STUCK of the second explorer run (2026-12-07)

Part of rover-bot#42. The explorer's second real run (`x-a`, about 16:20) called a rover that was driving forward "stuck", backed
off and marked a no-go. The cause was in the odometry filter (`pi/slam/odometry.hpp`), not in the explorer.

## What the filter did

Replay of `x-a` (`slam-replay ~/rover-data/recordings/x-a --odom ...` reproduces the recorded `odom.csv`), frame by frame:

1. **The pivot's last frame taught the gains.** The 88 degree right pivot ends with the gyro seeing the turn stop one frame sooner than
   the model's first-order lag (tau 0.15 s) says. In a pivot the gains act on the turn as the SUM and on the speed as the DIFFERENCE,
   so a one degree gyro innovation was read as the wheels' fault and both gains were pulled from 0.07 to 0.03 / 0.023. The gains had
   no limit on their learning and no knowledge that a pivot's end is where the model is least right.
2. **The straight leg's fits were noise, and passed the gate.** On this carpet the floor fit of a moving frame has 3 to 30 inliers,
   a residual of about 0.56 px and reads +-25 mm a frame (`docs/2026-12-07-tape-drive.md`). The leg's `meas_v_mps` read
   -0.07, -0.15, -0.42, +0.49, -0.22, ... on a rover going forward at carpet speed. The gate (chi-square 9) is relative to the
   innovation's variance, and that variance contained the speed's own uncertainty, which had grown while the gains and speed
   were being pulled about: the worse the state, the wider the gate. After four refusals it also "reacquired" (let the measurement in with the
   noise raised to just pass).
3. **The gains followed the garbage to the floor** (0.005 within half a second of the leg), the model then predicted no motion,
   the speed estimate went to about zero, and x stood at 28 mm.
4. **STUCK fired on "the model predicts nothing and the camera is noise".** The old rule counted a frame as still when the fit
   read under 0.04 m/s on one frame; noisy fits read that on about every other frame, so the evidence count rose. After
   `stuck_time_s` (1.5 s) STUCK was raised. The explorer's "moving" test (`pose.v > 0.03` for two frames and not STUCK) agreed
   with the collapsed speed, and its no-progress rule saw x not advance.

The explorer needed no change: it believes the filter, and the filter was wrong.

## Was the 2.5 s stall on the 8 s leg real?

No. The lab video (hub-centroid track of the yellow wheel hub, `lab-emeet-*.frames.csv`) shows the rover creeping at
about 3 to 5 cm/s over those frames (60 px/s earlier on the leg, 25 to 40 px/s there), not stopped: the right motor drags, the
level is near the breakaway and the rover slowed. The filter's single-frame "still" test (under 0.04 m/s) called a 0.035 m/s creep with
noise rest on about half its frames. "Broke away at level 0.55 (asked 0.40)" is the explorer's breakaway controller doing its job on a
rover that was in fact moving slowly.

## The fix (`pi/slam/odometry.hpp`; the twin's profile keeps the old behaviour, its fits being exact)

* **Gains learn only when the data can teach them.** No learning while pivoting, for `gain_pivot_hold_s` (0.8 s) after a pivot, nor until the
  drive has been steady for `gain_settle_s` (0.5 s; target changed under 30 % frame to frame). Otherwise the gains' and the deadband's
  Kalman rows are zero and their process noise is off. The rate is limited (0.2 m/s/V a second, the deadband 0.5 V/s).
* **The gains stay in a band** round a configured prior: `slam_wheel_gain_milli` (115), `slam_wheel_gain_right_permille` (880: the right
  motor drags), `slam_wheel_gain_band_permille` (1450). Per floor profile in `rover.conf`.
* **A floor forward measurement needs a good fit by its own numbers:** at least 20 inliers, quality 0.5, residual under 0.45 px, the body
  not turning (under 12 mrad a frame), and, when the model says over 0.03 m/s, the model's sign unless the fit is strong (35 inliers,
  0.3 px, quality 0.8). A refused fit counts as gated.
* **The gate cannot open on uncertainty.** The prior's part of the forward gate is capped at 8 mm, and a forward measurement does not
  "reacquire". Garbage after a blind period is refused.
* **SLIP** is judged only on a good fit (20 inliers, 0.5, 0.45 px).
* **STUCK needs positive evidence.** The wheels are driven and either the front end says nothing moved, or good still fits
  (25 inliers, quality 0.7, 0.35 px) whose mean speed over the last three of them (within 1 s) is under 0.02 m/s times the floor scale,
  with the head and the gyro quiet. A noisy fit or a creep no longer counts. "The model predicts nothing and the camera is noise" is
  nothing.

## Results (replay, before = the filter of origin/main)

Taped legs (distance against the tape, mm):

| leg | tape | before | after | error before | error after |
|---|---|---|---|---|---|
| tape-leg2 | 368 | 255 | 351 | -113 | -17 |
| tape-leg3 | 356 | 303 | 337 | -53 | -20 |
| tape-leg5 | 432 | 322 | 364 | -110 | -68 |
| tape-leg6 | 800 | 844 | 762 | +44 | -38 |
| tape-leg7 | 343 | 350 | 399 | +7 | +56 |
| chi-square (35 mm a leg) | | 24 | 8 | | |

(the unit-test clips of legs 6 and 7: 768 and 380 mm.)

| recording | before | after |
|---|---|---|
| x-a gains | 0.005 .. 0.2 | 0.085 .. 0.167 |
| x-a STUCK frames | 24 | 0 |
| x-a SLIP frames | 80 | 44 |
| x-a first leg, pose x after the pivot | 5 mm in 2 s | 310 to 370 mm (the lab camera: 0.2 to 0.3 m) |
| x-leg1 end | 931 mm | 974 mm |
| x-leg1 gains | 0.005 .. 0.141 | 0.090 .. 0.127 |

Stall recordings, frames flagged STUCK (the rule must still catch real stalls): floor-03 154 (before 154), floor-02 (wheels off) 30 (30),
floor-04-pivots 30 (30), starts-fwd-rev-01 88 (88), wheels-up-03 142 (142). The real-stall clip is STUCK 1.67 s after the drive
with the level and with the pan-mounted camera model.

An ablation on `x-a` showed that each rule is needed: without the pivot freeze the gains collapse at the pivot's end; without the fit
rules the leg's noise walks them; without the evidence rule STUCK returns on the creep.

## Tests

* `pi/slam/test_odometry.cpp`: one test per rule (no learning in or after a pivot with the old behaviour moving the gains; the band and step
  limit; the forward measurement rules; the gate cap; STUCK evidence: still good fits and the no-motion flag raise it, noise and a good-fit creep
  do not, and the old rule raises it on both).
* `pi/slam/test_odometry_real.cpp`: `real-x-a-pivot` (x-a 6.9 to 12.7 s: the pivot and the first leg) and `real-x-a-creep` (24.7 to 28.9 s)
  clips, shipped against a legacy configuration: the legacy gains collapse to 0.005 and the creep is STUCK for 24 frames; shipped
  gains stay over 0.089, the leg moves 371 mm and the speed is over the explorer's limit on every leg frame, no STUCK. The taped-leg and
  stall clips stay within their limits.
* `pi/slam/test_moving_rule.cpp`: the real-stall pin changed. The old filter taught the explorer's breakaway controller a false floor
  of 0.50 (streak 2) and 0.55 (streak 4) from that stall. Now the model's speed is believed at once, so streak 2 teaches 0 and
  streak 4 0.40; STUCK arrives at 1.67 s. The test now says "no more than before".
* `mk/test.mk`: the new `slam_wheel_gain_right_permille` key's bounds.

## What remains

* A stall on a floor where the camera is unusable (no inliers, no sonar change) is no longer caught by the filter flag: v follows the model.
  The explorer's own no-progress rule and the sonar remain.
* The model's speed is believed for the first 1.7 s of a stall (the breakaway controller sees "moving" at 0.33 s on the real-stall clip).
* The gain prior (115 / 880) and the band are tuned to this carpet; tape-leg5 is still 68 mm short and leg7 56 mm long.
* The floor measurement itself is still poor (the floor-tracking worktree).
