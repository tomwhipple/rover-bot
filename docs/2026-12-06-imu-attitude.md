# The body's attitude from the IMU, and what it says about the camera's pitch (2026-12-06, #45, #39)

Question: the mount scan (`2026-12-06-mount-calibration.md`) gave roll +1 degree but a pitch of +2..3 degrees for floor-06 and -4 for
floor-02/03. Is the body's attitude different in the recordings (carpet pile, the board in floor-03), so that the right model is a
constant mount offset plus the IMU's attitude per frame?

## Is attitude recorded? Yes

`roverslam` records all of the BNO085's reports it enables at 100 Hz (`imu_accel_interval_us=10000` in every `meta.txt`): the
accelerometer (gravity included, Q8), the gyro and the game rotation vector. The gravity report is off (`gravity_us = 0`) and not needed:
at rest the accelerometer is gravity. Nothing had to be enabled and the recorder and replay formats are unchanged.
`tools/imu_attitude.py` reads `events.bin` and prints pitch and roll (accelerometer and game rotation vector) over a recording, at rest and
moving, per rest run and per station window (it takes the station times from `slam-match`, which now prints them).

Convention (`pi/slam/attitude.hpp`): the BNO085's z is up (the gyro's yaw sign is right: +0.93 correlation with the odometry's turn rate on
floor-05; +0.65 on floor-04's pivots); x is assumed to point ahead and y left, **which the recordings cannot confirm** (accelerometer x and y do not
correlate with the odometry's acceleration or centripetal term: the drives are too gentle, `tools/imu_axes.py`). Pitch is positive nose down,
roll positive right side down. The accelerometer's step is 1/256 g, 0.22 degrees; the game rotation vector agrees to 0.1 degree.

## What the IMU says (degrees; median at rest, sd in brackets)

| recording | at rest, whole run | at the stations (keyframes) | rest while moving between |
|---|---|---|---|
| floor-02 | pitch +3.39 (0.19), roll +0.90 (0.20) | #0: pitch +3.6, roll +0.9 to +1.1 | pitch +3.6 |
| floor-03 (wheels on a board) | +3.40 (0.41), roll +1.79 (0.78) | #0: +3.4, roll +0.9; #1: +3.4, roll +2.5 | rest runs +3.2 to +4.2 |
| floor-04-pivots | +3.85 (0.28), roll +1.13 (0.67) | no stations | |
| floor-05-straight | +2.26 (0.79), roll -0.90 (1.11) | no stations | |
| floor-06-wander50 | +3.40 (0.58), roll +1.13 (1.10) | #0: +2.0 to +2.25 (roll -0.9, first stop of the recording, settling); #1: +3.6, roll +0.7; #2: +3.6, roll +1.1 to +1.4 | +3.6 to +3.85 |

(The recorded sign of the accelerometer's x gives "+3.4 nose down" under the assumed axes; the sign convention only matters for what follows.)

## Does it explain the pitch disagreement? No

- floor-02 and floor-03 have the same body pitch to a quantum (+3.6 and +3.4 at the first stations, +3.39 at rest). The board in floor-03 changed
  nothing measurable. The scan said -4 for this pair against +2..3 for floor-06; the body did not differ by anything like those 6 degrees.
- floor-06's two good stations (#1, #2) sit at +3.6, the same as floor-02/03. Only floor-06#0 differs (about -1.4 degrees of pitch and -1.8 of roll),
  and it is the recording's first stop, still settling.
- So the body's pitch at the stations is constant to about +-0.3 degrees (one station 1.4 off), and the scan's disagreement is not the body's attitude.
  More likely the pair scans are poorly constrained (the profile for floor-02/03 is flat from -6 to -1, those views have little parallax) and the
  pitch is one number that the data pins to about +-3 degrees. The IMU cannot give the camera's pitch relative to the body: the absolute +3.4 includes the
  board's own mounting in the body, unknown. The constant offset still has to be calibrated.
- Roll does move: -0.9 to +2.7 degrees between stops (floor-03#1 +2.5, floor-06#0 -0.9, others +0.7 to +1.4), within recordings as well. That is
  the scatter that the single mount roll (+1, spread 1) could not follow.
- Attitude while driving (accelerometer pitch sd 1 to 5 degrees, roll sd 2 to 9) is shaken by the motors and the gyro-hub restarts (#43); only stations
  (at rest, 0.6 s medians, refused above 0.8 degrees of spread) are used.

## Using it in the matcher

The rays are rotated by the keyframe's body attitude (`CameraIntrinsics::body_pitch_rad/body_roll_rad`, applied after the pan) before the planar
constraint, and the mount scan then solves the camera's offset from the IMU's level. `StationMatchParams::att_pitch_scale / att_roll_scale`
(0 off, +1 as measured, -1 the other way: the axes are not known); `slam-match --att-pitch S --att-roll S`. Scan over floor-02, floor-03,
floor-06 (15 pairs), score at the best cell (the sum of capped inlier counts; 606 at (0,0) without attitude):

| pitch scale | roll scale | best mount (pitch, roll) | score |
|---|---|---|---|
| 0 | 0 | -3, +1 | 655 |
| 0 | +1 / -1 | -4, +1 / -1, +1 | 663 / 623 |
| +1 | 0 / +1 / -1 | -8 (grid edge), 0 / 0 / 0 | 598 / 585 / 586 |
| -1 | 0 | +3, +2 | **713** |
| -1 | +1 / -1 | +1, +2 / +2, +2 | 691 / 642 |

The data prefer pitch scale -1 (+9 %, a sharper peak: the profile now runs 524 to 713 over -8..+3 against 442 to 655), roll scale 0 or +1 (no
signal: 663 against 655). Pitch scale -1 is what a board mounted with x pointing backwards would give (then roll's sign flips too: roll -1 scored worse, 642,
so that story is not tidy), or is chance with six stations. **I cannot tell which; the sign needs a tilt on the real rover** (put a block under the front
wheels, read the accelerometer: one reading settles it). Attitude is therefore OFF by default (scales 0) and the table below is with scale -1 only as an experiment.

With the attitude at scale -1 and the mount (3, 2) the real pair pitches are closer but not equal: floor-02/03 -2.5 net, floor-06#1/#2 +1.5 net (before
-4 and +2): 4 degrees apart instead of 6. Residual pitch spread of the stations' bodies is +-0.3 degrees (one at 1.4); the **mount's** pitch is still +-3
from the scan, so the 1 m cap on the floor follower stays: a floor mark's error grows with the square of its distance (the mount record's 28 cm at 1 m for 4 degrees
is 21 cm for 3 degrees, and 84 cm at 2 m); to hold 5 cm at 1 m the pitch must be known to under 1 degree. Per-frame pitch for the follower's ground distances is NOT wired: only keyframes carry an attitude (the Keeper's), the follower runs on frames. With the attitude
this steady (+-0.3 degrees between stops) a per-frame pitch would change its distances by little (0.3 degree is 2 cm at 1 m); it is the mount that limits the cap, not the
attitude. The cap is not lifted here.

## The cross-recording table

`~/rover-data/maps/2026-12-06/matching3/att-off` (mount -3, +1, no attitude) and `att-pitch-neg` (scale -1, mount 3, 2), each with `table.txt` and pictures.

- floor-02#0 / floor-03#0: accepted in every setting, heading -4.4 to -5.4 degrees (the stable number); direction -9 to -19 degrees, length about 1.4 m from the sonar scan.
- The 1.45 m did NOT go away, and I no longer think it is an artefact: the pair has real parallax (a rotation alone explains 17 % of the inliers; a synthetic
  room needs 20 cm or more for that), the sonar scan prefers 1.4 m over every length 0.3 m away by 11 to 31 points, and in `att-pitch-neg/best-1-floor-02#0-floor-03#0.png`
  the marker board is about 1.25 times larger in floor-03's view: the rover was nearer the bin. Both maps start at their own origin, so odometry says nothing about
  it. Whether it is 1.45 m or 0.8 m needs a tape-measured placement of the two starts; it is not "near-identical views".
- Other cross pairs: with attitude fewer pairs are accepted (floor-02/03 only; floor-06#1/#2 vetoed by the sonar at 0.33 violation, accepted without attitude with 73 to 122
  inliers at heading -42 to -46), and no pair is stable against mount perturbation except floor-02/03's heading. Honest reading: the attitude does not make the cross-recording
  table trustworthy; it makes the stable pair a little more stable.

## Heading-only for small baselines (enforced)

`TwoViewParams::weak_parallax_share` (0.35): when a rotation alone explains this share of the epipolar inliers or more, the pair's direction is not claimed
(`heading_only`), so the graph is given a heading edge only. `TwoView::rot_fraction` is printed by `slam-match` (`rot`). In a synthetic room (about 1 m deep) the
share is 1.00 at 5 mm, 0.92 at 2 cm, 0.48 at 5 cm, 0.33 at 10 cm, 0.20 at 20 cm, 0.11 at 35 cm (`test_weak_parallax`), so under about 10 cm. `SweepVerdict::peak_margin`
(how much better the best length scored than any length 0.3 m away) is reported too, as evidence for the veto thresholds (item 4d of the plan); it is not used as a gate yet.

## On disk and on the bus

- The keyframe's attitude is kept in the saved map's manifest (`keyframe` line: `att_valid`, pitch, roll after the old ten fields; older manifests read as "not valid"),
  taken by `Keeper` from the accelerometer samples that the IMU thread passes it through its own ring (`keep_imu_`), and by `slam-match` from the replay.
  The recorded twin has no accelerometer, so twin keyframes have none.
- The bus: `CameraModel` has `mount_pitch_rad` (below the horizontal, positive down, head at pan 0) and nothing for roll; `Keyframe` has nothing for the body's attitude.
  Missing, additively: `CameraModel.mount_roll_rad` and `Keyframe.body_pitch_rad`, `body_roll_rad`, `attitude_valid`. The schema is robo-control's; I did not change it:
  nothing on the bus consumes it yet, the matcher reads the disk. It wants its own PR there when the console should show a keyframe's lean.

## Needs the real rover

- the sign of the IMU's axes (a block under the front wheels, one accelerometer reading);
- recordings made on purpose: a long rest at five different lean states, and a calibration station for the mount (one station, a feature-rich scene, a known slide);
- the hub restarts under motor power (#43), which is why only rest values are used.
