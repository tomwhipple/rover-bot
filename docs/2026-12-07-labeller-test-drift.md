# Why the labeller twin test failed on its own, and what was changed (2026-12-07, part of #77 and #42)

`sim/tests/test_labeller_bus.py` drives the twin's `tour_b` with `roverslam`, the labeller and the console's model and holds the filter's pose
at every keyframe to 0.5 m and 20 degrees of the truth, and each object's bearing to what its keyframe's errors explain. Alone on an idle
machine it failed in 4 of 5 runs on main at 3834c9f, 3 of 5 on a later branch and 1 of 5 at eb7c0aa. Two kinds of failure: the heading of the
last keyframe group (15 to 19) at about 21 degrees, and the bearing check by 0.1 to 1.3 degrees against its margin of 3.

The answer is both: **a filter fault** (the gyro was refused at the start of a pivot, so the heading ran ahead of the body) and **a set-up fault** (the test
ran the twin without its simulated gyro, which the real rover always has, so that fault was the only thing holding the heading, and the bearing
check's bound was not exact).

## The 12 runs on origin/main (ad8bab0), the test as it is

The test unchanged, one at a time, roverslam recording (`--record`, so `odom.csv` and the frames are kept: the only change from the test's
`--no-record` service mode) so that each run can be replayed. Evidence in `~/rover-data/maps/2026-12-07/labeller-drift/main/` (per run: the
recording, `truth.csv`, `roverslam.log`, the pytest output; `table.txt`, `heading_error.png`, `runNN_err.csv`).

| run | result | frames | final heading error | max | first > 5 deg | first > 10 deg | err gained in: rest / pivots / drives |
|---|---|---|---|---|---|---|---|
| 01 | FAIL (heading 22.8 deg) | 680 | 22.8 | 23.4 | 32.1 s | 32.4 s | +2.2 / +15.9 / +4.6 |
| 02 | FAIL (bearing, object 91: 44.8 against 43.6) | 690 | 17.7 | 18.4 | 32.1 | 32.5 | +1.9 / +11.3 / +4.5 |
| 03 | pass | 703 | 9.7 | 11.1 | 32.5 | 33.8 | +1.4 / +4.4 / +3.9 |
| 04 | pass | 713 | 9.8 | 11.3 | 32.5 | 33.7 | +1.6 / +3.3 / +4.9 |
| 05 | pass | 692 | 10.6 | 11.8 | 32.5 | 33.7 | +2.1 / +4.3 / +4.2 |
| 06 | pass | 678 | 7.6 | 8.3 | 32.7 | - | +0.5 / +2.8 / +4.3 |
| 07 | pass | 714 | -0.4 | 3.8 | - | - | -1.1 / -3.0 / +3.7 |
| 08 | pass | 713 | 6.5 | 7.8 | 32.4 | - | +0.2 / +1.5 / +4.8 |
| 09 | pass | 693 | 5.0 | 6.1 | 33.8 | - | +3.3 / -3.3 / +5.0 |
| 10 | pass | 691 | 12.1 | 13.7 | 32.5 | 32.8 | -1.5 / +9.1 / +4.5 |
| 11 | FAIL (bearing, object 91: 40.2 against 40.1) | 691 | 16.1 | 16.9 | 32.3 | 32.6 | +1.4 / +10.7 / +4.0 |
| 12 | pass | 701 | 8.3 | 9.7 | 32.4 | - | -1.2 / +4.6 / +4.9 |

3 of 12 failed (one of each kind); in 11 of 12 the error passed 5 degrees and in 7 of 12 passed 10, **always in the third pivot** (`turn_to 90`, sim
time 32.1 to 33.8 s, the rover facing the partition at x = -0.7 and turning north); before it every run is within 4.5 degrees of the truth
(`heading_error.png`: the curves are one bundle, a step of -3 degrees in the first pivot, +5 in the leg, and a fan opening in the last pivot).
The bearing failures are the same fault seen from the other side: object 91 is in keyframe 15, whose heading was 17.7 and 16.1 degrees off.

What was *not* different between the good and the bad runs, each checked in the 12:

* **frame timing**: the frame interval is 67 ms median, 68 to 73 ms at most, never over 150 ms, in every run; no frames dropped or bunched; 678 to 714
  frames (the differences are the script's simulated-time waits). The twin's State and the frames share one boot clock.
* **the flags and measurements**: no STUCK, SLIP, VISION_LOST or LOST frame in any run; the far-field turn was used in 254 to 260 frames of each, and
  refused (`gated`) in none; the floor fit lost in the same few frames of the pivot in good and bad runs alike. The pan was 0 throughout every
  pivot (the head is back at centre before `turn_to`), so the head model and the rest lock are not involved.
* **the data**: replaying a recording with `slam-replay --odom` reproduces the live `odom.csv` byte for byte, twice. The cause is in the filter's
  arithmetic on the frames, not in the scheduling that made them.

What differed was how far the filter's heading ran ahead of the body in the **first 0.8 s of the pivot**: the true turn was 82 to 86 degrees in each
run and the filter's 85 to 102 (run 07, the best: 85.3; run 01: 101.6). Frame by frame (`scratch/perframe.py`, run 01): the true turn per frame
2.4, 2.75, 2.9, 3.0 degrees from the 3rd frame of the pivot; the filter's 3.1, 4.0, 4.1, 4.4 and up to 5.2: more than any camera measurement said
(the far field 2.8 to 4.1, the floor fit 2.5 to 4.0). The motor model, with gains learned on the straights (0.08 to 0.10 m/s per volt at that point
in the runs, 0.04 at the end: a pivot of the twin turns at 0.6 of what an ideal pair of wheels with those gains would), predicts a turn rate far
above the body's, the camera's far-field turn is given little weight on the twin's profile (`far_turn_rel` 1.0: the camera is off the axis), and
the floor fit is lost for about 8 frames in the middle of the pivot. Replaying one recording with a different `slam_wheel_lag_ms` (44, 0, 20, 70)
moves the final error of run 07 between 0.8 and 15 degrees: the pivot is on a knife edge, and the runs differ in where it falls.

## With the twin's gyro: the same fault, smaller, and then found

`slam_drive.py` has `sensors=True` (the twin's simulated gyro; docs/2026-12-06-explorer-twin-fidelity.md): "the real rover has a gyro (BNO085)"
and the test ran without it. The same 12 runs with it (`gyro/`, the filter unchanged): 12 of 12 pass, final errors -1.9 to 11.7 degrees, **still up to 12
in one run**, and still in the third pivot (+8.9 degrees in run 08). The gyro should hold a pivot to a fraction of a degree. It does not at the start:

```
 t       true turn  filter's  gyro   used gated   (frames of run 08, the pivot starts at 31.87 s)
 31.94     1.61      1.59             31    0
 32.00     2.44      3.89             15   16     <- the gyro (bit 16) is refused
 32.07     2.77      4.79             15   16
 32.14     2.92      5.42             15   16
 32.20     3.01      4.54            159    0     <- the fourth refusal lets it in (bit 128), with its noise raised
```

At rest the filter is sure the turn rate is zero (the rest lock's zero updates leave its standard deviation at 0.6 deg/s) and its covariance for the
turn rate grows only by the process noise (`q_w`) in the frame the wheels start. The model predicts the turn from the gains and the new PWM,
a prediction that is 3 or more sigma above the gyro's reading, and the chi-square gate (9) refuses the gyro, the most precise measurement, as an outlier;
`reacquire_after` is 4 refusals. The heading is integrated from the turn-rate state, which only the measurements move, so three frames of the
model's rate are three frames of heading: 3 to 13 degrees. This is a fault of the filter that the real rover has too, with its gyro, at the start of any pivot from rest where the model's
rate is above the body's by more than the gate (a pivot on the real floor reads 0.72 of the gyro on the floor fit's account:
docs/2026-12-06-slam-odometry-real-floor.md, so the real model is not exact either).

## The fix, in the filter

`OdomConfig::w_step_rel` (0.5): the motor model's change of the turn rate over a frame is good to that share of the change (added to the turn rate's
variance in the prediction: `p_ww += (w_step_rel * (w_model - w_before))^2`). Zero while the turn rate is steady, so every steady drive and rest is unchanged; at a
pivot's start (a change of 0.8 rad/s in a frame) it is 0.4 rad/s, the gate lets the gyro and the camera correct the turn rate in the first frame, and the
heading follows them. 0 turns it off.

* a deterministic unit test, `test_a_pivot_from_rest_is_not_ahead_of_the_gyro` in `pi/slam/test_odometry.cpp`: a plant whose gains (0.03) are far under
  the filter's prior (0.18), the filter confident of them, a rest and a pivot with the gyro only: heading 0.81 rad (46 degrees) ahead of the body without
  `w_step_rel` (the gyro refused three frames, `used`/`gated` as above), 0.003 rad with it;
* the recordings of the 12 gyro runs replayed with the fix (the data are the same; the filter differs): the largest heading error of each run
  2.5, 3.2, 4.1, 2.0, 2.1, 2.9, 0.8, 4.3, 1.5, 2.0, 1.4, 2.2 degrees (was 2.4 to 12.0 in the same recordings);
* every existing test unchanged and passing: `test_odometry` (with the rest-lock test), `test_odometry_twin`, `test_odometry_real` (the real stall, cruise,
  pivots and straights), `make slam-cv-test`, `make pi-test`, `roverslam-test`.

## What the fix does not do

Without the gyro the same pivot still turns 4 to 23 degrees too far: replaying the 12 no-gyro recordings with the fix gives final errors 21.6, 15.6, 8.9, 10.9, 11.8, 9.7, 1.0,
7.6, 5.1, 11.8, 15.4, 9.7 (was 22.8, 17.7, 9.7, 9.8, 10.6, 7.6, -0.4, 6.5, 5.0, 12.1, 16.1, 8.3): no better, as expected, since there the camera alone corrects the model
and the twin's far field is marked untrustworthy in a pivot. This is the limit docs/2026-12-06-rest-lock.md recorded ("the end of the run without the gyro is still 20 to 25 degrees off");
the twin profile's `far_turn_rel` 1.0 is the twin's, the real front end's far field agrees with the gyro within 1 to 5 %. It matters on the real rover **in a gyro
dropout** during a pivot (the real recordings have gaps of 0.3 to 6.5 s under motor power, floor-04 and -06; the twin's `--gyro-dropouts` simulates them and is off
by default). That deserves an issue of its own: "the heading through a pivot when the gyro drops out: the model over-predicts, the camera far field is weighted for no
parallax" (not opened here).

## The set-up, in the test

* `sensors=True`: the twin has the simulated gyro, as the real rover has its BNO085 (the profile and `--no-imu` are as before; roverslam refuses
  the simulated sensors outside the twin). That changes what the test measures from "the filter's luck without a gyro" to the labeller's hand-off and placement on a
  filter that has what the real one has. The limits are not widened: 0.5 m and 20 degrees as before (observed: 0.08 m and 7.5 degrees at most over 15 runs).
* the bearing check's bound, which was `heading error + pan error + atan(position error / distance) + 3 degrees`: the position term is an angle
  whose exact value is the arcsine (the object is that far from where the filter put the camera, and the true camera is that far from it), the arctangent is smaller by up
  to 3 degrees when the distance is a few times the error (the two failures: 0.4 m of error at 0.3 to 0.5 m), and the margin of 3 degrees was sized to hide this and was not
  derived. With the arcsine, the bearing is explained to within **-0.17 to 0.39 degrees** (the largest excess in each of 15 runs of about 80 single-sighting objects),
  from the heading, the pan (measured at the frame's time against the message's: up to 1.0 degree) and the position. The margin is now **1.0 degree**
  (`BEARING_MARGIN_DEG`), two and a half times the largest excess.

## Counts after

All with the fix and the gyro, evidence in `~/rover-data/maps/2026-12-07/labeller-drift/` (`fixed12/`, `final_solo/`, `final_beside/`; plots `fixed12/heading_error.png`,
`gyro/heading_error_live_unfixed.png`, `gyro/heading_error_replay_fixed.png`, `main/heading_error.png`):

* the 12-run table again (the test's scenario, recorded, live): 12 of 12 pass; heading error at the end -1.5 to 1.4 degrees, **the largest at any time 1.2 to 3.0 degrees** (was 3.8 to 23.4
  without the gyro, 2.4 to 12.0 with it and the filter unfixed; first > 5 degrees: none), the curves one bundle within 3 degrees from the start to the end
  (`fixed12/table.txt`; the frame interval 67 ms, at most 72, the same as before);
* `test_labeller_bus.py` as committed, alone, 15 times: **15 of 15 pass**; the keyframes' pose error at most 0.08 m and 6.9 degrees, the pan at most 0.9 degrees,
  the bearing's excess over what the errors explain at most 0.29 degrees (a run before the margin was set, 15 runs, 15 of 15: at most 0.39);
* the same test 5 times with `test_pose_bus.py` and `test_stations_bus.py` running beside it at the same time: **5 of 5 pass** (and the two others: 2 and 3 passed each time).

Before, on this machine: 3 of 12 failed alone (above); the filter fix alone (no gyro) would not have changed that count.

## Left

* the heading through a pivot without a gyro (above), an issue of its own;
* the explanation of why the learned gains at the third pivot (0.06 to 0.10) differ so much from run to run (the gain's covariance there is as large as the
  gain, 0.076 against 0.09: the straights teach it little) was not pursued; it is why the pivot was on a knife edge, and `w_step_rel` makes the pivot not depend on it when a gyro is there;
* the twin test, real time, still takes about 50 s a run; nothing here changed the waits (PR #86's simulated-time waits are in).
