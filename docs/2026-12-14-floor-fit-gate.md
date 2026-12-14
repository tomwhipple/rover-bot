# The floor fit's gate against each frame's true motion: it is not why the filter reads short (2026-12-14, rover-bot#46)

Result in one paragraph. docs/2026-12-12-drive-scale.md found that on the taped legs of 2026-12-07 the floor fit summed over every frame is 1.01 of the
tape while the filter's gate lets through frames that add to 0.32 of it, and took the gate for the reason the fused estimate is 0.91 of the tape at floor
scale 1.00 (so 1150 to make it up). Read frame by frame against the truth, that does not hold. **The frames the gate refuses read long, not right**: on
the taped legs those refused for their residual alone read 1.41 of their truth, those under 20 inliers 1.21; in the twin, where every frame's truth is
exact, the refused frames read 1.5 to 2.0 of it. The frames it keeps read 0.91 (legs) and 1.11 (twin, at its floor scale 760). The 1.01 is clean frames that
read short plus noisy ones that read long. **No setting of the gate moves the fused estimate by more than 0.03**: with the gate's forward rules off
altogether the filter uses 0.72 of the legs' frames (0.38 shipped) and reads them at 0.906 of the tape at scale 1.00 (0.914 shipped); the loosest
combination tried reads 0.939, its extra frames weighted down by the fit's own noise model. In the twin the run-to-run spread of the drive scale (sd
0.060 and 0.026 for the two worlds) does not move under any setting, because each run's fused scale follows that run's own fit (fused = the used
frames' reading less about 0.07). Nothing changed in the shipped filter; the 1150 stays until the long taped drives. It does not stand in for refused
frames: it makes up for the frames the filter weights most reading short (residual under 0.3 px 0.78 of the truth, 35 inliers or more 0.80, the used frames at cruising speed 0.93).

Everything here is numbers. No camera picture of the real rover was opened; the recordings were read by slam-replay and the scripts below.

## Data and tools

* The five taped legs of 2026-12-07 (`~/rover-data/recordings/tape-leg{2,3,5,6,7}`, tapes 368, 356, 432, 800, 343 mm; docs/2026-12-07-tape-drive.md). Only
  each leg's total is measured, so a frame's truth is the tape spread over the drive's window in proportion to the wheel model's speed. The shape of the
  start and the coast is the model's: frames under 4 mm a frame of that truth are left out of the speed table.
* Ten twin benchmark runs on the resolvable carpet at floor scale 760 (docs/2026-12-12-drive-scale.md section 4, five seeds each of lab_home and
  doorway_home, made by PR #202's branch with its drive scale on, 11 to 16 m each), kept in `~/rover-data/analysis/2026-12-14-floor-fit-gate/twin-runs`
  (each run's `rec/`, `truth.csv`, `slam.conf`). Replayed with main's filter and the run's own settings; truth per frame from truth.csv on frames
  driven straight (3 mm or more, under 1 degree).
* `make floor-gate-sweep GATE_ARGS='OUT TAG "MA_OUT ..." odom:K=V ...'` (tools/floor_gate_sweep.sh) replays both with the settings changed and prints
  the score; `python3 sim/floor_gate_study.py study OUT TAG NAME=RUN ...` prints the tables below.

## 1. What the gate refuses, against the truth

Each frame in the first stage of the gate it fails, in the filter's order (pi/slam/odometry.hpp `floor_update`): no fit; under 12 inliers or quality 0.3
(not offered); the sideways check; under 20 inliers; quality under 0.5; residual over 0.45 px; the gyro turning; the sign against the wheels'; the
chi-square gate; used. Fit over truth summed over the group, and the median |fit - truth| per frame.

| stage | legs: frames | fit/true | median error mm | twin: frames | fit/true | median error mm |
|---|---|---|---|---|---|---|
| no fit | 15 | 0 | 12.0 | 58 | 0 | 11.2 |
| under 12 inliers or quality 0.3 | 42 | 1.36 | 13.4 | 551 | 1.37 | 29.5 |
| sideways check | 0 | | | 1208 | **0.95** | **1.8** |
| under 20 inliers | 35 | 1.21 | 7.6 | 253 | 1.71 | 10.6 |
| quality under 0.5 | 1 | 0.83 | 2.5 | 134 | 1.75 | 16.9 |
| residual over 0.45 px | 34 | 1.08 | 5.7 | 2539 | 1.53 | 10.3 |
| turning | 10 | 0.81 | 3.8 | 95 | 1.09 | 2.1 |
| sign | 3 | -0.17 | 13.4 | 559 | -0.52 | 8.3 |
| chi-square | 7 | | 0.5 | 13 | 0.91 | 6.3 |
| **used** | 89 | **0.91** | 3.3 | 7879 | **1.11** | 2.5 |

Refused by one criterion alone: residual (legs 24 frames, 1.41, 4.7 mm; twin 1987, 2.04, 9.5 mm), inliers (2, 2.39; 20, 1.34), the turn (10, 0.81, 3.8 mm; 92,
1.13, 2.1 mm), the sideways check (twin 1167, 0.95, 1.8 mm).

The gate's own numbers against the error (fits past the weak gate): the error grows and the reading goes long as the residual rises and the inliers and quality
fall, on both floors. Residual under 0.3 px: legs 0.78 of the truth and 1.0 mm, twin 0.96 and 1.7 mm; 0.3 to 0.45: 0.90 / 3.8 mm and 1.12 / 4.8 mm; 0.45 to
0.6 (refused): 1.19 / 7.1 mm and 1.38 / 9.1 mm. Inliers 35 or more: 0.80 / 1.6 mm and 1.07 / 3.2 mm; 12 to 20 (refused): 1.21 / 7.6 mm and 1.70 / 10.6 mm. So
the residual and the inlier count are what they are meant to be, predictors of a bad frame, and what they predict is a frame that reads long.

The one group of refused frames that is right: in the twin the sideways check refuses 9 % of the straight frames whose forward motion is good (0.95, 1.8 mm).
On the taped legs it refuses none; on the real exploring recordings of 12-10 to 12-12 7 % of driven frames, pivots included.

By speed (truth, mm a frame), the fit's reading over every frame, the used ones and the clean ones (residual 0.3 px or less, 35 inliers or more):

| speed | legs: every | used | twin: every | used | clean |
|---|---|---|---|---|---|
| 4 to 8 | | | 1.22 | 1.20 | 0.97 |
| 8 to 11 | 0.97 | 1.01 | 1.15 | 1.08 | 0.98 |
| 11 to 14 (the legs' cruise, 153 frames) | 1.01 | 0.93 | 1.14 | 1.05 | 0.92 |
| over 14 | 0.73 | 0.70 | 1.00 | 0.95 | 0.82 |

In the twin the clean fit reads shorter as the rover goes faster (0.97 to 0.82). The legs were all driven at one level, so they cannot show it.

## 2. Loosening the gate, by replay

`make floor-gate-sweep`, legs at floor scale 1000 and 1150, the twin at 760. Twin: fused distance over true on straight frames (mean over five runs, sd),
the share of straight frames whose forward fit was used, end and largest position error (sim/slam_score.py), means.

| setting | legs fused/tape 1.00 | 1.15 | legs used | lab fused (sd) | used | end / max mm | doorway fused (sd) | used | end / max mm |
|---|---|---|---|---|---|---|---|---|---|
| shipped | 0.914 | 0.970 | 0.38 | 0.991 (0.060) | 0.54 | 207 / 326 | 1.053 (0.026) | 0.64 | 350 / 592 |
| fwd_min_inliers 12 | 0.916 | 0.972 | 0.39 | 0.991 (0.060) | 0.54 | 204 / 324 | 1.053 (0.026) | 0.64 | 352 / 595 |
| fwd_min_quality 0.3 | 0.914 | 0.970 | 0.38 | 0.991 (0.060) | 0.54 | 206 / 325 | 1.053 (0.026) | 0.64 | 351 / 593 |
| fwd_max_rms_px 0.6 | 0.929 | 0.991 | 0.47 | 1.005 (0.068) | 0.66 | 206 / 336 | 1.068 (0.026) | 0.74 | 345 / 618 |
| fwd_max_turn_rad 0.02 | 0.922 | 0.983 | 0.42 | 0.993 (0.062) | 0.55 | 209 / 326 | 1.055 (0.026) | 0.64 | 355 / 596 |
| floor_left_sigma 4 mm | 0.914 | 0.970 | 0.38 | 0.987 (0.058) | 0.62 | 234 / 338 | 1.049 (0.029) | 0.73 | 384 / 619 |
| fwd_after_left_refusal | 0.914 | 0.970 | 0.38 | 0.986 (0.058) | 0.62 | 221 / 328 | 1.049 (0.029) | 0.73 | 376 / 593 |
| inliers 12, rms 0.6, turn 0.02 | 0.939 | 1.008 | 0.56 | 1.009 (0.068) | 0.67 | 196 / 330 | 1.070 (0.026) | 0.75 | 350 / 624 |
| the same, quality 0.3, forward after a sideways refusal | 0.940 | 1.009 | 0.61 | 1.005 (0.068) | 0.76 | 202 / 334 | 1.066 (0.029) | 0.86 | 379 / 629 |
| no forward rules (fwd_min_inliers 0) | 0.906 | 0.973 | 0.72 | 0.985 (0.062) | 0.83 | 234 / 346 | 1.044 (0.026) | 0.88 | 392 / 607 |

`fwd_after_left_refusal` is new, a switch in OdomConfig (off): a fit that fails the sideways check still offers its forward motion, without its turn.

Read: the most the legs move is 0.914 to 0.940 at scale 1.00, by letting in frames that read long (in the twin those frames read 1.2 to 1.3 of the truth:
the used frames of the loosest setting read 1.02 to 1.31 per run). The twin's spread does not narrow and its end error is not better beyond the seeds' scatter;
admitting the twin's right-but-refused sideways frames makes the end error worse in both worlds. No change is shipped.

## 3. What the 1150 is, and what would settle it

Per twin run the fused drive scale follows the run's own used frames: 0.880 against 0.952, 1.049 against 1.143, ... 1.007 against 1.076 (all ten in the study
output). The spread from run to run is the fit's own (its used frames read 0.95 to 1.16 of the truth from run to run), not the share the gate passes.
On the legs the fused estimate at scale 1.00 is 0.91 to 0.94 whatever the gate, because the frames with the most weight read short (0.78 to 0.80 of their
truth on the legs, though at the start and the coast where the truth here is the model's shape) and the wheel model reads 0.94. The 1150 makes up for that.
Whether it is a speed effect (the twin's clean fit reads 0.97 at 4 to 11 mm a frame and 0.82 over 14) or a fixed one cannot be told from five legs driven at
one level.

What settles it: taped straight drives of 2 m or more on both carpets, at two speeds (the 2026-12-07 legs' about 0.19 m/s, and about half of it), replayed with
`make floor-gate-sweep` (scale 1000 and 1150) and with PR #202's `odom:drive_scale=1`. If the clean fit's reading is the same at both speeds, the factor is a
constant of the camera model and belongs in the calibration; if it falls with speed, a speed term in the fit's noise or a blur correction, not a gate.

## Not done

* The fit's per-run bias in the twin (its used frames 0.95 to 1.16 of the truth from run to run) is not explained.
* Why the twin's sideways check refuses good forward fits is not found.
* The real per-frame truth is the model's shape; only the legs' totals are measured.
