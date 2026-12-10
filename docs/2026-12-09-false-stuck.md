# The false STUCK of the explorer's second leg (2026-12-09)

Part of rover-bot#42. In the camera-only Explore recorded as `20261210-001129` (2026-12-09, carpet, 200 s) the rover raised STUCK on open
carpet with nothing near it, backed off and gave the leg up. The lab's overhead camera shows it was never stuck. A first false STUCK
on this carpet was fixed on 2026-12-07 (`docs/2026-12-07-false-stuck.md`: the gains collapsing on a noisy fit); this is a different one, and
the earlier fix's rules are what it got through.

## The evidence

The explorer's trace (`explore-trace.csv`, `t_s` the boot clock) and the replay (`slam-replay --csv --odom`, `tools/stuck_window.py`, one line a
frame, 67 ms apart, no dropped or late frames):

* 2844.8 to 2846.6 s: cruise, estimated 0.07 to 0.19 m/s, 35 to 45 floor-fit inliers.
* 2846.7 s on: the explorer's command falls (0.48 to 0.42) and the estimate with it. From 2846.69 to 2847.55 s the floor fit is **valid and
  good** (35 to 48 inliers, quality 1.00, residual 0.14 to 0.30 px) and reads 0.3 to 5 mm a frame, mean 1.7 mm (0.025 m/s).
  A fit that good "by its own numbers" is STUCK's evidence of rest; the mean of the last good fits was under the rule's 0.02 m/s and STUCK was
  raised at 2847.29 s (the live run at 2847.6 s; the replay is a few frames earlier).
* 2847.62 to 2848.49 s: the rover accelerates (the explorer's breakaway raises the command 0.52, 0.57, 0.67). The fit now **sees it**, but
  badly: 6 to 31 inliers, quality 0.15 to 0.93, residual 0.33 to 0.57 px, and reads +5, +8.5, +3, +17, +4, +8, +24, +23, +8, +22, +18, +34,
  +22 and -21 (6 inliers) mm in 14 frames: 13 of the 14 forward, 176 mm in sum (202 mm with the filter's floor scale 1.15). The filter
  refused the floor forward measurement on 8 of the 14 (the rule that wants 20 inliers and a clean residual), used it on 3 and was offered none on 3,
  and STUCK, up since 2847.29, held the speed at zero with a sigma of 0.02 m/s: v 0.003 to 0.01 m/s while the rover did 0.2.
* 2848.55 to 2848.69 s: three frames with no fit (0 to 9 inliers, `floor_valid` 0): the fit said "no measurement", correctly. The back-off.

The lab camera (`~/rover-data/incidents/2026-12-09-false-stuck/f-00.jpg` to `f-26.jpg`, the rover tracked by its dark body with
`track_dark_blob.py`: the body's centroid and width). Times are seconds into the run as the task gave them, so boot time is that plus 2815.27.
The picture's scale changes by 40 % as the rover goes away (body width 396 px at f-00, 235 at f-17), so px are turned to mm with
0.87 mm/px at the mean width (350 px) scaled by 350 over the width in each frame. 0.87 is fitted to the cruise before the creep (f-00 to f-09: 278 px
(raw) against the filter's 241 mm path of the same stretch, which uses the floor scale fitted to taped legs), so it is **not independent of the
filter in the cruise**; it agrees with the rover's size (a 0.2 m chassis at 250 to 300 px). Uncertainty taken as 15 %.

| lab frames | into the run | px/step | mm/step | speed mm/s | what the filter said |
|---|---|---|---|---|---|
| f-00 to f-08 | 29.0 to 31.0 s | 18 to 49 | 15 to 41 | 85 to 130 | cruise, right |
| f-09 | 31.24 | 21 | 21 | 90 | v falling |
| f-10 to f-12 | 31.47 to 31.95 | 13, 13, 11 | 13, 13, 11 | 47 to 57 | creep: fit 0.3 to 5 mm a frame; STUCK raised at 32.0 s |
| f-13 | 32.29 | 26 | 28 | 83 (over 0.34 s) | v 0.003 |
| f-14 | 32.53 | 29 | 32 | 133 | v 0.004, STUCK |
| f-15 | 32.76 | 36 | 41 | 180 | v 0.004, STUCK |
| f-16 | 32.97 | 40 | 47 | 225 | v 0.004, STUCK |
| f-17 | 33.24 | 52 | 68 | 250 | v 0.005, STUCK; then the back-off (f-18: the rover reverses) and it stands (f-23 on) |

The distance from the creep's start (f-09, 2846.55 s) to f-17 (2848.55 s): **about 254 mm** (+-15 %), over the creep and the acceleration. The
estimate over the same stretch read 37 mm; the stretch f-13 to f-17 alone is 217 mm, the "fifth of a metre" of the task. The fit's own sums:
creep 2846.69 to 2847.55 s 21 mm raw (24 mm with the floor scale) against the lab's 37 to 50 mm: the good fit **under-reads a creep at
0.05 m/s by about half**; acceleration 176 mm raw (202 with the scale) against 217: the poor fits, taken together, were about right.

## The cause

Not one of the candidates alone; two rules of the filter, in order.

(1) **The camera's "about zero" was taken for rest on a body that was moving.** At 0.05 m/s the rover moves 3 mm a frame and the floor fit's noise is
2 to 3 mm a frame with a bias toward zero; the rule that STUCK needs a good fit whose mean over the last eight good frames is under 0.02 m/s
cannot tell that from a stall (the real stall of floor-03 reads the same: -1 to +5 mm, mean about 1). Nothing in the fit separates them.
What does is a witness that does not share its noise: **the gyro's 1.5 to 6 Hz band** (the IMU witness of `docs/2026-12-07-imu-motion-witness.md`) read
0.040, 0.027, 0.028, 0.020, 0.022 rad/s over the creep, loud, as a rolling body's is; every real stall on carpet reads 0.002 to 0.003 (0.014 at most).
(2) **STUCK, once up, could not be ended by what the camera then saw.** The flag's release wants two frames with a clean residual (0.35 px or less);
the acceleration's 14 fits were 0.33 to 0.57 px and counted as "head moving, no evidence either way", and the forward gate refused them, so the
speed estimate was held at zero by the flag itself and not by the wheel model.

Against the other candidates:

* **(a) the fit returning a confident zero** was not what happened in the acceleration: it returned motion (positive on every frame, 176 mm in sum)
  and, where it had nothing, it said so (`floor_valid` 0, 0 inliers). In the creep it did return a valid, good, small number, which was the
  under-read above and is an honest reading of a sub-pixel shift, not a fault of validity. No change to the fit.
* **(b) a floor patch that does not move in the picture** is excluded: the camera looks level over the carpet and sees only the floor (the bottom 28 % of
  the frame), the room and boxes (above), never the rover's body or shadow (frames 536 and 548, `tools/dump_frames.py`); the same fit reads 3 to 10 mm a
  frame in the cruise, so the floor patch moves.
* **(c) a gate that rejects a fast fit and falls back to zero**: partly. The forward gate refused the poor fits, correctly by its own rule, but the
  fall-back to zero was the STUCK flag's hold, not a gate default; with STUCK not raised the same refusals leave the wheel model to carry the
  speed (and a SLIP flag, the floor moving less than the model expected, is what the replay then raises: 0.04 against 0.08 m/s).
* **(d) the gains collapsing**: no. 0.165 / 0.102 all through (the band's ceiling and its right-gearmotor ratio); the model's target speed was 0.08 m/s
  through the creep, the rover did 0.05.
* **(e) timing**: no. Every dt is 67 ms; no frame dropped or late.

An independent picture check was tried and abandoned: phase correlation of the floor strip between frames (per frame and over ten frames) reads
+-3 px at carpet's grain for 1 px signals and does not correlate with the fit (r = -0.01 on the cruise); it says nothing here.

## The change (`pi/slam/odometry.hpp`; the floor fit, `floor_follower.hpp`, `floor_feed.hpp` and the front end are untouched)

1. **The gyro band vetoes the fit's "about zero".** When the wheels have been driven for `imu_rest_drive_s` (1.5 s: the start's strain is not motion),
   the head has been quiet for `stuck_veto_head_quiet_s` (0.5 s: the servo is loud) and the band over the half second is at or over
   `stuck_imu_veto_rms` (0.016 rad/s, twice the rest threshold, the same as the witness's release), good still fits do not count as evidence
   of rest. The front end's own "nothing moved" (a static picture) still does. The twin profile has it off, like the witness.
2. **A camera-raised STUCK ends on six poor fits that read forward.** The last six frames, each with at least `stuck_loose_inliers` (8) inliers, whatever
   the residual, each reading forward by more than `stuck_floor_speed` (0.04 m/s), median over `stuck_loose_speed` (0.08 m/s). A stall's noise
   (bursts of 10 to 20 mm among 0 to 3 mm) fails the minimum; a first try with a mean and a looser minimum ended floor-03's stall for 1 s and was
   tightened (the real-stall events are now identical to before).

No timeout was changed. Both are constants of `OdomConfig`, not of `rover.conf`.

Cost: the window is half a second long, so after a stop from speed the band stays loud for up to 0.5 s and a real collision is flagged that much later
(floor-02, wheels in the air, after a reversal: STUCK 0.47 s later, 23 frames flagged against 30).

## Tests

* `pi/slam/testdata/real-creep-accel`: a cut of the recording (31.0 to 37.5 s, 98 frames, 2.1 MB: the same size as the other real clips; `slam-cut`).
  `test_odometry_real`: no STUCK; the distance over the creep and acceleration (2846.55 to 2848.55 s) between 150 and 330 mm (lab 254 +- 30 %; the
  filter reads 180); the mean speed over the last 0.7 s of the acceleration over 0.08 m/s (it reads 0.18); with the two rules off the clip is STUCK
  for 20 frames and reads 33 mm.
* `test_odometry`: `test_a_fit_near_zero_needs_the_gyro_band_to_agree` (a band of 0.03 after 3 s of drive: not STUCK; the same without the rule: STUCK;
  a quiet band, a loud first second, a window that is not whole, a band of 0.014: STUCK as before) and
  `test_poor_fits_reading_motion_end_a_camera_stuck` (ends within 0.6 s; not without the rule; a stall's noise does not end it).
* `make slam-cv-test`, `make pi-test`: pass (the stall clips `real-stall`, `real-stall-imu`, `real-x-a-*`, the taped legs unchanged).

## How often, in the seven recordings (replay of origin/main, `tools/replay_all.sh`, `tools/zero_fit_survey.py`)

A stretch is 0.4 s or more with the wheels driven (for 1.5 s), the body not turning, the model expecting 0.02 m/s or more, the floor fit's mean
under 0.04 m/s in magnitude and a sign of motion that is not the fit: the gyro band at 0.016 or more on 70 % of the frames, or the picture's own
shift at 0.3 px or more, the head still.

| run | stretches | seconds | wheel model minus estimate over them | STUCK events before (frames) | of those, band loud on arrival | after |
|---|---|---|---|---|---|---|
| 20261209-233118 | 4 | 3 | 29 mm | 4 (8) | 4 | 1 (2) |
| 20261209-234020 | 4 | 4 | 46 mm | 1 (11) | 1 | 1 (11) |
| 20261210-001129 | 2 | 2 | 23 mm | 3 (45) | 3 | 0 (0) |
| 20261210-001645 | 4 | 4 | 37 mm | 0 | | 0 |
| 20261210-002726 | 3 | 2 | 30 mm | 1 (2) | 1 | 0 |
| 20261210-003452 | 3 | 3 | 24 mm | 3 (13) | 2 | 1 (6) |
| 20261210-004214 | 7 | 7 | 48 mm | 4 (22) | 4 | 1 (2) |

27 stretches, 25 s, 237 mm in all by the wheel model's reckoning (the model is itself low in a creep): the fit reading about zero on a moving body is
common, 2 to 7 times a run, and mostly harmless, because the filter follows the model through it. It costs distance when it makes a STUCK: 16 STUCK events in
the seven runs, 15 of them with the band loud (a moving body) when they rose, 8 of those 2 frames long. The one with a lab camera, 20261210-001129 at 2847 s, lost
about 217 mm (the lab's 254 against the estimate's 37); the others are 1 to 8 mm of estimated travel under 0.03 to 0.06 m/s of model for 0.13 to
0.8 s: at most 163 mm all told by the model, not measured. The four events that remain were raised inside the first second of a drive (0.67 to 0.93 s,
before the veto starts): two of 2 frames, one of 0.4 s, one of 0.73 s (head moving).

## Before and after (replay of all seven, and the 2026-12-07 stalls and taped legs)

STK is events, STKfr is frames flagged, path is the sum of the pose's steps, the end pose is x, y in mm and the heading.

| run | STK before | STKfr | path mm | end pose before | STK after | STKfr | path mm | end pose after |
|---|---|---|---|---|---|---|---|---|
| 20261209-233118 | 4 | 8 | 9025 | 1514, 272, 123.7 | 1 | 2 | 9028 | 1503, 275, 123.7 |
| 20261209-234020 | 1 | 11 | 11839 | 643, -270, -72.1 | 1 | 11 | 11839 | 643, -270, -72.1 |
| 20261210-001129 | 3 | 45 | 3521 | 357, 249, -81.7 | 0 | 0 | 3845 | 456, 309, -81.9 |
| 20261210-001645 | 0 | 0 | 10876 | -332, -212, -125.9 | 0 | 0 | 10876 | -332, -212, -125.9 |
| 20261210-002726 | 1 | 2 | 10461 | 112, -128, -122.5 | 0 | 0 | 10490 | 121, -136, -122.5 |
| 20261210-003452 | 3 | 13 | 12716 | 1782, -440, -166.9 | 1 | 6 | 12758 | 1743, -437, -166.9 |
| 20261210-004214 | 4 | 22 | 14383 | 499, 1239, -16.4 | 1 | 2 | 14381 | 499, 1230, -16.3 |
| floor-03 (real stall) | 3 | 119 | 1210 | 130, -50, 121.7 | 2 | 117 | 1239 | 105, -54, 121.7 |
| floor-02 (wheels off) | 1 | 30 | 397 | 136, -8, -6.0 | 1 | 23 | 401 | 132, -7, -6.0 |
| floor-04-pivots | 1 | 30 | 255 | -37, -46, -163.1 | 1 | 30 | 255 | same |
| starts-fwd-rev-01 | 4 | 88 | 2358 | 69, -14, 10.2 | 4 | 88 | 2358 | same |
| wheels-up-03 | 1 | 142 | 8 | 3, 0, 0.0 | 1 | 142 | 8 | same |
| x-a, x-leg1 | 0 | 0 | 1554, 1613 | | 0 | 0 | same | same |
| tape-leg2, 3, 5, 6, 7 | 0 | 0 | 387, 371, 373, 815, 391 | | 0 | 0 | same | same |

The recording of the fault reads 324 mm more path and ends 99 mm further on in x, 60 mm in y; over the creep and acceleration alone the estimate goes
from 37 to 189 mm (the lab 254 +-15 %: still about a quarter short, below). The real stall on carpet keeps both of its long events (floor-03's 393 s
blip, 1 mm and 2 frames, is gone: some windows of its band read over 0.016); the wheels-up and starts-fwd-rev recordings are unchanged; floor-02
loses 7 frames at the start of its event (above).

## Tools

`tools/stuck_window.py FE_CSV ODOM_CSV T0 T1` (the fit's and the filter's state a frame at a time), `tools/dump_frames.py REC OUT T0 T1 [STEP]` (the
recording's frames as JPEGs), `tools/zero_fit_survey.py DIR NAME...` (the stretches, the STUCK events and the table above) and
`tools/replay_all.sh SLAM_REPLAY OUT` (the replays it reads).

## What is still uncertain

* **The distance scale of the lab camera** is fitted to the filter's own cruise (0.87 mm/px, +-15 %): the lab's 254 mm is the cruise-calibrated
  figure, not a tape measure; the "within 30 %" of the test is the honest width of it. A tape strip laid in the lab's view would pin it (the open
  item of #42, step 3).
* **The creep's under-read is not explained**: the good fit read about half of the lab's speed at 0.05 m/s (21 mm against 37 to 50 over 0.85 s).
  The estimate then follows the model (0.08 target, the rover 0.05), so a SLIP flag is raised where it is fair, but the filter's speed in a creep is about
  twice the fit's and the rover's true speed is between. If a fit's sub-pixel bias is the cause it is the front end's (floor_follower, LK at 0.5 px steps
  on carpet), and the follower is shared with the range layer, so it is not touched here.
* **The acceleration is still under-counted** (180 mm against 254 in the stretch): the poor fits are refused and the model (0.04 to 0.2 m/s) under-predicts
  the breakaway's jump. Letting poor fits in at a low weight is a filter change with a wider reach than this fault.
* **The veto does not act in the first 1.5 s of a drive**, where the strain of a start is as loud as motion; the four remaining events in the seven
  recordings (0.13 to 0.73 s) are there. A rover that starts slowly can still be called STUCK by the camera, as before this change.
* **A real stall with a loud band** (the wheels spinning on a loose surface, a body vibrating against a wall) is not caught by the camera any more;
  the front end's "nothing moved" and the IMU's own witness (quiet band) remain, and the explorer's no-progress rule. No such stall is in the
  recordings (the only real stall on carpet reads 0.002 to 0.003); a hard push at a wall remains open (#42, step 4).
* **The explorer's reaction**: its command rose while STUCK was false and the rover then accelerated past cruise (the breakaway controller reacting
  to a speed estimate that was too low). With the estimate right the command should not rise; that is `explorer.hpp` and not changed here.
* The replay differs from the live run by a few frames (STUCK at 2847.29 s against 2847.6 s); the live trace was not re-run.
