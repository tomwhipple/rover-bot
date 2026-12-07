# The tape drives of 2026-12-07: the estimate reads 0.65 of the distance (part of #39)

Five straight drives of the real rover on carpet, along a tape on the floor, each with a recording (`~/rover-data/recordings/tape-leg2` ...
`-leg7`, the owner's table in `~/rover-data/tape/2026-12-07/truth.md`, snapshots beside it; not committed except the two clips below). The
owner read the tape at the front face of the lens by eye, before and after each leg: each reading is good to about an inch (25 mm), so a leg's
distance is good to about 35 mm (two readings), and a single ratio is noisy. Legs 1 (an open-loop 46 degree turn) and 4 (a heading hold that
oscillated) are not distances and are not used.

| leg | drive | tape (mm) | estimate before (mm) | ratio | estimate now (mm) | ratio | error now (mm) |
|---|---|---|---|---|---|---|---|
| 2 | 2 s | 368 | 221 | 0.60 | 255 | 0.69 | -113 |
| 3 | 2 s | 356 | 261 | 0.73 | 303 | 0.85 | -53 |
| 5 | 2 s | 432 | 265 | 0.61 | 322 | 0.75 | -110 |
| 6 | 4 s | 800 | 517 | 0.65 | 844 | 1.06 | +44 |
| 7 | 2 s | 343 | 221 | 0.64 | 350 | 1.02 | +7 |
| all | | 2299 | 1485 | 0.65 | 2074 | 0.90 | |

"Before" is the shipped configuration (the recorded `odom.csv` reproduces to the digit: `slam-replay` of the recordings with `pi/rover.conf`);
"now" is the same replay with `slam_floor_scale_permille = 1350`, the whole recording each time. The 4 s leg and the 343 mm leg are within 50 mm
now; the three other 2 s legs are 53 to 113 mm short. The old estimate was 0.60 to 0.73 on every leg; the mean of the five ratios, 0.65, is what
the owner asked for as the first approximation. The estimate is not repeatable to better than a few cm in any case: cutting the same recording
1.5 s or 2.5 s later moves the end of leg 6 by 40 mm and of leg 7 by 70 mm (the filter's start is a different run).

## Where the 0.65 comes from

All replays are `slam-replay` over the recordings, the front end's CSV (`--csv`) beside the filter's (`--odom`). `build/tape/*.py` in the
working tree (not committed) holds the scripts.

**(a) The front end's floor measurement alone.** During the drives the floor fit is mostly noise. A frame moves 8 to 12 mm; the fit's
forward value on a frame that passes the filter's gate (12 inliers, quality 0.3) runs from -190 to +160 mm, with 3 to 30 inliers (a still
frame has 38 and 0.02 px rms, a moving one 0.3 to 0.7 px), the median image shift is 4 to 16 px a frame (the gyro's turns included), and only
14 to 31 of the 32 (63 for the 4 s leg) driven frames pass. The sum of the passing frames is 0.3 to 0.7 of the tape; the mean of the passing frames
times the number of driven frames (the only way to bridge the failed ones; biased low if the failures are the faster frames) is, per leg,
0.73 1.13 0.53 0.72 0.96 of the tape, **0.78 in all**: the front end alone reads about 0.78, per-leg scatter 30 %.

**(b) What the filter made of it.** The filter ends at 0.65, that is 0.83 of the front end's 0.78 (the same ratio, 0.83 to 0.84, at a scale of 1.4;
0.70 at 2). The filter uses the floor fit's forward motion on about 20 frames of a leg and bridges the rest with its motor model (PWM times the
gains it learns, about 0.07 to 0.13 m/s a unit), and the noise above makes its measurement weight small and its learned gains uncertain; at the
start of a drive its speed is 0.04 to 0.1 m/s for the first 4 to 6 frames while the rover is already moving 5 px a frame. So the shortfall has two parts:
about 0.78 from the floor fit's metres and about 0.83 from the filter on top. A scale on the fit's metres therefore reaches the end of the
drive at about 0.7 of its size: 1.35 on the fit moves the five legs from 0.65 to 0.90, not to 0.88.
The tape's own two-point fit (tape = 1.46 x estimate + 4.5 cm) shows the same: part of the missing distance is a per-drive offset
(start-up and stop), part a scale. With one 4 s leg the two cannot be separated.

**(c) What pitch, height, principal point and focal length do to (a).** All four move the floor fit's metres by a smooth factor (the metres a floor
pixel stands for are `f h / v^2` per pixel of shift at a row `v` below the horizon): the height and the focal length multiply it (`h` 200 mm:
x1.21, `f` +6 %: x1.06); a pitch up moves the floor at each row farther (a level camera read as pitched up by 2.3 degrees: x1.4 at the band's
far edge, x1.15 at its near edge, so about x1.3 to 1.5 on the metres); a row offset of the principal point acts as a pitch. The five legs cannot tell them
apart: they are all one factor on the same band of the same frames. What the replays show:

* **Tilt, level model** (`slam_cam_tilt_decideg`, up negative), chi-square of the five legs against the tape with 35 mm per leg (`odom` is the
  filter's end, `fe` the front end's estimate of (a)): tilt 0: odom 125, fe 86; -0.8 deg: 65, 62; -1.2: 72, 51; **-1.6: 32, 32**; -2.0: 35, 180;
  -2.4: 65, 92; -3.2: 48, 56. The curve falls to about 1.6 degrees up, and past 2 degrees it is noise (the floor band moves with the horizon and the passing
  frames fall from 14 to 2 a leg at -3.6 degrees; at the measured 4.7 degrees up the fit passes no frame on three legs, the starvation
  `docs/2026-12-07-measured-camera.md` found). The fitted pitch is **1.6 degrees up, with a spread of at least 1 degree**, and the filter's end still reads 0.83 there.
* **Mounted camera** (`slam_cam_mount = pan`, 4.7 degrees up at pan 0 by the board of 2026-12-06): the filter reads 0.69 (chi-square 97); the pan
  axis' and the camera's pitch can be varied by 3 degrees and the filter's end stays between 0.66 and 0.72. The fit does not respond to pitch in a way these
  five legs resolve.
* **Height** 120 / 200 / 250 mm: 0.56 / 0.82 / 0.96.
* **Scale** (the front end's metres times a factor, `slam_floor_scale_permille`; exactly linear for the front end): chi-square of the filter's end
  1000: 125; 1200: 36; 1300: 25; **1400: 24**; 1500: 28; 1700: 43; 2000: 69. The least-squares value is 1.36 (statistical 1-sigma 0.05, dropping any one
  leg: 1.35 every time except leg 6, which gives 2.0); the front end's own estimate wants 1.26 (1.17 on the median). The per-leg values run from 1.25 to 1.97.

## The fit

A single factor on the floor fit's metres: **1.35 +- 0.15** (the least-squares value 1.36; the +-0.15 is the scatter of the legs and of the two estimators
about it, the tape's own error is a third of that). It is a measured scale, not a pitch: pitch alone cannot be fitted (above), and the filter, not
only the front end, is short.

**Does the board agree?** `tape-leg6-after.jpg`: the bin's foot is 107 px below the image centre (rows of the 648 x 486 frame, principal point 243),
the board's marker spacing (focal 632) puts it at 1.27 m; a level camera at 0.165 m puts a floor point at 1.27 m at `632 x 0.165 / 1.27 = 82` px. That is
a pitch up of `atan(107/632) - atan(82/632) = 2.2` degrees (more if the bin's foot is behind the board's face), or a lens 0.215 m up, or a principal point 25 px
off; the pitch is the likeliest and it is the same sign as the measured camera (2026-12-06: 4.7 degrees up from vertical lines, pan 0). `tape-end-board.jpg`:
the board at 0.98 m by the camera against 1.04 m on the tape, so the focal length is right to about 6 % (if anything 6 % low, which would
make the fit's metres x1.06 larger, in the right direction but 1/6 of the need; it is within the reading error of the tape). So the board's 2.2 degrees, the replays' 1.6 degrees (spread over 1) and the earlier 4.7 degrees
are all "up", of the same order, and 2 to 2.5 degrees accounts for about x1.3 to 1.5 of the fit's metres, i.e. for the 0.78 of (a). They agree as far as
the data reach; they do not pin the pitch to better than 1 degree, and the three differ by more than that.

## What was changed

* `slam_floor_scale_permille` (rover.conf; default 1350 in `pi/rover_conf.hpp`, valid 300 to 3000): the front end multiplies the floor fit's forward and
  sideways metres by it (`CameraConfig::floor_scale`; not the turn, not the far field, not the floor follower's geometry). The "not moving" speed
  of the STUCK rule (tuned in the level model's metres) scales with it. The twin's profile ignores it (its camera is true by construction), so the twin tests and
  `sim/slam_drive.py` are as before; `slam_cam_mount = pan` takes it too (a mounted camera that reads right wants 1000 there; it is not the default).
* The front end's start-up line (and `meta.txt`'s `frontend_geometry`, and `slam-replay`'s summary) ends in "floor scale x1.35, fitted to taped drives
  2026-12-07 (+-0.15, cause not separated ...)".
* Height 165 mm, tilt 0 and the focal length are unchanged: nothing here measures them better than they were.
* `pi/slam/testdata/real-tape-leg6` (4 s, 2.4 MB) and `real-tape-leg7` (2 s, 1.8 MB), cut by `slam-cut` from 1.5 s before the drive to a little after it, and
  `run_tape` in `test_odometry_real.cpp`: with the shipped factor the end is within 50 mm (two readings' worst case) of the tape (810 against 800 and 337
  against 343), with the old (scale 1) it is not (530, 223). The existing real clips' checks pass unchanged with the new default.

## What it cannot tell

* Pitch, height, principal point and focal length: one factor.
* How much is the front end and how much the filter's weighting and start-up (0.78 and 0.83 above are one estimator of (a) with 30 % scatter per leg).
* Whether it is a scale or a per-drive offset: one 4 s leg against four 2 s ones; the 2 s legs are still 50 to 110 mm short with the scale that is long on the 4 s one.
* Carpet other than this one, other speeds (0.6 and 4 s, 2 s only), the battery (11.5 V at leg 6).
* The turn, the far field and the floor follower's distances are not scaled: the scale is for the forward and sideways metres of the fit only.

## A better measurement

* The board at two taped distances from the camera (0.5 and 1.0 m, level floor, no motion): the board's pose gives the pitch and the height (the lens's
  height above the floor at the board's foot) directly and the focal length; with the board in view from the 0.4 m to the 1.5 m of the band the distance
  scale of the floor fit can be computed without driving.
* The rover pushed by hand along the tape, wheels free, camera recording, a reading at the wheel (a mark on the tire against the tape at each 100 mm): the floor
  fit against a known path without the motor model, with the filter's weight and start-up out of it; and the same driven.
* A 1.5 to 2 m drive at several speeds, so that one drive is not 90 % start-up; the readings taken at the wheel mark and the camera's lens both.
* Why the fit loses frames in motion (inliers 3 to 30 of 40; the shift is 8 px a frame and more, the carpet is smooth): if the front end gave a clean fit on
  most frames the scale could be measured from the front end alone.
