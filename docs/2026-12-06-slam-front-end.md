# Measurements of the camera front end, the gyro and the head pan

2026-12-06 · the front end of the odometry (`pi/slam/front_end.hpp`), the gyro and head-pan
handling (`pi/slam/body_inputs.hpp`) and the replay tool (`slam-replay`), run on two real
recordings of today and on the Pi. Issues #38 (replay) and #42 (odometry, step 1). The recordings
are on the lab server in `~/rover-data/recordings/`: `rec-b` (100 s, rover and head still) and
`wheels-up-03` (75 s, rover on a stand: wheels driven at PWM 45 forward, reverse and spinning, then
a head sweep 0, -60, +60, 0 degrees; one IMU hub restart). Nothing was tuned on these after the
numbers below were taken, except two thresholds (the corner strength, 5, and the "no motion" limit,
0.05 px), which were set after a first run on these same recordings: the noise floor and the
driven-wheels figures are therefore not an independent test of the 0.05 px.

The numbers come from `slam-replay REC --csv out.csv` and `tools/slam_evidence.py` over the CSV.
Angles are degrees, positive to the left; the floor numbers are millimetres per frame in the
frame before.

## What the camera's geometry is, and is not

(Updated 2026-12-06: the figures below were taken with the 0.28 m placeholder; the owner has since measured
the real rover's lens at about 0.165 m, level, by ruler, and the defaults are now those. The twin's own
camera is still 0.28 m.) The camera height (0.28 m here) and tilt (0, level) were placeholders.
Every floor number below scales with that height and every output row carries
`floor_calibrated = 0`; `slam-replay` and `roverslam` print "measured by hand, not calibrated". The focal length is the
first calibration's 632 px at 648 wide (316 px at the half-size frames). The far-field turn does
not depend on height or tilt.

## Settings (defaults; `slam_*` keys in `/etc/rover.conf`)

Corners: 3 x 3 minimum eigenvalue of the Scharr gradient tensor of the pyramid's first level, at
least 5 (the bench carpet is faintly textured; an earlier 20 found too few corners, 5 gives a corner
in about 100 of the 160 cells),
one corner per empty grid cell: far field 24 x 25 px cells above the horizon row (121.5) with 8 px
at the top left out, floor 18 x 11 cells below it. Pyramidal Lucas-Kanade, 3 levels, 21 px window,
forward-backward check at 1.0 px. Floor fit: classic RANSAC (no USAC), tolerance 1.0 px, floor
points to metres through the camera model, range limit 4 m. "No motion seen": the larger of the two
bands' median track shifts under 0.05 px with at least 20 tracks kept. Far-field turn: median of
the per-point bearing changes. Gyro: trapezoid integration between frame times, no integration
across a gap of more than 50 ms between samples or over a restart, an interval with less than 90 %
covered is "no gyro". OpenCV threads: 2. Yaw sign +1 and pan sign +1; pan lag 0.

## Noise floor: the body still (`rec-b`, 1501 frames, 100 s)

| Quantity per frame | mean | sd | largest |
|---|---|---|---|
| Far-field turn (deg) | -0.0000 | 0.0004 | 0.0015 |
| Floor turn (deg) | +0.0001 | 0.0094 | 0.050 |
| Floor forward (mm) | +0.004 | 0.086 | 0.335 |
| Floor sideways (mm) | -0.003 | 0.222 | 1.116 |
| Median shift of all tracks (px) | 0.0135 | 0.0016 | 0.0207 |
| Tracks kept | 98.3 | 2.4 | 88 to 104 |
| Floor RANSAC inliers | 56.5 | 1.8 | 48 to 61 |

False "motion" (a frame not flagged "no motion seen"): 0 of 1501. Frames whose floor fit says more
than 2 mm or 0.05 deg: 0 of 1501. Frames whose far-field turn exceeds 0.05 deg: 0 of 1501. Summed
over the 100 s: far turn -0.003 deg, floor turn +0.108 deg, forward +6.0 mm, sideways -4.4 mm. The
0.05 px limit of "no motion" is three times the largest median shift seen here.

## Wheels spinning on the stand (`wheels-up-03`): the STUCK signature

Four stretches with the applied PWM over 0.5 (45 on both wheels, opposite for the spin), 91
frames. A command was non-zero on 22 or 23 of each stretch's 25 or 26 frames.

| Stretch (s) | frames | "no motion seen" | median shift (px) | far turn sd (deg) | floor forward sd (mm) | gyro turn sd (deg) |
|---|---|---|---|---|---|---|
| 6.93 to 8.33 | 25 | 25 | 0.0139 | 0.0007 | 0.128 | 0.0033 |
| 9.40 to 10.86 | 26 | 26 | 0.0133 | 0.0003 | 0.104 | 0.0040 |
| 11.93 to 13.40 | 26 | 26 | 0.0122 | 0.0004 | 0.101 | 0.0051 |
| 14.46 to 15.93 | 26 | 26 | 0.0129 | 0.0005 | 0.073 | 0.0055 |

All 91 driven frames say "no motion seen" with a still gyro (no turn above 0.014 deg a frame): wheels
commanded, nothing moving. With the wheels off and the head still, 967 of 974 frames say the same
(the other seven are around the IMU restart and the first frames of the sweep). This is the
same noise floor as `rec-b`: driving the wheels does not move the image.

## Pan sweep (`wheels-up-03`, 60 frames where the head moved more than 0.5 deg)

The head moved up to 4.8 deg a frame (72 deg/s). Image turn is the far-field turn; pan is State's
`pan` applied angle, interpolated to the frame time.

| | pan lag 0 | pan lag 44 ms |
|---|---|---|
| Cumulative pan, min / max (deg) | -60.00 / +60.00 | same |
| Cumulative image turn, min / max (deg) | -59.88 / +63.92 | same |
| Scale, image turn on pan change (through the origin) | 1.0189 | 1.0281 |
| Residual per frame after the scale, rms / max (deg) | 0.818 / 2.77 | 0.451 / 1.69 |
| Correlation of the two series | 0.980 | |

Scale error: the image turns 1.9 % more than the pan angle says at lag 0. It is not symmetric:
the image turn on the positive side ends 3.9 deg (6.5 %) past State's +60 and on the negative side
0.1 deg short of -60. A focal length 2 % too long would give a uniform excess, not this; what is
seen is as likely the head going further than State says on the positive side (servo or State) as
anything in the focal length. Not resolved here; the focal length is not changed.

Lag: cross-correlating the far-field turn (frame k + lag) with the pan change (frame k) peaks at
+66.7 ms in the 66.65 ms frame grid (correlation 0.989 against 0.980 at 0), and a parabola through
the peak gives +43.9 ms: the image shows a pan angle State reported about 44 ms earlier. A scan of
the lag from 0 to 80 ms in 10 ms steps (replay with `slam_pan_lag_ms`) had its lowest residual at
40 to 50 ms. This is the camera's boot-clock time against the bus's. The default stays 0 and the
key `slam_pan_lag_ms` is where 44 goes; the measurement is of one sweep with a 15 fps camera and
is good to perhaps 10 ms.

Fast pan (frames over 3.5 deg of pan change, 54 of them): the far-field tracks kept 25.8 of 33.6
(78 % to 100 % followed, 92 % on average, never fewer than 10 kept), the spread of the points'
turns 0.20 deg against 0.003 deg when still; a far-field turn was found on every frame. Blur does
not lose the tracking at 72 deg/s; it costs about 0.2 deg of scatter a frame.

Over the whole recording the summed far-field turn is +0.68 deg for a summed pan change of 0.

## Gyro

| | `wheels-up-03` | `rec-b` |
|---|---|---|
| Frames with gyro / without | 1119 / 7 | 1499 / 2 |
| Yaw rate mean (bias), deg/s | +0.0011 | +0.0005 |
| Yaw rate sd, deg/s | 0.037 | 0.014 |
| Largest rate seen, deg/s | 0.218 | 0.185 |
| Summed turn | +0.081 deg in 75 s | +0.049 deg in 100 s |

The IMU hub restart in `wheels-up-03` (0.3 s without samples, at 10.4 s) took the gyro from five
frames (10.398 to 10.665 s; four with no data at all, one 73 % covered), nothing was integrated
over the gap, and the rate 3 s before (-0.005 deg/s) and after (+0.003) the gap is the same noise: no
step in bias. The two frames at the start of each recording have no gyro because the IMU has not
started. `slam-info` and `meta.txt` now both say `imu_restarts=1` for this recording (the bug
below).

Gyro against the camera: the correlation of the gyro's turn with the camera's turn less the head's
is 0.084 (`wheels-up-03`) and -0.025 (`rec-b`). The body did not turn in either recording, so
**the yaw sign cannot be read off these**; it needs a floor turn (the configured sign stays +1, and
the correlation printed by `slam-replay` and in `meta.txt` is where it will show: +1 means the sign is
right, -1 flips `slam_gyro_sign`).

## Cost on the Pi (Cortex-A72, 4 cores; OpenCV 5.1.0 static, NEON, `-O3 -mcpu=cortex-a72 -flto`)

Front end per frame, in ms, replaying `wheels-up-03` on the Pi (1126 frames, JPEG decoding not
included, the Pi otherwise as it was: `roverd`, `rovercam`):

| Stage | 1 thread | 2 threads | 4 threads |
|---|---|---|---|
| Pyramid and derivatives (once a frame) | 0.64 | 0.54 | 0.50 |
| Corners (one per empty cell) | 0.24 | 0.24 | 0.24 |
| Lucas-Kanade forward | 3.29 | 1.77 | 1.04 |
| Lucas-Kanade back (the check) | 3.20 | 1.69 | 0.97 |
| Fits (far median, floor RANSAC) | 0.07 | 0.07 | 0.07 |
| **Front end, mean** | **7.44** | **4.32** | **2.81** |
| Front end, max | 16.80 | 9.33 | 6.92 |

Live: `roverslam --record` from the cross-built binary, 90 s, nothing moving, camera at 15 fps,
IMU at 100 Hz, bus on, the front end on 2 threads: 1352 frames, none dropped (queue high water 1),
**front end 8.07 ms mean, 10.56 max** (pyramid 0.89, corners 0.40, LK forward 3.35, LK back 3.29,
fits 0.13), the core's whole frame (including the library's gyro and pan work) 8.09 mean and 10.58
max. A second run of 60 s with the final build: 901 frames, 7.61 mean, 9.95 max. The same stages cost about twice as much live as in replay because the camera, its encoder, `roverd`,
the decoder, the recorder and the IMU poll share the four cores. Process CPU 26.5 s user + 4.5 s
system in 90.2 s: 34 % of one core, 8.6 % of the Pi. Budget: 14 ms a frame on two threads. Left: 6 ms
of the budget at the mean, 3 at the worst.

Threads: **2**, as "Using the whole Pi" has it. Four would give 2.8 ms in replay but takes the
cores `rs-frame` (decoding) and `rs-imu` need to stay responsive; one is at the budget's edge at its
worst (16.8 ms). The live run's frame latency (arrival to core) was 43.8 ms mean, 49.3 max.

## What still allocates per frame

The front end's own code allocates nothing after warm-up: every buffer (point sets, pyramids,
derivative images, fit pairs, RANSAC scratch, medians) is made in its constructor, and the pyramids
are reused (built once a frame and handed to the next). OpenCV allocates inside
`calcOpticalFlowPyrLK`: `test_front_end_alloc` counts every `malloc` of a warm frame (all code, the
C++ library's included): **307 allocations, 725 KB, a frame** with 144 points: one 2646-byte buffer
per point per LK call (`LKTrackerInvoker`'s window buffer, larger than its stack part) which makes
264 of them, and about 43 small ones (the vector of pyramid headers on each call, `parallel_for_`
bookkeeping). They are the same size every frame and come from the allocator's free lists; the
costs above include them. The test holds the count to 2 per point + 60 so that an allocation of
ours per frame would show. Removing them means a Lucas-Kanade of our own or a window that fits
OpenCV's stack buffer; not done.

## Determinism

`slam-replay` without `--time` gives the same CSV bytes on every run, and the same bytes with 1, 2
and 4 OpenCV threads (host with libjpeg, md5 compared; Pi with libturbojpeg, md5 compared on
`wheels-up-03`: `83ff4524...` on all four runs). The RANSAC's draws come from a generator seeded by
the frame counter. No nondeterminism was found in the library; the cost columns (`--time`) differ
by nature and are left out unless asked for. The host's output and the Pi's are not byte-identical
(different JPEG decoders and CPUs): the pan scale of the test recording is 1.0129 on the host and
1.0131 on the Pi.

## What the synthetic tests show (`test_front_end`)

A textured image shifted by 1.5, 3, -3 and 6 px: far-field turn within 0.03 deg of the shift through
the focal length (the median over the columns, arctangent included). A floor rendered through the
camera model, the rover moved by known amounts, recovered to: forward 0.2 to 1.3 mm, sideways 0.7
to 1.3 mm, turn 0.03 to 0.06 deg (bounds in the test: 3 mm and 0.1 deg), the still far field above
it 0.0000 deg. The same frame twice: "no motion seen". A blank frame, and two unrelated ones: not.
These use the placeholder height; they say the geometry and the fit are consistent, not that the
height is right.

## Bug fixed: `imu_restarts`

For `wheels-up-03` `slam-info` said "imu restarts 1 (1 by the hub itself)" and `meta.txt`
`imu_restarts=0`. `meta.txt` counted only the restarts the reader asked for. `imu_restarts` is now
every restart event (the same as `slam-info`), with `imu_restarts_by_reader` and
`imu_unsolicited_resets` beside it; `test_recorder` checks that a recording's `meta.txt` and its
events agree.

## Not measured, not done

- Floor motion on a real floor: the recordings are on a stand, so the floor fit has only been tested
  against synthetic floors and against stillness. The 5 fps floor drives of the first look
  (`~/lab-sessions/robo/`) are in another format and were not converted. Camera height and tilt
  (#39) are not measured; floor distances are not trustworthy until they are.
- The yaw sign (needs a floor turn), the gyro's bias over temperature or time beyond 100 s.
- Blur and tracking at the speeds of a driven rover on carpet; the fastest image motion here is the
  head's 72 deg/s.
- The pan lag from more than one sweep; the head's positive-side excess.
- The twin (`sim/`, #35, #41): `rover_twin.py` renders a "mast" camera (60 degree field of view) into
  an MJPEG stream on 127.0.0.1 with `X-Timestamp-Ns`, so `roverslam --url` could record it;
  I did not try it, and did not build anything for it. Its floor's texture and field of view are not
  the real camera's, so it would test the plumbing, not the numbers here.
- `make cross-gate` builds and checks every new program; the Pi ran the tests (`test_geometry`,
  `test_inputs`, `test_front_end`, `test_front_end_alloc`, `test_replay` with the test recording
  copied over) and passed. The sanitizers have no arm64 runtime in the image, so the Pi runs are
  plain builds.
