# Where the heading went: two flipped bits in the gyro (2026-12-09)

Part of #42. Data: the four camera-only recordings of 2026-12-09 (20:46, 20:49, 20:55, 20:59 in `~/rover-data/recordings/`). The rover stayed within about
2 x 1.5 m in the first three. After #142 the composed replay ended 2.66 m from the start at 19 degrees right, against an owner's tape truth of about 2.1 m dead
ahead; #142 explained about 6 of 25 degrees. This record finds the rest.

## Result

**The other ~19 degrees are 22.9 degrees from two gyro samples.** In run 3 (20:55), at 50.18 s and 50.89 s into the run, in the middle of a pivot at -40 deg/s, the
IMU reported yaw rates of -1872 and -506 deg/s for one sample each. They are single-sample bit flips on the IMU bus (raw integer -16732 against about -340
expected, xor 0x4014; -4520 against about -420, xor 0x1001: bit 14 and bit 12). They are inside the sensor's range, so `plausible()` in `pi/imu/bno08x.hpp` kept
them. The gyro integrator took each as a rate held for 10 ms: -18.3 and -4.6 degrees of heading, 22.9 degrees in one Explore, all of it too much right
turn. Nothing else was found to be wrong with the gyro: no scale error, no steady bias, no sample loss, no pan error (below).

The fix is `pi/slam/gyro_despike.hpp`: a gyro sample that differs from the last kept one by more than 1.2 rad/s plus 50 rad/s^2 times the time between them is
dropped (three in a row at most, so a rate that really steps is believed from the fourth sample; a hub restart or a stretch over 0.1 s starts over). On all
four runs (81,350 samples) exactly these two samples are dropped and nothing else; the next largest change between consecutive samples in the whole set is
17 deg/s, the 99.99th percentile 14. `slam-replay --no-despike` restores the old behaviour for comparison, `CoreConfig::gyro_despike` is the switch, and the
summary reports `gyro_spikes_dropped`. The filter (`odometry.hpp`) is unchanged.

## The table

Heading error at the end of each run, against the pictures (see the method below; the error bar on one number is 2 to 3 degrees). Positive: the filter turned
too far to the right, the pictures say less. "Picture minus X" over 438 frames pairs from run 2 to run 3 and 309 from run 2 to run 4, base up to 0.2 m, at
least 8 s apart (medians):

| estimator | run 2 to run 3 | run 2 to run 4 | within run 3 | within run 2 |
|---|---|---|---|---|
| live, as recorded | +22.2 | +23.1 | -0.1 | 0.0 |
| replay before #142 | +22.3 | +23.2 | -0.1 | 0.0 |
| replay after #142 | +19.7 | +20.6 | -0.1 | 0.0 |
| **replay after this** | **-0.1** | **-2.6** | -0.1 | 0.0 |
| gyro integral, raw | +20.8 | +21.7 | | |
| gyro integral, despiked | 0.0 | -1.5 | | |

(Within a run the picture and every estimator agree; the step is between the stations of run 2 and run 3, and is the one pivot of run 3 that holds the two
flipped samples. The remaining -2.6 on the run 2 to run 4 column is within the parallax bar of those long pairs.)

End poses of the four runs composed (the owner's tape truth is about (2.1, 0) m):

| replay | end | distance from start | from the tape point |
|---|---|---|---|
| before #142 | (2.47, -1.15) m, heading 133.5 | 2.72 m at -25.0 deg | 1.21 m |
| after #142 | (2.51, -0.88) m, 149.9 | 2.66 m at -19.3 deg | 0.97 m |
| **after this** | (2.57, -0.15) m, 173.1 | 2.57 m at -3.3 deg | **0.49 m** |

The end bearing moves from 19 degrees right to 3 degrees right. What is left of the 0.49 m is mostly the forward distance (2.57 m against about 2.1 m: 22
percent, the floor scale and wheel gains, as in `docs/2026-12-08-filter-heading.md`), not heading. The four replays differ only in run 3 and run 4 (run 1
and run 2 have no spikes); the taped legs of `docs/2026-12-07-tape-drive.md` have none either and are unchanged.

## How the pictures were used as a truth, and how far to trust them

Offline, per pair of frames with overlapping views (chosen at rest: wheels idle, gyro quiet, pan steady, and a live-filter position close enough to predict the
overlap): ORB matches, then (a) a pure-rotation homography `H = K R K^-1`, which is exact at zero baseline, and (b) the essential matrix with `recoverPose`,
which tolerates a baseline but is degenerate for pure rotation. The body's heading change is the camera yaw change minus the pan change. Camera: f = 632 px,
cx = 324, cy = 243. The picture is calibrated against the gyro on consecutive frames: picture = 0.9 x gyro with H (the homography under-reads fast turns at
frame spacing; this is why long-baseline-in-time, short-baseline-in-position pairs are used) and 1.005 x the pan servo's commanded angle.

What each assumes, and its error (picture minus gyro on pairs a short time apart, median absolute deviation as sd, by the filter's position difference of
the pair):

| pair base | sd |
|---|---|
| below 0.05 m | 0.2 deg |
| 0.05 to 0.1 m | 1.2 to 1.7 deg |
| 0.1 to 0.3 m | 4 to 5 deg |

A lateral displacement t over a scene depth d is indistinguishable from a yaw of about atan(t/d) for a fronto-parallel wall, so the long pairs carry that
bias. The step found (about 22 degrees) is far over it and agreed on both H and E on the same pair (E -4.4, H -4.6, against the gyro's -26.1: inliers 390 and
294), carried by about 600 edges with an interquartile range of 1.5 degrees independent of the baseline between 0.1 and 0.3 m. Between run 2 and run 3 the
picture's rotation is 0.0 degrees: the rover was not handled between them.

## Where it accrues, and what it is not

- **Not scale.** Over 28 to 31 pivot segments the picture's turn is 0.997 x the gyro's for left turns (n 10) and 1.014 x for right (n 14) with H, 0.985 and
  0.999 with E; one pivot's sd is 1.2 to 2 degrees. The camera's far-field turn against the gyro's over run 3's segments is 0.94 on the sum, 0.86 to 1.09 per
  segment; the spread is the camera's.
- **Not bias.** Within runs 1 and 2 the picture and the gyro (rest bias taken out) show no drift.
- **Not samples lost at 4 ms polling.** `gyro_covered` is 1.000 on every valid frame; the intervals are 10.4 ms median, 13.4 ms at the 99th percentile, 19 ms
  maximum.
- **Not the pan.** Pairs with both pans within 3 degrees of 0 have a median residual of about 0. The 16 pairs with the pan 30 degrees apart show +1.9. The
  servo turns 1.005 degrees of picture per commanded degree.
- **Not hub restarts** (bridged by #142; the table above already contains it: -2.6 against the gyro's own -1.5 over the same edges).
- **Not the owner's rough "dead ahead":** the pictures and the filter disagreed by 22 degrees in the stretch of run 3 that holds the spikes, and agree
  after the despike.
- **The two samples.** In run 3 the gyro's turn is -18.3 degrees at 50.18 s and -4.6 degrees at 50.89 s over the spike samples against the true -0.4 each; the
  camera's turn in the same two frames was -2.5 and -3.4 degrees (those frames' gyro increments were -20.5 and -8.4). A pivot at a peak of 308 deg/s over a
  frame, read from the gyro, was the signature in the first scan of the segments: the "peak rate" was the flip.

## What was not established

- The pictures cannot say how much of the remaining -2.6 degrees (run 2 to run 4) is the gyro and how much is the parallax of the pair; error bar 2 to 3
  degrees. Across runs 3 and 4 the one number to read is the within-run agreement, which is under 1 degree on 2766 edges after the fix (mean absolute 1.4
  including parallax).
- Bit flips in a low bit (under about 70 deg/s) are not caught by the despiker or by `plausible()`; each is under 0.7 degrees. The scan found none that
  stood out from the noise (changes of the yaw rate between consecutive samples: 90th percentile 1.1, 99th 3.8 deg/s).
- Why the bus flips bits (cable, pack sag, inrush) is not known; see `docs/2026-12-07-imu-*.md`. The flips are rare (2 in 81,350 samples here, 0.02 per
  thousand) but one costs 18 degrees.
- No real-rover run was needed: the pictures decided, so the "turn check" routine (N whole turns each way between two stations) and its schema change in
  tomwhipple/robo-control are not built. If the scale ever needs a number from the rover itself, that run is the smallest that would give it.

## Tests

- `test_odometry`: `test_a_gyro_spike_is_dropped`: a pivot at -40 deg/s with two flipped samples (-1872, -506 deg/s) integrates to the true heading within 1.5
  degrees, a real step to 300 deg/s is believed from the fourth sample, a restart, a long silence and a NaN.
- `test_odometry_real`: `run_spike` on the new clip `pi/slam/testdata/real-gyro-spike` (47 to 54 s of the 20:55 run): both samples dropped; without the
  despiker the filter's turn over the clip is 22.9 degrees more (-133.8 against -110.6).
- The pre-push gate runs everything else; a drop of anything on the other recordings would have shown as a change in a pinned heading.
