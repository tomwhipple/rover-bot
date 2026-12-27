# 2026-12-27: why the finds close less range than the rover drives, on the twin and on the real rover (rover-bot#149)

[2026-12-26-stall-scale-restore.md](2026-12-26-stall-scale-restore.md) left open why the finds of the twin's final leg close only 0.76 m of range per metre driven, and
whether the real rover's do. Recordings, replays and host tests only: no simulator ran, no picture was opened. Old mast throughout unless said.

## Result

- **The twin: the find is short, not the drive.** On the 55 free final legs of 12-25 and 12-26 the finds close 0.74 m per TRUE metre (95 % 0.72 to 0.78); the pose travels
  0.96 (0.95 to 0.97). So nearly all of the 0.76 is the find's range.
- **Why: the picture's bottom edge cuts the triangle, and the twin's triangle is too big.** With all of it in view the finds close 1.03 per true metre. Once its near side is
  below the picture, what is left does not say how big it is. The fit then slides from the size it had to a smaller one, whose centre is up to 0.07 m farther off. The slide is
  long on the twin because its worlds draw the tape 13 % larger than the detector's nominal (the owner's) triangle. It is not blur, speed or frame time: a standing rover's finds do it too.
- **The real rover: its finds close short as well, by its own pose: 0.66 (95 % 0.51 to 0.80; 44 legs of 18 recordings).** There is no truth, so this is range per metre of POSE travel. For the
  finds to be right the pose would have to read about 1.5 times the drive, and on the five taped legs it read 0.84 to 1.11. So a real shortfall is likely, its size is not established.
- **It is not the twin's cause.** The real triangle is fitted at its nominal size, before and after the cut. Holding the size changes the real ratio by +0.03 (0.02 to 0.06). The cause on the real
  rover is not found.
- **No behaviour is changed.** `slam_home_size_prior_mm` (0, off) makes the fit lean to the nominal size. The first thing to try is the twin's triangle at its true size: a day batch, below.

## What was measured

Lab record: mira `~/rover-data/analysis/2026-12-27-find-scale/` (`NOTES-hypotheses.txt` was written after a look at three twin runs and before any pooled count; the grouping of the real legs by range
and by cut was chosen while looking, so only its "all" row is free of that). The tool is `sim/find_scale.py` (host test `sim/tests/test_find_scale.py`), on `slam-home-marker --table`.

A leg is a stretch of straight driving with finds and the head ahead. Its ratio is the slope of the find's distance on the distance to the marker, the true one or the pose's. Medians are over legs,
intervals are a 95 % bootstrap over recordings, "spread" is 10 to 90 % of the legs. **Cut** is how far the triangle's nearest corner or side is below the
picture: on the old mast the floor begins 0.69 m ahead of the reference point, so the cut starts with the centre at 0.78 m (base near) to 0.87 m (a corner near).

## (a) The twin

The finds the runs recorded (`home.csv`), against `truth.csv`; free final legs:

| free legs | legs | range per true metre | spread | pose travel per true metre |
|---|---|---|---|---|
| 12-25 and 12-26, all finds | 55 | **0.74** (0.72 to 0.78) | 0.61 to 0.94 | **0.96** (0.95 to 0.97) |
| all batches since 12-23, base near | 51 | 0.72 (0.71 to 0.74) | 0.53 to 0.98 | 0.96 (0.96 to 0.97) |
| ... finds with under 5 cm cut | 7 | 1.03 (1.03 to 1.04) | 1.01 to 1.04 | 0.80 (0.75 to 1.06) |
| ... finds with over 3 cm cut | 44 | 0.68 (0.60 to 0.78) | 0.47 to 0.90 | 1.01 (0.99 to 1.02) |
| all batches, any other side near | 111 | 1.00 (0.98 to 1.00) | 0.84 to 1.03 | 0.94 (0.91 to 0.95) |

The 0.76 is a property of the approach: most free legs of 12-25 and 12-26 come in from behind the base, and few of the earlier batches' do. With the point or a corner near, the far side is whole and
fixes the size.

**The error by place, not by speed.** Find minus truth is -0.02 m at 1.3 m, falls evenly to -0.036 m at 0.8 m, and from about 7 cm of cut climbs, on some legs to +0.03 m. Up to the cut, driving and
standing medians agree within 2 mm in every 2.5 cm bin (713 driving legs), which leaves no room for blur or a frame-time error. Standing finds climb past the cut too.

**The size does it.** The detector run again on every frame of 95 twin recordings that kept their pictures (approaches with the base near; find minus truth, fitted size):

| cut | as shipped | size prior 0.01 | nominal = the drawn size | drawn size and prior 0.01 |
|---|---|---|---|---|
| 0 to 5 cm | -0.035 m, x1.17 | -0.035, x1.14 | -0.035, x1.04 | -0.035, x1.01 |
| 10 to 15 cm | -0.022, x1.07 | -0.016, x1.00 | -0.025, x0.96 | -0.032, x1.00 |
| 15 to 20 cm | +0.005, x0.86 | -0.012, x1.00 | -0.009, x0.87 | -0.033, x1.00 |
| range per true metre, finds over 3 cm cut (8 legs) | 0.67 | 0.87 | 0.85 | **0.96** |

The worlds' tape boxes are 0.30 m long along the tape's CENTRE lines, so the outer side is 0.335 m; the owner measured 0.30 m, outer edge, and `HomeMarkerParams` has that. The fit reads
the twin's triangle at x1.19 and the real one, nearer than 1 m, at x0.93 to 1.03 (medians by 5 cm of range).

**Synthetic pictures** (`test_home_marker`, a straight approach from 1.08 to 0.63 m) do the same with no simulator, blur or JPEG:

| drawn size | turned | whole | cut | cut, prior 0.01 |
|---|---|---|---|---|
| x1.13 (the twin's) | base near | 1.00 | **0.58** | 1.00 |
| x1.13 | 20 degrees off | 1.00 | 0.86 | 0.80 |
| x1.00 (the real one) | base near | 1.00 | 1.20 | 0.95 |
| x1.00 | 20 degrees off | 1.00 | 0.81 | 0.95 |
| either | a corner near | 1.00 | 1.00 | 0.99 to 1.00 |

So at the true size the cut still makes the ratio wrong, in either direction, by up to 0.2.

## (b) The real rover

101 recordings of 12-06 to 12-12 with an `odom.csv`, the detector on every frame: 44 legs in 18 recordings, 9.9 m of pose travel in all. Only two were a Go home's servoed final leg (they learnt x1.08
and x0.85); the rest are any straight driving with the marker in view.

**The denominator is the pose.** It is the camera's floor fit, the wheel model and the gyro fused, at floor scale 1.15. On five taped legs (12-07, 2.3 m in all) that filter reads 0.97 of the tape,
0.84 to 1.11 by leg (`2026-12-12-drive-scale.md`). (The 0.65 of issue #42 is the filter of 12-07 at scale 1.00.) A pose that reads short makes the ratio too HIGH, so it cannot explain a low one.

| legs | legs, recordings | range per metre of pose travel | spread |
|---|---|---|---|
| **all** | 44, 18 | **0.66** (0.51 to 0.80) | 0.00 to 1.67 |
| that get nearer than 0.95 m | 19, 13 | 0.70 (0.65 to 0.84) | 0.44 to 1.79 |
| finds with the whole triangle in view | 37, 15 | 0.62 (0.35 to 0.82) | -0.04 to 1.82 |
| finds with over 3 cm cut | 9, 8 | 0.66 (0.47 to 0.80) | 0.32 to 0.81 |
| under 0.1 m/s; 0.1 or more (pose replayed) | 15, 10; 25, 11 | 0.67 (0.53 to 1.08); 0.64 (0.50 to 0.84) | |

- **It does not hang on which odometry.** Replayed through main's filter: 0.66 (0.51 to 0.85), 40 legs, 13 of 17 recordings under 1. Against the wheel model alone 0.73 (0.54 to 0.88), against the floor fit alone
  0.78 (0.56 to 0.87). The floor fit shares the camera's geometry with the finds; the wheel model does not.
- **Not blur.** Stops of the rover before and after a drive, standing finds only: 0.62, 7 pairs, six of them 0.46 to 0.83, one meaningless at 1.2 m. Too few for more than the direction.
- **The method is not the cause.** The same estimator on 104 twin legs gives the truth's ratio to -0.02 (spread -0.10 to +0.03).
- **Not the twin's mechanism.** The whole triangle closes no better than the cut one, and the size prior moves the legs with cut finds by +0.03 (0.02 to 0.06; 10 legs).
- **Not a wrong camera pitch by itself.** The detector run with the pitch 0.5 to 2 degrees off either way leaves the legs nearer than 0.95 m at 0.63 to 0.86. The 0.86 needs 2 degrees, and then the
  triangle fits at x1.19 of the owner's measure.
- **Range or speed:** the sample shows no dependence on either and is too noisy to exclude one. Beyond 1.15 m a leg's ratio is mostly noise (the fitted size wanders between its limits).

What the real number can tell: a metre of the pose's travel mostly comes with well under a metre of range, so a scale learnt from the finds would read low on the real rover too.
What it cannot tell: how much of that is the range, and why.

## What carries to the new head

- The mechanism does, nearer: the floor begins 0.42 m ahead of the reference point, so the triangle is whole down to a centre at 0.50 (base near) to 0.59 m. On the new head's twin legs (12-25) the finds close 1.04 (1.03 to 1.04, 53
  legs) per true metre whole and 0.75 (0.72 to 0.94, 46 legs) with over 3 cm cut.
- The real ratio does not: every real recording here is from the old mast, whose geometry was never calibrated on the floor. The new head has to be measured.

## What was built

- `HomeMarkerParams::scale_prior_m`, setting `slam_home_size_prior_mm` (0 = off, as shipped; 10 is what was tried), `slam-home-marker --scale-prior M`. With it off the detector computes what it did.
- `test_home_marker` drives the synthetic approach and states the limit.
- `sim/find_scale.py`, for the new head's first recordings.

## Proposed for a day (nothing prepared)

1. **The twin's triangle at the owner's size** in the five home worlds (centre lines 0.265 m). Two arms on the old mast's go-home test, free and held as on 12-26. Expected from the frames above: range per true metre
   on base-near legs from 0.7 to about 0.85. The final-leg settings judged on the twin were judged on the oversized triangle, so the bars of 12-26 should be looked at again.
2. A third arm with the prior at 10 as well: expected about 0.96. The prior without the world's fix is not worth a batch: on the real rover's recordings it changes little.

## Not established

- The cause of the real shortfall, and its size against a tape. The standing check at taped distances (issue #149, Next 2) decides it: finds at 0.6, 0.9 and 1.2 m give the range's slope with no odometry in it.
- The twin's -0.02 to -0.036 m offset with the whole triangle in view (range read 3 % stretched and a few centimetres short). It does not make the 0.76 and was not looked into.
