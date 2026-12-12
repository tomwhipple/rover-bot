# Map accuracy against the twin's truth: a benchmark, the baseline, and where the error comes from (2026-12-12, rover-bot#46, #45)

Result in one paragraph: `make map-accuracy` (sim/map_accuracy.py) runs the real `roverslam` exploring in the twin and scores pose, stated sd, map, loop closure
and home fixes against the twin's truth. On main f04b0bf (5 seeds in each of two worlds, the real odometry profile on the twin) the pose ends 0.14 to 0.96 m
off after 7 to 16 m of path (max 0.26 to 0.98 m, 23 to 141 mm per metre; the real rover: 0.7 to 1.2 m after 15 to 50 m, home-fix size 48 mm per metre), the
drive's along-track scale is 0.82 to 0.95 of the truth (7 to 10 % short), and the drives' scale error is nearly all of the error: drives add
70 to 97 mm per metre driven along the track, 11 to 20 mm across it; a pivot adds 0.5 to 1.3 mm of position, the rests 30 mm a run. The mean scale is the twin's
calibration constant, but setting it right does not help: the run to run spread of the scale (+-0.1) stays and the error with it. The stated sd is about right
or too large in the twin (error over sd 0.9 to 1.1 late in a run), where the real rover's is 2 to 2.6 times too small: the twin is not like the real rover in that, so
the sd was not tuned to it. Setting the scale constant right does not help (the run to run spread of the scale stays, +-0.1). The map drawn with the TRUE pose is 25 mm median / 130 to 167 mm p95 from the true surfaces and holds 60 % of the true surface in
reach; drawn with the filter's pose it is 65 to 108 mm / 330 to 400 mm and holds 31 to 37 %: half the coverage and most of the blur are the pose's.
The landmark corrector, judged on the same recordings, accepts 105 of 3247 station pairs and 27 of the 105 are wrong: it does not meet the bar of #45.

Commits: the tool and all tables are measured on main f04b0bf (the benchmark was rebased on 89b28cf, which changes the explorer's box default (#194) and adds Go home
along the driven path (#195); neither changes the estimator, and the runs pass an explicit explorer box as before).

## 1. The benchmark

`sim/map_accuracy.py` (README: sim/README.md, "Map-accuracy benchmark"); `make map-accuracy MA_WORLD=lab_home MA_SEEDS="1 2 3 4 5" MA_OUT=dir`;
`make map-accuracy-test PYTEST_WORKERS=0` (the scorer on a hand-made run, also in `make sim-test`); `make slam-match ARGS="--conf run/slam.conf --truth run/truth.csv
--tsv out.tsv run/rec"` for the corrector (new target, reads the same recordings). A run is `explore_run.run_explore` with the real odometry constants on the
twin's camera (`--profile rehearse`; docs/2026-12-07-lab-rehearsal.md), the carpet wheels with pivot scrub, the new bus's gyro gaps, the gyro's vibration, the
home marker fix on, recorded, the map saved; no director. The twin's sonar leads the explorer (`--range sonar`, default): on the camera alone it stops after
3 to 5 m in both worlds ("no floor in the picture": the floor model does not find the twin's carpet), and a benchmark needs a path long enough to drift. The pose
estimate does not use the sonar on the way; the map's drawing does, so the map columns below are for a sonar-and-camera map, not the real rover's camera-only one.

Worlds: `lab_home` (lab of 2026-12-07 with the home triangle at the start, 3.8 m x 3.2 m) and `doorway_home` (new, `sim/worlds/doorway_home.xml`: the doorway world, two
rooms of 3 x 4 and 3.5 x 4 m, the same triangle at its start). `lab_home_mid` is in the tool and was not run. The doorway world's floor is read 1.27 times too long by the
rehearsal's default floor scale (drive scale 1.27 over 8.8 m on the first run); `slam_floor_scale_permille` 730 for that world gives the lab's 0.93 (`WORLD_CONF`).
Runs end when the explorer has covered what it will (7 to 16 m of path, 200 to 490 simulated seconds): the 20 to 50 m asked for were not reached (the explorer finishes what it
will; whether the second room was reached was not scored). Real time, about 8 minutes a run.

Scored, per run: (a) pose error at every odometry row (15 a second) and at the saved map's stations, maximum and end, per metre of true path and per pivot, and by phase
(drive, pivot, rest by the commanded PWM of the truth log: the sum of the error's increments over the rows of the phase, along and across the true step, and the heading);
(b) stated sd against the error (rms ratio, share within 1 and 2 sd); (c) the saved grid's occupied cells (log-odds 24 or more) to the nearest true surface (median, 95 %),
the share of the true surface in reach (1.5 m of the path and in view) with an occupied cell within 0.10 m, the free cells (-8 or less) inside a true solid, and the
same after the best rigid alignment (trimmed ICP: what is left is blur); (d) loop closure: true surface points seen from two stations 60 s or more apart, put on the map
by each station's pose, the distance between the two places (the "1.2 m apart" measure); (e) home fixes: size, and the error before and after it (the log has no time and the
fix moves the map frame, not the filter's own pose, so the fix is put where it fits best: a lower bound on the error left).

## 2. Baseline (main f04b0bf, 5 seeds a world)

| | lab_home mean (min to max) | doorway_home mean (min to max) | real rover |
|---|---|---|---|
| path m | 11.0 (7.0 to 13.5) | 12.9 (9.6 to 16.0) | 15 to 50 |
| pivots | 33 | 31 | 99 in one session |
| end pose error mm | 384 (67 to 959) | 304 (138 to 609) | 700 to 1200 at the far corner |
| max pose error mm | 612 (259 to 979) | 429 (333 to 672) | |
| max error per metre of path, mm | 62 (23 to 141) | 34 (21 to 44) | 24 to 47 (0.7 to 1.2 m over 15 to 50 m); home fixes 48 (median 4.8 % of the path since the last fix) |
| end heading error, deg | 3.3 (2.2 to 4.6) | 2.7 (0.4 to 7.7) | |
| error at the stations (map pose), mean mm | 254 | 221 | |
| drive scale, estimate over truth | 0.903 (0.822 to 0.954) | 0.917 (0.904 to 0.932) | not known |
| end error per pivot, mm | 12.7 | 10.0 | |
| error over stated sd, position, last third of the run | 1.08 (0.25 to 2.02) | 0.88 (0.59 to 1.44) | 0.4 to 0.5 (sd 2 to 2.6 times too small) |
| error over stated sd, heading, last third | 1.74 | 1.79 | |
| within 1 / 2 sd, position, last third | 61 % / 88 % | 69 % / 95 % | |
| map: occupied cells to true surface, median / p95 mm | 108 / 404 | 65 / 328 | |
| map after best rigid alignment, median / p95 mm | 59 / 249 | 45 / 195 | |
| true surface in reach that is mapped | 31 % | 37 % | |
| free cells inside true solids | 4.6 % | 3.5 % | |
| loop closure, same true point from two stations 60 s or more apart: median / max mm | 317 / 651 | 304 / 586 | 1200 (the second service instance) |
| home fixes applied per run | 1 in 5 runs (370 mm; the filter's true error there 323 mm, 61 mm left) | 0 | 39 in 2 days |

Per-run tables are what `map_accuracy.py run` prints (and `map_accuracy.json`); the per-phase rows are in the attribution below. The doorway runs were not at one commit's
binaries to the last (seed 1 ran before the floor scale was set; its table is the `cal730b` run).

How like the real rover is the twin?

* Size and growth of the position error: the same order, a little under. 21 to 44 mm per metre (doorway) and 23 to 141 (lab, with two bad runs) against the real 24 to 47
  at the far corner and 48 in the home fixes. The twin's paths are short (7 to 16 m), the real ones 15 to 50 m, and an exploring run turns back on itself, so the end error is
  smaller than the sum of the errors made (the along-track error added by the drives is 70 to 97 mm per metre, the end error 20 to 40 mm per metre).
* Pivots: the real pivot data (docs/2026-12-11-twin-drive-scale.md section 4 and the record's fit: 0.0001 m per rad of pivot against 0.048 m per metre driven) say pivots are not
  where the real error is either. The twin agrees: 0.5 to 1.3 mm of position per pivot. The 99 pivots of one real session are then at most a few centimetres.
* The scale: the twin's 7 to 10 % short is a calibration constant of its camera (the floor scale, tuned so the lab world reads like the lab's 0.93), not a measurement of the
  real rover's; it is the kind of error the real rover has (home fixes grow with the distance driven), its size in the real rover is not known.
* The stated sd: NOT like the real rover. The twin's sd is about right, or too large (0.6 to 1.1 of the error in the last third; 1.7 to 2.0 in single bad runs), the real one 2 to 2.6
  times too small. The twin has no source of error the filter does not model (no slip beyond the wheel fit, no per-surface scale, no carpet pile that changes the floor fit's scale).
  So the sd was not calibrated to the twin: that would make the real rover's worse.
* Missing error sources (not added): a per-surface scale (the floor fit reads carpet and tile through one constant; the real scale differs by surface), pivot slip with a
  translation of the body (the twin's pivots move it 3 to 4 mm per radian, and the real ones are not known), the real camera's calibration error. The real
  recordings give no truth for them; the home fixes (error grows 0.048 m per m driven + 0.0001 m per rad) are the only target, and the twin's along-track error of 70 to 97 mm per
  metre is already above it. A profile that adds more would be tuned to a number nobody has measured.

## 3. Attribution (where the error comes from)

By phase (the sum over the rows of the phase of the error's increments, 5 seeds each):

| | lab_home mean (min to max) | doorway_home mean (min to max) |
|---|---|---|
| drives: error along the track, mm per metre driven | -97 (-178 to -46) | -83 (-96 to -68) |
| drives: error across the track, mm per metre driven | -12 (-45 to +11) | +11 (-20 to +33) |
| pivots: position error added, mm per pivot | 0.6 (0.2 to 1.1) | 1.1 (0.2 to 1.8) |
| rests: position error added, mm per run | 30 (5 to 64) | 34 (11 to 61) |
| heading added by drives / pivots / rests, deg per run (signed) | -0.5 / -0.8 / -0.1 | +2.1 / +1.4 / -0.9 |
| heading turned in drives / pivots, deg per run (absolute sum of the increments) | 217 / 84 | 263 / 95 |

* Straight-line scale: the largest share by far. 70 to 97 mm of error per metre driven along the track, 10 times the cross-track term and 100 times a pivot's. It is the drive
  scale of 0.82 to 0.95 (estimate over truth) and is the estimator's: the floor fit's scale (the twin's constant) and the wheel model's gains, which share one number. Its constant
  part (the mean 0.93) is a twin calibration; the part that varies run to run is not (next but one point).
* Pivots: 0.6 to 1.1 mm each, 20 to 40 mm a run, under 10 % of the end error. The heading they add is -0.8 and +1.4 deg a run on average (largest single run 2.5 deg, the
  gyro's drift while the wheels turn).
* Heading drift between fixes: the heading's own error ends 0.4 to 7.7 deg (mean 2.7 to 3.3) and wanders by +-4 deg inside drives; it turns the along-track error into the
  cross-track one (the cross-track term, 11 to 45 mm per metre, is the heading's). With a perfect pose the same runs end with 0.
* The map's own drawing (`--sensors truth`: the twin's true pose in place of the filter's, lab_home, 2 seeds): occupied cells 25 mm median (the cell's size), 130 to 167 mm p95,
  60 % of the true surface in reach mapped, 2.7 to 5.2 % of the free cells inside solids, loop disagreement 3 to 34 mm. Against the filter's pose: 108 / 404 mm, 31 %, 4.6 %, 317 mm.
  So the pose costs the map about 80 mm of median distance, 250 mm of p95 and half of the coverage; the drawing alone (the range of the sonar's cone and the cell grid) costs
  25 mm and 130 to 167 mm, and what the map leaves out (40 % of the surface in reach, nothing seen of a surface at a grazing angle) is the drawing's.
* Sensitivity, not switching off (a variant that takes a source away changes what the estimator's constants were fitted to): with `--wheels equal` (no wheel mismatch, no pivot
  scrub, the real profile's constants unchanged) the drive scale falls from 0.93 to 0.73 and the end error to 0.62 m; with the gyro's vibration, gaps and noise taken away it
  falls to 0.55 with -448 mm of along-track error per metre (3 seeds; the likely reason is the IMU witness reading the quiet gyro band as a body at rest, not checked): the estimator's
  scale rests on a model of the wheels and of the gyro's band that has to match the hardware, and no variant was cleaner than the baseline.
* The scale's constant part is NOT what is left to remove: with the floor scale set so that the mean drive scale is 0.97 (`slam_floor_scale_permille` 1075, lab_home, 3 seeds) the
  per-run scale is 0.86, 0.98 and 1.08, the along-track error per metre driven falls from -97 to -29 on average, and the position error does not fall: end 628 mm (baseline 384),
  max 68 mm per metre (62), loop disagreement 390 mm (317). What stays is the run to run spread of the scale, +-0.1 around the constant: the learned wheel gains and the deadband move
  with the floor and the pivots before each drive (`pi/slam/odometry.hpp`: gains learned on straight steady drives only, in a band of 1.45 round the prior), and a drive's length is
  then set by where they were. A fixed scale constant cannot take that out; a number that is measured for each drive could (a floor fit that is good by its own numbers: the
  filter already uses it, and a scale error that the home fix reads is the one witness the real rover has).

## 4. The landmark corrector against truth (#45)

`slam-match --truth` over the 10 benchmark recordings (the run's own slam.conf, the twin's camera): 3247 station pairs, 105 accepted (82 full, 23 heading only), 27 of the 105
wrong (heading over 5 deg or direction over 20 deg), heading within 2 claimed sd 88 of 105 (84 %), direction within 2 sd 55 of 82 (67 %), worst heading error 32 deg, worst
direction 174 deg. Refusals: 2566 too few matches, 240 too few inliers, 186 inliers in a narrow band, 85 near-planar, 30 repeated structure. The bar of #45 (at least 30 accepted pairs
at 0.3 to 1.5 m, none wrong, 90 % within 2 sd) is not met in the twin: the pair count is there, the wrong accepts (26 %) and the calibration (84 % / 67 %) are not. What stands
between it and `on`: the wrong accepts first (the twin's textures repeat; a gate on the pair's own geometry, not only its inliers), then overlap (79 % of the pairs have too few matches:
the views do not overlap, as the real record says), then the re-anchor and redraw of the map already drawn. Not built here.

End to end, `slam_corrections=on` in the benchmark (lab_home, seeds 2 to 4; one run each, not repeatable: the twin runs in real time and the explorer's route changes with the pose):

| seed | | path m | end error mm | stations: map pose error mean mm / heading mean deg | map median / p95 mm | loop late median mm |
|---|---|---|---|---|---|
| 2 | off | 11.6 | 959 | 411 / 2.8 | 125 / 546 | 559 |
| 2 | on | 14.9 | 710 | 365 / 8.9 | 125 / 434 | 465 |
| 3 | off | 11.7 | 593 | 300 / 1.9 | 125 / 525 | 366 |
| 3 | on | 3.8 | 131 | 36 / 0.6 | 55 / 146 | 64 |
| 4 | off | 13.5 | 83 | 309 / 2.0 | 225 / 515 | 327 |
| 4 | on | 3.6 | 145 | 72 / 0.7 | 25 / 371 | 209 |

Seeds 3 and 4 with corrections ended after 3.6 to 3.8 m (the explorer's run ended by itself; 2 and 1 home fixes landed) so their small errors say nothing; seed 2 is the only
comparable run: the end error is lower (710 against 959 mm), the stations' heading error is three times the baseline's (8.9 against 2.8 deg mean, worst 16 deg), which is what wrong
accepted pairs do. No conclusion that corrections help or hurt is drawn from three runs; the pair table above is the evidence, and it says do not turn it on.


## 5. Changes

PR 1 (this): the benchmark, the doorway_home world, the record. PR 2: the home fix guard (docs/2026-12-12-home-fix-guard.md). Not done: honest uncertainty (the twin cannot
calibrate it, see 2; a real-rover calibration needs the home fixes' error against the filter's sd, which the record has for 39 fixes and which a conf-backed inflation could use:
sd x 2.3 at the sd's consumers would be the first step, with a floor session), pivots (not where the error is), the corrector on in the twin (4), the 20 to 50 m paths.
