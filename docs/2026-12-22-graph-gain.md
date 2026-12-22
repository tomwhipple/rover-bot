# Why the pose graph does not bring the stations nearer the truth (2026-12-22, rover-bot#45)

**Result.** The graph cannot gain much in place from the pairs it gets. What is wrong with the map is the **length** of the drives (a drive's length is off by
17 to 19 % rms, its direction by about 2 %), and a pair of stations says nothing about length. With the true lengths and no graph at all, the stations are 0.07 m off instead of 0.29 m.
With every accepted pair replaced by its true pose, length included, they are still 0.25 m off, because four pairs in five join stations at most three apart.

Three more findings:

* **Part of the question was the tool.** `slam-match` replayed the recordings with the real rover's floor scale (1150) and not the runs' own (730 in
  doorway_home, 1000 elsewhere). That made the legs in doorway_home 1.4 times too long. The estimate is 0.285 m off, not 0.484 m. Mended, with a host test. The graph still
  gains nothing after that: 0.285 to 0.279 m.
* **The graph makes the heading worse (2.28 to 2.58 degrees) because it trusts the odometry's turns too little.** It gives a leg's turn a standard deviation
  five to seven times the true error. A calibrated value turns the loss into a gain on the twin (2.00 degrees). On the real home-map runs it was better in two runs and
  worse in two, and the mean was slightly worse. **So it is not shipped**; the corrector is unchanged.
* **The real-run triangle table is a noisy judge.** A change of 0.002 rad in one setting moves run 5 by up to 0.6 m.

Everything is offline: no twin was run and no picture opened. `slam_corrections` stays `shadow` on the real rover.

## 1. Data and method

* The 48 recordings of [2026-12-22-aimed-pairs.md](2026-12-22-aimed-pairs.md): 20 for tuning (the match look's batch, lab_home and doorway_home), 28 held out (the same two worlds
  driven again, and 6 runs in lab_2026_12_07_home). None has a gyro. Real: the five home-map runs.
* `slam-match --truth CSV --graph-out FILE` (new) writes the graph as numbers: the stations, the legs with their variances, and the match edges. A small program
  solves it again with one thing changed, through the shipped `pose_graph.hpp`. Solving once at the end gives the same as the corrector station by station (0.282 and 0.282 m; 0.276 and 0.278 m).
* **Place** is the mean distance of the stations from the truth in the first station's frame, **heading** the rms. "Aligned" is after the best rigid fit.
* **Right** means within 5 degrees of the true heading and, when a direction is claimed, within 20 degrees of the true one.

## 2. The replay used the wrong floor scale

The floor scale is not a mount key, so a replay took it from the settings. The benchmark drives doorway_home at 730 and the lab worlds at 1000 through roverslam's
own switch, which the run's `slam.conf` does not show. The recording's `meta.txt` does ("floor scale x0.73"), and `slam-match` now reads it
(`recording_floor_scale_permille`). A recording that does not say, or that was made before the mount lines, keeps the settings' scale.

| mean over 48 recordings | estimate, place / heading | graph, place / heading | graph nearer in place, heading |
|---|---|---|---|
| replayed at 1150 (as reported before) | 0.484 m / 2.30 deg | 0.486 / 2.49 | 23, 13 of 48 |
| replayed at the run's own scale | 0.285 / 2.28 | 0.279 / 2.58 | 24, 11 |

In the 36 runs driven without corrections the live stations were 0.256 m off. The replayed estimate is 0.280 m off, and differs from the live figure by 0.035 m a run on average (0.245 m at 1150).

The scale also touches the matcher's odometry gate and the length range of its sonar check, so the pair counts of earlier records move a little:

| accepted / wrong | at 1150, all pairs | own scale | at 1150, 0.3 to 1.5 m | own scale |
|---|---|---|---|---|
| look off | 68 / 4 | 65 / 6 | 23 / 2 | 23 / 3 |
| look on | 74 / 4 | 69 / 4 | 31 / 2 | 28 / 2 |
| held out | 196 / 18 | 197 / 21 | 52 / 5 | 53 / 9 |

No earlier verdict is overturned by these counts, but the studies behind them were not run again.

**Every tool that replays the camera front end now decides this in one way** (`choose_floor_scale`, `pi/slam/recording_mount.hpp`): `slam-replay` and `slam-match` use the recording's
scale when the recording is held against a truth (`--truth`, or the run's `truth.csv` beside it) or says it was simulated, and the settings' otherwise, so a refit on real recordings
still asks what today's settings make of them. They print which one was used and why, and warn when the two differ. `ROVER_FLOOR_SCALE=recording` or `=settings` forces either, and
`--set` in `slam-replay` comes over both. `slam-landmarks`, `slam-live`, `slam-home-fix` and `slam-home-marker` take the live filter's poses from `odom.csv`, and `slam-match-real`
takes no pose from the replay, so the scale does not enter there. On the first doorway_home recording (seed 1, look off; true path 10.60 m) `slam-replay` gives a path of
15.43 m and ends 0.84 m off at 1150, and 10.36 m and 0.07 m off at the run's 730 (the live filter: 10.29 m).

## 3. The experiments

All at the run's own scale. 314 edges, 288 of them right.

| what is changed | tuning (20): place m / heading deg | held out (28): place / heading |
|---|---|---|
| no graph: the estimate | 0.275 / 2.09 | 0.292 / 2.42 |
| **the shipped graph** | 0.282 / 2.20 | 0.276 / 2.75 |
| only the right pairs | 0.280 / 2.10 | 0.269 / 2.38 |
| pairs with their true heading and direction | 0.269 / 1.33 | 0.269 / 2.01 |
| pairs with their true heading, no direction | 0.273 / 1.22 | 0.285 / 1.88 |
| pairs with their own heading, true direction | 0.278 / 2.04 | 0.271 / 2.70 |
| pairs with their own direction, no heading | 0.284 / 3.69 | 0.287 / 3.21 |
| pairs with their own heading, no direction | 0.282 / 2.00 | 0.292 / 2.75 |
| pairs with their true pose, length included | 0.239 / 1.48 | 0.256 / 2.22 |
| **no graph, the legs' true lengths** | **0.064** / 2.09 | **0.078** / 2.42 |
| the shipped graph, the legs' true lengths | 0.068 / 2.11 | 0.087 / 2.79 |
| leg covariance x 2 / x 4 / x 8 | 0.288, 0.293, 0.301 / 2.39, 2.53, 2.65 | 0.276, 0.276, 0.275 / 2.87, 2.96, 2.99 |
| leg covariance x 0.25 / x 0.06 | 0.273, 0.271 / 1.85, 1.60 | 0.273, 0.290 / 2.41, 2.48 |
| legs as they are: 20 % along, 2 % across, 1 degree | 0.268 / 1.71 | 0.275 / 2.27 |

* **Do the few wrong pairs undo the gain?** In heading they cost 0.1 degrees on the tuning set and 0.4 held out. In place there is no gain for them to undo.
* **Does the direction edge pull along a wrong length?** Not measurably. Directions help the place a little held out (0.292 to 0.276 m) and not at all on the tuning set. When the legs may
  stretch along their length but not sideways, the directions still do not find the lengths.
* **Does the measure hide a gain?** No. Aligned, the place is 0.197 m by the estimate and 0.194 m by the graph (tuning), and 0.196 and 0.191 m (held out).
* **Is `--graph` a faithful replay?** For the corrector, yes: the same class, settings, leg covariance and order. It has no home anchors. The floor scale was the difference that mattered. The live service's
  timing (its queue, when it solves) was read in the code and not compared edge by edge. In the 12 runs driven with corrections on, the live stations were 0.251 m off and the replayed graph's 0.293 m,
  0.088 m apart a run on average, but there the live pose steered the run and the home fix was in it.

## 4. Which pairs there are

| stations apart | pairs (tuning + held out) | path between, m | estimate's place error between the two, m | heading error, median: match / estimate, deg (tuning; held out) |
|---|---|---|---|---|
| 1 | 72 + 92 | 0.1 to 0.2 | 0.03 | 0.69 / 0.37; 0.87 / 0.47 |
| 2 to 3 | 31 + 46 | 0.3 | 0.04 to 0.05 | 0.88 / 0.81; 0.43 / 0.81 |
| 4 to 7 | 17 + 33 | 0.9 to 1.3 | 0.08 to 0.12 | 1.00 / 1.12; 0.73 / 0.86 |
| 8 or more | 7 + 16 | 4.6 to 4.7 | 0.14 to 0.21 | 2.22 / 2.19; 1.07 / 0.87 |

* 77 % of the pairs join stations at most three apart. The odometry's turn between two neighbours is already better than the match's.
* 15 of the 48 recordings have a pair that spans 3 m of path or more. The gain follows the span:

| longest span in the recording | recordings | estimate | shipped graph | pairs' true pose |
|---|---|---|---|---|
| under 1 m of path | 19 | 0.284 m / 1.92 deg | 0.292 / 2.65 | 0.277 / 1.89 |
| 1 to 3 m | 14 | 0.302 / 2.74 | 0.268 / 2.46 | 0.259 / 1.70 |
| 3 m and more | 15 | 0.269 / 2.32 | 0.271 / 2.42 | 0.204 / 2.14 |

## 5. The weights against the true errors

A mean squared normalised error of 1 is a true standard deviation. Below 1 the graph trusts the measurement too little, above 1 too much.

| | true error (tuning; held out) | mean z² with the graph's sd | with the filter's own sd |
|---|---|---|---|
| a leg's turn | 0.87; 1.15 deg rms | **0.02; 0.05** | 5.4; 9.4 |
| a leg's place (per axis) | 0.13; 0.15 m along, 0.014; 0.017 across | 1.2; 1.2 | 1.4; 1.4 |
| a pair's heading | 1.56; 1.95 deg rms | 0.21; 0.34 | |
| a pair's direction | median z² 0.14; 0.12 | mean 6; 27: a few are 30 to 170 deg off | |

* The graph adds 0.05 rad a leg and 0.10 rad per radian turned to the filter's own figure. The true error of a leg's turn does not grow with the turn (0.6 to 0.9 degrees
  from under 10 to 180 degrees of turn, tuning). So a neighbour's match with a 1.6 to 1.9 degree error overrules a turn known to about 1 degree.
* The legs are therefore not overconfident in the graph, and scaling them up makes it worse.
* The length error is not one factor a run: with each run's own best scale the spread of the length ratio stays (0.19 before and after, tuning).

## 6. The fix that was tried: a calibrated turn

The most likely cost on the tuning legs is 0.012 rad a leg and nothing per radian (mean z² 1.05 there, 1.79 held out). Through the corrector, station by station:

| | tuning: place / heading | held out: place / heading | heading nearer than the estimate | accepted / wrong edges (48) |
|---|---|---|---|---|
| estimate | 0.275 / 2.09 | 0.292 / 2.42 | | |
| shipped (0.05, 0.10) | 0.282 / 2.20 | 0.278 / 2.85 | 11 of 48 | 314 / 26 |
| calibrated (0.012, 0) | 0.269 / 1.67 | 0.278 / 2.24 | 31 of 48 | 313 / 24 |

The five real home-map runs (the triangle's mean distance in m, corrections on, the home fix unseen):

| run | 1 | 2 | 3 | 4 | 5 | mean of 2 to 5 |
|---|---|---|---|---|---|---|
| no corrections | 0.13 | 0.55 | 0.98 | 1.55 | 1.76 | 1.21 |
| shipped | 0.13 | 0.45 | 0.51 | 0.52 | 0.24 | 0.430 |
| calibrated | 0.13 | 0.39 | 0.44 | 0.58 | 0.42 | 0.456 |

Runs 4 and 5 are worse, so it was taken back, by the rule set beforehand. The evidence against it is weak. Over 36 settings (0.004 to 0.07 rad a leg, with 0 and 0.10 per radian) the mean of runs 2 to 5 goes
up and down between 0.35 and 0.60 m without a trend, and run 5 between 0.17 and 0.79 m. At 0.10 per radian, 0.016, 0.018 and 0.020 rad a leg give run 5 0.17, 0.75 and 0.25 m. Which edges the graph rejects flips with small changes. The
real runs had a gyro and the twin's did not, so the twin's number need not be theirs.

To try it: `slam-match --graph --knob leg_rad_per_leg=0.012 --knob leg_rad_per_rad=0`, `slam-landmarks --leg-rad-per-leg 0.012 --leg-rad-per-rad 0`.

## 7. The ceiling

What a perfect matcher could give, with the shipped weights and the same drives:

| pairs | their true heading and direction: place m / heading deg (tuning; held out) | their true pose, with the length |
|---|---|---|
| the ones accepted now | 0.269 / 1.33; 0.269 / 2.01 | 0.239 / 1.48; 0.256 / 2.22 |
| every pair within 0.7 m and 60 degrees | 0.243 / 1.54; 0.252 / 1.92 | 0.214 / 1.66; 0.213 / 2.03 |
| every pair within 1.5 m and 60 degrees (2592) | 0.192 / 0.25; 0.182 / 0.32 | **0.019** / 0.34; **0.020** / 0.39 |

* The pairs accepted now, made perfect in what they claim, would take 2 to 8 % off the place error and 17 to 36 % off the heading error.
* A matcher that accepted every pair within 1.5 m without a mistake (it accepts about one in nine of them now) would still leave 0.18 to 0.19 m, two thirds of the error.
* A length on the pairs removes the rest, but only with pairs that far apart. The sonar comparison's length is not good enough for it: on accepted pairs over 0.3 m it is off by 20 to 30 % (median), against the
  odometry's 9 to 13 %.

## 8. Limits

* The twin's length error comes from its floor fit and its wheel model. That the real rover's drives are off by as much was not measured here. If they are not, the graph's part in the error is larger there.
* The recordings are explorations of 5 to 14 m that rarely come back. A run made to close loops was not tried.
* The two sets share worlds. The gain of the calibrated turn held out (2.42 to 2.24 degrees, 16 of 28 recordings nearer) is small against the spread between recordings.
* The true-length experiment keeps each leg's direction and turn as the odometry has them.
* "Every pair within 1.5 m" chooses by true distance and heading, not by what a camera could see past a wall.

## 9. Next

* Put the effort into the length of a drive ([2026-12-12-drive-scale.md](2026-12-12-drive-scale.md)), or into a measured length between two stations (the time-of-flight sensor's
  sweep), before more or better pairs.
* Judge a change on the real runs over a small range of a setting, not at one value.
* Calibrate a leg's turn on real runs with the head's present sensors before changing the corrector's cost.

Tables, scripts and output: `~/rover-data/analysis/2026-12-22-graph-gain/` (README there).
