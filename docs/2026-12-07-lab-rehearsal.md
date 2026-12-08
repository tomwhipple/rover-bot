# The lab rehearsal: the REAL odometry profile in closed loop on the twin (rover-bot#42, 2026-12-07)

The rover's real odometry profile (floor scale 1.35, wheel-gain prior and band, the IMU rest witness: `core_config_from(rover_conf::defaults())`)
had only ever run on recordings, which cannot show a closed-loop fault; the first two real explorer runs found one at once
(`docs/2026-12-07-false-stuck.md`). The twin ran a kinder profile (`slam_odom_profile = twin`). This record is what was built to run the real
profile in closed loop in a room like the lab before the next real run, and what it showed. Twin, host tests and replays only; nothing was run
on the rover.

## 1. What was built

| piece | where |
|---|---|
| the rehearsal switch `roverslam --rehearse-real-profile` (with `--sim-sensors FILE --no-imu`); the refusal rules in `sim_sensors_refusal()` | `pi/slam/main.cpp`, `pi/slam/slam_config.hpp` |
| the simulated gyro's three axes in the sensors file (record v2, 48 bytes) so the IMU witness can run | `pi/slam/slam_app.hpp`, `sim/rover_twin.py`, `sim/gyro_analyze.py` |
| the vibration model of the simulated IMU (`--gyro-vibration`) | `sim/imu_vibration.py`, `sim/tests/test_imu_vibration.py` |
| the new IMU bus's rare resets (`--gyro-gaps new-bus`: 0.3 s, 0 to 2 a minute of pivots, at motor starts) | `sim/rover_twin.py` |
| the plain-carpet look (`--floor-preset plain-carpet-2026-12-07`, and `--carpet-grain/--carpet-repeat/--image-blur/--image-noise/--image-fixed`) | `sim/rover_twin.py` |
| the wheel set `carpet-2026-12-07-pivot` | `sim/wheel_model.py` |
| the lab world and the same with a soft panel | `sim/worlds/lab_2026_12_07.xml`, `lab_2026_12_07_panel.xml` |
| the named runs `lab_rehearsal`, `lab_panel` and the scoring of a rehearsal run | `sim/explore_run.py`, `sim/rehearsal_score.py` |
| the floor statistics tool | `sim/floor_stats.py` |
| the straight-leg scenario `lab_line` (2.0 m) | `sim/slam_drive.py` |
| the closed-loop host test (simulated time, the real-profile filter, a plant with a poor floor fit, a soft panel) | `pi/slam/test_rehearsal_real.cpp` |
| `make slam-rehearse` | `mk/slam.mk` |

### The switch

`roverslam` still refuses simulated sensors unless `slam_odom_profile = twin` (a real rover must never run on simulated sensors by accident).
`--rehearse-real-profile` is the explicit other way in and only works with `--sim-sensors FILE`, `--no-imu` and the profile `rover` (the
default); with the twin profile, without the file or with a real IMU it exits 2 with a message that says "twin only". It prints a "REHEARSAL"
banner. The refusal rules are tested in `test_rehearsal_real` (C++) and `sim/tests/test_sim_sensors.py` (the binary).

**The floor scale of a rehearsal (2026-12-08).** The real profile reads the floor through the carpet's scale (`slam_floor_scale_permille` 2100, the
real carpet's), and the twin's floor reads true metres, so a rehearsal that kept it over-read every distance by about 2 and polluted every pose
number (the earlier like-for-like runs used 1.0 by hand). `--rehearse-real-profile` now sets the floor scale itself, from
`--rehearse-floor-scale-permille N` (300 to 3000, default **1000**; the run's `slam_floor_scale_permille` is not used in a rehearsal, and
`sim/explore_run.py --conf-set slam_floor_scale_permille=N` is turned into the switch). It was measured two ways on the twin, and they disagree:
a scripted 2 m straight leg reads 0.71 of the true metres raw (so the leg needs about 1.4), while over whole exploring runs (the filter's path against the
true one in 2 s drive windows, `build/h`-style script of the PR) the filter at 1000 reads 1.09 of the true path and at 1400 reads 1.38. The leg is one
slow straight drive from rest; the exploring runs are short legs, turns and stops, which is what a rehearsal exists to rehearse, so 1000 is the default
and the leg's 1.4 is the number to use only for a scripted straight leg. The numbers are in `docs/2026-12-08-pose-corrections.md`.

### Which settings come from which side

| setting | side | where it is set |
|---|---|---|
| floor scale | twin (since 2026-12-08) | `--rehearse-floor-scale-permille`, default 1000 (the real carpet's `slam_floor_scale_permille` is NOT used in a rehearsal; see above) |
| wheel-gain prior 0.115, right ratio 0.88, band 1.45 | real | `slam_wheel_gain_*` defaults |
| IMU rest witness (8 mrad/s, 1000 ms quiet) | real | `slam_imu_rest_*` defaults |
| every other `OdomConfig` constant (the `rover` ones, not `OdomConfig::twin()`) | real | `OdomConfig()` |
| camera height 267 mm, calibrated, pan lag 0 and tau 0 (fast head) | twin | `slam_drive.TWIN_CAMERA` + `FAST_HEAD` in the run's conf |
| camera model `level`, focal 632 px, stream width | shared default (the twin's camera is built to match) | defaults |
| the wheels | twin physics, fitted to the real rover (`carpet-2026-12-07-pivot`) | `--wheels` |
| the sonar's faults | twin, fitted to the real ones | `--sonar-faults floor-2026-12-07` |
| the gyro: noise, bias, rare resets, vibration | twin | `--sim-sensors`, `--gyro-gaps new-bus`, `--gyro-vibration` |

## 2. The world and what was assumed

`sim/worlds/lab_2026_12_07.xml`: a room 3.8 m by 3.2 m (x -3.0 to 0.8, y -1.7 to 1.5), the start 3.0 m from the east wall facing it (the taped
legs ran toward a wall at 2.95 m), walls 1.0 m tall with a skirting board, posters and a shelf with boxes (the real room's far field has shelves,
boxes and cables; the front end's far-field turn needs something to turn on). A desk on four thin legs against the east wall (top 0.72 m: the rover
may drive under it; the sonar sees the legs and the wall), a cardboard box beside it, an armchair on four thin legs (frame underside 0.285 m; the
head's top is at 0.257 m; the sonar's beam looks through between the legs), the calibration board leaning on the north wall, the lab camera on a
tripod (thin legs, body above the beam). **Assumed, not measured:** every size and place; the room's size (the owner: "I don't have 3m clear in
this room... but it should be enough"); the walls' height; that the front end's far field is as rich as the posters and the shelf make it.

## 3. How faithful it is

### The floor (the front end's view of the carpet)

Real statistics, from `make slam-replay` over the recordings (frames with the wheels driven, a second after the drive started, no turning;
`sim/floor_stats.py`): the fit is valid on 93 to 100 % of the frames but has 3 to 30 inliers (median 24 pooled over seven recordings), a residual
of 0.44 to 0.61 px, quality 0.12 to 0.94, and only 7 to 49 % of the frames pass a "usable" test (20 inliers, quality 0.5, rms 0.45); the forward
reading is noise at both signs (42 % negative; sd 29 to 145 mm a frame against 13 mm of travel) with a mean of 0.65 of the truth before the scale.

| | real (7 recordings) | twin, tuned preset on a 2 m scripted leg | twin, in the 8 exploring runs |
|---|---|---|---|
| fit valid | 0.93 to 1.00 | 0.95 | 0.96 to 0.99 |
| inliers median [p10..p90] | 24 [6..50] | 24 [11..40] | 40 [21..69] |
| residual (median) | 0.44 to 0.61 | 0.25 | 0.15 to 0.18 |
| usable share | 0.07 to 0.49 | 0.52 | 0.86 to 0.90 |
| negative forward readings | 0.42 | 0.00 | 0.17 to 0.19 |
| forward reading / truth (before the scale) | 0.65 | 0.65 | not scored |

**How close:** on a scripted leg the inlier count and the reading's ratio to the truth match the real ones; the *noise* does not (the twin's
fits are consistent and biased low, the real ones are noisy at both signs: sd 6 mm against 57 mm a frame; no negative readings). In the exploring
runs the twin's floor is *better* than the real one (the rover drives near walls, skirting boards and furniture, which give the fit texture):
usable 0.88 against 0.07 to 0.49. So the exploring rehearsal is optimistic about the floor; the C++ test is where the poor fit is run. The preset
(`carpet_grain 7, carpet_repeat 6, image_noise 3, image_blur 1, image_fixed 2.3`) is a compromise: a variant with `image_fixed 2.0` gives fits
that are valid 0.71 of the time with 14 inliers and 0.04 usable, which is closer to the legs' worst and drives the filter to VISION_LOST.

On the **2 m straight leg** (five seeds, the carpet wheels, level 0.6, true 2010 to 2023 mm) the real profile read **1138, 1188, 1230, 1185,
1198 mm** (0.56 to 0.61 of the truth); the real rover read 351/337/364/762/399 for taped 368/356/432/800/343 (0.84 to 1.16) after #114. The
floor reading was about 0.38 of the true speed for the first nine seconds of the leg and 1.1 after: the preset was tuned on a different speed
(equal wheels) and does not hold on this leg. **This is the rehearsal being pessimistic and inconsistent on the floor**, not a measure of the product.

### The wheels

`carpet-2026-12-07` (fitted to pulses and straight legs) has almost no scrub, so a steady pivot at the explorer's 0.45 turned 90 to 95 deg/s
where the real rover's explorer and drive recordings of the day turn **44 to 53** (x-a, x-leg1). With the weak right wheel and a pivot twice as
fast as the filter's wheel model expects, the real profile refused the gyro at the start of every pivot and the heading estimate fell 80 degrees
behind in the first minute. This was a fault of the rig. `carpet-2026-12-07-pivot` is the same wheels with a pivot scrub of 0.09 N m
(30 to 45 deg/s at 0.45 in the runs; the fit's own pulses and straight legs unchanged). It is tuned by two runs, not fitted: the pivot rate at the
higher levels is not checked against the real one.

### The gyro and the IMU witness

The twin's gyro integrates to within 3 degrees of the true yaw over a 270 s run (the resets included). The vibration model
(`sim/imu_vibration.py`) is band-limited noise (1.7 to 5.2 Hz) on all three axes whose level follows the true body speed, the drive and the head's
pan rate, calibrated so that the witness (`imu_witness.hpp`) reads: rest 0, motors on and body held 0.002 rad/s (strain at a drive start about
2.5 s), creep 0.018 to 0.074, cruise 0.16 to 0.18, pivot 0.054; axis shares as in the study (cruise x 0.78, y 0.07, z 0.15; pivot x 0.41, y 0.04,
z 0.55). It reproduces the study's classes, not its individual windows. Its z axis is a little over-strong (0.10 rad/s rms injected; the filter
sees 0.066 after its own band): the test bound is 0.11.

### Where it is not faithful

The floor's noise (above); the floor in exploring runs (better than real); the pivot's rate at levels other than 0.45; the room's size and
clutter; the far field (the twin's is rich, the real one is not known); the sonar's faults are the twin's model, not a replay; the vibration is a
level model, not a mechanism; one lab day's wheels.

## 4. What it showed

### The eight exploring runs (`make slam-rehearse REHEARSE_SEED=n`, 420 s limit)

Seeds 1 to 8, the real profile, the carpet wheels with a pivot scrub, the sonar's faults, the plain carpet preset, the new bus's resets, the
vibration. All eight ended by finishing the exploration (222 to 358 s), none by a limit, STUCK or POSE LOST. "Control error" is the filter's
heading against the wanted one over a leg (what the explorer steers); "filter error" is the filter's heading against the true one.

| seed | sim s | floor covered | contacts | false STUCK rows | pose error end / worst (m) | heading error end / worst (deg) | legs: control error mean / worst (deg) | legs: filter error mean / worst (deg) | back-offs | range stops (true cm) | wheel gains end L / R |
|---|---|---|---|---|---|---|---|---|---|---|---|
| 1 | 303 | 91 % | 0 | 7 | 0.84 / 0.96 | -44 / 48 | 1.3 / 3.1 | 21 / 45 | 7 | 7 (18 to 118) | 0.147 / 0.117 |
| 2 | 261 | 86 % | 0 | 5 | 0.45 / 0.93 | -33 / 34 | 1.2 / 3.2 | 11 / 29 | 7 | 7 (21 to 156) | 0.157 / 0.113 |
| 3 | 353 | 96 % | 0 | 9 | 0.14 / 1.36 | -25 / 32 | 1.2 / 2.9 | 19 / 28 | 10 | 10 (35 to 149) | 0.141 / 0.097 |
| 4 | 296 | 88 % | 0 | 19 | 0.65 / 0.77 | -22 / 29 | 0.8 / 2.5 | 15 / 24 | 4 | 4 (33 to 134) | 0.165 / 0.145 |
| 5 | 239 | 72 % | 0 | 10 | 1.48 / 1.51 | -58 / 61 | 1.3 / 4.8 | 31 / 58 | 8 | 8 (14 to 95) | 0.158 / 0.106 |
| 6 | 295 | 77 % | 0 | 13 | 0.91 / 1.45 | -34 / 38 | 1.4 / 4.4 | 21 / 34 | 9 | 9 (38 to 211) | 0.080 / 0.070 |
| 7 | 222 | 77 % | 0 | 8 | 0.81 / 1.30 | -9 / 14 | 1.1 / 2.9 | 4 / 9 | 5 | 5 (36 to 135) | 0.088 / 0.073 |
| 8 | 358 | 90 % | 0 | 18 | 1.20 / 1.50 | -36 / 47 | 1.1 / 3.5 | 19 / 40 | 12 | 12 (16 to 280) | 0.117 / 0.072 |

Per run, also: explorer STUCKs 0 in all eight; pivots end 0.8 to 1.3 degrees (mean) from their wanted heading by the filter and 4.5 to 29 by the
truth (the filter's error); back-off swings 0.5 degrees at most; closest approach to anything 9 mm (seed 3), 37 mm (seed 5), 89 mm (seed 7), 10
to 21 cm in the others (no contact, so no pushes and no missed STUCK to count); false STUCK rows (the flag up while the true speed was over
0.03 m/s) lasted 0.5 to 1.9 s a run in 2 to 5 episodes of 0.1 to 0.6 s and never reached the explorer (no STUCK back-off); the wheel gains started at 0.115 / 0.101 and ranged 0.079 to 0.167 (left) and 0.070 to
0.147 (right) within a run, which are the edges of the band (0.115 / 1.45 and 0.115 x 1.45); runs 6 and 7 end at the floor of the band.
Gyro resets: 2 to 5 a run, 0 to 2 while turning (at most 17 degrees of true yaw inside them in total). `docs/img/lab-rehearsal-seed3-path.png`
and `lab-rehearsal-seed5-path.png` show the true path (red) and the filter's (blue) of a good and a bad run.

![seed 3](img/lab-rehearsal-seed3-path.png) ![seed 5](img/lab-rehearsal-seed5-path.png)

### The three targeted cases

1. **The straight 2 m leg:** section 3: the real profile read 1.14 to 1.23 m for 2.02 m (floor reading low in the rehearsal's floor: fidelity).
2. **A push at a soft panel.** In MuJoCo (`lab_panel`, a soft panel across the room 1.2 m from the start) the rover did not touch the panel
   in 150 s: it stopped for the sonar's other readings three times and the camera's far field showed the panel; no push to score. The C++
   test (`test_rehearsal_real`, a plant that stops at a panel the sonar cannot hear, the real-profile filter, the explorer): **with a camera that
   shows the standstill** the forward drive ended 0.8 s after the first touch (the camera rule's STUCK, level 0.71 at that point, one touch);
   **with a floor that shows nothing** it ended 1.2 s after the first touch by the IMU witness (STUCK after 1.07 s of motors driven and a quiet band;
   18 witness frames; four touches in the 20 s after, level at most 0.50). The explorer's own hit rule did not fire. At the highest breakaway level
   the first case is the one that reached it (0.71). Held by the test: the drive ends within 3 s of the first touch in both.
3. **The third exploring run in one process:** not run here (`sim/tests/test_console_explore.py` is the other agent's); the pre-push gate runs
   it. Seen in the gate: see the PR.

### With no range sensor (the real rover's burned, #123): the baseline on main

The twin has `--range-model none` (the firmware's 999 for ever; the same name as the other agent's tie-break) and the named run `lab_norange`
(the rehearsal above with the sonar's faults replaced by no sensor). The lab world's walls are plain white for these runs (the real room's; the
eight sonar runs above had a faint plaster speckle on them), with the pale carpet, the skirting board, the brown box, the thin dark legs, the
checker board and the black tripod as before. Eight seeds on main as it is (no camera route yet): **every run ends 8 s after it starts with
"explored: no frontier left (0 frontiers, 0 unreachable)", 0 legs, 0 m driven, a map of one station and no known cell (coverage 0 %).** There is
no crawl at the creep: with no reading the mapper draws nothing, so there is no free cell and no frontier, and the explorer reports success.
This is the baseline the camera-range work starts from; note that the end reason ("explored") is wrong for a rover that saw nothing: it should
say that it has no way to see.

### Findings, ranked by what they would cost the real run

0. **With no range sensor the explorer ends at once and calls it "explored" (product, expected; found in the eight `lab_norange` runs).**
   Nothing is driven; the cost is the whole run until a camera route exists.

1. **The filter's heading is worse than the gyro alone (product, partly sensitive to the rig).** The simulated gyro integrates to within 3 degrees
   of the truth over a run (270 s), but the filter ends 9 to 58 degrees off (five of eight runs over 30; 14 to 61 at the worst moment), the pose 0.14 to 1.5 m off, and the
   explorer steers well to a wrong heading (control error 1 to 3 degrees, filter error 10 to 30): maps are warped (seed 5's picture) and the
   coverage of the reachable floor is 72 to 77 % in the three runs that end with the largest error or the gains at the floor (5, 6, 7). The gyro is refused on only 2 % of the frames (the starts of
   pivots); the rest of the error comes from the camera's turn measurements being let in at their sigma: over seed 1 the floor turn summed to
   -518 degrees and the far-field turn to -481 for a true -443 (gyro -449), and the sum of their absolute values is 4.7 times the gyro's. The
   statistics of these measurements in the twin are about those of the real recordings (x-a: floor +27 %, far -14 %; x-leg1: floor -38 %, far
   +69 % of the gyro's signed sum; the absolute sums 2.4 and 4.5 times), so the *magnitude* is not obviously a fault of the rig. Corroboration on
   real data: `floor-04-pivots` (another day, twenty pivots) replayed with the shipped settings ends with the filter's heading 91 degrees from the
   gyro's integral; x-a and x-leg1 (short) 3.6 and 0.5. Not isolated: which measurement carries the error, and whether the twin's head timing (pan
   lag 0) biases the camera's turn. A cheap discriminating run: the same recordings with the floor turn and the far turn given a larger sigma.
   **Cost: the map and every leg after a few minutes; the run still finishes.**
2. **The wheel gains run to the edges of their band (product; the rehearsal's floor is kinder than the real one, so it is a floor under the
   real problem).** In every run a gain reaches 0.079 / 0.070 (the band's floor) or 0.167 / 0.147 (its ceiling); runs 6 and 7 end at the floor.
   That is the signature of #114's collapse, now bounded by the band rather than going to zero. With the gains at the floor the motor model
   under-predicts the speed by about 40 % (0.105 against 0.178 m/s on the 2 m leg), so a poor camera has the filter's speed too low and pose error grows.
3. **A moving rover can be called LOST on a poor floor (product; found in the C++ plant, not in MuJoCo).** In the 150 s open-room case of
   `test_rehearsal_real` the position sigma passes 1 m on a leg (frames with 3 to 30 inliers refused as a speed witness, the far field missing for a
   frame) and the filter says POSE LOST at 99 s with the rover truly moving at 0.15 m/s, which ends the explorer's run ("the pose is lost"). In the
   eight MuJoCo runs it did not happen (their floor is better than the real one). A known-fault check in the test marks it (it fails when it
   is fixed, so that the mark gets removed).
4. **Range stops far from anything (fidelity of the sonar model, and a cost in time).** Of the 62 range stops in the eight runs, 4 were at a true
   distance over 1.5 m (a jump to a near reading that was not there): legs given up and frontiers marked; the others were at 9 to 150 cm. The
   explorer recovered every time (all runs finished). This is the sonar fault model doing what it was built to do.
5. **Brief false STUCK flags (product, no cost so far).** 5 to 19 rows a run (0.5 to 1.9 s) with the true speed over 0.03 m/s; none reached
   the explorer. The false STUCK of 2026-12-07 (the filter standing still while the rover moved, the leg given up) did not occur in any run.

What works: no contact in eight runs (closest approach 9 mm, once; the others 37 mm and more); no explorer STUCK; no run lost, none timed out; the IMU witness in closed loop
(the push in the C++ test, 1.2 s) and the camera rule (0.8 s) end a push at an unseen panel; the control follows the filter within 1 to 5 degrees;
the real profile's floor scale and wheel prior do not stop the legs.

## 5. Tests

* `pi/slam/test_rehearsal_real.cpp` (in `make pi-test`, simulated time, about 25 s): the real profile's constants (floor scale 1.35, witness on);
  the refusal rules of the switch (nine cases); an open room on a poor floor for 150 s (a moving rover is not called STUCK for more than 3 frames,
  the heading stays within 25 degrees, legs are done); a **known fault** check for finding 3; a soft panel with a camera that shows the standstill
  and with a floor that shows nothing (the forward drive ends within 3 s, at most five touches in the 20 s after).
* `sim/tests/test_imu_vibration.py`: rest is exactly 0; the motors held and a stall read 0.002 once the strain is over; creep, cruise and pivot
  levels and that they are never quiet; axis shares; the dependence on the true speed; repeatability by seed.
* `sim/tests/test_sim_sensors.py`: the 48-byte records, and the binary's refusal of the rehearsal switch without a file, with the twin profile and
  with a real IMU.
* `sim/tests/test_worlds.py`: the two lab worlds are listed.

## 6. How to run

```
make slam-rehearse REHEARSE_SEED=3                          # one 420 s run in real time, results in build/rehearse-out/seed3/
make slam-rehearse REHEARSE_RUN=lab_panel REHEARSE_SECONDS=150
make slam-rehearse REHEARSE_RUN=lab_norange                 # no range sensor, on the camera alone (the sonar's faults are off)
build/test/test_rehearsal_real --table                      # the closed-loop host test's numbers; REHEARSAL_LOG=1 prints the explorer's log
```

`result.json` of a run has a `rehearsal` part: pose error end and worst, false and missed STUCKs, each leg's heading error against its wanted
heading, the pivots, the back-offs with their reasons and (for a range stop) the true distance, contacts with what, how fast and for how long, and
the filter's gains. Run one or two at a time under `nice`, never while a gate runs.
