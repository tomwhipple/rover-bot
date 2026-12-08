# The filter's heading follows the gyro (rover-bot#42, 2026-12-08)

Finding 1 of `docs/2026-12-07-lab-rehearsal.md`: the filter's heading was worse than its own gyro (9 to 58 degrees off in the lab rehearsals against a gyro
good to a few degrees; 91 degrees from the gyro's integral on `floor-04-pivots`). This note isolates the cause, says what was changed and shows the
numbers before and after. "Before" is main at 5b9ef32 (after #120, floor scale 2.1); "after" is this branch. The before replays are the same code with
`OdomConfig::gyro_first = false` (`slam-replay --odom-param gyro_first=0`), which is the old filter to the digit; the before twin runs are a build of main.

## 1. Which measurement carried the error: none of them

The measurement that carried the error is **the gyro's own update, through the way the heading was integrated**, not a camera turn, not the motor model's
turn through the wheel gains and not the bias state.

The heading was the integral of the filter's turning rate `w` (`integrate_pose`: `dth = 0.5 (w_prev + w) dt`), and `w` is a blend: after the gyro's update
the posterior `w` keeps its share of the prediction (the motor model's turn, whose uncertainty is a process noise of 0.6 rad/s per root second, 5 mrad on a
frame's turn, against the gyro's 2.2 mrad at a 100 mrad frame, the 2 % scale term). A measurement of the turn never reaches back into the heading
(`update()` zeroes the pose rows of the gain: the pose is dead-reckoned), so what the blend lost on each frame is lost for good: about
`(1 - K)` of the difference between the model's turn and the gyro's, every frame the rover turns. The model's turn is not the body's (the lag, the
gains learned on straights, a pivot at another scale), so the loss has a sign and sums: +18 % of the turn on `floor-03`, 20 degrees in 3 s of fast pivots in
`tape-leg4`, 11 degrees on its 5 s clip, and in the twin's rehearsals 3 to 68 degrees.

The isolation, on the real recordings, the filter as it was (`gyro_first=0`), the sum over the frames the gyro delivered of
(filter's heading step - gyro's turn), degrees (`build/iso/isolate.sh`, not committed):

| recording (gyro frames / without) | as it was | floor turn out (sigma enlarged x1000) | far turn out | both camera turns out | bias frozen at 0 (`q_bias`=0) | gyro's scale term 20 -> 0.5 % | both turns out and scale 0.5 % |
|---|---|---|---|---|---|---|---|
| floor-03 (2078 / 23) | +20.7 | +26.6 | +18.7 | +26.0 | +20.6 | +19.4 | +30.2 |
| floor-04-pivots (874 / 252) | -28.1 | -33.3 | -34.5 | -38.9 | -28.1 | -27.9 | -38.5 |
| floor-06-wander50 (1748 / 353) | +2.2 | +2.7 | -1.2 | -1.3 | +2.2 | +1.8 | -1.3 |
| x-leg1 (356 / 2) | -1.5 | -1.8 | +1.2 | +0.1 | -1.6 | +0.4 | +1.0 |
| x-a (470 / 2) | +0.9 | -1.8 | -3.8 | -6.3 | +0.7 | +0.5 | -4.5 |
| tape-leg4 (279 / 6) | +20.6 | +21.7 | +25.7 | +27.2 | +20.6 | +22.1 | +28.6 |
| tape-leg1 (238 / 1) | -7.1 | -7.5 | -8.0 | -9.3 | -7.1 | -7.7 | -10.3 |

* **Taking the camera's turns out makes it a little worse, not better** (the camera's noise helps hide the model's loss, it does not cause it).
  So the sums of the camera's absolute turns (2.4 to 4.7 times the gyro's, the finding's worry) are noise that averages out and is let in at a sigma
  that costs little: it is not what drags the heading.
* **The bias state is not it**: with the bias frozen at zero every number is the same to 0.2 degrees. On the real recordings it stays within about +-0.03 deg/s
  (the gyro's median reading at rest, taken on frames with no motion, is 0.000). A moving camera *could* move it (the gyro update's w and bias terms are coupled through the covariance, and every
  camera update that moves `w` moves the bias with it) and in the twin it wanders 0.06 deg/s; it is made safe below, but it does not explain the real numbers.
* **A tighter gyro does not fix it** (the scale term at 0.5 %): the loss is the prediction's share, not the gyro's noise.
* **Scale, outliers, timing**: the gyro is refused on 1 to 3 % of the frames (the first frames of a pivot, where the model leads); the heading was already
  blended at its weight on the other 97 %, so refusal is not the main loss. Camera timing against the gyro was *not* tested here (not established; the
  summary's "gyro vs camera" slope on floor-04 is 0.996 with a correlation of 0.996, which says nothing about a few-millisecond offset). The camera's floor turn reads 0.2 to 2.5 times the gyro's signed sum on these recordings (it is a noisy measurement);
  that it was not the cause is shown by the table.
* **`floor-04-pivots`' 91 degrees** (the finding) is mostly **not** the filter's blend: the gyro was absent on 252 of its 1126 frames (twelve dropouts of up
  to 6.5 s while the motors ran: `docs/2026-12-06-explorer-twin-fidelity.md`), during which the filter turned -218 degrees (the far field read -99 on the
  frames of those stretches that had one), and the gyro's integral has nothing there. On the frames the gyro delivered the filter was 28 degrees off its
  integral; now 0.2.

## 2. The mechanism

`OdomConfig::gyro_first` (default true), in `pi/slam/odometry.hpp`:

1. **The gyro carries the heading on every frame it delivers** (`gyro_valid`, not still): `heading += gyro_turn - bias * dt`, exactly, whatever the motor
   model or the camera say and whether or not the gyro passed its chi-square gate. The gyro's own noise (the 0.2 mrad and the 2 % scale term) is added to
   the heading's variance; its covariance with the bias is kept. The body's turning rate `w` is still fused as before, from the gyro (gated), the camera and
   the model: it is the speed of the turn the position integrates its arc with, the speed coupling to it, and the carry through a gap.
2. **The camera's turns are checked against the gyro's and reported** (`OdomOut::far_dev_rad`, `floor_dev_rad`, with `*_dev_valid`; worst a frame on the
   fast-pivots clip 0.8 degrees): on the gyro frames the far-field and floor turns are compared with the gyro's turn and counted as heard (used) when within
   the gate and refused when not; they still enter `w` (`gyro_first_fuse`, default true) but never the heading nor the bias. With `gyro_first_fuse = false`
   they are only checked; the taped legs' distances then move by 20 to 30 mm either way (the speed's coupling to w: -19/+41 mm on legs 2 and 6), which is the noise of
   the measurement, not a gain, so the default keeps the distances to the digit (it also kept the gap behaviour in the C++ plant).
3. **The bias is learned only at rest**: a frame the filter holds still (`still_`: the front end's "no motion" flag or the rest lock, with the wheels not
   driven) measures it directly (`rest_bias_update`: the gyro's whole turn over the frame is the bias, noise the gyro's 0.2 mrad; before it was learned
   through `w` pinned at 0.01 rad/s, three times looser). In motion every update's bias gain is zeroed (a consider update): the camera and the model cannot move
   it. The rest witness of #118 (`imu_witness.hpp`) is not used for this: it says "the wheels are driven and nothing moves", which is not rest. Bias is not
   learned while STUCK either (the wheels are driven).
4. **Where the gyro does not deliver** (a dropout, a restart, the hub's reset), nothing changed: the camera, the model and the rest of the filter carry
   the heading as before.

Why this one and not a sigma schedule or gating: the loss is in the integration, not in a weight. Enlarging the camera's sigmas does nothing (table), and
a gyro sigma small enough to take the whole turn is the same as taking it, but with a noise term that has to be tuned against the model's lag. Taking the
gyro's turn as the heading's step makes the heading exactly the gyro's integral (less the bias) and costs nothing where the gyro is absent.

Also in this change: `slam-replay --odom-param K=V` (the filter's heading-relevant settings, `gyro_first`, `gyro_first_fuse`, the sigmas) for the
isolation, `OdometryFilter` unchanged in its state size, the twin profile unchanged in its constants (the rule applies to both).

**The range** (the coordinator's addition): the STUCK check never counted an unchanging range as evidence of rest. `update_flags` starts from
`sonar_still = true` and a *changing* range in the window (a jump of 2 to 8 cm between two frames) only vetoes STUCK (and the IMU witness's quiet count): STUCK
needs the camera's no-motion flag or good still fits, or the IMU witness. The sonar update has its own 0.2 to 3.5 m window. So 999 cm for ever (no echo) could
not make a STUCK; but a reading outside the window could still veto (a jump from 3 m to 999 is "other object", over 8 cm: no veto, but a step of 2 to 8 cm
between two out-of-window readings would). It is now excluded explicitly: only a reading inside the window (both ends) can testify. Test:
`test_a_no_echo_range_is_no_evidence_of_rest` (the wheels driven for 8 s, the camera blind, range none / 999 cm / 1 m unchanging: no STUCK; and a still
camera with 999 cm throughout: STUCK). The explorer's own moving rule and the camera-range work are not touched.

## 3. Before and after

### Real recordings (`slam-replay`, shipped settings), degrees

"On gyro frames" is the sum of (filter's heading step - gyro's turn) over the frames the gyro delivered (the table's "difference"), "worst" is the largest
running value; "gap" is the filter's own turn on the frames without gyro (unchanged by the rule; the far field's sum over the same frames, where it had one, in brackets).

| recording | gyro frames / without | gyro's integral | before: filter total | before: on gyro frames (worst) | after: filter total | after: on gyro frames (worst) | gap, filter (far) |
|---|---|---|---|---|---|---|---|
| floor-02 | 1349 / 2 | -5.1 | -4.5 | +0.7 (2.1) | -6.0 | -0.9 (1.0) | 0 |
| floor-03 | 2078 / 23 | +109.2 | +140.5 | +20.7 (20.7) | +121.5 | +1.7 (1.8) | +10.6 (+11.1) |
| floor-04-pivots | 874 / 252 | +10.2 | -236.1 | -28.1 (28.1) | -207.9 | +0.2 (0.2) | -218 (-99) |
| floor-05-straight | 809 / 242 | -3.7 | +10.5 | -0.3 (0.3) | +11.2 | +0.4 (0.5) | +14.4 (+15.3) |
| floor-06-wander50 | 1748 / 353 | -28.8 | -126.4 | +2.2 (2.8) | -128.4 | +0.3 (0.3) | -99.8 (-78.3) |
| x-leg1 | 356 / 2 | -56.6 | -58.1 | -1.5 (1.5) | -56.3 | +0.3 (0.3) | 0 |
| x-a | 470 / 2 | +61.1 | +62.0 | +0.9 (1.5) | +61.4 | +0.3 (0.3) | 0 |
| tape-leg1 | 238 / 1 | -40.0 | -47.1 | -7.1 (7.1) | -40.0 | -0.0 (0.0) | 0 |
| tape-leg2 | 252 / 2 | -5.9 | -4.7 | +1.2 (1.3) | -6.0 | -0.0 (0.0) | 0 |
| tape-leg3 | 252 / 2 | -10.8 | -10.9 | -0.1 (0.2) | -11.0 | -0.2 (0.2) | 0 |
| tape-leg4 | 279 / 6 | +56.9 | +53.1 | +20.6 (20.6) | +32.6 | +0.1 (0.1) | -24.4 (-11.0) |
| tape-leg5 | 252 / 2 | +3.9 | +4.8 | +0.9 (0.9) | +3.9 | -0.0 (0.1) | 0 |
| tape-leg6 | 283 / 1 | +3.8 | +4.3 | +0.5 (1.5) | +3.8 | -0.0 (0.0) | 0 |
| tape-leg7 | 252 / 2 | +1.1 | +1.8 | +0.7 (0.7) | +0.8 | -0.3 (0.3) | 0 |
| starts-fwd-rev-01 | 1489 / 11 | +9.8 | +10.7 | +1.0 (1.3) | +10.5 | +0.8 (0.8) | -0.0 |

The taped legs end within a few degrees of their start heading by the gyro (legs 2, 3, 5, 6, 7: -6.0, -11.0, +3.9, +3.8, +0.8) as before; the heading of
leg 1 (the open-loop 46 degree turn) now reads -40.0 as the gyro does (-47.1 before). Distances of the taped legs (the end x of the full replay, tape
368 / 356 / 432 / 800 / 343 mm for legs 2, 3, 5, 6, 7): 330 / 353 / 378 / 813 / 348 before **and after, to the millimetre** (the default `gyro_first_fuse`).

### The twin, the real filter profile, eight rehearsal seeds (`explore_run.py lab_rehearsal`, 420 s limit, two runs at a time under nice)

The before runs are a build of main (5b9ef32) with the same twin; the runs are real time and the simulation is not bit-repeatable (the explorer's different legs
change the later floor), so single seeds move by more than the table's last digit says. End = at the end of the run; worst = the largest in the run. Heading
error is the filter's against the truth's.

| seed | sim s before / after | coverage before / after | pose error end (m) before / after | pose error worst (m) before / after | heading end (deg) before / after | heading worst (deg) before / after | legs: heading error mean (deg) before / after |
|---|---|---|---|---|---|---|---|
| 1 | 301 / 276 | 99.5 / 94.0 % | 1.01 / 0.74 | 1.50 / 0.87 | -50.3 / +0.2 | 50.9 / 5.3 | 22.7 / 1.4 |
| 2 | 358 / 304 | 98.3 / 98.9 % | 0.51 / 1.06 | 1.44 / 1.06 | -27.2 / -7.9 | 38.6 / 13.0 | 22.2 / 5.5 |
| 3 | 328 / 372 | 94.5 / 93.7 % | 0.30 / 0.53 | 1.21 / 0.87 | -2.8 / -5.7 | 14.2 / 9.2 | 4.4 / 3.3 |
| 4 | 326 / 420 (limit) | 87.7 / 96.0 % | 1.26 / 1.47 | 1.93 / 1.59 | -68.1 / -1.2 | 76.8 / 8.0 | 43.0 / 1.4 |
| 5 | 406 / 279 | 89.8 / 98.7 % | 0.48 / 0.81 | 1.50 / 0.96 | -34.3 / -2.4 | 34.3 / 8.5 | 11.6 / 1.9 |
| 6 | 266 / 239 | 95.8 / 98.8 % | 0.79 / 0.86 | 1.51 / 1.07 | -36.1 / -0.6 | 40.9 / 6.5 | 20.4 / 1.2 |
| 7 | 278 / 296 | 96.6 / 99.1 % | 1.56 / 0.77 | 1.69 / 0.93 | -56.1 / -10.9 | 56.5 / 19.1 | 32.3 / 8.5 |
| 8 | 321 / 282 | 94.7 / 98.3 % | 1.63 / 0.52 | 1.68 / 0.57 | -51.5 / +0.6 | 56.3 / 6.4 | 25.8 / 1.3 |
| mean | 323 / 308 | 94.6 / 97.2 % | 0.94 / 0.84 | 1.55 / 0.99 | 41 / 3.7 (abs) | 46 / 9.7 | 22.8 / 3.1 |

The heading error falls from 3 to 68 degrees at the end to 0.2 to 11, the worst moment from 14 to 77 to 5 to 19. Coverage rises in six of eight runs (mean 94.6 to 97.2 %).
The pose error at the end is no smaller (0.94 to 0.84 m, four runs worse, four better); its worst moment is (1.55 to 0.99 m). The pose error is not a heading
error any more (section 4). What remains of the heading error (seeds 2, 3 and 7: 6 to 11 degrees at the end) is the twin's gyro, not the filter: replaying the seed 1 run
with its own IMU events, the raw gyro integral is 15 degrees from the truth over the run (11 of them at rest: the twin's bias drifts 0.03 deg/s),
and the filter's heading 5 (the bias learned at rest, a few degrees from the gyro's motion noise and vibration: moving +3, rest +2).

### The camera alone (no range sensor: `lab_norange --range-sensor none`, main at d93c60b, 420 s limit; seeds 1, 3, 5)

The real rover runs with no range for the foreseeable future, so these matter most. Before = main, after = this branch, one run each (real time, noisy).

| seed | coverage before / after | pose error end / worst (m) before | pose error end / worst (m) after | heading end / worst (deg) before | heading end / worst (deg) after | legs: heading error mean (deg) before / after | legs done before / after | explorer LOST stops before / after |
|---|---|---|---|---|---|---|---|---|
| 1 | 39.0 / 54.4 % | 1.00 / 1.32 | 0.51 / 0.55 | -25.1 / 28.6 | +1.6 / 7.5 | 7.5 / 2.0 | 9 / 12 | 0 / 11 |
| 3 | 50.2 / 47.0 % | 0.74 / 0.95 | 0.64 / 0.74 | -36.1 / 36.2 | -5.0 / 9.4 | 18.9 / 1.8 | 19 / 13 | 3 / 0 |
| 5 | 50.9 / 39.3 % | 1.12 / 1.13 | 0.76 / 0.83 | -41.5 / 43.6 | +1.5 / 6.9 | 17.2 / 1.4 | 12 / 15 | 12 / 14 |

On the camera alone the heading error goes from 25 to 42 degrees at the end to 1.5 to 5, and the pose error at the end falls in all three (0.74 to 1.12 m to 0.51 to 0.76 m). The
coverage does not follow (the three runs all reach the 420 s limit or nearly, and the explorer's own pace with no range decides it: 39 to 54 %, 50 to 47 %, 51 to 39 %): not
a result of the filter. The explorer's LOST stops are as many as before (finding 3 is unchanged: the position's sd, not the heading's).

`doorway_east --range-sensor none` (the camera-range agent's case, seed 1): ends "the pose is lost" before (79 s) and after (48 s). In that run the twin's trace says the gyro is
absent for the whole run (`gyro 0, gyro_away 1.00`): the rule has nothing to act on and the filter is the old one, so this change cannot have changed how the pose's sd grows
there (it does not change the position's covariance when the gyro is missing; with the gyro it adds the gyro's noise to the heading's variance only). It is a run without gyro:
what loses the pose there is not this fix's to say.

### Without the gyro, and with gaps

* **No gyro** (the recording replayed with the gyro never accepted, `real-fast-pivots`, and the twin's C++ plant): the heading is what it was before, to 0.5 degrees
  (test). The rule has nothing to act on.
* **Gaps, real**: `floor-04`, `-06`, `-05`, `tape-leg4` above: the gap rows (filter's own turn over the stretches without gyro) are the same before and after to a
  few degrees (-218 / -218 on floor-04, the model's turning rate carries them; the far field read -99 on the frames that had one).
* **Gaps, the twin's `--gyro-gaps worst`** (38 % of the frames without gyro, seed 2, one run each): heading error at the end **-175 degrees before, -16 after**
  (worst 175 / 23, legs 110 / 13 degrees mean, pose error 1.53 / 0.31 m): with so many gyro frames missing the old filter's loss on the rest was fatal; now the
  frames that have the gyro carry it. The new-bus gaps of the eight seeds above (26 to 40 frames of 5700) are in the table.
* **Gaps, the C++ plant** (`test_rehearsal_real`: the gyro away 1.5 s of every 8 on the poor floor): mean heading error 6.7 / 6.9 degrees after / before (worst 10.4 / 11.7).

## 4. What dominates the pose error now

`build/iso/poserr.py` over the eight runs after the fix: the end error of (a) the run, (b) the filter's steps along the **true** heading, (c) the filter's
heading with every step scaled by the run's true / filter path length, (d) both:

| seed | filter path / true (m) | as run | true heading | scaled steps | both |
|---|---|---|---|---|---|
| 1 | 11.6 / 9.6 | 0.74 | 0.72 | 0.82 | 0.80 |
| 2 | 14.0 / 9.3 | 1.06 | 1.33 | 0.20 | 0.34 |
| 3 | 13.6 / 10.4 | 0.53 | 0.69 | 0.39 | 0.55 |
| 4 | 13.1 / 11.6 | 1.47 | 1.52 | 1.34 | 1.38 |
| 5 | 12.3 / 6.7 | 0.81 | 0.82 | 0.45 | 0.48 |
| 6 | 10.4 / 6.6 | 0.86 | 0.80 | 0.18 | 0.15 |
| 7 | 13.2 / 9.2 | 0.77 | 0.73 | 0.20 | 0.21 |
| 8 | 11.0 / 9.1 | 0.52 | 0.53 | 0.22 | 0.25 |

An oracle heading changes nothing (the heading is the gyro's now); an oracle **scale** takes the end error to 0.15 to 0.55 m in six of eight (the filter's path is
1.2 to 1.9 times the true one: it over-reads the distance in these runs, which have the shipped floor scale of 2.1 on a twin floor that reads the true metres
and a wheel-gain prior of the real carpet). So the next job is the **forward distance**: the floor scale (2.1 on the real rover, fitted to taped drives; the twin
reads true, so the rehearsal's fit is not the real one: the 1.35 / 0.65 floor of the C++ plant is the same story) and the wheel gains' band, then the speed's
share of each. Seeds 1 and 4 are not scale errors (0.8 and 1.3 m with either oracle; seed 4 ran to the limit and lost the pose a number of times).
Back-of-envelope on the real rover: a heading error of 3 degrees over a 2 m leg is 10 cm; the real distance error on the taped legs is 20 to 110 mm per
leg at a drive of 350 to 800 mm.

## 5. Findings 2 and 3 of the rehearsal note

* **Finding 2 (the wheel gains at the edges of their band)**: **not shared, unchanged.** The gains still end at or reach the band's floor (0.079 / 0.070) or ceiling
  (0.167 / 0.147) in every run after the change as before (the lowest left/right gain of a run is 0.079 / 0.070 in seeds 1, 4, 6 and 0.14 to 0.16 / 0.09 to 0.15 in the others; the highest is the ceiling in all). They are learned from the floor fit's forward
  speed on straight drives; the heading never enters. Left.
* **Finding 3 (a moving rover called POSE LOST on a poor floor)**: **not shared, unchanged.** In `test_rehearsal_real`'s 150 s open room the position sigma passes
  1 m (y 1.001 at 56 s with the heading's sigma 0.019 rad: the speed's variance integrating into the position, not the heading) and the pose is called LOST at 56 s
  (99 s before: the path is a different one). The known-fault check stays, with the mark. In the eight rehearsal runs the explorer's LOST stops are 5 to 18 a run, as before.

## 6. Tests

* `test_odometry` (`pi/slam/test_odometry.cpp`): `test_a_pivot_from_rest_is_not_ahead_of_the_gyro` has a third case, the gyro-first rule on with no `w_step_rel`
  (the heading is the gyro's from the first frame: worst 0.0004 rad, the old filter's fault 0.06 rad and more); its two older cases now set `gyro_first = false`,
  because they pin the fault of the old filter and the cure that fitted it (they are the "before" of this change). `test_a_no_echo_range_is_no_evidence_of_rest`.
* `test_odometry_real` (`pi/slam/test_odometry_real.cpp`): `real-fast-pivots` (new, 4.4 to 9.6 s of `tape-leg4`, 78 frames, 1.3 MB: pivots up to 100 degrees a second,
  the far field lost in the blur, a gyro gap): the heading follows the gyro's integral within 1.5 degrees (0.02), the filter before the rule is 11 degrees off; with no gyro the
  heading is what it was before (0.5 degrees).
* `test_rehearsal_real`: the open room's heading error within 3 degrees (was 25; now 1.6 worst, 2.5 / 4.7 before); the gap case; the panel case moved to
  0.85 m (the first leg) because with the heading right the explorer's later legs are not where they were and the 2.2 m panel was not reached before the pose was lost
  (touch to end of forward drive 1.2 s and 1.9 s as before); the floor-scale check says 2.1 (it was stale on main since #120).
* The twin data's existing replays, the explorers, the mapper tests and `slam-cv-test` pass.

## 7. Not established

* Which of the gap carry (the model's turn against the far field's) is right: on floor-04 the filter turns -218 degrees in the gyro's dropouts where the far field read -99;
  neither is known. The rule left it as it was. The twin's seeds with the new bus's rare gaps do not test it; `--gyro-gaps worst` does, once.
* The camera's timing against the gyro: not measured.
* The 15 recordings are the data the filter was tuned on (floor-04, -05, tape legs) or near it; the fix needs no tuning, but the 91 degrees of `floor-04` was
  the gyro's absence as much as the blend.
* Eight real-time twin runs a side: the pose error at the end is noisy by 0.3 m between repeats (a different leg changes the floor); the heading error is not.
* The rehearsal floor over-reads the speed (the twin's floor with the real scale of 2.1), so section 4's oracle scale is that floor's, not the real one's.
