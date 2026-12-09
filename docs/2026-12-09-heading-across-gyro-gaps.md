# The heading across the IMU hub's restarts (2026-12-09)

Part of #42. Four camera-only Explores on the real rover (`~/rover-data/recordings/20261209-204602`, `-204920`, `-205533`, `-205925`; about 13 min,
18.7 m of estimated path) ended at (2.48, -1.32) m, 2.8 m at 28 degrees right of a rough tape truth of about 2.1 m dead ahead. This note says what the
gyro gaps did to the heading, what was changed, and what is left. Nothing here touched the rover; every number is a replay (`slam-replay`) or a
unit/replay test.

## The cause, in short

When the hub restarts (the gyro is away for 0.27 to 0.33 s, four or five frames at 15 fps) inside a pivot, the filter has no gyro for those frames and
carried the heading by the motor model's turning rate. The model's pivot rate is the pivot's rate at full speed; it does not follow a pivot that
starts or stops inside the gap, and over the 16 gyro gaps of the four runs it turned 31.6 degrees more than the camera's far field saw (23.9 in run 2,
7.7 in run 4; runs 1 and 3 had only still gaps). That is the order of the 28 degrees of end-pose heading error. The camera's far-field turn was available
on 70 of the 73 gap frames and was not used for the heading (it only updated the model's rate, gated); it now carries the heading through a gap. After the
change the same replays end at 2.66 m at 19 degrees right (the rough truth is 0.97 m away, was 1.21 m): the gaps explain about 6 of the 25 degrees at
most, with the rest not accounted for (below). The wheel gains at the ceiling and the forward over-read are not caused by the gaps.

## 1. Per gap (all 17 events; 16 are gyro gaps)

The 17 events are the reader's restart records: 16 cause 2 (the hub restarted itself) and one cause 3 (the reader re-sent a Set Feature at +172.7 s in run 4,
not a restart; the gyro did not go away for it). "Filter" is the filter's heading change over the gap frames, before the change (replay of the shipped
code at origin/main 6a37e37); "far" is the camera's far-field turn summed over the same frames less the head's (the frames on which it was valid; its
count of how many is given); "bridged" is the mean of the gyro's rate over the three good frames before and after the gap times the gap's length (a
linear interpolation, which is wrong when the pivot starts or stops inside the gap: the rates before and after are in the last column). "After" is
the filter with the change.

| run | at s | frames | pivot (rates before / after, deg/s) | filter before | far (frames with it) | bridged | filter after |
|---|---|---|---|---|---|---|---|
| 1 | 106.3 | 4 | still (-4.9 / -2.3) | -0.20 | -0.24 (4) | -0.96 | -0.22 |
| 1 | 107.6 | 4 | still (-3.1 / 0.5) | 0.59 | 0.62 (4) | -0.36 | 0.58 |
| 1 | 123.4 | 5 | still (-2.2 / 0.0) | -0.42 | -0.41 (5) | -0.36 | -0.38 |
| 2 | 53.4 | 5 | pivot ends (-100.5 / -1.3) | -34.65 | -14.12 (2) | -16.96 | -33.92 |
| 2 | 80.0 | 5 | still (2.8 / 0.1) | 1.73 | 1.44 (5) | 0.49 | 1.35 |
| 2 | 136.0 | 5 | still (2.2 / -0.3) | 1.16 | 1.07 (5) | 0.32 | 1.01 |
| 2 | 139.6 | 5 | still (-6.9 / 0.0) | -0.81 | -0.93 (5) | -1.15 | -0.87 |
| 2 | 221.0 | 4 | pivot ends (-74.4 / 0.0) | -16.60 | -14.28 (4) | -9.92 | -13.42 |
| 2 | 229.5 | 4 | pivot ends (-60.1 / -0.1) | -15.64 | -14.29 (4) | -8.02 | -13.43 |
| 2 | 301.7 | 4 | still (2.8 / 0.0) | 0.09 | 0.29 (4) | 0.37 | 0.27 |
| 3 | 100.1 | 5 | still (3.3 / 0.0) | 0.23 | 0.22 (5) | 0.56 | 0.21 |
| 4 | 73.5 | 5 | pivot ends (-77.1 / 0.1) | -18.59 | -16.75 (5) | -12.83 | -15.75 |
| 4 | 108.9 | 5 | pivot ends (-72.2 / 0.0) | -17.24 | -13.84 (5) | -12.03 | -13.01 |
| 4 | 160.0 | 4 | pivot ends (-61.7 / -1.0) | -16.33 | -15.32 (4) | -8.36 | -14.40 |
| 4 | 176.4 | 4 | still (2.3 / 0.6) | 0.36 | 0.26 (4) | 0.38 | 0.25 |
| 4 | 187.9 | 5 | pivot ends (-69.0 / 0.0) | -7.09 | -5.58 (5) | -11.50 | -5.24 |

("At s" counts from the first frame of the run's front-end CSV. The replayed run's own filter starts at the identity, so the run poses below are per run.)

What the table shows:

- Every gap is 4 or 5 frames (0.27 to 0.33 s). The seven big ones (turns of 5 to 35 degrees) are all pivots that STOP inside the gap (the rate after the gap
  is 0 to -1 deg/s): the model keeps turning at the pivot's rate (it has the lag of the wheels' speed, but the rover's turn ended with the command), so it
  over-turns by 1 to 4 degrees on the 60 to 77 deg/s pivots (the camera's turn is the reference) and by about 20 on the 100 deg/s one in run 2 (-34.65 against the
  camera's -14.1 over 2 of the 5 frames and the interpolation's -17.0).
- The far field is available on every frame of the gap in 15 of the 16 (run 2's +53.4 s: 2 of 5; the pivot's blur), and it reads **1.03 to 1.10 (mean 1.06)** of
  the gyro's turn on the seven pivots here (window of the gap and 1.2 s either side; the gyro's own turn in those windows is the reference). Its turn is
  scaled by `gap_far_scale` = 0.94 when it carries the heading, and the table's "after" column is with that.
- The "bridged" column is not a witness for the pivot gaps: the rates before and after disagree there (the pivot ended), and the linear mean (-8 to -17) is
  smaller than the camera's by 3 to 5 degrees. Which is nearer the truth is **not established**: the one clean check is the gyro samples after the gap
  (below), which decay from -24 deg/s to 0 within 90 ms at +53.4 s, i.e. the pivot did end in the gap, within the last 50 to 100 ms, so the true turn lies
  between the interpolation and the camera's.
- The sum of "filter before" minus "far" over the gaps is -23.9 degrees in run 2 and -7.7 in run 4: the rover's real heading at the end of those runs
  was that far from what the filter said, in the direction of an extra right turn, before any other error (the camera's scale 1.06 included). After the
  change the sums are -18.2 (run 2; 19.8 of it the +53.4 s gap where the camera saw 2 of 5 frames) and +3.0 (run 4).

Replay of the four runs, composed in order from the identity, against the rough truth (2.1, 0) m:

| | end of run 4, composed (m) | straight line from the start | to (2.1, 0) |
|---|---|---|---|
| as run on the rover (the report; one continuous pose) | (2.48, -1.32) | 2.8 m at 28 deg right | 1.4 m |
| before (this repository at 6a37e37, replayed per run and composed) | (2.47, -1.15) | 2.72 m at 25.0 deg right | 1.21 m |
| after | (2.51, -0.88) | 2.66 m at 19.3 deg right | 0.97 m |

(The composition chains each run's end pose from the identity through the one before; it is not the rover's continuous pose, which the replay of each
run alone cannot reproduce, so the "before" row is 0.2 m from the rover's own.)

Per run, the filter's own end poses (x m, y m, heading deg), before then after: run 1 (0.66, -0.12, 33.3) then the same; run 2 (0.03, -0.20, 90.7) then
(-0.02, -0.18, 96.4); run 3 (-0.47, 0.13, 48.7) then (-0.47, 0.13, 48.6); run 4 (-1.56, 0.21, -39.2) then (-1.58, 0.10, -28.5). The gaps account for
about 6 of the 25 degrees at the end of the composed run, and for 0.24 m of the 1.2 m. The rest is not in the gaps (see "not established").

## 2. Does the restart reset anything the reader trusts?

First ten gyro samples after each of the 7 restarts of run 2 (`build/restarts.py` in this worktree; the samples' yaw axis, deg/s, 10 ms apart):

- Nothing is wrong at the first sample. After a pivot-end gap the first samples are -24.5, -27.9, -23.8, -19.2, -14.2, -12.6, -11.0, -7.1, -3.4,
  -0.6 (+53.4 s: a decaying pivot, the pivot had been -100 before the gap); after the still gaps they are +0.3 to +1.7 then 0 (+80.1 s), -3.9 to -6.0 then
  0 (+136.0 s, where the rate before was a creeping +3 to +4), +0.3 to +0.1 (+301.7 s). No rate offset appears: the samples settle to 0.0 to 0.3 deg/s within 100 ms.
- The accuracy field is 0 in every gyro sample of both recordings checked (30577 and 20425 samples, including the first second after each restart): it is
  not filled by the reader, so it tells nothing.
- The first sample is 125 to 127 ms after the reader noticed (and the gyro was silent for 0.17 to 0.18 s before it noticed): about 0.30 s in all. The
  sample time is 5 to 8 ms before its packet time in the first sample (as every sample), so no timestamp step is evident. The filter's `gyro_covered`
  shows one partial frame per gap (58 % covered); that frame is dropped whole (the gyro measured 0.04 degrees in it: no loss).
- So the reader trusts nothing wrong after a restart; the whole cost is the 0.3 s without a gyro, and what the filter does in it. (Not checked: whether
  the hub's own heading reference, the game rotation vector, steps at a restart; the filter does not use it for the heading.)

## 3. The mechanism

`OdometryFilter::integrate_pose` advances the heading by the gyro's turn when it delivered the frame (job 1, `gyro_first`) and by the filter's turning rate
`w` (the motor model plus the camera's turns) when it did not. In a gap the heading now advances, in order, by:

1. **The camera's far-field turn** (`OdomIn::far_turn_rad` less the head's, times `gap_far_scale` 0.94), when the camera tracks the far field on that frame
   and the turn is under 0.5 rad; its variance is the far-field measurement's own (its sigma, parallax, turn share and the head's noise), added to the heading's;
   the heading's variance rows no longer carry `w` for that frame. `OdomOut::gap_source` is 1.
2. **The gyro's last rate, held** (`gap_rate_hold_s`; never faster than the model), where the camera has no turn. Off by default: see below. `gap_source` 2.
3. **The motor model**, as before. `gap_source` 3.

The rule applies only for gaps of up to `gap_max_s` = 0.5 s after the gyro last delivered (the hub's restarts are 0.27 to 0.33 s: all 17 of 2026-12-09): a longer
dropout, and a rover with no gyro at all, keep the model exactly as before. The status line and `summary.json` count the gap frames by the witness
(`odom_gap_frames_camera`, `_gyro_rate`, `_model`), the odometry CSV has a new last column `gap_src`, and the replay switch is `--odom-param gap_witness=0|1`
(also `gap_far_scale`, `gap_max_s`, `gap_rate_hold_s`). The explore trace is unchanged.

Why this and not the others:

- The spec's second witness, the gyro's rate bridged when the rates before and after agree, is only knowable after the gap; and in the 16 real gaps the rates
  agree only for the still ones (where nothing needs fixing). Holding the last rate forward (causal) was worse than the model on the twin's rehearsal plant (the
  mean heading error over the gyro-gap case 4.9 degrees with no witness, 6.3 with the camera, 8.0 with the camera plus the held rate) and on the real gap of
  run 2 (+53.4 s) gave -33.9 where the camera's two frames and the interpolation said -14 to -17. It stays as a setting, off.
- The camera over-reads the gyro's turn by 6 % on the real rover; 0.94 takes that out (`gap_far_scale`). The twin's camera is exact: the rehearsal test sets it to 1.
- Using the far field in longer gaps lets its per-frame noise add up (and the twin's 1.5 s gaps came out worse with a 1.0 s window than a 0.5 s one: 8.1 against
  6.3 degrees mean error with the held rate on): 0.5 s keeps the rule to the restart-sized gaps. On floor-04 the window moves the end heading from 135 (1.0 s) to 157 (0.45 s),
  with the truth unknown there.

Tests: `test_odometry.cpp`'s new `test_a_gyro_gap_in_a_pivot_takes_the_best_witness` (a pivot with a 0.33 s gap, the model over-predicting: the camera's witness ends within
1.2 degrees of the body's and under half the model's error; the held rate the same when switched on; no window = the old filter; `gap_source` 1/2/3);
`test_odometry_real.cpp`'s `run_gap` on the new clip `pi/slam/testdata/real-restart-pivot` (217 to 224.5 s of the 20:49 run: the +221.0 s restart in a 74 deg/s pivot; the
camera's -14.3 against -15.6 for the model: the filter turns -13.4 on all four gap frames); `test_rehearsal_real.cpp`'s gap case (1.5 s of every 8; no more than 2
degrees worse in mean error than the filter without the witness: 6.3 against 4.9, and under the bound against the filter before job 1).

## 4. Before and after

Real recordings (end pose of the whole recording; gap_witness off, then on; x, y mm and heading deg):

| recording | before | after |
|---|---|---|
| floor-02 | 136.2, -7.8, -6.0 | same |
| floor-03 | 130.7, -50.1, 122.0 | 130.5, -49.8, 121.7 |
| floor-04-pivots | -51.3, -24.4, 169.8 | -42.8, -39.6, -171.5 |
| floor-05-straight | 92.9, -28.0, 11.5 | 93.5, -25.9, 11.7 |
| floor-06-wander50 | 773.0, -784.1, -127.0 | 776.9, -794.9, -127.0 |
| starts-fwd-rev-01 | 69.1, -13.6, 9.7 | 69.1, -14.2, 10.2 |
| tape-leg4 | 715.8, -47.5, 32.2 | 717.3, -40.0, 34.8 |
| x-a, x-leg1, tape-leg1, 2, 3, 5, 6, 7 | | identical (no gap inside the 0.5 s window while moving) |

The taped legs (docs/2026-12-07-tape-drive.md): distances for legs 2, 3, 5, 6, 7 are unchanged to the digit (342, 359, 379, 824, 350 mm against 368, 356, 432,
800, 343 taped); leg 4 moves 1.5 mm. floor-04's final heading moves by 19 degrees (169.8 to -171.5, i.e. 188.5): its gaps are the old bus's, 0.27 to 0.87 s and two of 6.5 and 6.1 s
(the gyro away for a whole pivot), and neither carry can be checked against anything but the far field there (it read -66 and -6 degrees over the two long gaps).
That table row is **not** shown to be better: floor-04's heading was already carried by the model in its long gaps, which the rule leaves alone; its short gaps
are now the camera's. It is reported, not claimed.

The four Explores, composed: ends 2.72 m at 25 degrees right before, 2.66 m at 19 degrees right after, against the rough truth (2.1, 0): 1.21 m before, 0.97 after.
The gap frames of the four runs by witness: camera 70, gyro rate 0, model 3 (run 2's +53.4 s: three frames the camera had no turn on).

The twin: `test_rehearsal_real` (the real profile in closed loop, the gyro away 1.5 s of every 8, 150 s on carpet): mean heading error 6.3 degrees, worst 9.2,
against 4.9 / 11.2 with no witness and 5.3 / 11.8 before the gyro-first rule: the witness is not an improvement there (the plant's model is exact; the camera is
noisy; 70 % of frames carry a turn), within the bound. The eight rehearsal seeds were not rerun: the twin's gaps (`--gyro-gaps`) are not the real hub's gaps (the
real ones are 0.3 s and stop inside pivots, which the twin does not do), so the seeds would measure the twin's gap model, not this. Run them if a decision depends on them.
The gyro-absent case is unchanged by construction (the rule needs the gyro to have delivered within 0.5 s; `test_odometry_real`'s no-gyro check still passes).

## 5. The forward over-read and the gains at the ceiling (section 7 of docs/2026-12-08-pose-lost-poor-floor.md)

- The four runs end at 2.66 m after the change (2.72 before) for a taped truth of about 2.1: an over-read of 27 % in the straight line from the first pose
  to the last, with the heading about 19 degrees off the truth; the path is not straight, so the over-read of the forward distance cannot be separated from the
  heading's. The runs used floor scale x1.15 (the rover's `meta.txt`: "fitted to taped drives 2026-12-07 (+-0.1; the front end alone reads them at 0.98"). The taped legs in this
  repository read 342, 359, 379, 824, 350 mm for 368, 356, 432, 800, 343: -7, +1, -12, +3, +2 %. Neither is evidence that the scale is wrong by 15 %: **no change to the scale**.
- Gains at the end of each run (left, right): (0.158, 0.104), (0.145, 0.087), (0.167, 0.124), (0.149, 0.100); the band's ceiling is 0.167. The left gain is at or
  near the ceiling in every run, as before, and the right is not: the left wheel's gain is the one the filter keeps raising. The gap change does not touch the gains.
  For the floor session (section 7): one straight, creeping leg and one hand-pushed leg at a known distance would separate the left gain from the floor scale.

## 6. Why the hub restarts under motor load (for the bench)

What the repository knows (`pi/imu/bno08x.hpp`, `docs/2026-12-07-imu-own-bus.md`): the BNO08x answers a read with clock stretching, which the Pi's BCM2835 I2C
controller handles badly; before the IMU's own software bus (12-07) it stopped answering for about 90 ms every 3 to 7 s, and since then only occasionally and
at motor starts. The recording's "cause" is the reader's own code, not the part's: 1 the reader gave up and started over, 2 the hub restarted by itself (the
reader saw the advertisement and "reset complete"), 3 the reader re-sent a Set Feature because a report did not answer (rover-bot#43). The part's own reset
cause (its Product ID response, byte 1; `reset_cause` in `bno08x.hpp`) is 1 power on, 2 internal reset, 3 watchdog, 4 external, 5 other, per the datasheet as the
header quotes it ("[doc]", not read here: no datasheet is on this machine and nothing was downloaded); the sim hub's capture shows "cause 2" there, an internal reset.
That is not the same number as the recording's cause 2.

Do the restarts cluster at motor starts? In the four recordings, 10 of the 17 events fall within 1.0 s after a change of the drive command to a start or a reversal
(counts from the explorer trace's commanded speeds, restart time = when the reader noticed, 0.18 s after the gyro went quiet): runs 1 to 4, 2 of 3, 4 of 7, 1 of 1, 3 of 6
against 19 % of the run time spent within 1 s after such a change. The chance of that many or more at 19 % is
under 0.1 %. All 17 fall in a drive, turn or back-off phase of the explorer, none in a rest, taking or sweep phase. So the restarts follow the motors, not the clock; whether it is inrush
(the pack sags at a start: the 12-07 table had the resets at 12.0 V and the clean runs at 12.2 V or more), the motor wires' noise on the I2C cable, or the board's ground,
is not separated by these data (no current or voltage record in the recordings). For the bench: a scope on the hub's 3.3 V and the SDA at a pivot start;
the pack voltage during a start; and the cable routed away from the motor leads. No hardware work was done.

## 7. Not established

- Which of the camera's -14.3 and the interpolation's -9.9 is the truth for a pivot that stops inside the gap; the camera's scale of 1.06 is measured on the gyro's own windows, not
  inside gaps. Second order for the end pose: the gap carries differ by 1 to 4 degrees each.
- What the other 19 of the 25 degrees at the end of the four runs (composed) are: the gaps explain about 6 (and 0.24 m of the 1.2 m); the rest could be the gyro's bias or scale over 13 minutes
  (the bias is learned at rest, but the gyro was not checked against anything outside the board), the camera-only run's stops, or the rough truth itself (2.1 m dead ahead is a tape on the floor of
  one session). The next check: a heading hold with the board (`tools/board_truth.py`) on a run with restarts.
- A retroactive correction at the end of a gap (interpolating between the rates before and after when they agree) is not built: for the gaps that need it (the pivot ends inside) the
  rates do not agree.
- The gap witness is on the twin's rehearsal plant 1.4 degrees worse in mean heading error (the model there is exact): reported, within its bound.
- The eight rehearsal seeds: not rerun (above).
- Whether restarts are caused by the motor inrush, the cable, or the pack's sag (above).
