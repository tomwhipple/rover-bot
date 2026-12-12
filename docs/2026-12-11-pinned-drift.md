# The pose that wandered 1 m in the doorway corner (2026-12-11, #46 step 3b)

On the afternoon of 2026-12-11 the second roverslam service instance (pid 10107, 14:05:54 on, runs `20261211-210726` to `-212203`) put the doorway
corner's fixed things about 1.2 m from where the first instance put them. The lab record (`~/rover-data/analysis/2026-12-11-home-fix/RECORD.md`, section 3)
settled which instance is wrong (the second, confidence 0.8: its pose ended 0.9 to 1.15 m east of what the corrector's place matches say) and named the
suspect: wheel slip and the push stop, with no home sighting to correct it. This record asks which input carried the pose, from the recordings' own
`odom.csv`, `explore-trace.csv` and `run.txt`, the roverslam log, and a replay of the instance's inputs through the filter.

Numbers are per frame of `odom.csv` (the filter's own log); "map frame" is the explorer's (x south, y east). The independent truth for the pose's error is
the corrector's station matches (monocular, 0.2 to 0.3 m of noise each): the record's table, quoted here, not remeasured. Scripts and tables:
`~/rover-data/analysis/2026-12-11-pinned-drift/` (scripts 01 to 12, replays in `replay/`); no camera picture was opened.

## Summary

1. **The pinned stretches did not carry the pose.** In the instance's 28 commanded drive legs the pose moved 0.008 m in the frames flagged STUCK; the push
   stop (210945, 14:11:19) moved it 0.018 m of path and 0.000 m net from the moment the picture stopped to the end of the back-off; the back-offs that
   measured no movement moved it 0.008 m. Holding the pose in all of them (the three candidates of the issue) would have moved the end pose by 0.05 m.
2. **The legs the pose drove are what the floor fit and the wheel model both say.** Where the floor fit was accepted (81 % of the commanded-drive frames,
   607 of 747) the pose's path over those frames is 3.23 m against the fit's 3.33 m (0.97); the wheel model's integral over all the drive frames is 4.09 m
   against the pose's 4.0. The frames with no accepted fit (gated 62, absent 78) carry 0.86 m of the pose's 4.3 m of drive path (0.13 m of it in
   SLIP-flagged frames, where the model's noise is raised threefold); there the wheel model and the gyro speak alone.
3. **One cause is plain: the pose crept while the rover stood.** With the wheels undriven and no command out (sweeps, settles, choosing) the pose
   travelled 3.5 m of path and 0.22 m net (map frame (-0.13, +0.18)) over the six runs, because the rest lock let go: it asks the model's own state to be
   at rest, the camera lifts that state when the head sweeps, and then the camera's fits keep it lifted. In those frames the gyro's 1.5 to 6 Hz band read
   under 0.004 rad/s (2 810 of the 3 530 unlocked frames, 2.72 m of the path, net (-0.09, +0.16)), which is the level of a body at rest (0.000; rolling
   reads 0.014 or more). The fix in this change holds the body then (section 4); in the replay it moves the end pose 0.12 to 0.21 m west, toward the places the
   matches give.
4. **The rest, 0.7 to 0.9 m, has no witness that disagrees.** Every stretch where the pose moved has the gyro, the wheel model and the floor fit in step, so
   the data here cannot say which is off. What is left in the filter's own numbers: the pivots (section 3) are the largest block of motion no camera
   measurement checks, and the size of the whole drift (about 9 % of 11.9 m of path) is at the top of the 2.5 to 9 % the morning's home fixes showed. Not
   changed.
5. **The filter under-stated its error.** Its position sd (per axis) was 0.14 m after 210726, 0.28 after 210945, 0.35 after 211538 and 0.46 at the end,
   never past the soft limit of 0.5 (UNCERTAIN did not show in this instance); the error at the same points was 0.05 to 0.17, 0.13, 0.85 and 0.92 to
   1.15 m: 2.0 to 2.6 times the sd late in the instance. Part of the reason is the start: the first instance ended UNCERTAIN (sd 0.51, log 13:49 to 14:05), and the
   continued map's start set the sd to 0.01 m (log 14:05:54 to 14:06:54). Carried over, the two instances' sd would have been about 0.7 m and the corner pose
   flagged UNCERTAIN throughout. That is the start of a continued map, not the odometry filter: not changed here, listed below.

## 1. The budget

Instance 2, six recordings with an `odom.csv` (210726, 210945, 211345, 211538, 211723, 212203), 11.95 m of path (`run.txt`), 14 min of recording. The
pose travelled from (3.250, -1.616) to (2.725, -0.328), 1.39 m. The table sums each explorer phase's segments in the map frame (the net of each segment, then
the sum), so a pivot that swings the pose out and back counts as its net:

| cause (explorer phase) | segments | sum of segment net moves, m | net sum dx, dy (m) | what the evidence says |
|---|---|---|---|---|
| drive legs forward | 28 | 3.99 | +0.23, +1.08 | floor fit and wheel model agree with the pose (see 2); 12 of the 28 legs ended with under 5 cm of pose net (0.12 m of path in all) |
| back-offs | 13 | 0.78 | -0.19, -0.21 | 7 reverse legs; the one pinned back-off held (STUCK), the others agree with the fit (-0.82 m by the fit, -0.71 m the model) |
| pivots | 99 | 2.71 | -0.38, +0.21 | wheel model alone speaks (floor forward not used above 0.012 rad a frame) |
| sweeps (standing) | 55 | 0.59 | -0.05, +0.18 | the rover stands: the lock's failure |
| settles (standing, after a stop) | 103 | 0.47 | -0.13, +0.04 | mostly standing; the first fraction of a second is the coast |
| choose, post, plan, finish, others | 270 | 0.2 | about 0 | |
| **all** | | | **-0.55, +1.30** | |

By run (map frame, the phases with 0.05 m or more): 210726 drive (+0.16, +0.55), 210945 drive (-0.06, +0.31), back-off (-0.11, -0.12), 211538 drive
(+0.04, +0.24), the others small. The first run's east move (0.8 m from the handover pose) is mostly right: the match for its station 45 says 0.62 m
from the first instance's station 38 where the pose says 0.73. The error was 0.05 to 0.17 m at its end and grew to 0.85 m by the end of 211538, while the pose
travelled 0.66 m east in y from station 45's -1.00 to station 59's -0.34 and the matches say the rover stayed within 0.5 m of the earlier stations.

### The pinned stretches

| evidence | frames | pose path in them | net |
|---|---|---|---|
| STUCK raised in a commanded forward drive (17 more in the back-offs) | 13 | 0.008 m | |
| STUCK frames plus the 1.0 s before each onset (the detector's own window) | | 0.111 m | (+0.05, +0.01) in the map frame |
| push stop of 210945: picture stopped (3004.15) to the end of the back-off (3006.9) | 41 | 0.018 m | 0.000 |
| back-offs whose pose net was under 3 cm (a back-off measured as not having moved) | | 0.008 m | (-0.001, -0.007) |
| legs ending within 5 cm of their start | 12 | about 0.15 m | |
| commanded-drive frames where the fit was accepted and read under 2 cm/s | | 0.109 m | |

The push leg itself: the pose moved 0.225 m before and 0.018 m after the picture stopped, the fit's accepted frames said 0.133 m of the 0.229 m (33 of 48
frames accepted), SLIP was raised on 19 and STUCK on 10 frames; the recorded verdict (boxed-in record section 6, the image stops at 3004.15) puts the move before
the stop at about 0.20 m. The STUCK path (`zero_update` on v and w) did what it is for: the back-off's floor fits read -0.16 m over 11 accepted frames, the pose
moved 0.008 m.

### The legs against the fit

| | frames | wheel model | floor fit (accepted frames) | pose |
|---|---|---|---|---|
| commanded forward drive, 28 legs | 747 (607 accepted, 62 gated, 78 no fit) | 4.09 m | 3.33 m | 4.0 m in the map frame; 3.23 m over the accepted frames |

Gains: 0.115/0.101 at the start (the prior), 0.157/0.085 within the first leg of 210726 (61 frames, 57 accepted fits), 0.159/0.078 by the end of 210945,
0.166/0.096 at the end. The first instance's first run learned 0.166/0.096 too: the gains did not collapse, and the right wheel's 0.5 of the left's is what
both instances learned.
## 2. Standing frames

Frames with the wheels not driven (`driven` 0) and no command out, instance 2: 10 650 frames. The pose's step in them, summed per frame, is 3.54 m; the
signed sum is (-0.18, +0.22) m in the map frame: sweeps (-0.06, +0.19), settles (-0.11, +0.02), the rest about 0. A standing rover has no true displacement.
By the floor measurement used in the frame: forward fit in 2.28 m of the path, the sideways check, turn and far-field turn with the gyro 0.53 m.

Counting only sweeps, choosing and post-run frames (script 08), instance 2 crept (-0.07, +0.18) m, instance 1 (same code, same carpet, 5.5 m in the
corner) (+0.14, +0.02), the morning's two runs (-0.01, -0.05) and (-0.21, +0.07): 0.05 to 0.25 m per run group, not a bias in one direction, and in
instance 2 it happened to run east.

Why the lock let go: `rest_lock_s` needs the wheels undriven for 0.4 s, the model's v under 0.01 m/s and w under 0.05 rad/s, and the gyro not turning. Of the
standing frames in which it did not hold, the model's state failed v (656 frames, 1.18 m of path), v and w together (910, 1.19 m), w alone (1 426, 0.37 m) or the
undriven time (183, 0.18 m); 434 frames met the state's conditions and were let go by the gyro's turn test (0.18 m). The head sweep reads as motion in the
fit, lifts the state, and the lock cannot take while the state is lifted.

The gyro's band (`imu_rms`, the same input as the STUCK witness) in those unlocked frames: 2 810 frames under 0.004 rad/s with 2.72 m of the path and the whole
net (-0.09, +0.16); 90 frames 0.004 to 0.008; 93 frames 0.008 to 0.016 (0.03 m); 414 frames over 0.016 (0.16 m, the rover really moving: the coast after a
stop, or pushed); 123 frames with no whole window (0.02 m). The band at rest reads 0.000 and a rolling rover 0.014 to 0.12 (the STUCK witness's
measurements, `OdomConfig::imu_rest_rms`).

## 3. What the filter knew, and the pivots

The pose sd (`odom.csv` `sd_x_mm`, `sd_y_mm`, per axis, which is what the log's "position sd" shows): 0.012 m at the start of 210726, 0.14 at its end, 0.28 at the end of
210945, 0.31, 0.35, 0.44, and 0.46 at the end of 212203. It grew all the time, about 4 % of the path (the first instance's 0.51 m came after 20.9 m, 2.4 %). It
never passed the soft limit (0.5), so the explorer and the map saw no UNCERTAIN flag in this instance; the first instance's at 13:48:56.

Pivots: 99 segments, 2.71 m of net moves, (-0.38, +0.21) summed. In a pivot the model's translation (the two sides' unequal gains, 0.159 and 0.078, times
the volts) and the front end's raw floor fit (accepted frames only) carry opposite signs in 78 of the 84 pivots over 5 degrees; the filter does not use the fit's forward
motion above 0.012 rad a frame, and the raw fit includes the camera's lever arm, so it is no witness here. Whether the real rover's centre moves as the
model says in a pivot is the open question with the largest pose motion behind it, and a taped pivot on this carpet (start and end marks, both pivot
directions, several angles) would decide it. Not changed.

## 4. The change: the IMU's witness locks the body at rest

`OdomConfig::imu_rest_lock_s` (0.5 s; 0 = off, also off while `imu_rest_rms` is 0): the wheels undriven, the gyro not turning, and the gyro band under
`imu_rest_rms` (0.008 rad/s) on every frame for 0.5 s (the band covers the half second before each frame, so the body has been quiet for a second) lock the body as
the rest lock does: v and w are zero, "no motion" is used, the gyro's bias is learned. A loud band, a turning gyro, a driven wheel or a window that is not whole
ends it at once. One more counter (`imu_rest_s_`), no allocation, no new input. The twin has no gyro vibration (`imu_rest_rms` 0 there): its behaviour does
not change. `slam-replay --odom-param imu_rest_lock_s=0` is the filter as it was; `--odom-param rest_lock_s=...` is exposed beside it.

The owner's candidates and what the data say:

| candidate | what the replay or log says | done |
|---|---|---|
| hold the pose when the push stop or STUCK says the rover is not moving (and the frames the detector's evidence covers) | holds 0.111 m of path, moves the end pose 0.05 m; the push stop 0.000 m | no (the STUCK path already holds v and w) |
| a back-off measured as not having moved does not move the pose | 0.008 m of path | no |
| inflate the uncertainty when the floor fit is rejected for N frames in a commanded drive | 0.86 m of the pose's 4.3 m of drive path; no replay can say what N; the error is not larger there than elsewhere | no |
| (found) hold at rest on the IMU's witness | 0.12 to 0.21 m of the error, section 5 | yes |

## 5. The replay

`slam-replay` over the instance's seven recordings concatenated (`~/rover-data/analysis/2026-12-11-boxed-in/replay/inst2`, 14 608 frames, the service's
settings: `--conf pi/rover.conf --set slam_cam_mount=pan`), the odometry filter only. With `imu_rest_lock_s=0` the replay reproduces the live run's end pose to
within 0.08 m (replay (1.133, 0.871) m filter frame, live (1.060, 0.897)), and the 211723 start to 0.03 m. The same inputs with `imu_rest_lock_s=0.5`:

| end of run | pose, lock off (map x, y) | pose, lock on | shift | the record's error then (east) | error with the lock |
|---|---|---|---|---|---|
| 210726 | (3.360, -0.845) | (3.373, -0.964) | 0.12 m, west | 0.05 to 0.17 m | -0.07 to +0.05 m |
| 210945 | (2.989, -0.599) | (3.035, -0.773) | 0.18 m | 0.13 m | about 0 |
| 211345 | (3.055, -0.566) | (3.068, -0.704) | 0.14 m | 0.34 to 0.41 m | 0.20 to 0.27 m |
| 211538 | (3.029, -0.328) | (3.038, -0.471) | 0.14 m | 0.85 m | 0.71 m |
| 211723 | (2.809, -0.264) | (2.874, -0.459) | 0.21 m | 1.13 to 1.15 m | 0.93 to 0.95 m |
| 212203 | (2.773, -0.269) | (2.836, -0.475) | 0.22 m | 0.92 m | 0.70 m |

(The errors are the matches' along y; each carries 0.2 to 0.3 m of noise, so only the shift is a measurement.) The pose path with the wheels undriven fell from
3.65 m to 1.00 m; STUCK frames 49 and SLIP frames 137 in both; the gains end the same; the position sd at the end 0.49/0.47 m falls to 0.42/0.41 m, because the
locked frames add no process noise: the pose is held and so is a little more sure of itself. On the first instance's inputs the end pose moves 0.10 m
((3.147, -1.620) to (3.049, -1.590)); there is no independent truth for it.

**What the fix would have done to that afternoon:** the corner pose error 0.9 to 1.15 m by the record would have been about 0.7 to 0.95 m. It does not
bring the pose home, and the sd (0.42 m) would still have been under the soft limit.

## 6. Not done

- The remaining 0.7 to 0.9 m. Candidates the data cannot separate: the pivots' translation (section 3), a scale error common to the wheel model and the floor
  fit (the gains are learned from the fit, and the fit's floor scale is 1.15 fitted on 2026-12-07's taped drives), the head's lever arm in the fit while it
  pans in a drive. A taped drive-and-pivot course on the corner's carpet, with the pose logged, separates them.
- A continued map starts with an sd of 0.01 m whatever the last instance's was (the first instance ended at 0.51, UNCERTAIN). The saved map would need to carry
  the sd, the continued start take it (`fix/46-continue-map-start`, PR #171's code). It would not have moved the pose, only flagged it.
- The sd's growth rate against the error: 2.0 to 2.6 times late in this instance, 1.7 in the morning's fix 5. One instance does not tune a covariance; the
  fixes' sizes against the sd at each fix (39 of them, `RECORD.md` section 2) are the data to do it from.
- Nothing about the floor model, what counts as floor, the camera stops or the remembering of obstacles was touched.
