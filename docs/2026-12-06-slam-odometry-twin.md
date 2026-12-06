# The odometry filter against the simulated twin

2026-12-06 · the filter (`pi/slam/odometry.hpp`), its inputs in the library (`pi/slam/slam_lib.hpp`,
`pi/slam/body_inputs.hpp`), scripted drives on the simulated twin (`sim/slam_drive.py`), their scoring
(`sim/slam_score.py`) and the gate's replay of short cuts (`pi/slam/test_odometry_twin.cpp`). Issue #42,
steps 2, 3 and 5. There is no real drive on a floor yet: every number below about driving is the twin's.
The one real recording used is `wheels-up-03` (rover on a stand, wheels driven), for STUCK.

## What was built

**State** (9): x, y, heading; forward speed `v`, turning speed `w`; gain left, gain right, **one**
deadband; gyro bias. The motor model is the design's, `wheel = gain * (volts - deadband)` with
`volts = (pack - 2.6) * |pwm| / 255`; the body follows the wheels' target with a first-order lag
(`tau` 0.15 s: the twin coasts 0.04 to 0.17 m after a command). Each piece of the frame interval that
has its own State is advanced exactly, so the prediction does not depend on where the 20 Hz States
fall; the PWM acting at `t` is State's at `t - 44 ms` (`slam_wheel_lag_ms`, from the pan measurement).
One deadband because with one PWM level a gain and a deadband cannot be told apart (only
`gain * (volts - deadband)` shows), and both wheels run on the same floor: the deadband is the floor's,
the wheels differ in their motors, which is a gain. The gains absorb a change of floor and the mismatch
of #29 (a curve is `gr != gl`).

**Measurements** (each scalar, each with a chi-square gate of 9, each may be absent; Joseph form; the
speeds are updated first and the pose is then integrated from the posterior mean speeds):

| Measurement | Noise | Notes |
|---|---|---|
| gyro turn over the frame | 0.2 mrad + 2 % of the turn | bias is a state; not used on the twin (it has no gyro) |
| far-field turn | 0.4 mrad + 0.1 rad per metre driven + 1.0 x the turn | the better turn source standing and driving straight, a poor one pivoting |
| floor-fit turn | 2 mrad x scale + 10 % of the turn | scale = sqrt(40 / inliers) x (1 + 2 (1 - quality)) x residual factor |
| floor-fit sideways | 2 mm x scale, plus 3 cm x the turn | not a state: the lever arm (camera 0.13 m ahead of the axle) x the turn; a fit that fails it is dropped for the frame |
| floor-fit forward | 1.5 mm x scale + 3 % (10 % uncalibrated) | residual factor: (rms / 0.3 px)^3, at most 30, above 0.3 px |
| sonar range-rate | 12 mm + 10 % | head within 3 deg of centre, range 0.2 to 3.5 m, no jump over 6 cm for 3 frames, speed over 4 cm/s, not turning |
| no motion seen | v and w are zero, 0.01 | the pose does not advance; with the wheels driven the gains are held |

A measurement refused four frames in a row is let in with its noise raised until it just passes (the
floor changed under the model): that is how the gains follow a change of floor. A stuck rover's
zero-speed frames update the speeds but not the gains (a consider update), so a stuck wheel does not
teach zero grip.

**Flags**, per frame in `FrameResult::odom` and as edge events through `ResultSink::on_odom_event`:
STUCK (the larger side's volts over 1.5 V, the camera sees no motion or a fit slower than 2 cm/s,
the gyro still, the sonar unchanged, for 0.5 s; ends on two moving frames or a second undriven), SLIP
(the floor's speed under 0.6 of the model's, once the model's target has held 0.5 s, for 3 frames;
ends over 0.8), VISION_LOST (no camera measurement for 8 frames), LOST (sd over 1 m or 0.5 rad).
The output carries the pose and its covariance, the speeds, the gains and their sd, the bias, the model's
and the floor's speed, the measurements used and gated out, the flags and events.

`slam-replay --odom FILE` and `roverslam --record DIR` (DIR/odom.csv) write one row per frame; the
columns are documented in `pi/slam/odom_csv.hpp`. The exit statistics (`odom_*` keys in the summary and
`meta.txt`) carry the filter's cost per frame, the measurements used and refused, and the events.

## How the twin recordings are made and compared

`sim/slam_drive.py SCENARIO OUTDIR` runs the real chain in real time: `rover_twin.py` (firmware core,
its pty, the mast camera's MJPEG stream, the true pose) feeds `roverd --simulated`, which is on a
loopback Zenoh bus; `roverslam --record DIR --no-imu` records the stream and the bus exactly as on
the rover; a Python controller sends Intents at 20 Hz (straight, `fwd_to` a coordinate, `turn_to` a
heading with closed-loop pivots on the true yaw). The recording's format therefore has one source,
`roverslam`'s recorder: nothing was written in Python. The twin now sends `X-Sensor-Boot-Ns` as
`rovercam` does and writes `--truth-log`: one row per mast frame keyed by that same boot-clock ns, so a
replayed frame finds its truth by equality. `sim/slam_score.py` and the C++ test put the filter's pose
and the truth in the first frame's axes and report the largest position error, the end heading error,
the path length and the turned angle. The twin has no IMU: every drive is without a gyro. Rendering is
CPU EGL (`MUJOCO_GL=egl`), one scenario at a time, grey JPEGs of quality 10 (quality 4 raised the
error of a square from 90 to 367 mm; 10 and 20 give the same result).

The twin's camera: the front end reads the twin's floor 4.5 % long at the modelled height 0.28 m, so
the twin's replays use `slam_cam_height_mm=267` and `slam_cam_calibrated=1`.

## Results

Full runs, one run each (the twin drives in real time and varies between runs: `square_bare` started
0.5 m from the west wall ended 3.8, 7.1 and 29.7 deg off on three runs, see "Near a wall"). Drift is the
largest position error over the run divided by the true path; the heading error is at the end.

| Scenario | Path (m) | Turned (deg) | Max position error (mm) | Per metre | End heading error (deg) | Events |
|---|---|---|---|---|---|---|
| line on the bare floor | 1.63 | 0 | 18 | 1.1 % | +2.2 | none |
| line on the hard patch | 1.63 | 0 | 58 | 3.6 % | +0.8 | none |
| line on the carpet patch | 1.61 | 4 | 120 | 7.5 % | -0.7 | none |
| line, right wheel 8 % weak | 1.65 | 20 | 17 | 1.0 % | +0.3 | none |
| into the kerb, 4 s driven | 0.87 | 0 | 24 | 2.7 % | +0.2 | STUCK once |
| across the carpet and back | 3.17 | 4 | 334 | 10.6 % | +0.4 | none (full run taken before the last STUCK change; the committed cut: no events now) |
| square on the bare floor | 2.94 | 358 | 85 | 2.9 % | +7.4 | none |
| square on the carpet | 1.45 | 360 | 105 | 7.2 % | +3.9 | none |
| square on the hard patch | 2.52 | 361 | 147 | 5.8 % | +18.9 | none |
| square, right wheel 8 % weak | 2.81 | 428 | 103 | 3.7 % | +13.5 | none |

Per turn: the heading error at the end of a square is 1.1 to 5.2 % of the turned angle (about 2 deg per
90 deg pivot on the bare floor and the carpet, 4.7 deg on the hard patch); this is without a gyro and
the bounds belong to that.

**Gains at a change of floor.** Entering the carpet from the bare floor (speed 0.20 to 0.10 m/s at the
same PWM) the motor model's speed is within 20 % of the truth's 1.1 to 1.7 s after the speed fell and stays
there (`edge_cross`, the committed cut). On synthetic inputs (`test_odometry`) a gain step of 1.8 times
settles to 10 % in 1.6 s, back again the same. "A few seconds" came out as 2 s or a little under. It is
set by the gains' common process noise, `q_gain` = 0.025 m/s/V per square root of a second; 0.1 would
settle in about half a second and make the speed noisier on a steady floor (not run). Leaving the
carpet, the front end read 2 to 3 times the true speed for about a second (below); the gains followed
that and the position error peaked at 334 mm.

**The wheel mismatch** is a gain difference, learned slowly: the two gains share the floor's fast
process noise and part only at `q_gain_diff` = 0.004 m/s/V per square root of a second (the motors', not
the floor's). On `mismatch_line` the right gain ends 3.3 % below the left (the weak wheel is 8 % down
in the twin's motor, about 4.5 % in the speeds the body shows: the line curved 20 deg over 1.65 m),
and the filter's end position is 12 mm from the truth's. With the camera cut the learned curve carries
the heading to within a quarter of the true turn (`test_odometry`, synthetic). In the squares the gains
drift with the pivots (a pivot at PWM 67 gives wheel speeds lower than the forward gains say; the gains
at the end of `mismatch_square` are 0.036 against 0.076 on the straights): the model has no term for
the in-place scrub.

**STUCK.** Against the kerb it is raised once, 0.5 s after the body stops, with the gains unchanged;
there is no STUCK in any other run, including the squares' and the line's starts and stops. On the real
`wheels-up-03` recording (wheels driven at PWM 45 against nothing, camera still, gyro still) the filter
raises STUCK 0.5 s after the wheels are driven (at 7.5 s), holds it through the driven stretches, ends
it at 17.1 s once the wheels have been off for a second (144 frames flagged), and the gains stay at
their prior. A 1.3 s cut of it (19 frames, `pi/slam/testdata/wheels-up-stuck`) raises it once in the
gate. SLIP is only seen at the carpet's edges.

**Lag.** `slam_wheel_lag_ms` against the square on the bare floor (max position / end heading):
0 ms 113 mm / 12.8 deg; 22 ms 100 / 11.2; 44 ms (the default) 85 / 7.4; 66 ms 52 / 3.6; 88 ms 52 / -1.0. The
line and the carpet's edges do not depend on it (within 2 mm). The twin's own lag from firmware PWM to image is not
what the Pi's 44 ms is: the default stays, and the scan says the heading through pivots wants the
right lag.

## The gate's replay: bounds and what they are

`make slam-twin-data` regenerates `pi/slam/testdata/twin/*` (nine short cuts with their truth, 4.4 MB;
`wheels-up-stuck` 0.57 MB; with the earlier clip the test data is 5.96 MB). `make slam-cv-test` replays
them (a few seconds) and holds the filter to bounds set from the measured values with margin of 1.4
to 3 times (the replay is deterministic here; the margin is for another compiler or JPEG decoder).

| Clip | Frames | Path (m) | Max position (mm) | mm per m | Bound | End heading (deg) | Bound | Events |
|---|---|---|---|---|---|---|---|---|
| line_bare | 44 | 0.49 | 12.5 | 25 | 40 | -0.19 | 1.0 | none |
| line_hard | 44 | 0.49 | 30.8 | 63 | 100 | 0.39 | 1.5 | none |
| line_carpet | 52 | 0.30 | 36.1 | 121 | 180 | -0.23 | 1.5 | none |
| mismatch_line | 44 | 0.46 | 9.6 | 21 | 35 | 0.14 | 1.0 | none |
| kerb | 52 | 0.46 | 15.8 | 34 | 55 | 0.10 | 1.0 | STUCK x1 (required) |
| edge_cross | 79 | 0.70 | 19.9 | 29 | 45 | -0.56 | 1.5 | none; settles in 1.14 s (bound 2.8) |
| corner_bare (one pivot of 90 deg) | 83 | 0.73 | 5.8 | 8.0 | 15 | 0.37 (0.24 deg/rad) | 1.5 deg/rad | none |
| corner_carpet | 89 | 0.36 | 14.2 | 39 | 60 | -0.83 (0.53 deg/rad) | 1.5 deg/rad | none |
| corner_hard | 83 | 0.63 | 12.6 | 20 | 35 | 3.17 (2.0 deg/rad) | 4.0 deg/rad | none |
| wheels-up (real) | 19 | - | - | - | - | - | - | STUCK x1 (required), gains moved under 0.005 |

The cuts are short (0.3 to 0.7 m): the per-metre figures of a short cut include the gains' start from
their prior and are larger than a long run's. The full-run figures above are the better ones for
drift; the cuts only guard against a regression.

## What the twin's front end showed (and the filter allows for)

- **Periodic floor textures alias.** The first patches used a checker rug and a checker tile: on them
  the floor fit read the speed 20 % short on the carpet and 11 % short on the hard patch, and in the
  middle of the carpet 50 % long (the gains followed, then the pose was out by 330 mm over 1.6 m). The
  patches now use speckled materials like the room's floor (`sim/worlds/parts/base.xml`: `pile`,
  `slate`); the front end then reads the hard patch 3.2 % short and the carpet 8 % short (at 0.1 m/s;
  the bare floor 1.1 % short). Real carpet is not a checkerboard; a real periodic floor (tiles with
  grout, a patterned rug) can do this to the camera and nothing in the filter can tell.
- **At a texture boundary** (leaving the carpet at 12.9 s of `edge_cross`) the floor fit's residual
  rose to 0.5 to 0.7 px (clean fits: 0.1 to 0.25) while its speed read 2 to 3 times the true one for
  about a second, with the inlier count and quality unchanged. The filter widens the floor noise with
  the residual (cube above 0.3 px, at most 30 times); that cut the peak position error from 420 to 314
  mm and did not remove it.
- **The far-field turn** is the best turn source when the body goes straight (0.3 to 0.46 mrad a frame,
  against 1.0 to 2.4 for the floor's) and the worst pivoting (it loses 7 to 28 % of the turn: the
  mast is ahead of the axle), so its noise carries the turn itself; the floor's turn is within 1.6 % of
  the true pivot on the bare floor and carpet and 3 % on the hard patch.
- **Near a wall** the floor fit is lost (VISION_LOST): the third leg of a square that started 0.5 m
  from the west wall ended facing it, and the next pivot ran on the wheels alone and ended 25 deg
  off. The squares now start 1.2 m from it. The wheels alone carry a pivot to 5 to 10 % of its angle
  here; with the gyro this goes away, and it has not been tried (the twin has none).
- **The front end's "no motion" flickers** at the noise floor when the body is held (fits of under
  1 mm a frame): STUCK counts a fit slower than 2 cm/s as still, and holds the gains for those frames.

## Real floor, first look (floor-02, floor-03)

Not twin numbers and not bounds. Two recordings of the real rover wandering on carpet on battery (90 s and
140 s), camera 0.165 m up and level, replayed with the new defaults (`slam-replay`, no truth: there is no
ground-truth pose on the real floor, so no drift figure exists). The filter was changed after seeing them
(everything below that follows "changed" was tuned on these two clips).

- **Gyro and camera agree** on the 14 pivot pulses (the owner's check); the filter's gyro update was
  accepted 2051 of 2078 frames on floor-03 (27 refused: the hub restarts), and rode through the 5 restarts
  (23 frames without a gyro) on the camera and the wheels.
- **Gains.** The commanded straight (PWM 52 both sides) curves right at 7 to 11 deg/s. The filter's left
  gain settles above the right: floor-02 at 36 s 0.067 and 0.036 m/s/V (ratio 1.8), turning at -11.6
  deg/s with the speed 0.048 m/s against the camera's 0.039; floor-03 at 15 s and 32 s 0.042 against 0.011
  and 0.048 against 0.012. At the ends of the recordings: floor-02 0.057 / 0.035, floor-03 0.098 / 0.092.
  They are not steady: with the wheels at two PWM levels (52 straight, 67 pivots) the gain and the
  deadband ride a ridge, and the pivots (which scrub on carpet) pull the gains down. The deadband sits at
  its limit, 1.3 V. The gains' absolute values should not be read as the rover's: the left/right ratio on
  the straights is the usable part. SLIP never fired (0 frames); VISION_LOST none.
- **The head's pan breaks the floor fit.** While the head sweeps (+-20 degrees, 4 deg a frame) the floor
  fit reads the head's turn as 3.4 deg a frame of body turn and 5 to 25 mm a frame of motion that is not
  there. The filter already took no floor measurement then (`pan_still_rad`); the STUCK logic did not
  and could not raise on floor-03. Changed: a frame with the head panning, or a fit with a residual over
  0.35 px, is no evidence for or against stillness (the count neither grows nor falls); the gyro's
  still threshold is 3.4 deg/s (a stuck real rover read 0.7 deg/s mean over 10 s); a breaking frame
  takes only half a frame's time off the count; the floor-fit speed under which the body counts as still is 2 cm/s.
- **STUCK on floor-03, 98.6 to 108.6 s** (forward at PWM 52 for 10 s against a board, the body did not
  move): raised once at 104.1 s, cleared at 109.05 s, 74 frames. It is 5.5 s late because the
  evidence only comes in the 0.2 to 0.3 s the head is still in each 1 s of sweeping. On floor-02 STUCK
  is not raised (an earlier version flagged 39.9 to 41.1 s, where the rover reversed slowly at 2 cm/s
  after a pause; with the 2 cm/s threshold it does not). The short cruises that moved (14.5 and
  31.5 s on floor-03, 14.1 and 35.5 s on floor-02) raise nothing.
- **Camera height.** The recorded floor distances were computed with the old 0.280 m default; the
  replays here use the new default 0.165 m.

## Cost

`slam-replay --time`, per frame, the whole `step()` read from the clock around it: 2.0 us mean, 6.9 us
largest on the lab server; on the Pi (Cortex-A72, cross-built `-O3 -flto`, 480 frames of
`square_bare`) 23.5 us mean, 47.5 us largest (two runs: 23.5 and 23.6), 0.04 % of the 66 ms frame
period. No heap use (the unit test counts allocations: none). The state is 9, so each of the seven
scalar updates is a 9 x 9 outer product; there is no virtual dispatch.

The Pi measurement was taken before the owner put the rover on the floor; no Pi use afterwards.

## Tuned on the data it is tested on

Also the STUCK evidence rules, the gain and deadband limits (gain 0.2, deadband 1.3 V, deadband sigma 0.3)
and `stuck_floor_speed` were set on the real floor-02 and floor-03 clips, so those clips are not a test of them.

All of it: the noise values in `OdomConfig` (far/floor turn terms, the residual factor, the floor
and sonar sigmas), `q_gain` (for the 2 to 3 s settle), the STUCK/SLIP thresholds (1.5 V, 2 cm/s, the
0.5 s settle before SLIP), the camera height 267 mm and "calibrated" on the twin, and the twin's own
patch textures were all set while looking at these scenarios, and the gate's bounds are then taken
from the same clips. The committed cuts are the same drives. The kerb and the real `wheels-up-03`
clips were looked at while the STUCK logic was written (the first version did not raise on the kerb:
the learned gains had fallen to zero grip, so the "driven" test changed from the model's speed to the
wheels' volts). Nothing was held out.

## Not measured

- Any real floor drive: the gains' prior (0.07 m/s/V, deadband 0.8 V), the track (0.18 m) and the mast's
  and head's offsets are the twin's or the design's, not the rover's (`slam_track_mm`,
  `slam_cam_ahead_mm`, `slam_wheel_lag_ms` are new settings for them).
- The gyro in a drive (the twin has none): its update, the bias and the stuck test with a gyro are
  tested on synthetic inputs only.
- The sonar update on anything but the twin's wall ranging (its effect on the speed was not separated
  from the floor's).
- LOST was never reached; VISION_LOST on a dark or blurred floor (only on the wall case).
- Run-to-run spread: one run of each scenario was scored (the twin varies by a few tenths of a second
  in real time, and `square_bare` ended 7 to 30 deg off on three runs of two geometries).
- Whether the filter's numbers are the same on the Pi and here: the Pi's `test_odometry` passes; the
  replay's pose was not compared across the two.
- ~~The pose is not published on the bus~~: it is now, without linking protobuf (a hand-written encoder held to
  the library's bytes by a test); see docs/2026-12-06-slam-pose-on-the-bus.md.
