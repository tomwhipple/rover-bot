# A sensor is used, and shown, only while it is there and working (2026-12-15, rover-bot#240)

The owner's rule (2026-12-15): **the mapper uses a sensor, and shows it, only while it is there and working, and says so when it is not.**
The audit of #240 (a reading of cddf2f0, nothing run) found eleven places where `roverslam` used a sensor that was absent or dead. The IMU breakout failed on the bench
(SCL held low) and is unplugged until a replacement comes, so the next floor sessions run on the camera, the time-of-flight sensor and the wheels, with no gyro.
This record has one section per pull request. PR 1 (gaps 1, 2, 3 and 8) bites today; PR 2 (gaps 4, 5, 6) is at the end.

## PR 1: no IMU, a hung bus, a mirrored sensor

### Gap 1: a hung I2C bus must not hang the stop (and the start)

**What was wrong (the audit was right).** `Slam::stop()` joined the IMU thread and the time-of-flight reader's thread *before* the core, the map and the recorder
drained, and a read on a bus whose line is held low blocks in the kernel for ever (the bench: minutes, not killable; read from source since: it returns, see "The clock-stretch timeout" at the end). systemd then killed the service after 30 s
(`TimeoutStopSec`), and the last map save and the recording's close were lost. The start had the same exposure: the `open()` of the device was made on the main thread.

**The fix.**
* `stop()` gives the two bus threads one deadline *together* (`Parts::bus_join_ns`, setting `slam_bus_join_ms`, default 4 s, 0.5 to 15 s) on the monotonic clock. Each thread
  ends by setting a done flag as its last act; `join_bounded()` sleeps in 5 ms steps (no busy waiting) until the flag is set or the deadline passes. A thread that is done is
  joined. One that is not is **left behind**: detached, counted (`bus_threads_abandoned` in the summary and `meta.txt`), a line in the journal. Then the shutdown goes on as
  it always did: the producers are done, the core, the map and the recorder drain, the map is saved and the recording is closed. The explorer's own end takes up to 8 s before
  that, so a stop is at most about 8 + 4 + the drain, well inside 30 s.
* The start: `open()` of the IMU's device runs on a helper thread with a 3 s deadline (`BoundedCall`, sensor_presence.hpp); and the question "does it answer" (gap 2) is asked
  by a probe (imu_probe.hpp) that runs on a helper thread with a 5 s hard deadline. A bus that does not return is "absent: bus not answering"; the service starts without an IMU
  thread, and the time-of-flight reader is not started either when it shares that bus.

**How a thread stuck in the kernel is left behind safely.** The thread keeps running, in the kernel, and when (if ever) the kernel lets go it returns into objects: the `Slam`
(its rings, counters, stats) and the bus object `main` made. Neither may be gone by then:
1. `~Slam` never destroys a `Slam` that has an abandoned thread: it prints a BUG line and ends the process with `_Exit`. (A test that must go on after an abandonment
   leaks the object on purpose, and says so.)
2. `main` ends the process itself, with its own exit code and **no destructors**, when `abandoned_threads() > 0` (`leave(code)`: after the map, the recording and the summary
   have been written; `fflush`, then `_Exit`). Its stack, with the bus objects, the tof reader and everything the stuck threads can touch, is therefore never unwound.
3. The IMU's bus object is made on the heap; a bus whose probe or open hung is `release()`d (leaked) on purpose, so the helper thread finds it alive.
4. The late writes a returning thread makes are to atomics and to rings nobody reads any more; the one plain member it writes (`imu_stats_`) is under a mutex and skipped once the
   thread has been orphaned.
5. `BoundedCall` (the open and the probe) keeps its function and its result in a `shared_ptr` state the helper owns a reference to, so nothing of the caller's stack is touched after
   a timeout.
A process with a thread in uninterruptible sleep still cannot finish exiting until the kernel returns it; that is the kernel's, and by then everything the service owed has been saved.

**The test** (`pi/slam/test_recorder.cpp`, under ASan/UBSan): `hung_bus_stop_test` runs the real `Slam` with a fake IMU bus whose `read_packet` blocks on a condition variable for
ever and a fake time-of-flight source whose `step` does the same and ignores the cancel flag, with a 0.4 s join deadline and a real recording. `stop()` returns within the
deadline (and not before it), both threads are counted as abandoned, every frame received was written and reads back, nothing is truncated, `meta.txt` says
`bus_threads_abandoned=2` and the IMU is "absent", not "yes". Then the fake is released and the threads end into the (deliberately leaked) object. `imu_probe_test`: a hub that
reports is `kAnswered`, a device that opens and says nothing is `kSilent` after its listening time, a bus that never returns is `kHung` at the deadline.

**End to end, on the twin** (`sim/tests/test_imu_bus_hang.py`, in `make sim-test`, about 20 s). `roverslam --sim-imu-hang S` (TWIN ONLY: refused unless
`slam_odom_profile = twin`, with the IMU on and without `--sim-sensors`) makes the IMU a simulated BNO085 (`pi/imu/sim_hub.hpp` on the boot clock, `pi/slam/sim_imu_bus.hpp`)
that answers like the real hub until S seconds after the first run begins (not after the process starts: on a loaded machine the run can begin later than any fixed time),
after which every call on its bus blocks for ever. No device is opened and no device lock is taken. The
test starts the chain (twin, `roverd --simulated`, roverslam as the unit starts it, with a recording directory and a maps directory), starts a run by MapCommand once the gyro
is `PRESENT` (asked again while the mapper answers `ROBOT_UNFIT`: it may not have heard its first `ControlState`, sent every 0.5 s, when the test has), lets the bus
hang 5 s into the run, waits until `MapStatus.sensors` shows the gyro `FAILED` ("last report ... ago"; it was `PRESENT` before), then sends SIGTERM with the run still on. roverslam
exits 0 about 5.3 s later: the 4 s join deadline plus the drain, well inside the unit's 30 s. It says that it left the IMU thread behind and that it ends without unwinding.
The newest map revision is written after the signal and marked clean, the run's recording is closed (`run.txt` `state=ended`, `end_reason=shutdown`), and the summary says
`bus_threads_abandoned = 1` and `imu = FAILED: its bus hung ...`. (The test found that the summary said `yes: answering` for a gyro that answered and then went
quiet. It says `FAILED` when the IMU thread was left behind, or when no report came within `slam_imu_window_ms` before the stop; `test_recorder` `sim_imu_bus_test`.) What the simulation cannot do is put the stuck thread in
the kernel's uninterruptible sleep: it sleeps in the simulated bus, so the process's exit is not held up as it would be on the rover (see above).

### Gap 2: "present" means the device ANSWERED

**What was wrong (the audit was right, with one correction).** `imu_status` was `on` once `open()` of the device node succeeded (main.cpp), and `imu yes` in the summary. With the
IMU unplugged the node still opens (the bus is there), so a run drove with no gyro and said nothing. `GyroWatch::ever_ok` starts false for each run, so a run that begins with the
gyro absent has no gyro hold and no gyro limit, silently. *Correction:* the explorer's own `gyro_valid` cannot serve as "seen" at the service: the filter's first frame counts as
valid ("not an absence": `explorer.hpp` `p.gyro_valid = r.gyro_valid || r.prev_t_ns == 0`), so with no IMU at all `ever_ok` would turn true on the first frame. "Seen" is
therefore taken from the **reports themselves**.

**The fix.**
* `ImuPresence` (sensor_presence.hpp): the IMU thread (or the twin's simulated gyro) notes each valid report's arrival; "present" is a report within `slam_imu_window_ms`
  (default 1.5 s). "Seen" (ever, in this service's lifetime) is carried at the service, not per run.
* At start: the probe above brings the IMU up with the IMU thread's own driver and listens for 3 s. `imu_status` becomes `on: answered`, `absent: no report in 3 s (the device
  opened, nothing answered)` or `absent: bus not answering ...`, never `on` for a device that only opened. The start-up line says `NO GYRO: ...` with the protections that are off.
  A silent IMU does not stop the service starting (the IMU thread goes on trying: a gyro that comes up later is used from then on).
* Before each run (`ExploreService::gyro_verdict`, from the policy and the presence): 
  * the IMU answered in the window: `gyro on`;
  * **configured but silent, never seen**: the run goes ahead in a **declared no-gyro mode** (default; the setting `slam_require_imu = off`). Everything says so: the start-up
    line; the recording's meta (`imu_status = absent: no report in 3 s ...`, per run `run_gyro = NO GYRO: imu absent: no report in 1.5 s; off: gyro heading hold, ...`); the summary
    (`imu = absent: no report in N s ...: NO GYRO`, never `yes`); and **the map status on the bus**: the answer to the start command (`MapStatus.reply_text`: `exploring: NO GYRO:
    imu absent: no report in 1.5 s; gyro hold, turn limit, tilt stop off`), and, while the mapper is idle, `MapStatus.end_text` (the start note, prefixed `NO GYRO: imu absent.`),
    which `maprun status` prints; 
  * with `slam_require_imu = on` the run is **refused** (`REFUSAL_ROBOT_UNFIT`, text `not started: IMU configured but silent for 1.5 s (slam_require_imu = on)`); also for `--explore`;
  * **seen in this service's lifetime and away now**: today's behaviour, carried: the Explorer is told the gyro was seen (`mark_gyro_seen`), so it holds the wheels while the gyro is
    away and ends the run after 9 s (`gyro AWAY (last report 3.2 s ago): wheels held, run ends after 9 s`);
  * no IMU configured at all (`--no-imu`): the same declared no-gyro mode, never refused (nothing was promised). The twin's simulated gyro counts as an IMU.
* The maprun field: no new field was added (robo-control is not changed here). `maprun status` prints `end_text` only after a run has ENDED and does not print `reply_text`
  at all; the answer to a start command is shown by the command's own reply line. **Follow-up for robo-control**: a `string sensors = 38;` on `MapStatus` (and a line in
  `maprun status`/the console) carrying `gyro on` / `NO GYRO: ...` / `ToF: ...` while idle and during a run.

**The no-gyro table** (what `roverslam` does with no gyro, from the code):

| Protection | With the gyro | In no-gyro mode |
|---|---|---|
| Heading | gyro first (`gyro_first`), the camera and wheels correct it | the camera's far-field turn is the heading's witness (`odometry.hpp` integrate_pose: `!gyro_valid && |far_turn - pan| < 0.5`), the wheels carry it between |
| Gyro hold (wheels held while the gyro is away, run ends after 9 s) | on once the gyro was seen | **off** (`GyroWatch::ever_ok` never true): nothing to wait for |
| Gyro limit (run ends/refuses when the gyro was away over `gyro_max_away` of the driving) | on once seen | **off** (`away_share_if` is 0 until seen) |
| Tilt backstop (`slam_tilt_stop`, needs the IMU's quaternion and accelerometer) | on | **off**: no sample is fresh, it never trips |
| IMU rest witness (a quiet band while driven raises STUCK, `slam_imu_rest_mrads`) | on | **off**: `imu_valid` false (no window of samples): no evidence |
| STUCK from the camera and the sonar | on | **on**, camera alone (`gyro_still` is true with no gyro, so the camera's "nearly still" decides) |
| Push stop (`stall_*`: leg commanded at the stall level, no new ground) | on | **on**: it reads the pose's progress, not the gyro |
| Camera range stop, sweeps, contact back-off | on | on |

Nothing reads a stale or a zero gyro as "at rest": with no report, `GyroIntegrator::integrate` has no samples (`valid` false), `ImuWitness::rms_at` has no window (false), and
the tilt watch needs a fresh quaternion and accelerometer.

**Gap 8 (a gyro that delivers constant values reads as rest): the audit's premise is the design.** The audit proposed "an exactly zero band is not whole". The IMU witness *is*
meant to read 0.000 for a gyro at rest (`imu_witness.hpp`: "a rover at rest reads 0.000"; `test_imu_witness`: "nothing in, nothing out"), and a BNO085 at rest does deliver
unchanging values with fresh timestamps; a frozen or dead stream is already caught by the gap rules (a hole over `gap_ns` clears the filters; fewer than 80 % of the window's
samples is "not whole"). Changing it would take the witness away exactly where it is meant to work. Not changed; the case that matters today (no IMU) is covered above.

**The tests.** `test_sensor_presence` (verdicts: silent, seen, away, required, not configured; the words, including the 120-character form MapStatus carries); `test_explore_service`
`test_the_gyro_presence` (silent: goes ahead, the answer and the recording's run line say `imu absent: no report in 1.5 s` and the protections; required: refused with the setting
named; answering: the plain answer; seen then away: `gyro AWAY` and the Explorer knows it was seen; no IMU: declared); `test_recorder` (the summary says `yes: answering` only when
reports arrived); `pi/test_rover_args.sh` (the three settings are validated).

### Gap 3: the time-of-flight frames are mirrored on this mount

**What was wrong (the audit was right).** The bench of 2026-12-15 (#143, #228) measured `flip_cols = true`, `flip_rows = false` for the new head; `main.cpp` set neither, so the
recording's `kEvTof` events, the map (with `slam_range_sensor = tof`) and the console had the scene mirrored left to right.

**The fix.** The orientation is a mount setting: `slam_tof_flip_cols` (default 1, the new head) and `slam_tof_flip_rows` (default 0), applied **once, where frames enter**:
`Slam::push_tof` orients each frame (`orient_tof`, tof_frame.hpp) before it is recorded or given to the map, so the recording's events (which the console reads), the map and the
stop all get the scene's left on the left. `meta.txt` says which orientation was applied (`tof_flip_cols`, `tof_flip_rows`).

**The twin.** `sim/tof_model.py` already gives the scene's orientation (row 0 the top, column 0 the left, +y); the new test `test_the_twins_frames_are_the_scenes_orientation`
pins that. So the **twin profile flips nothing**: with `--sim-tof` roverslam does not apply the settings (and says so), and the one place that decides is `main.cpp`
(`parts.tof_flip_cols = sim_tof.empty() && slam_tof_flip_cols`). The bench tools (`tof_dump`) keep their own `--flip-cols`.

**The tests.** `test_sensor_presence` `test_orient_tof`: a frame where zone (row r, column c) holds 100 r + c, flipped by columns, by rows, by both and twice, 8 x 8 and 4 x 4, with
`valid`, `status` and `sigma` moving with the zone; `test_recorder` `tof_reader_test(true)`: the frames of a fake reader come out of the recording mirrored.

## What no-gyro mode is worth (the twin, new head, lab world)

Twin, `--mount new`, lab world, 300 s simulated, seeds 1 and 2, with the gyro and with `--gyro-off` (no gyro sample reaches roverslam). "Camera alone" is
`slam_range_sensor = camera` (run `lab_norange`), "with the sensor" is the time-of-flight run (`lab_tof`). Pose columns are the filter's pose against the twin's truth at the end.

| run | seed | ended | coverage % | true path m | pose error at end m | heading error at end deg | contacts |
|---|---|---|---|---|---|---|---|
| camera, gyro | 1 | sim limit | 49.6 | 6.5 | 0.23 | -2.0 | 0 |
| camera, no gyro | 1 | the pose is lost | 34.0 | 4.5 | 1.66 | 115.0 | 0 |
| camera, gyro | 2 | sim limit | 60.5 | 6.7 | 0.18 | 2.0 | 0 |
| camera, no gyro | 2 | the pose is lost | 29.4 | 2.6 | 1.39 | -84.6 | 0 |
| ToF, gyro | 1 | sim limit | 90.1 | 7.8 | 0.22 | 2.2 | 0 |
| ToF, no gyro | 1 | the pose is lost | 88.9 | 5.6 | 1.40 | -163.0 | 0 |
| ToF, gyro | 2 | no frontier left | 96.7 | 4.6 | 0.07 | 0.3 | 0 |
| ToF, no gyro | 2 | the pose is lost | 88.2 | 6.1 | 1.02 | -89.4 | 0 |

**Verdict: driving without a gyro is badly wrong in the twin.** The heading error at the end is 85 to 163 degrees (with the gyro: 0 to 2), the pose is lost in all four runs (the run
ends by itself, safely, with no contact), and the map of the camera-alone runs is half what it is with the gyro (29 to 34 % against 50 to 60 %). The time-of-flight sensor carries most of the
coverage (88 to 89 %, close to the gyro runs' 90 to 97 %) because it sees the walls whatever the heading, but the pose it is drawn in is wrong by 1 to 1.4 m and by tens of degrees,
so that map is not one to keep. Whether a real floor does the same is not known: the twin's camera is true by construction and has no head pitch; the real front end's far-field rotation may do better or worse.

**Cheapest remedy (not implemented: not small, and it needs real frames to tune).** Take the turn angle of a pivot from the camera's far-field rotation (the front end's own rotation
estimate when the floor fit is poor, which the filter already uses as the heading witness when the gyro is absent but evidently too weakly here), and when the pose is lost in no-gyro mode
re-localise on the map by scan matching at the next station instead of ending. Until then a no-gyro run is a short, supervised look, with `slam_require_imu = on` for any run whose map is to be kept.

## The heading without a gyro, measured on the real recordings and fixed (PR 2, rover-bot#240)

**The question.** The twin says no-gyro mode is useless for a map (the pose lost in 4 of 4 runs, 85 to 163 degrees wrong). The filter's only heading witness without a gyro is the
camera's far-field turn, and `odometry.hpp` says that on the real floor it agreed with the gyro within 1 to 5 %. So either the real rover does far better than the twin, or the
filter uses the far turn too weakly. Nobody knew which; this section is the answer, from recordings (nothing here looks at a picture: replays through `make slam-replay` and
the numbers it prints).

### How it was measured

`slam-replay --no-imu` (new; `ReplayOptions::drop_imu`) drops the recording's IMU samples and restarts, so the library sees exactly what no-gyro mode sees (the recording's own
mount, here the old mast's, comes from its meta as for any replay). 34 of mira's recordings were replayed twice, with the gyro and without, and the with-gyro run's heading
is the reference: **22 exploring runs of 2 to 10 minutes** (2026-12-09 to 12-12), and 12 short ones (pivots `floor-04-pivots`, `x-a`, `floor-05-straight`, `tape-leg1`; straights
`floor-02`, `tape-leg3`, `tape-leg5`, `starts-fwd-rev-01`, `rec-b`, `wheels-up-03`; `floor-03`, `floor-06-wander50`). The tools are `tools/nogyro_batch.sh` (the replays) and
`tools/nogyro_heading.py` (the tables: per recording the heading error at the end and its worst value, the **pivots** (a turn of the reference of 20 degrees or more at over 15 deg/s),
each pivot's turn error in degrees and in % of the turn, the share of pivot frames in which the far turn was valid and used, LOST); `tools/nogyro_floor_witness.py` asks the same
of the floor fit's turn. The "before" runs are the new build with `nogyro_far_primary = 0`, which is the filter as it was (checked below).

### Where the heading was lost (before)

* **Not the far field's validity.** The far turn was valid in 90 % of the frames of 608 pivots (96 to 100 % in 18 of the 22 exploring runs) and used by the filter in 84 %. Where
  it fails: one run with an empty far field (53 %: the camera looked at something with no far corners for minutes), and pivots faster than 100 deg/s (30 % and 22 % valid in
  `floor-04-pivots`, whose pivots go to 172 deg/s; the explorer's own pivots are 20 to 60 deg/s, where 92 % are valid). The 0.5 rad gate never decided anything.
* **The far turn is right; the heading did not take it.** The filter feeds the far turn into the speed state `w`, and the heading is the integral of `w`. On the real recordings that
  left **11.5 % of the turned angle wrong** (5718 of 49511 degrees), and the signed errors are the odd thing: the *turn* is the right size (the no-gyro turns are 102.5 % of the
  gyro's) but every pivot ended about 9 degrees to the right of the gyro's in the explorer's pivot rates (30 to 60 deg/s: mean -9.3 degrees a pivot), whichever way it turned.
  Added up, that is the end error: 17 pivots of a run, 120 degrees. A frame by frame look at one pivot (`--trace`) shows the heading step following `w`, which lags the far turn by about
  a frame at each end of a pivot (the end frame: gyro 1.31, far 1.52, filter 2.26 degrees); a lag alone would cancel between the two ends and between left and right, so the
  same-sign part is the model's, not the camera's (the right gearmotor is the draggy one). I did not isolate it further: it goes away when the heading takes the far turn directly.
* **The wheels' model between: no good as a heading.** Where a pivot has no far turn at all (the empty far field above, 35 pivots) the model turns the heading 0.4 to 2.5 times the true
  angle (rms 0.85 of the turn). The floor fit's turn is the next witness and it is a good one: in the frames of the same pivots with no far turn, a floor fit with quality of 0.3 or
  more and 12 or more inliers reads 0.94 to 0.98 of the gyro's turn within 0.4 to 0.7 degrees a frame (a pivot turns 2 to 3 degrees a frame); worse fits read 1.0 with 1.7 degrees of noise.
* **Scale.** The far turn reads **1.047 of the gyro's** over the 608 pivots (1.00 in `floor-04-pivots` and the straights, 1.05 in the exploring runs): the camera sits about 0.13 m
  ahead of the wheels, so a pivot also swings it sideways, and far points 2 to 4 m away move with that. It depends on the room (and on the mount), not on the filter.
* **Straight driving and arcs did not lose the heading.** The 100 s straight recordings end within 0 to 3 degrees. **The head's panning** (`pc`, subtracted) shows no excess in the
  numbers above (I did not split the pivots by whether the head was moving; the explorer does not pan while pivoting).

### What was changed (all behind the no-gyro state; the gyro's path is untouched)

`odometry.hpp`, `integrate_pose` and `camera_updates`; the state is "this filter has had no gyro frame for `nogyro_after_s` = 1 s" (the real IMU's first valid frame comes 0.13 to 0.2
s into a recording, so a run with a gyro never enters it). In that state, on a moving frame:

1. the heading advances by the **far turn** (less the head's) when it is valid and inside the 0.5 rad gate, times `nogyro_far_scale` = 0.955 (the measured 1.047, inverted), its
   variance `far_gap_var_` (the filter's own for the measurement) added to the heading's. As in a gyro gap (`gap_source` 1): the heading is the witness's, not `w`'s;
2. else the **floor fit's turn** (the fit that passed the filter's gate and sideways check, less the pan's share) times `nogyro_floor_scale` = 0.96 (`gap_source` 4, new);
3. else the **wheels' model**, with `nogyro_blind_rel` = 0.8 of its turn as the heading's sd (`gap_source` 3): where neither camera source has the turn, the open-loop wheels are
   not trusted (the measured rms error of the model is 0.85 of the turn; before, the heading's sd did not grow at all there).

Settings (`OdomConfig`, replay `--odom-param`): `nogyro_far_primary` (default 1; 0 is the filter as it was), `nogyro_after_s`, `nogyro_far_scale`, `nogyro_floor_scale`,
`nogyro_blind_rel`. `OdomConfig::twin()` and `twin_gyroless()` (the twin profile: the host tests' twin clips recorded without a gyro, and the scripted tours of `test_stations_bus`, which run `--no-imu`; the pre-push gate
showed the tours making 3 stations instead of 4 or 5 with the far-field heading) set `nogyro_far_primary = 0`: their bounds are the learner's. The rover profile, and the rehearsal on it (`--rehearse-real-profile`, which is what every twin row in this section ran), have the far-field heading. Not done:
a rotation-only RANSAC fit over the far corners, a larger search range or fewer pyramid levels at pivot rates, and a slower pivot in no-gyro mode: the numbers do not call for them
(90 % of pivot frames already have a far turn, and 84 % use it; the pivots that lose it lose it to an empty far field, which neither a fit nor a slower pivot would fill).

**Cost per frame.** No allocation (a few doubles and flags; the front end is not touched, so its NEON paths and allocation test are as they were). The filter's step is 2.33 us a frame
(mean, `--time`, 128 s recording) with the change and 2.34 us without, on mira; the front end is 1.0 ms a frame on the same machine. Nothing measurable.

**With a gyro: unchanged.** The front end's CSV and the filter's odom CSV and summary of 11 recordings replayed with the gyro are byte for byte the same with the change on and off (the
first version of the change differed at the first frames, before the IMU's first valid frame: that is why the state waits 1 s). `test_odometry_real`, `test_odometry_twin` and the rest of `slam-cv-test`
and `pi-test` pass unchanged; `test_odometry` has a new test, `test_no_gyro_the_far_field_carries_the_heading` (the far turn carries the heading through a pivot the model over-predicts, to 1.7
degrees where the speed state's `w` gave more than twice that; where the far turn is missing the heading's sd grows by more than the model's own).

### The real recordings, gyro withheld, before and after

Heading error against the with-gyro run (deg, end of the run and worst value), whether the pose was declared LOST, and the pivots' errors (the sum of each pivot's absolute error, and
as a share of the angle turned). "Far valid" is the share of pivot frames with a far turn.

| recording | s | pivots | turned deg | end err before | worst before | lost before | end err after | worst after | lost after | pivot err before | pivot err after | far valid in pivots |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| 20261209-204602 | 128 | 8 | 447 | -38.5 | 38.9 | no | -2.9 | 7.4 | no | 39 (8.8 %) | 12 (2.7 %) | 96 % |
| 20261209-204920 | 308 | 23 | 1475 | -119.3 | 121.9 | lost | -0.4 | 13.4 | no | 135 (9.2 %) | 39 (2.7 %) | 96 % |
| 20261209-205533 | 188 | 10 | 818 | -85.6 | 85.7 | no | 2.0 | 7.4 | no | 80 (9.8 %) | 13 (1.6 %) | 99 % |
| 20261209-205925 | 206 | 14 | 1377 | -144.7 | 145.0 | no | -23.0 | 26.9 | no | 155 (11.3 %) | 47 (3.4 %) | 87 % |
| 20261209-233118 | 308 | 17 | 1367 | -118.0 | 122.1 | no | 4.7 | 10.6 | no | 125 (9.2 %) | 23 (1.7 %) | 97 % |
| 20261209-234020 | 428 | 33 | 2626 | 91.7 | 180.0 | lost | -20.4 | 23.0 | no | 257 (9.8 %) | 36 (1.4 %) | 92 % |
| 20261210-001129 | 200 | 18 | 1146 | -120.1 | 120.4 | no | -8.3 | 9.4 | no | 114 (10.0 %) | 14 (1.2 %) | 99 % |
| 20261210-001645 | 426 | 32 | 2714 | 52.4 | 179.6 | lost | -18.7 | 23.8 | no | 309 (11.4 %) | 41 (1.5 %) | 96 % |
| 20261210-002726 | 426 | 40 | 3422 | 69.6 | 179.9 | lost | 7.0 | 8.7 | no | 306 (8.9 %) | 35 (1.0 %) | 100 % |
| 20261210-003452 | 426 | 36 | 2204 | 95.0 | 180.0 | lost | -85.8 | 87.1 | lost | 288 (13.1 %) | 107 (4.8 %) | 82 % |
| 20261210-004214 | 476 | 38 | 2722 | 4.9 | 179.9 | lost | -31.6 | 44.1 | lost | 352 (12.9 %) | 86 (3.2 %) | 80 % |
| 20261210-175939 | 111 | 11 | 783 | -69.0 | 69.6 | no | -1.3 | 2.9 | no | 65 (8.3 %) | 13 (1.6 %) | 100 % |
| 20261210-181520 | 308 | 24 | 2116 | 168.6 | 179.9 | lost | -4.0 | 5.0 | no | 211 (10.0 %) | 32 (1.5 %) | 99 % |
| 20261210-182507 | 426 | 28 | 2500 | 123.5 | 180.0 | lost | -36.1 | 37.8 | no | 245 (9.8 %) | 62 (2.5 %) | 93 % |
| 20261210-214519 | 508 | 35 | 1859 | 147.8 | 180.0 | lost | -67.3 | 179.4 | lost | 695 (37.4 %) | 384 (20.7 %) | 53 % |
| 20261210-224504 | 318 | 22 | 2031 | 92.5 | 179.9 | lost | -28.2 | 31.2 | no | 290 (14.3 %) | 63 (3.1 %) | 87 % |
| 20261211-164313 | 504 | 39 | 3642 | -92.6 | 180.0 | lost | -20.2 | 21.4 | lost | 462 (12.7 %) | 53 (1.5 %) | 91 % |
| 20261211-203012 | 543 | 36 | 2719 | 10.9 | 180.0 | lost | -5.1 | 10.7 | lost | 341 (12.5 %) | 43 (1.6 %) | 91 % |
| 20261212-164722 | 538 | 35 | 3070 | 38.3 | 179.9 | lost | -50.3 | 60.5 | lost | 335 (10.9 %) | 87 (2.8 %) | 89 % |
| 20261212-170222 | 332 | 22 | 2044 | -144.3 | 144.5 | lost | -6.9 | 7.7 | no | 155 (7.6 %) | 21 (1.0 %) | 98 % |
| 20261212-210434 | 428 | 25 | 2337 | 111.7 | 179.9 | lost | -33.8 | 33.8 | no | 269 (11.5 %) | 37 (1.6 %) | 93 % |
| 20261212-211813 | 606 | 42 | 3894 | -26.4 | 179.9 | lost | -62.9 | 62.9 | lost | 384 (9.9 %) | 88 (2.3 %) | 90 % |
| floor-02 | 90 | 0 | 0 | 2.7 | 4.8 | no | -1.7 | 3.6 | no | 0 | 0 | - |
| floor-03 | 140 | 1 | 23 | 0.5 | 10.3 | no | 10.1 | 11.5 | no | 0 (1.9 %) | 1 (2.9 %) | 100 % |
| floor-04-pivots | 75 | 9 | 1671 | -63.5 | 66.0 | lost | -16.8 | 21.2 | lost | 79 (4.7 %) | 31 (1.8 %) | 58 % |
| floor-05-straight | 70 | 4 | 169 | -3.8 | 5.6 | no | 2.6 | 2.8 | no | 6 (3.6 %) | 5 (2.8 %) | 99 % |
| floor-06-wander50 | 140 | 3 | 64 | 4.8 | 6.8 | no | 2.9 | 4.7 | no | 3 (5.4 %) | 3 (4.8 %) | 98 % |
| rec-b | 100 | 0 | 0 | -0.0 | 0.0 | no | -0.0 | 0.0 | no | 0 | 0 | - |
| starts-fwd-rev-01 | 100 | 0 | 0 | 1.7 | 1.7 | no | 1.4 | 2.0 | no | 0 | 0 | - |
| tape-leg1 | 16 | 1 | 41 | -0.6 | 2.1 | no | 2.5 | 2.6 | no | 1 (3.4 %) | 1 (2.8 %) | 100 % |
| tape-leg3 | 17 | 0 | 0 | 0.8 | 1.2 | no | -0.1 | 0.5 | no | 0 | 0 | - |
| tape-leg5 | 17 | 0 | 0 | 1.3 | 1.4 | no | -0.6 | 0.7 | no | 0 | 0 | - |
| wheels-up-03 | 75 | 0 | 0 | -0.0 | 0.0 | no | -0.0 | 0.0 | no | 0 | 0 | - |
| x-a | 31 | 2 | 229 | -13.2 | 14.5 | no | -0.6 | 1.5 | no | 15 (6.6 %) | 1 (0.3 %) | 100 % |

Over the 22 exploring runs: median end error **92.5 -> 18.7 degrees** (mean 89 -> 24, worst 169 -> 86), LOST **16 -> 7**; over all 608 pivots the error is **11.5 % -> 2.8 %** of the angle turned
(5718 -> 1377 degrees) and the turns are 99.9 % of the gyro's. The short pivot and straight recordings end within 0 to 3 degrees except `floor-03` (10.1 on a 23 degree turn that the
gyro run also ends 0.5 from) and `floor-04-pivots`, a spin-on-the-spot recording at up to 172 deg/s whose pose the *gyro* run loses too: no-gyro ends 16.8 degrees off after 1671 degrees turned.

**Why the no-gyro pose is still declared LOST in 7 of 22 runs, with end errors of 5 to 86 degrees.** The filter has nothing absolute to correct a dead-reckoned heading with, so its sd
grows with every pivot (to 21 to 29 degrees at the first LOST: 5 to 8 minutes in) and at 0.5 rad or 1 m of position it says LOST. The errors at those moments were 4 to 44 degrees, so
the sd is roughly honest; it is not a bug to tune away. The one run that is really bad is the one with the empty far field (`20261210-214519`: 384 degrees of pivot error, 20.7 %, lost at 103 s).

### The twin, same runs as the record above, with the change

Twin, `--mount new`, lab world, 300 s, `--gyro-off`, seeds 1 and 2 (runs `lab_norange_nogyro` and `lab_tof_nogyro`, `tools/nogyro_twin.sh`; rows by `tools/nogyro_twin_rows.py`, heading and
position against the twin's truth, the truth taken from the start pose). The "before" rows are the ones in the table above this section.

| run | seed | ended | coverage % | pose error at end m | heading error at end deg | before: heading error, lost, coverage % |
|---|---|---|---|---|---|---|
| camera, no gyro | 1 | the pose is lost at 174 s (run ends at 199 s) | 36.5 | 0.08 | -13.5 | 115.0, lost, 34.0 |
| camera, no gyro | 2 | the pose is lost at 247 s (run ends at 273 s) | 34.8 | 0.28 | -46.6 | -84.6, lost, 29.4 |
| ToF, no gyro | 1 | open floor the camera could not certify (290 s), not lost | 82.6 | 1.08 | -2.9 | -163.0, lost, 88.9 |
| ToF, no gyro | 2 | sim limit (300 s), not lost | 89.7 | 0.25 | +2.4 | -89.4, lost, 88.2 |

(A third camera-alone seed-2 run, from a launch of the same script that I had meant to stop, ended at 300 s with the pose lost at 283 s, heading -47.0 degrees, 43.1 % coverage:
the same outcome as the row above, the runs differ in timing only. No contacts in any run. The before rows' pose errors, 1.0 to 1.7 m, are not comparable with mine: I did not
re-derive their method, and with the twin's start offset removed these runs end within 0.1 to 0.3 m, except ToF seed 1 at 1.08 m.)

**What changed on the twin.** The pose is lost in 2 of 4 runs instead of 4 of 4, and only in the camera-alone ones, late (174 and 247 s, against the old end of those runs); the heading error is
2 to 3 degrees with the sensor (was 89 to 163) and 14 and 47 degrees camera alone (was 85 and 115). The time-of-flight maps are 83 and 90 % covered in a pose that is right
to a few degrees. The camera-alone maps are still 35 to 37 % covered and the pose is lost before the run is out.

### Plainly: is a map made without a gyro worth keeping

* **With the time-of-flight sensor, in a room like the twin's lab: yes for a short run.** Both twin runs end with the heading within 3 degrees, not lost, and the position within 0.25 m in one run and 1.08 m in the other
  (which stopped early on open floor the camera could not certify). One twin run of two seeds proves little; I would keep such a map only as a first look.
* **On the real recordings, camera only: a run of up to about 5 minutes holds the heading to within a few tens of degrees (median 19 degrees at the end of the 22 exploring runs, 17 of 22 under 35 degrees),
  and 7 of 22 runs of 2 to 10 minutes still end with the pose declared LOST.** A map drawn in a heading that is 20 to 40 degrees wrong at its end is not a map to keep or to merge with
  another: the lost runs are the long ones (4 to 10 minutes). The recordings of about 2 to 3 minutes end within 3 to 13 degrees (`20261209-204602`, `-205533`, `-001129`, `20261210-175939`); for anything longer, keep `slam_require_imu = on`, or re-localise (not done: see below).
* **A camera-poor room cannot be mapped without a gyro.** The one recording with an empty far field (`20261210-214519`) is 53 % valid in pivots and loses the pose in under two minutes. The twin's
  camera-alone runs lose it too (35 % of the floor mapped in a pose that is 14 to 47 degrees wrong).

### Does the twin's far field under- or over-state the real room?

Both, in different ways, and I cannot say which wins. The twin's far field is the true world's walls with no head pitch: far corners are there whenever a wall is in view, so its far turn is
valid more often than a real room's (which has 90 % valid on pivots in the recordings and an empty field in one of 22 runs), **over-stating** the real room; but its far turn is a pure rotation of true
geometry, with none of the real room's parallax (the real far turn reads 1.047 of the gyro's), and `OdomConfig::twin()` sets `far_turn_rel = 1.0` against the real 0.12, so the filter trusts it much
less there, **under-stating** it. The twin's camera-alone no-gyro result (heading 14 to 47 degrees wrong, LOST) is worse than the real recordings' median (19 degrees) at the same run length, which fits
a poorer far field in the twin's lab (bare walls). I would trust the recordings over the twin for the camera-alone question, and the twin only for what the sensor adds.

### Not done, and caveats

* `nogyro_far_scale` 0.955 and `nogyro_floor_scale` 0.96 were measured on the **old mast** (camera about 0.13 m ahead of the wheels' pivot, far points 2 to 4 m away). The new head has the camera
  about 114 mm up and level, and a different lever arm: the scale has to be re-measured on a new-head floor session (the replay's `--odom-param nogyro_far_scale=...` and `tools/nogyro_heading.py` print the scale estimate).* `OdomConfig::twin_gyroless()` keeps the old filter (`nogyro_far_primary = 0`): the host tests' no-gyro twin clips are bounds on the learner, not on this.
* Not done: re-localising on the map by scan matching after LOST (the "cheapest remedy" above), a rotation-only far-corner fit, pivot slowing. The numbers show the far turn is valid on 90 % of pivot frames,
  so the remaining error is the open-loop dead reckoning between and after pivots plus the room-dependent scale, not the witness's validity.
* Two other builders change `odometry.hpp` on `fix/240-tof-absent-and-sonar` and `fix/226-false-pin-new-head`; this change is contained to `integrate_pose`, `camera_updates`, the config block and the OdomOut comment.

## What was left (PR 1)

* Gap 7 (camera frames: no stale flag, a repeated frame is processed as live), gap 9 (a ToF stream of only corrupted frames is never restarted nor logged), gap 10 (ToF freshness
  from receipt), gap 11 (`tof_dump`/`imu_dump` take no `DeviceLock`): not touched; none is a few lines.
* A twin option that makes the IMU's bus reads block (gap 1 end to end on the simulator) was not added: the host test with a fake bus covers `Slam::stop()`; the service's own
  exit path (`leave()`) is exercised only on the rover.

## PR 2: the time-of-flight sensor that is not there, and the sonar that is gone

### Gap 4: the reader's state is published; "on" only after the first ranging frame

**What was wrong (the audit was right).** `meta.txt` said `tof_read = on, VL53L8CX ...` as soon as the device node opened (main.cpp); the reader's real state (starts, failed
starts, restarts, whether it ever ranged) went to the journal only (`tof_read_loop.hpp`).

**The fix.** `TofPresence` (sensor_presence.hpp), owned by `Slam`, is fed from two places: the reader loop publishes its counts after every step (`TofReadLoop::set_presence`:
running, starts, failed starts, restarts, last errno) and `Slam::push_tof` notes each ranging frame as it enters. The states:

| State | When | Words |
|---|---|---|
| off | no reader is on and the twin sends no frames | `ToF off` |
| absent | a reader is on and no ranging frame has arrived (the node opened, the start is under way or keeps failing) | `ToF absent: no ranging frame yet (starts 4, failed 4, last errno 5)` |
| on | a ranging frame within the last 1 s | `ToF on (812 frames, restarts 0)` |
| failed | frames came, none for over 1 s | `ToF FAILED: no frame for 3.2 s (restarts 1, failed starts 2)` |

These words are in the recording's `meta.txt` at the close (`tof_state`) and in each run's own recording (`run_tof`, `run.txt` `tof`), in the summary, in the journal at each run's start, and in `MapStatus.reply_text`
when a run starts and the sensor is asked for but not there (below). The start-time meta `tof_read` now says `reader started, not yet ranging: ...`, never `on`.
**Follow-up for robo-control:** a `string sensors` on `MapStatus` (the gyro's and the sensor's words, also while idle), shown by `maprun status` and the console.

**The tests.** `test_sensor_presence` `test_the_time_of_flight_sensor` (the four states and their words, with the counts); `test_recorder`: a reader that streams makes it `on` with every frame counted, a reader whose
start never ranges leaves it `absent` with `starts 1` in the summary.

### Gap 5: `slam_range_sensor = tof` with no fresh frames takes the camera's settings, and says so

**What was wrong (the audit was right).** With `tof` set the sweep narrows to 30 degrees and the look to 0.6 to 0.7 m (main.cpp), the run is labelled `tof` (`rec.range_sensor`), and the warning was printed
only for `slam_tof_read = off`: a sensor that never started, or failed, still changed the run, while the camera alone stopped the rover (the sensor's stop does act only on an answer under 0.5 s old, which was right).

**The fix.** Each run's configuration is made at its start (`ExploreService::begin_run`): when the run is configured for the sensor (`tof_range`) and the sensor has not given a frame within 1 s, the run takes the
camera's sweep half-angle and look radius (the values the settings give without the sensor, kept in `ExploreParts::tof_fallback`), its stop (`tof_range` off), is labelled `camera`, and the answer to the start
(`MapStatus.reply_text`) and the recording say `ToF absent ...; camera's rules`. A run that starts with frames arriving is the sensor's, as before. (A sensor that goes away *during* a run keeps the run's settings;
the stop already ignores a frame older than 0.5 s.)

**The test.** `test_explore_service` `test_the_tof_settings_need_frames`: frames arriving: tof, 30 degrees, 0.65 m, plain answer; reader on with no frame: camera, 45 degrees, 0.4 m, `ToF absent: no ranging frame
yet (starts 4, failed 4` in the answer and `camera` in the observer's run line; frames that stopped: `ToF FAILED`; no reader: `ToF off`.

### Gap 6: the removed sonar's State range is ignored unless the range sensor is the sonar

**What was wrong (the audit was right).** `State`'s range was fused in the filter (`odometry.hpp` sonar update, the stuck rule's `sonar_still`) and drawn by the mapper whatever `slam_range_sensor` said; only the firmware's
999 ("no range") kept it out. (The explorer already ignored it under the camera's range.)

**The fix.** `CoreConfig::use_state_range` (`!o.range_none` in main: false for `none` and `tof`): `SlamCore::on_bus` clears `have_range` on a decoded State before the filter's history and the map's tap see it: one
place for both. **The test.** `test_inputs` `test_the_states_range_can_be_ignored`: States carrying a valid range: with the flag the tap sees no range and no frame result carries one; without it all three do.

## The sensors on the bus (robo-control#205)

`MapStatus.sensors` (38) and `no_gyro_run` (39) now carry the verdicts of this document in every status, idle too (`ExploreService::fill_sensors`, encoded in `map_command_wire.hpp`).
Gyro: present (reports arriving), not configured (no IMU, no simulated gyro), absent (configured, never answered: reason `no report in N s`), failed (seen, silent now: `last report N s ago`).
Time-of-flight: not configured (no reader), absent (no ranging frame yet), present, failed (`no frame for N s`). A service with no presence to ask leaves the sensor out of the list (the console reads
that as unknown). Camera (PR 3, below): absent (no frame yet), present (a live frame within 1 s), failed (`no frame for N s`, `frames stale: N s old on arrival`, `frames repeated: not newer
than the last`). `no_gyro_run` is set from the run's declared mode for as long as the run goes on. A change of a sensor's state is a change of the status (it goes out at once); a reason's
counting seconds ride on the next one.

## What was left (PR 2)

Gaps 7, 9, 10 and 11 as in PR 1. The sensor going away *during* a run is not re-planned (the sweep and look stay the sensor's; the stop is safe). The `MapStatus` field for sensors is a robo-control follow-up.

## PR 3: stale camera frames, bad ToF frames, the frames' own time, the bench tools' lock

Host tests only; nothing here has run on the rover.

### Gap 7: a camera frame that is not live is not used

**What was wrong (the audit was right).** `Slam::frame_main` took every part of rovercam's stream as a new frame: the same frame served twice (a reconnect is served the newest frame rovercam
has, which roverslam may already have had: not so, see the last section) was recorded, decoded and given to the core a second time, and a frame captured long before it arrived was processed as the present. Nothing flagged either.

**The fix.** `CameraFrameGate` (sensor_presence.hpp), on the frame thread, before anything else: a frame that is not newer than the last one taken (the same `X-Frame-Seq` or an older one in the
same `X-Stream-Id`, or a sensor time not after the last) is **repeated**; a newer one whose sensor time is more than `Parts::camera_stale_ns` (1 s) before its arrival is **stale**. Neither is recorded,
decoded, given to the core, the keyframes or the floor: so a replay of the recording is what the run used. Each is counted (`frames_repeated`, `frames_stale` in the summary and `meta.txt`) and logged at the
1st, 2nd, 4th... A new stream id (rovercam started again) starts the numbering over. When a frame has a number and a stream id, its number alone decides whether it is new (the sensor time
only decides when there is no number), and the last sensor time kept is never later than the frame's arrival: so one frame stamped in the future cannot make every later frame look repeated.
**Not caught:** a frame with no sensor time (rovercam leaves `X-Sensor-Boot-Ns` out of a frame over 2 s old, `capture_stamps.hpp` `kMaxAgeNs`) cannot be judged stale and passes as live; the summary's
`camera_state` adds `N frames without a sensor time passed unjudged` when there were any. The 1 s bound is far above the pipeline's own delay (exposure to the core 35 ms, docs/2026-12-07-camera-range.md) and the
twin's (rendered, encoded, served on the same machine).

`CameraPresence` says whether the camera is there: `camera on (N live frames, M stale, K repeated: not used)`, `camera absent: no frame yet`, `camera FAILED: ...` with the reason (no live frame for
over 1 s, measured from the frame's own time; or what comes is stale or repeated). It is in the summary and `meta.txt` (`camera_state`, judged at the stop) and on `MapStatus.sensors` as the camera's entry
(robo-control#205 Next 2; the enum already had it, so no schema change).

**The tests.** `test_sensor_presence` `test_the_camera`: the gate's verdicts (repeats by number, by an older number, by sensor time; stale; a new stream; frames with no number or time) and the
presence's states and words. `test_recorder` `camera_gate_test`: the real `Slam` against a fake camera whose first 10 frames are 2 s old and which sends every 7th part twice: every stale and
repeated frame is found, only the live ones are recorded and reach the core, the recording holds exactly the live frames in order, and the meta has the counts and `camera on`.
`test_explore_service`: the camera's entry on the status: absent, present, failed with `frames stale`, present again.

### Gap 9: a sensor that sends only bad frames is started over, and said

**What was wrong (the audit was right).** The reader (`vl53l8cx.hpp`) restarts a ranging sensor that is silent for `stall_ns` (5 periods, at least 1 s), but a corrupted frame (the driver's header/footer
check) reset that clock like a good one, so a stream of nothing but corrupted frames was never restarted; and the loop logged restarts and failed starts only, so it was not said either.

**The fix.** The stall clock runs from the last *good* frame (or the start): corrupted and refused frames no longer hold it off. A restart because frames came but none was good is counted apart
(`Stats::bad_frame_restarts`, in `TofReaderCounts`, the loop's summary and `tof_dump --stats`) and not as a timeout. The loop logs a bad frame at the 1st, 2nd, 4th... (`dropped a bad frame (corrupted N,
refused M so far ...)`) and the restart with its reason (`the sensor sent only bad frames while ranging (restart N; ...): starting it over`). One good frame between bad ones keeps the session.
A restart counts as one for bad frames only if a bad frame came within two periods of it; one bad frame followed by silence is a silence (a timeout).

**The tests.** `test_vl53l8cx` `test_only_corrupt_frames_restart` (a sensor that corrupts every frame is restarted within the stall time, counted as a bad-frame restart and not a timeout, again
after each start while it lasts, ranging again once the frames are good; every other frame corrupted: no restart); `test_tof_source` `test_only_bad_frames` (the same through the loop: the log lines
and the summary).

### Gap 10: the time-of-flight sensor's freshness from the frame's own time

**What was wrong (the audit was right).** The frame carries its time (`TofFrame::boot_ns`: the end of its read on the rover, the twin's sensor time in the twin), but `TofPresence` noted each frame at its
arrival in `push_tof`, and the explorer measured the age of the sensor's range from when the mapper handed it over (`tof_rx_`), which is later by the mapper's wait for the frame's pose.

**The fix.** `TofPresence::note_frame(now, frame_ns)` keeps the frame's own time (its arrival when it has none or is stamped after it; never turned back by an older frame), and the explorer's
`tof_age_s` measures the sensor's freshness from `TofRangeIn::t_ns` (the hand-over, as before, when it has no time) for the outcomes that trust it: certifying a leg's floor, clearing the
camera's foot, the probe. The VL53L8CX gives no time of its own, so on the rover the frame's time is the end of its read by roverslam's reader, the earliest time there is.

**The leg stop is the exception** (from the review of PR 3). The mapper holds a frame 100-250 ms for its pose, so with the core running over about 0.5 s behind every frame would be older than `fresh_s`
by its read and the rover would no longer stop for what the sensor sees. A stop is the cautious outcome, so it still judges by the hand-over (`tof_rx_`); a frame older than `fresh_s` by its own read
at the time it is judged is counted (`ExploreStats::tof_frames_old_at_judge`, in the explore ToF summary line: `N frames judged older than fresh_s by their read`), so a run whose core lags says so.

**The tests.** `test_sensor_presence` `test_the_time_of_flight_freshness` (a frame 1.5 s old on arrival is not fresh in a 1 s window; one with no time or a future one counts from its arrival; no turning
back); `test_explorer_tof`: frames 0.6 s old by their read (over `fresh_s` 0.5) certify nothing and clear no camera foot, and are counted as old; one handed over at once but 0.6 s old by its read,
with an obstacle at 0.10 m during a leg, still stops the leg (and is counted); 0.2 s late, the sensor stops the rover as before and nothing is counted.

### Gap 11: one reader per device, the bench tools included

**What was wrong (the audit was right).** Only roverslam took the IMU's lock (a `flock` on the bus's node); `imu_dump` and `tof_dump` took none, so either could read a device roverslam was reading.

**The fix.** `DeviceLock` (single_owner.hpp) is now the device's, not the bus's: an open-file-description record lock (`F_OFD_SETLK`) on the byte of the bus's device node at the device's 7-bit address.
roverslam takes it for the IMU (0x4B) and, with `slam_tof_read = on`, for the sensor (0x29). If another program holds the sensor's lock at the start, the read loop does not touch the bus and
tries the lock again every 5 s (logged at the 1st, 2nd, 4th... try, and `the sensor's device is free now (after N tries): reading it`); meanwhile the sensor is absent on `MapStatus` with the
reason `the device is in use by another program (tof_dump?)` and `tof_read = waiting for the device (...)`, a warning. `imu_dump` and
`tof_dump` take it for theirs and exit 1, saying who may be in the way, while another program holds it. Two devices on one bus are read side by side as before (roverslam on the IMU and `tof_dump`
on the sensor: the bench's step 5 in docs/2026-12-09-tof-pi-side.md).

**The tests.** `test_single_owner` (per device: a second lock on the device refused, one on the bus's other device taken; the words; a dead holder's lock dropped); `pi/test_dump_lock.sh`
(`test_single_owner --dumps`): each tool is refused with exit 1 while its device is held and passes the lock while only the other device is held. `test_tof_source` `test_device_held_elsewhere`:
nothing on the bus while held, absent with the reason, tried again and read once free; stopped while held, nothing on the bus and said.

## What was left (PR 3)

The twin option that blocks the IMU's bus reads (gap 1 end to end) is not added. Whether rovercam can re-serve stale frames: it cannot, see the last section.

## The open questions of #240, read from source (2026-12-23)

Three of the four "not determined" points of the audit can be settled without the rover. Read: the Pi's kernel source, `rovercam` and the firmware; counted: the real recordings
of 2026-12-09 to 12-12 (their time stamps and `State` events only, no picture opened). Nothing here ran on the rover. The fourth, whether a real floor loses its pose
without a gyro as the twin does, still needs the floor.

### The clock-stretch timeout: it returns, after 0.8 s of busy-waiting per transaction

The Pi runs kernel 6.18 (docs/2026-12-04-slam-measurements.md); `rpi-6.12.y` and `rpi-6.18.y` are the same in every point below.

* `pi/board-imu.sh` loads the `i2c-gpio` overlay with the bus, the two pins and the 2 us delay. [The overlay](https://raw.githubusercontent.com/raspberrypi/linux/rpi-6.18.y/arch/arm/boot/dts/overlays/i2c-gpio-overlay.dts)
  has no timeout parameter and sets none, so [the driver](https://raw.githubusercontent.com/raspberrypi/linux/rpi-6.18.y/drivers/i2c/busses/i2c-gpio.c) takes its default, `HZ / 10`: **100 ms**.
* [`sclhi()`](https://raw.githubusercontent.com/raspberrypi/linux/rpi-6.18.y/drivers/i2c/algos/i2c-algo-bit.c) waits for the clock line in a loop (`cpu_relax()`: no sleep, no look at signals) and
  **returns** `-ETIMEDOUT` when the 100 ms are over.
* With the clock held low from the start, one transaction (a read or a write of any length) meets it **eight times**: the address byte is tried four times (`retries = 3`), each try but the last
  followed by a stop condition, and one more stop at the end. So it takes about **0.8 s, spins a core all that time, and fails with `ENXIO`**. The I2C core does not repeat it (only for `EAGAIN`).
  A line that goes low in the middle of a transaction costs two timeouts, 0.2 s.
* The other line, SDA held low, has no timeout: every bit reads as 0 and the transaction runs at its normal speed.

So no single call blocks for ever, and a signal (`SIGKILL` too) takes effect within about 0.8 s. **The minutes seen on the bench are most likely our own retries** (this is worked out, not reproduced):
`write_packet` tried a write 20 times, for a hub that is busy for some milliseconds, which is 16 s on a held bus; the driver's shutdown makes up to 12 such writes, **over three minutes**, after the
stop was asked for, and `imu_dump` ends through that shutdown. An address scan of the 112 addresses of a held bus takes 90 s by itself.

**The fix.** `write_with_retries` (`pi/imu/bno08x.hpp`) makes no other try once 100 ms have passed (`kBusHeldNs`; twenty NACKs of a busy hub take under 30 ms), and `shutdown()` gives up at the first
write that failed that slowly. On a held bus a step of the driver is then at most two transactions, 1.6 s, and the shutdown one, 0.8 s: together under `stop()`'s 4 s, so the IMU thread should be joined
and no longer left behind. The bounds of gap 1 stay as they are, for a call that really does not return. The start's probe says `absent: bus not answering` as before: a sensor that gave nothing and on
whose bus a step took 0.5 s or more is `kHung` (`imu_probe.hpp` `kHeldStepNs`), so that the service does not go on spinning a core in the kernel for a bus that is held.

**The tests.** `test_bno08x` `test_held_bus` (a bus on which each transaction fails after 0.8 s: one try a packet, no step over 1.7 s, the shutdown within 0.9 s; a hub that is only busy still gets its
twenty tries, and is written when it answers at the fifteenth); `test_recorder` `imu_probe_test` (a bus that takes 0.6 s to fail each transaction is `kHung`).

### `rovercam` cannot serve a frame again; a frame can be old only by waiting on its way

* Each frame gets its number once, when it is pushed into the ring (`frame_ring.hpp`), and roverslam's request (`/mast.mjpg`, no `?from=`) is served by `wait_newest(seen)`, where `seen` is the newest
  frame **at the moment of the request** and then the last one sent. So no frame comes twice on a connection, and a new connection starts with a frame that did not exist when it was made. **This
  corrects gap 7 above**, which says that a reconnect is served the newest frame `rovercam` has. A camera that hangs gives no frame at all: the response ends after 5 s, `/snap.jpg` says 503. Only `?from=`
  (the lab's recorder) reads older frames, which is what it is for.
* What can happen is a delay: a frame that waits in the socket because roverslam is behind keeps its `X-Sensor-Boot-Ns` and is judged stale by the gate; a frame that reached `rovercam` itself
  over 2 s late has no sensor time and passes the gate unjudged (as said in gap 7).
* **On the rover neither has happened.** The 92 recordings of 2026-12-09 to 12-12 (made before the gate, so with nothing left out) hold 286,960 frames: age on arrival median 33 ms, 99.9 % under 42 ms,
  **at most 55 ms**; none without a sensor time, none not newer than the one before.

**The test.** `pi/test_rovercam.sh`: the stand-in camera hangs; a reader that connects then is sent no frame, a snap gets 503, and when the camera goes on the next reader starts at a frame from after the hang.

### The removed Ping: 999, or an echo that never was; nothing in the firmware knows that it is gone

The firmware (`rover.ino` `servicePing`) goes on triggering D10 every 60 ms and listens for up to 25 ms with the pin an input without a pull-up. What it can report:

| On the pin in the 25 ms | `T` range |
|---|---|
| no edge, or a rise with no fall | 999 (no echo) |
| a rise and a fall under 0.1 ms apart | 0 ("blinded") |
| a rise and a fall further apart | the time over 58 us: 2 to about 431 cm |

So never above 999, and between 432 and 998 nothing. With no sensor to hold the pin it floats, and the pan servo's pulse is on the next pin, D9: the source says that this
pulse coupled into the wire (it is why the pin is held low outside the window). Every window of 25 ms has a servo pulse (every 20 ms) in it, so a coupled one would read as its width, about 25 cm with the head centred.
**On the rover it does not happen**: of the 380,806 `State`s in the same 92 recordings, all after the Ping burned, 380,804 say no echo and two (2026-12-10) say 335 cm. The recordings do not say whether
the dead sensor was still plugged in, and there is none yet from the new head (2026-12-14), whose wiring is different: look at `range` in the first one.

**What a false reading would do.** `roverslam` ignores it (gap 6). `roverd` would show it as a valid range, and the firmware would limit the forward speed (under 80 cm down to the creep at 10 cm, flag
`SLOWED`), never stop. No change is made: the readings are right as they are, and turning the Ping off in the firmware needs a flash. The slow-down and the 999 are covered by the firmware's host tests
(`test_drive_into_range` and the caps); the pin's timing is in the sketch, which has no host test.
