# A sensor is used, and shown, only while it is there and working (2026-12-15, rover-bot#240)

The owner's rule (2026-12-15): **the mapper uses a sensor, and shows it, only while it is there and working, and says so when it is not.**
The audit of #240 (a reading of cddf2f0, nothing run) found eleven places where `roverslam` used a sensor that was absent or dead. The IMU breakout failed on the bench
(SCL held low) and is unplugged until a replacement comes, so the next floor sessions run on the camera, the time-of-flight sensor and the wheels, with no gyro.
This record has one section per pull request. PR 1 (gaps 1, 2, 3 and 8) bites today; PR 2 (gaps 4, 5, 6) is at the end.

## PR 1: no IMU, a hung bus, a mirrored sensor

### Gap 1: a hung I2C bus must not hang the stop (and the start)

**What was wrong (the audit was right).** `Slam::stop()` joined the IMU thread and the time-of-flight reader's thread *before* the core, the map and the recorder
drained, and a read on a bus whose line is held low blocks in the kernel for ever (the bench: minutes, not killable). systemd then killed the service after 30 s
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
that as unknown). The camera is not judged yet. `no_gyro_run` is set from the run's declared mode for as long as the run goes on. A change of a sensor's state is a change of the status (it goes out at once); a reason's
counting seconds ride on the next one.

## What was left (PR 2)

Gaps 7, 9, 10 and 11 as in PR 1. The sensor going away *during* a run is not re-planned (the sweep and look stay the sensor's; the stop is safe). The `MapStatus` field for sensors is a robo-control follow-up.
