# SLAM — design

The rover builds a map of the rooms it drives in, keeps track of where it is on that map, explores
by itself, and keeps the map between runs. The console shows the map with labelled objects. Status
and the order of work are in [rover-bot#36](https://github.com/tomwhipple/rover-bot/issues/36); the
measurements this design rests on are in
[2026-12-04-slam-measurements.md](2026-12-04-slam-measurements.md).

## What the rover has to work with

- **The pan head** carries both sensors, 0.28 m above the floor: the camera (OV5647, 648x486 at
  15 fps, 54 degrees across, level) and one Ping))) sonar (whole centimetres, a reading every
  50 ms). The head pans +-75 degrees at 62.5 degrees per second. The reported pan angle is the
  firmware's, not a measurement.
- **No wheel encoders.** What the Pi knows about the wheels is the PWM the firmware applied and
  the pack voltage. How far that moves the rover depends on the floor.
- **An IMU is optional.** A BNO085 on the Pi's I2C adds a gyro heading and the tilt of the body.
  Everything below works without it and is better with it.
- **The Pi 4** (four Cortex-A72 cores, 8 GB) does all of the estimation and mapping. Only the
  labelling of objects runs elsewhere, on a lab machine.
- **No fiducial tags are assumed.** A tag the camera happens to see is one more landmark (see
  Landmarks).

What the sensors are like, measured:

- The sonar answers with one object somewhere in a wide cone, not with the distance straight
  ahead. A 30 cm wide bin at 0.87 m was reported across 82 degrees of pan, at the same range to
  within 3 cm, and the reading changes to the next object within one 2 degree step at each edge.
  With two objects in the cone the reading flips between them while nothing moves.
- It cannot see anything below its own height: the edge of a board on the floor, cables, paper.
- The camera sees the floor in the lower third of the frame, from about 0.75 m ahead. The carpet
  has enough texture to track.

## Programs

`roverslam` is a new service on the Pi beside `roverd` and `rovercam`, in C++, run as `robot`. It
never touches the serial port: it reads the rover's State from the bus, like any other listener,
and frames from `rovercam`. The firmware's limits stay where they are.

    rovercam ── frames (luma, capture time) ──┐
    roverd ──── State (range, pan, PWM, pack) ─┼─> roverslam ──> pose, map tiles, keyframes, events
    IMU (optional) ───────────────────────────┘        │  ▲
                                                        │  └─ Intents (only while it explores)
                                             saved maps on the Pi, copied to the lab server

*Status 2026-12-06: `roverslam` is a systemd service, `pi/roverslam.service`, installed and enabled by
`make deploy` (after `roverd` and `rovercam`, restarted on failure; since #46 it records each exploring run, see
"A recording of each exploring run" below; docs/2026-12-06-slam-pose-on-the-bus.md).
Only one `roverslam` may use the IMU's I2C bus, so `make slam-record` (the hand recording) stops the service for the length of a
recording and starts it again after. Not yet run on the Pi.*

The estimator, the map and the planner are one library with no bus, camera or clock inside it:
the service feeds it live data, the replay tool feeds it a recording, and the tests feed it the
twin. All three run the same code.

Off the Pi:

- **The console's Map tab** (robo-control) draws what `roverslam` publishes.
- **The labeller** (robo-control, on the lab server or a laptop) names what the keyframes show.
- **The recorder** stores the new messages with the session, so History shows the map and the
  estimated path beside the lab cameras' pose of the rover.

## A recording of each exploring run

Every real drive is a run of the system itself: `roverslam` as its service, started and stopped by the same `MapCommand` the
console's Map tab sends (`python -m robo.maprun explore --wait` from mira, robo-control#98), recorded by the service and judged
afterwards from the recording (`tools/run_report.py`). Not a second `roverslam` with test options, not a script that drives.

- **What is recorded.** One recording for each exploring run: it opens when a `MapCommand` Explore is accepted and closes 4 s after
  the run ends (any reason). The recorder keeps the latest 4 s of frames and IMU reports (at most 6 MB) in memory all the time, and
  the recording starts with them. Nothing else is written while the service idles (`pi/slam/run_recording.hpp`, `RunWriter`).
  `--explore` (a run begun by the service itself) records too; `--record DIR` still records the whole process, `--no-record` nothing.
- **Where.** `slam_record_dir` (`/var/lib/rover/recordings` in `pi/rover.conf` and in the code's default; `make deploy` creates it, owned
  by `robot`, and never empties it; an installed `/etc/rover.conf` from before has not got the line and gets the default; an empty
  value turns it off). `<dir>/<UTC stamp>/` (`20261208-101500`, `-2` if two begin in a second):
  - the replay files (`frames.bin`, `frames.idx`, `events.bin`, `meta.txt`), which `slam-replay` and `slam-info` read;
  - `run.txt`: `key=value` lines: the limits the MapCommand asked for and those in force (box, time limit, cruise speed), the map's id and
    directory name, `end_reason`, `end_text`, `run_seconds`, path, legs, stucks, range stops, and `state=running` until it ends;
  - `explore-trace.csv`, what `--explore-trace` writes (10 rows a second; headings and rates in radians; the columns `want` and
    `leg_m` are the heading it wants and the leg's planned length);
  - `odom.csv`, the filter's row for each camera frame in the recording;
  - `.rover-run`, the marker.
- **The budget.** `slam_record_keep_mb` (4000). Before a run's recording opens, the oldest run directories are removed until the total
  is under it. Only directories with the marker, named like a stamp, are counted or removed; a symlink is never followed, a directory
  without the marker or a file in a run's directory it did not write is left alone.
- **A failure never stops the run.** When the directory cannot be made (a read-only disk, no space), the answer to the start says
  `exploring (NOT recorded: ...)`, the log says it, and the failure counts are printed when the service stops. A write that fails mid-run
  is counted and logged, and the run goes on. The service never exits because of the recording.
- **What it costs on the Pi.** The camera's JPEGs are written as they come, not re-encoded: the bytes are the stream's, about 19.5 KB a frame
  at 15 a second, so about 18 to 19 MB a minute with the IMU reports (measured on the recording of a 30 s run: 9.8 MB in 31.7 s with
  `odom.csv`); the trace and `odom.csv` add under 0.3 MB a minute. 4000 MB holds about 3.5 hours of runs. The work is on the recorder's
  thread (`rs-rec`), off the core's and the map's: the pre-roll while idle is a copy into a ring (0.05 ms of CPU for each second of input
  on this machine) and recording is a write to the page cache (0.14 ms for each second of input, 0.01 % of a core; `test_run_recording
  --bench` measures it again). The Pi's SD card takes 0.3 MB a second. If the queue to the recorder fills, frames are dropped and counted
  (`frames_dropped_recorder_queue` in `meta.txt`), the core never waits for the disk.
- **From mira, one run.** `python -m robo.maprun explore --wait` (robo-control; `make map-run CMD="explore --wait"` there), then
  `make slam-runs`, `make slam-fetch REC=last`, `make slam-report REC=<the stamp>`. The report says how each leg and pivot went, every
  stuck and range stop with the readings that caused it, the gyro's gaps and the wheel gains, and, when a lab camera session covers the
  run (`~/lab-sessions/robo/<session>/video/lab-emeet-*`), writes the lab frames at each leg's start and end and at each stop beside it,
  so a claim of "stuck" can be checked by eye.
- **From the lab's sessions, the same run** (rover-bot#163 step 7; `slam-fetch` stays until step 10). `roverslam` publishes the run's
  record (`rec/*`) and the lab's logger records it with the mast camera's video, so `make slam-runs-lab` lists the rover runs in the
  newest lab sessions (with any holes) and `make slam-run REC=<stamp>|last` writes the run's directory into
  `~/rover-data/recordings/<stamp>/` with robo-control's reader (`python -m robo.logger.runs`), the same files `slam-fetch` copies:
  every tool here reads `REC=<stamp>` unchanged. It never writes over a run: beside a `slam-fetch` copy it writes `<stamp>-lab` and
  compares the two file by file. A run with holes is refused, naming them, unless `ALLOW_HOLES=1`. `SESSION=auto` (the default) reads
  the sessions that span the run's time, `SESSION=name` one by name. On mira the sessions are `~/lab-sessions/robo`; on the Mac
  (`LAB=bus`, the default where that directory is missing) the lab's session service fetches them, video included, into
  `~/robo-sessions/lab/robo` first. `tools/slam_run.py` has the details; `tools/test_slam_run.sh` checks it in pi-test.
- **The tools read the lab's sessions** (robo-control#137 Next 3). `REC=` and `RECS=` of `slam-report`, `slam-info`, `slam-replay`,
  `slam-home-marker`, `slam-home-fix`, `slam-landmarks-truth`/`-triangle`, `slam-live` and `range-study` take each run from the lab's
  sessions as `slam-run` does, into `~/rover-data/lab-runs/<stamp>/` (`SLAM_LAB_RUNS`; extracted again only when its sessions have
  changed), whether or not a `slam-fetch` copy is there; the report's second line names the sessions and the holes. Only when the lab
  cannot give a run (no session holds it, a session cannot be read, it has holes and `ALLOW_HOLES=1` is not given, or the name is a
  recording made by hand, as all of `range-study`'s are) is the `slam-fetch` copy in `~/rover-data/recordings` read, and then two
  `slam-view: FALLBACK:` lines say so with the reason (the report says it too: "from a copy of the rover's own run directory"). For
  `REC=last` that is the copy of the run the lab named last; when the lab names none, the newest copy, and it says that this is a guess.
  That fallback goes with `slam-fetch` at step 10. `DIR=`/`DIRS=` read directories as they are.

## Time

Everything `roverslam` fuses is stamped on the Pi's boot clock: a frame's exposure start (the
sensor timestamp), a State's arrival from the firmware, an IMU sample. The wall clock is used only
for what leaves the Pi. The wall clock starts from the aLaMode's battery-backed clock
(`pi/board-clock.sh`) and NTP then corrects it; a step in it therefore cannot shift a frame against
the telemetry.

## Where the rover is: odometry

*Status 2026-12-06: built in `pi/slam/odometry.hpp` (one shared deadband, a gyro bias, STUCK and SLIP) and
tested against the twin only; numbers in docs/2026-12-06-slam-odometry-twin.md. The pose is published on the
bus (`robot/<id>/pose`, below) and `roverslam` is a service on the Pi (see "Programs"); both are proven on the
twin and by the cross-build, and have not run on the Pi.*

*Status 2026-12-09 (#39, #42): the camera's attitude is a function of the pan in the front end's floor fit, the far-field turn and the
floor follower (`slam_cam_mount = pan`, the real rover's default; the twin's camera is level). The gyro's pitch and roll are taken out of the
floor pairs in the camera's own frame at the pan; with that the front end reads the taped drives at 0.98 of the tape with no factor, and the
filter's floor scale is 1.15. See [docs/2026-12-07-measured-camera.md](2026-12-07-measured-camera.md) and
[docs/2026-12-09-measured-camera-adopted.md](2026-12-09-measured-camera-adopted.md).*

A filter holds the pose (x, y, heading), the forward and turning speeds, and the **surface
gains** (below). It predicts from the wheels and is corrected by the camera, the sonar and the
IMU.

**From the camera.** Corners are tracked from frame to frame (pyramidal Lucas-Kanade) in two
bands of the image:

- Above the horizon, points are far away, and their sideways shift is the rover's turn. This is
  the best-measured quantity the rover has without a gyro.
- Below the horizon, points lie on the floor. With the camera's height and tilt known, a floor
  point's pixel gives its position on the floor in metres, so the tracked floor points give the
  rover's motion over the ground directly, in metres, with no scale to guess. A robust fit
  (RANSAC) throws out points that are not on the floor.

While the head pans, the image turn is the rover's turn plus the head's; the rover's own turn then
comes from the wheels and the IMU, and the image measures the head. The rover does not sweep the
head while driving (see Rhythm), so the two rarely mix.

**From the wheels.** A motor model turns applied PWM and pack voltage into wheel speeds:
`speed = gain * (volts - deadband)`, where `volts = (pack - 2.6) * |pwm| / 255`. Left and right
have their own gains, so a rover that curves is modelled as one that curves.

**From the sonar.** Driving squarely at a surface, the change in range is the distance driven. It
is used only while the reading stays on one object (no jump) and as a check on the camera's scale. It teaches the motor model's gains
only while the stall window (below) holds enough of the model's travel to judge: used frame after frame driving at a surface, it does; in the
odd burst of two or three frames (a held body that shakes), it only corrects the speed.

**From the IMU, when fitted.** The gyro gives the turn rate between frames, during fast pivots
when the image blurs, in the dark and while the head pans. The tilt corrects the floor geometry
when the body pitches, and a pitch step marks a kerb being climbed. The spare BNO085 goes on the
Pi's own software I2C bus on GPIO4 and GPIO17 (`/dev/i2c-3`, set up by `pi/board-imu.sh`), not on the
hardware bus 1 that the board's clock uses: the motors' noise on bus 1 made the IMU's reads fail and its hub
restart ([the measurements](2026-12-07-imu-own-bus.md), [wiring](img/imu-wiring.svg), #43).

### Surfaces

The floor decides how far a PWM value moves the rover, so the motor model's gains and deadband are
states of the filter, not constants. The camera measures the real motion; the filter moves the
gains to match. On a change of floor (carpet to the board, a rug) they settle within a few
seconds of driving.

- With the camera unusable for a moment (blur, a blank wall close up, darkness), the wheels carry
  the pose with the gains just learned, and the uncertainty grows honestly.
- The gains are written into the map as a **surface layer**: each cell remembers the gain seen
  there. Driving back onto a mapped surface starts from its remembered gain.
- **Stuck:** wheels driven, the camera sees no motion, the range does not change (and the IMU is
  still). `roverslam` raises a `STUCK` event, marks an obstacle in the map at the front of the
  body (something the sonar cannot see), and the explorer backs away. The camera's evidence is
  positive only: a floor fit near zero is rest only when the gyro's band, after 1.5 s of drive with
  the head still, does not say the body is rolling (at or over 0.016 rad/s), and a STUCK the
  camera raised ends when six poor fits in a row all read forward (median over 0.08 m/s), so a
  creep the fit under-reads (2 to 3 mm a frame against its own 2 to 3 mm of noise) is not stuck and
  an acceleration out of it is not held at zero (`docs/2026-12-09-false-stuck.md`).
- **A stall STUCK does not see:** the body held on the spot but shaking, so no fit reads rest. While the forward measurements used (the floor's
  forward fit, the sonar's range-rate) read under 0.3 of the motor model's travel over their last six frames (within 1.5 s), the gains do not
  learn, and what those frames taught is undone when it is seen; the hold ends when they read over 0.45 of it (`gain_stall_share`,
  [2026-12-21-final-leg-stall.md](2026-12-21-final-leg-stall.md); 0.3 against 0.2 on the twin's held legs:
  [2026-12-23-stall-share-and-leg-gain.md](2026-12-23-stall-share-and-leg-gain.md)). A grip inside the gains' band never reads under 0.48 of the model.
  On the real floor it also fires on some slow creeps, with no material effect on the pose
  ([2026-12-22-stall-window-real.md](2026-12-22-stall-window-real.md)); `slam-replay --stall FILE` writes it frame by frame.
  With fewer fits than the window needs (40 mm of the model's travel) it cannot judge, and each fit teaches: on the twin a few fits in a hold took the gains to
  the band's floor. `gain_low_judged` (off) holds back the ones that read a stall ([2026-12-25-gains-in-a-hold-no-range.md](2026-12-25-gains-in-a-hold-no-range.md)).
- **Slip:** the wheels are driven harder than the motion seen explains, short of stuck. The
  uncertainty is raised and the surface cell is marked.

## What is around it: the map

A grid of 5 cm cells holding the log-odds that a cell is occupied, in tiles of 64 x 64 cells
that are created as the rover reaches them, so the map grows through doorways without a size
chosen in advance. Layers on the same grid: surface gain, obstacles found by getting stuck, and
how often a cell was seen.

**Sonar.** A single reading says: nothing nearer than r anywhere in the cone, and something at r
somewhere on the arc. One reading therefore clears the cone weakly and marks the whole arc weakly.
The information is in a sweep: as the head turns, an object holds the reading constant across a
window of pan angles and then lets go. Each such window (a region of constant depth) is one
object at that range; its edges, pulled in by the half-width of the beam, are the object's edges.
Sweeps are turned into these arcs first, and the arcs are what marks the map. Readings that flip
between two ranges are two arcs, not noise. The beam's width against range and target is a
measured table, not a constant.

**Camera.** The floor in front of the rover is followed up the image until it stops looking like
floor (colour and texture learned from the patch just ahead of the wheels, where the rover has
just driven). The point where it stops is the foot of an obstacle, and its pixel gives its
distance. This sees what the sonar cannot: low things, cables, the edge of a board, and it has the
narrow beam the sonar lacks, so it finds the true width of a gap or doorway. It marks free floor
strongly and obstacle feet weakly, since a change of floor colour is not an obstacle; the surface
layer and a careful approach settle those.

*Status (2026-12-06, #44):* built, in `roverslam --floor` (**off by default**) and `slam-replay --map --floor`
([docs/2026-12-06-floor-follower.md](2026-12-06-floor-follower.md)). The camera keeps its own layer, fused with the sonar's so that it never
lowers a sonar cell held at 8 or more (the planner's occupied); weights are full to 0.7 m, fall with the tilt error beyond, and nothing is
marked past 1 m. *The camera as the only range sensor (2026-12-07, #123, [docs/2026-12-07-camera-range.md](2026-12-07-camera-range.md)):* measured against
the tape and the sonar, the boundary is a range to about 1 m (+-0.1 m inside it) with the measured camera (the old mast's: 0.165 m up, 4.7 degrees up; the level model reads
0.3 to 0.5 m too near), blind nearer than 0.55 m from the lens (the old mast's; the new pan head, 0.119 m up and level, the ruler's figure since 2026-12-17 (design 0.114 m, 2026-12-14): 0.31 m, and a floor point 1.39 times
as uncertain at the same distance: [2026-12-14-new-head-geometry.md](2026-12-14-new-head-geometry.md), which also says which numbers follow the mount), and fails safe on a carpet lit differently from the one it learned (the exposure
compensation, opt-in, takes most of that back). `slam-replay --range-csv` and `make range-study` reproduce the tables. **No range sensor:** `slam_range_sensor = auto | sonar | none` (`roverslam --range-sensor`;
the default `auto` is `none` on the real rover, whose Ping))) burned on 2026-12-07 and `make deploy` never overwrites `/etc/rover.conf`, and `sonar` on the twin profile
and under simulated sensors; an explicit key or flag wins; the start-up line says which and why) makes the camera the explorer's range (stop at 0.62 m plus 0.5 s of
the speed it really drives, at least 0.20 m/s, slow at 0.90 m plus the same, 0.10 m/s asked, short pulses where the stop distance would pass the 1.0 m the camera is
trusted to, a leg ends after 0.30 m the camera has not vouched for), lets the mapper mark free floor beyond 0.75 m only after a nearer view, declares the blind strip ahead of the lens free until the rover has moved 0.15 m (`slam_start_strip = declare`; `seen`, off,
declares only what the picture looked over at floor, so a post standing there is not called free, but the rover too often does not leave its start: [2026-12-27-thin-posts.md](2026-12-27-thin-posts.md), [2026-12-27-strip-batch.md](2026-12-27-strip-batch.md); `slam_start_creep = on`, off, then creeps 0.20 m out of a start with no leg to offer, which cures that and still leaves too many posts hit: [2026-12-28-creep-first-leg.md](2026-12-28-creep-first-leg.md), [2026-12-28-creep-batch.md](2026-12-28-creep-batch.md); a wider clearance from the cells left unknown does not pay either: [2026-12-29-start-clearance.md](2026-12-29-start-clearance.md); with the new head a post 0.45 m from the start is hit in 3 of 88 twin runs and one at 0.30 m in 17 of 64, which `seen` does not cure: [2026-12-29-new-head-post.md](2026-12-29-new-head-post.md), nor a clearance from only the cells where a picture showed something standing: [2026-12-30-strip-blocked.md](2026-12-30-strip-blocked.md)), learns the floor's colours from the start's lower picture without a narrow upright thing standing in it, whose colour would
be floor for good (`slam_start_learn = floor`; `patch` learns all of it: [2026-12-27-start-patch.md](2026-12-27-start-patch.md), [2026-12-28-start-leg-batch.md](2026-12-28-start-leg-batch.md)), slows the station sweep to what the camera can use, and
ends a run with no camera evidence as "no camera evidence: nothing seen", never "explored"; the design and the twin's numbers are in the document
above ("The mode"). The explore rate on the camera alone (where the time goes: 70 % standing at stations, 60 % of it the head sweeping; legs of 0.25 m; what was
changed and what was not; what to expect in ten minutes; what a time-of-flight sensor would change) is in `docs/2026-12-08-camera-explore-rate.md`. With the camera as the range,
a run that ends with open floor it could not certify says so ("open floor the camera could not certify: N frontiers ..."), and is not "explored".
**The camera's marks** (#159, [docs/2026-12-14-stale-marks.md](2026-12-14-stale-marks.md)): a camera stop leaves a no-go capsule where it stopped. A capsule the camera made (and a leg's
refusal mark) is lifted by three frames in a row, head centred, whose bottom row is floor and whose floor is followed clear 0.10 m past it (`mark_contra_frames`);
STUCK, push, tilt, sonar and time-of-flight marks never are. A "no floor in the picture" stop's capsule is also a **face** that the explore service carries to the
next runs of the map while it runs (the floor model that refused the picture lives as long): an exploring run starts with them as marks, a go-home run keeps them
without planning round them, and only a contradicting frame or a probe that crossed one forgets it (`carry_faces`; `run.txt` counts `marks_lifted`, `faces_marked`,
`faces_carried`).
**How the camera draws a wall** ([docs/2026-12-23-frame-thickness.md](2026-12-23-frame-thickness.md)): a foot marks one cell, from its row away from the rover, and the cells between the certified floor
and the foot are left as they are. In the twin the drawing stands 6 cm (walls) to 8 cm (a door frame) into the free floor, mostly from the range error of the foot; the layer also takes the lens to
be on the pan axis, 27 mm behind its place. `sim/wall_thickness.py` measures it on a recording that has the truth.
**What the camera believes, shown (#123, robo-control#125).** With the floor layer on, `roverslam` publishes `CameraView` on `robot/<id>/map/camera_view` (about 4 a second, `slam_camera_view = on|off`, default on, `slam_camera_view_hz`, and one at each camera stop decision) so the console can draw the floor-end line, the corridor, the stop line and the ranges over the video. It is built from what the layers already computed for the frame: the mapper copies a fixed 480-byte struct of per-band results (state, foot or reach row, range, lateral place) in the pass that makes the range layer's points, with no second look at the image and no allocation; the explorer notes its rule's numbers (`CameraStopNote`); `rs-map` builds the message in the same pass (the camera's pan is the frame's), and the bus thread encodes it (`pi/slam/camera_view.hpp`, hand-written, byte-identical to the library's). Typical size 575 bytes (largest allowed 1048). On the host the per-frame fill costs 0.37 us, a message 0.4 us to build and 0.4 us to encode; the twin's camera-only run (`lab_norange`, 90 s) published 358 messages at 3.97 Hz.
**A time-of-flight sensor beside the camera (2026-12-09, #143, [docs/2026-12-09-tof-slam-side.md](2026-12-09-tof-slam-side.md)):** `slam_range_sensor = tof` (or `auto` with the twin's `--sim-tof` frames;
the real rover's default stays the camera until the part is fitted and proven) adds a VL53L8CX (8 x 8 zones over 45 degrees, to 4 m) on the pan head at the lens's height (0.119 m by the owner's ruler, 21 mm to the left of the camera's pan axis; 0.165 m on the old mast), level.
`tof_geometry.hpp` says what each zone's return means (floor where it should be, nearer than it, a drop, overhead, nothing); `tof_map.hpp` folds the 8 columns into rays that free
floor to what they certified (the lower rows to 0.46, 0.66 and 1.12 m, a level wall to 4 m) and mark the end of an obstacle with the cone's width, in the sonar's grid so that the camera's fusion applies unchanged
(floor rows paint no wall; a zone with no target frees 0.30 m at most; a frame with nearly no target frees only that); `tof_stop.hpp` stops the rover at 0.18 m from what the sensor sees in the body's corridor (main's rest gap 0.08 m, the sensor's 0.035 m lead, the close approach's 0.33 s run-on at 0.2 m/s; its clearance and corridor are main's too),
and the sensor's clear ranges certify the leg's floor in the close approach's memory,
and a camera foot the sensor corroborates is not stopped at the camera's 0.62 m; what only the camera sees (a cable, a flat dark patch) is still the camera's stop, at the camera's distance. On the rover `roverslam` reads the sensor itself
only with `slam_tof_read = on` (default off; `pi/slam/tof_read_loop.hpp`, [docs/2026-12-15-tof-in-roverslam.md](2026-12-15-tof-in-roverslam.md)), and every frame read is recorded
and published in the run's record for the console whatever the map does with it: reading the sensor and using it are two settings. Frames are recorded (`kEvTof`) and replayed
(`slam-replay --map-param tof=1`); the twin models the sensor from the datasheet (`sim/tof_model.py`, `--range-model tof --sim-tof`, 8x8 at 15 Hz, 8x8 at 5 Hz, 4x4 at 10 Hz).
On the real floor: about 85 % of columns right by eye, 13 % stopped early, 1.7 % run on (pale objects on pale carpet).
On the twin its first design erased walls (a dark skirting taken for floor); the fixed one is neutral in the scores and in one exploration
run reached 95 % in 60 s against 240 s: not enough evidence to turn it on, so it is off. About 0.4 ms a frame on mira, 3 to 5 ms expected on the Pi, four frames a second. Not run on the Pi.

## Rhythm: drive, stop, sweep

The head cannot sweep fast enough to map while moving, and the camera measures motion best with
the head still. So the rover drives a short leg with the head forward, stops, and sweeps. Each stop
is a **station**: a sonar sweep turned into arcs, and a few keyframes across the sweep with their
corner descriptors. Stations are the nodes of the map's skeleton.

*Status 2026-12-06: `pi/slam/station.hpp` finds them (rest 0.4 s, within 8 cm and 8 degrees, a sweep of 100 degrees
with 30 sonar readings, no repeat within 15 cm and 30 degrees); on floor-02, -03 and -06-wander50 it finds 1, 2 and 3
stations, one for each place scanned. Rule and counts in
[2026-12-06-stations-keyframes-saving.md](2026-12-06-stations-keyframes-saving.md).*

### With a run and without one (rover-bot#46)

The mapper's per-frame and per-pose work is not gated on a run: the pose, the floor model and its certification by being driven over, the
occupancy cells and the obstacles are drawn whenever the rover moves, whoever moves it. Only the station rule needs a stop and a head
sweep, and only the explorer sweeps. So with a person driving, floor and obstacles were always drawn, but no keyframe was made and nothing
was labelled. Now (`pi/slam/view_keyframe.hpp`, `hand_drive.hpp`, `Keeper::on_view`):

- No run and the rover moves: an **episode** begins, "mapping (driven by hand): N keyframes, N tiles, N m" shows in MapStatus's `end_text`
  and the log, and the on-rover recorder records it like a run (`started_by` "hand drive (no run)"). It ends after `idle 20 s`.
- A **view keyframe** is the current frame at the current pan, taken only when sharp (speed at most 0.10 m/s, turn at most 20 degrees a
  second, head at most 20 degrees a second): at a stop of a second where the view is new (0.15 m or 30 degrees from the last keyframe or station),
  and on the move every `slam_view_d_mm` (500) or `slam_view_deg` (30), never two within `slam_view_gap_ms` (2000). It is announced as a
  station's keyframes are, with the station id 0xFFFFFFFF, so the labeller and the keyframe mirror take it. No stop rule acts on a person's driving.
- A view is **not a station**: it has no descriptors (so no landmark matching) and no node in the pose graph. A single view cannot give the
  wide baseline matching needs, and a node made from one would pull the graph. A stop with a wide head sweep, by the person or not, makes a
  normal station as ever. Matching the views as graph nodes was tried by replay and is not worth it ([2026-12-23-place-floor.md](2026-12-23-place-floor.md)).
- Settings: `slam_view_keyframes` (0 turns it off), `slam_view_d_mm`, `slam_view_deg`, `slam_view_gap_ms`. Cost: 37 ns per State and pose on mira
  (`test_view_keyframe --bench`); a view's JPEG write and a commit at most every 10 s run on the map thread, no per-frame allocation.

## Staying right: correction

Odometry drifts. A pose graph over the stations is corrected by:

- **Keyframe matches.** A station's keyframes are matched (ORB descriptors, checked
  geometrically) against those of stations nearby and of stations that look alike. A match gives
  the bearing change, and with two or more matched stations the position. A match that disagrees
  with the estimate's own placement of the station by more than the leg's uncertainty allows (its
  heading, or its place off the claimed direction) is refused (`station_match.hpp`
  `odometry_disagrees`): in repeated texture a wrong motion fits the pictures as well as the true one.
  Two stations are matched only when their keyframes look the same way (no pair whose views are over 15 degrees apart has been
  accepted), and a station faces the leg that brought it. The **match look** (`explorer.hpp` `MatchLookConfig`,
  `slam_explore_match_look`, off by default) is a second sweep for that: after a station's sweep, when an earlier station within
  0.8 m looked another way, the rover turns in place to that station's heading and sweeps again, so the new station's keyframes
  look where the earlier one's did. At most one look in three stations
  ([2026-12-21-station-overlap.md](2026-12-21-station-overlap.md)). Two views of one wall are often refused by the geometry checks. The checks stay as they
  are: where the wall's texture repeats, the matches do not hold the direction of the move, and taking such pairs for their heading alone did not bring the
  graph nearer the truth ([2026-12-22-aimed-pairs.md](2026-12-22-aimed-pairs.md)). A pair gives heading and direction, not length, and most of the
  stations' place error is the length of the drives: on the twin even perfect pairs of this kind would take under a tenth off it
  ([2026-12-22-graph-gain.md](2026-12-22-graph-gain.md)).
- **Sweep fit.** A station's arcs are fitted to the map built so far. Weak alone, useful to
  refuse a wrong keyframe match.
- **Landmarks.** Things recognised with a known size give range and bearing. A tag (the lab's
  36h11 family) is the first kind; none is required. If tags are allowed later: four to six of
  80 to 100 mm, at camera height on walls and beside doorways, with ids apart from the lab's;
  their positions need not be measured.

After an applied correction the map already drawn follows the stations (`slam_corrections_redraw`,
default `reanchor`): the mapper keeps a ledger of what it drew between each two stations (an epoch: the
leg and the stop with its sweep, as differences of the sonar's grid and the camera's layer), and each
epoch is moved by what its two stations moved since it was drawn, blended along the leg; the grids are
made again from the moved epochs and the published grid from them. With nothing moved the ledger
gives the grid back bit for bit. The saved map a run continues is never moved, nor are the surface,
stuck and off-limits layers. The other way, `sweeps`, redraws the grid from the stations' sonar arcs
only (the legs and the camera's floor are lost). Record:
[2026-12-15-reanchor-redraw.md](2026-12-15-reanchor-redraw.md).

**What a correction does to the filter (2026-12-08, #45; `--pose-fix off|shadow|on`, off by default).** Two frames, as before: the
filter's (odometry, continuous, never jumps) and the map's (`map_pose = C o odom_pose`, where `C` is the graph's correction). Both stay.
An accepted match that passes the *fix gate* (`corrector.hpp` `FixGateConfig`: a heading-only match of at least 120 inliers in 30 cells,
confirmed by a second keyframe pair, its heading within 3 sd of the gyro's, and the place within 11.8 chi-square of what the odometry
says; a match with parallax carries a direction that is not trusted and is never a fix) does two things. (1) In the graph it adds a *near*
edge, "station j is within 0.15 m of station i" (`PoseGraph::add_match(..., near_sd)`), which moves `C` and the map. (2) It posts a
`PoseFix` (`odometry.hpp`: rows on x, y and heading with their variances, in the filter's axes) through a one-slot mailbox
(`fix_slot.hpp`, one atomic load per frame on the core thread) and `OdometryFilter::apply_fix` lowers the filter's COVARIANCE by a
consider-style Joseph update with a pose-only gain, after a chi-square gate against the filter's own covariance (a refusal changes nothing).
The filter's MEAN, the pose it reports and the explorer drives on, is not moved: the mean of the correction lives in `C`, so the two frames
keep the one relation they had and no continuous quantity (speed, gains, bias) is disturbed. The heading row is used only when the
filter's heading sd is at least 0.02 rad (the gyro's heading is better than a picture's 2 degree floor; with the gyro away it is not).
UNCERTAIN and LOST are read off the covariance every frame, so a fix that lowers the sd clears them; with `--pose-fix on` a LOST pose still
makes a station (`StationConfig::lost_ok`) so a match can find it again. Every refusal is counted with its reason (`pose_fix_refused: ...`
in the status, the `fix_why` column of the corrections trace, `pose fix refused:` lines in the log). Evidence and limits:
[2026-12-08-pose-corrections.md](2026-12-08-pose-corrections.md).

*Status 2026-12-14 (#45, the twin's wrong accepts): they were matches to repeated texture that a wrong motion explains, and nothing in the pictures
alone told them from right ones; their placement against the estimate's did. With the odometry gate the 2026-12-12 truth table's wrong accepts fall from
27 of 105 to 3 of 79 (76 of 78 right ones kept, the table re-judged), a second twin corpus's from 17 of 46 to 8 of 37 (all 29 right ones kept). The rest
are heading errors of 5 to 8 degrees and directions under 0.2 m. Not at the bar; corrections stay off:
[2026-12-14-wrong-accepts.md](2026-12-14-wrong-accepts.md).*

*Status 2026-12-23 (#45): the gate's place floor is 0.2 m (`odo_place_floor_m`; it was 0.4, which let any direction through between stations closer than that).
On 38 held-out twin recordings wrong accepts go from 16 of 234 to 11 of 229, all 218 right ones kept; the real runs are unchanged. Of the 11
left, 4 are headings over 5 degrees off and 7 directions, 5 of them between stations under 0.25 m apart: [2026-12-23-place-floor.md](2026-12-23-place-floor.md).*

*Status 2026-12-15 (#45 Next 0): the heading errors of 5 to 8 degrees sat on legs the estimate knew well; the gate's heading test now scales the filter's
leg sd by 2.5 (it read that much too small; part of that was the twin's gyro: [2026-12-23-filter-sd.md](2026-12-23-filter-sd.md)) and drops its floor to 4.5 degrees and its k to 2 (`odo_head_floor_deg`, `odo_head_k`, `odo_head_leg_gain`).
Over the 16 twin recordings with truth that are left, wrong accepts 9 of 54 to 4 of 49, all 45 right ones kept. Directions under 0.1 m are already
ignored by the corrector; none changed: [2026-12-15-remaining-accepts.md](2026-12-15-remaining-accepts.md). On 390 twin recordings from after
2026-12-17, 1.5 in place of 2.5 refuses 1 wrong pair and 5 right ones: [2026-12-23-stall-share-and-leg-gain.md](2026-12-23-stall-share-and-leg-gain.md).*

*Status 2026-12-10 (#45, real baselines and real drift): the five home-map runs (75 m, the pose 0.13 to 1.76 m off the triangle) are the first real
truth at real baselines. Of 780 station pairs the matcher accepted 50, all with views under 15 degrees apart; at 0.3 to 1.5 m 21 of 473 (none at
0.7 to 1.5 m), 2 of them wrong, 76 % within 2 claimed sd: the issue's bar (30 accepted, none wrong, 90 %) is NOT met, and corrections are not applied.
What stops it: stations a metre apart no longer look at the same floor (views over 15 degrees apart match 2 features), the carpet gives few features,
and the near-planar and narrow-band rules refuse most of the rest. Run on the five recordings in order (corrector on, home fix unseen) the triangle
came back from 0.55 / 0.98 / 1.55 / 1.76 m to 0.40 / 0.46 / 0.56 / 0.73 m (runs 2 to 5), 9 of the 10 judged corrections nearer. The corrector runs
in SHADOW on the real rover by default (`slam_corrections = shadow`: `corrections.csv` and `corr_*` in `run.txt`, nothing applied), and the home fix
stays on with it: an agreed sighting is an anchor (a prior) of the same pose graph on the station made next, so the frame moves once. Tools:
`make slam-landmarks-truth`, `make slam-landmarks-triangle`. [2026-12-10-landmark-matching-real.md](2026-12-10-landmark-matching-real.md).*

*Status 2026-12-07 (#45, real truth): the matcher judged on 136 real pairs from the printed board's truth (`slam-match-real`): masked, through
the head's mount, 25 accepted, all headings within 3 deg, claimed sd too small (68 % within 2 sd) until the new 2 deg / 5 deg floor (100 %);
the mount is needed (`slam_cam_mount = pan`, now used by the station matcher); the 60 degree span rule costs most real pairs but must stay.
Corrections stay off: the real pairs are all under 16 cm: [2026-12-07-match-real.md](2026-12-07-match-real.md).*

*Status 2026-12-07 (#45): a truth harness (`make match-truth`, opt-in) judges the matcher on the twin: baseline 12 accepted of 96
pairs, all wrong; after the head-pan model, horizon/self-twin/cells filters and an honest prior sd, 14 accepted, 11 good, 3 wrong,
sd not yet honest, sonar length only when its margin is 60. Corrections stay off:
[2026-12-07-match-truth.md](2026-12-07-match-truth.md).*

*Status 2026-12-06 (second slice of #45, PR for `feat/45-station-matching`): the LIBRARY is built and tested, none of it
is wired into `roverslam` yet. `match_geometry.hpp` (heading change and direction of the camera's move from matched
rays, RANSAC, refusals), `station_match.hpp` (descriptor matching, screening, pair matching), `sweep_check.hpp` (the
sonar veto), `pose_graph.hpp` (robust station graph solve), the `slam-match` replay tool, and the numbers on the five
real recordings. Live corrections are wired (`--corrections`, off by default: pose
`map_pose` against `odom_pose`, the redraw, match edges, the graph in the saved revisions, the explorer's re-plan; see
[2026-12-06-live-corrections.md](2026-12-06-live-corrections.md) for what the twin showed: the real matcher finds no true matches on the twin's
pictures yet). Not built: starting on a saved map and joining, the twin's loop-closure evidence. See
[2026-12-06-station-matching.md](2026-12-06-station-matching.md). The camera's pitch and roll (the first matching run's
wrong-tilt signature) are estimated from the matches: roll +1 degree, pitch 0 +- 4, so the floor follower's 1 m cap
stays: [2026-12-06-mount-calibration.md](2026-12-06-mount-calibration.md).*

**Starting on a saved map.** At start the rover sweeps once and matches the station against the
saved ones. A match places it on the old map and the session extends it; no match starts a new
map, which is joined to the old one when a later station matches.
*Status 2026-12-18 (rover-bot#45): the matching is built as a library and an offline tool (`pi/slam/map_find.hpp`, `make slam-find
ARGS="--station ID MAP_DIR [FROM_MAP_DIR]"`) and is NOT used by the start: the bar was no wrong "found" on held-out maps, and it gave 4 in 285 finds
on the twin (about 1 m off, along a wall whose texture repeats; away from the runs' common start 4 in 87, with 2.2 % of trials found) and at least 2 on real maps. The start rule under "Keeping the map" stands. Measured, and what
would change it: [2026-12-18-find-on-map.md](2026-12-18-find-on-map.md).*

**The home marker as a fix** (rover-bot#149, [2026-12-09-home-fix.md](2026-12-09-home-fix.md)). A map begun at home
(`slam_home_marker`, kept in the manifest as `home 0|1`) has the yellow tape triangle at its origin, map +x toward its
point. The detector ([2026-12-09-home-marker.md](2026-12-09-home-marker.md)) runs on frames the front end already decoded,
3 a second at most and never on a late frame. Four sharp finds within 1.5 s that agree on the triangle's place, and whose
implied error is inside `min(2.0, 0.15 + 3 sd + 0.08 d)` m (sd the filter's, d the path since the last fix), are a fix: a
rigid shift of the map frame, held until the rover stands and then applied like a station's correction, with the heading
when three finds read the point and agree within 3 degrees. The map already drawn is not redrawn: it keeps the drift it
was drawn with. The fix and the landmark corrector are not exclusive: with the corrector applying, the sighting is an anchor of its graph and
the graph's solve moves the frame (never two jumps); with the corrector in shadow the fix moves the frame as above.

## Exploring

The explorer runs on the Pi, in `roverslam`, and holds control as an agent like any other
controller: taking it only when free, giving it up to a person at once, ending with HOME and
RELEASE. It picks the nearest frontier (free floor next to unknown) it can reach, plans over the
grid with the body's radius, drives a leg, stops and sweeps. It prefers floor the camera has seen
free, approaches unknown floor at the creep, treats `STUCK` as an obstacle, and stays out of
cells marked by a person as off limits. A doorway is a gap the camera sees as free floor between
two obstacle feet wide enough for the body, whatever the sonar's wide beam says about it.

*Status (rover-bot#46, first slice):* the control client, the planner and the safety rules are built and tested, and the
rover explores one room on the twin. **From the console (2026-12-07):** the explore service is always in `roverslam` (bus and
map on), idle, and the console's Map tab starts and stops it over the bus (`robot/<id>/map/command`, status on
`robot/<id>/map/status`; [2026-12-07-explore-control.md](2026-12-07-explore-control.md)); `roverslam --explore` stays and means "start
at once". A start goes through the same control rules (it asks for control as an agent and is refused, with the reason in the status,
when a person holds it, a Stop is latched, the pose is LOST or the map was continued without a check); a person's TAKE or a Stop
ends the run and nothing resumes it. Not proved on the real console or rover. Numbers: on the twin
without a gyro it reaches 27 to 76 % of the reachable floor and ends when the camera loses track; with the twin's gyro
(simulated from the real recordings) and walls that carry skirting and posters it reaches 94 to 99 %, and with the twin's true
pose 99 to 100 % ([2026-12-06-explorer-twin-fidelity.md](2026-12-06-explorer-twin-fidelity.md)). A person's TAKE and a Stop end
it in about 0.05 s. Doorways, other rooms and the real rover are not done. Runs, rules with their numbers, and what the first
real-floor run needs: [2026-12-06-explorer-twin.md](2026-12-06-explorer-twin.md).
*(2026-12-07, rover-bot#46, #43, twin only)* **With the gyro the real hub delivers** (gaps of 0.3 to 6.5 s under motor power, none at rest, the gyro away for
a third to a half of the driven time; the twin's `--gyro-gaps real|worst` is made from the five floor recordings): the unchanged explorer made no contact in 48 twin runs and
covered 95 to 96 %, but its heading error had a tail (63 to 101 degrees, never flagged; one run stayed lost for 800 s). It now holds the wheels while the gyro is away
(`gyro_hold`; away while driven 34 to 49 % down to 6 to 10 %, 1.2 to 1.5 times the time), ends after 9 s without the gyro, ends (or, from the console, refuses the start)
with "the gyro was away N % of the last 40 s of driving: not exploring on this pose" over 85 %; the median pose error is not better, the tail is
([2026-12-07-explorer-gyro-dropouts.md](2026-12-07-explorer-gyro-dropouts.md)).

**The camera lost again at one place** (rover-bot#332, host tests and the twin). `VISION_LOST` stops an exploring leg, in its turn or its drive, and the
head sweeps. Standing still clears the flag whether or not there is floor to track, so the next leg can be lost the same way half a second after it sets off.
So each sweep after such a stop, until the rover is 0.20 m away from it, is asked whether the camera could measure the next leg (`still_view.hpp`): a turn over 30 degrees needs the far field in a quarter of the
frames with the head moving to that side, a shorter one the far field or a floor fit ahead. A leg that could not does not set off and its frontier is given up. With only such legs left
the rover turns 20 degrees and sweeps again, 6 times at one place at most and always the same way round, then the run ends "... the camera loses the floor here and found nothing to track towards any frontier".
The explorer also counts these stops within 0.20 m of the first (`lost_leg_giveup`, 3). From the third on, the stopped leg's frontier is given up and no
leg goes from there to within 30 degrees of its heading or the earlier two's (those are tried once more before the run would end); it takes other frontiers. Those given up are offered again once the rover is 0.5 m
away, or when nothing else is left and it stands over 0.20 m away. With nothing left to try from that place the run ends "no leg could be driven: the camera loses the floor each
time one sets off from here" (`BLOCKED`). It never drives on the wheels alone (`max_blind_legs` 0). An outside director is offered what is left. A go-to and
Go home keep their own rule (below). Why, with the counts: [2026-12-31-lost-leg-loop.md](2026-12-31-lost-leg-loop.md); `tools/lost_legs.py` counts such stops in traces and logs.

**Off limits** (robo-control#98, built 2026-12-09, twin only). The rectangles a person marks (axis-aligned in the map frame, at most 64,
`pi/slam/off_limits.hpp`) are one list, in force for the explorer whether or not a run is on: the planner keeps the body's radius and
its margin from them, a frontier inside that clearance is not gone for, a leg whose body's width meets one is abandoned, and a rover that
stands in one leaves by the shortest way out. The list at the start is the continued map's (saved with it, below), else the configured
one (`--off-limits`, `slam_off_limits`). The console replaces the whole list with `MAP_COMMAND_SET_OFF_LIMITS` (On the bus), also
during a run: the running explorer takes it at once on its own thread (`Explorer::set_off_limits`), and a leg being turned to or driven
whose rest comes within the body's radius of a rectangle is abandoned there (stop, sweep, plan); the next plan keeps out of it. On the
plant (`test_explorer`), a rectangle set 0.15 m ahead of a driven leg: the leg abandoned at once, the track never inside it (closest
0.14 m), the room explored.

**The explore box** (rover-bot#148, built 2026-12-10, host tests only). A run is bounded by a box in the map frame, and the robot must stand in it
at the start. The configured default (`--explore-box`, 6 m square around the origin) fitted one room; the rover now maps a house, and a run
started 7.7 m down a hall was refused for being "outside the box". The rule (`pi/slam/explore_box.hpp`, in `ExploreService::explore_request`):
- **No box asked** (an empty area field; also GO_HOME), rover-bot#193 (2026-12-12; the owner: the house is the natural limit, and a box cut
  the director's choices without telling it): **there is no box**. `ExploreConfig::has_box` is false for the run and `MapStatus.limits.has_box`
  is false (the `box_*` fields 0). The planner and the frontier search cover the whole map: `Explorer::run_rect` takes the grid's extent (the
  tiles it holds: every cell the map knows) with a metre around the rover, **read again at each plan** so it grows with the map; a frontier's
  unknown neighbour outside the rectangle still counts as unknown (frontier.hpp), so no frontier is cut off and nothing known lies outside.
  The planner is built for 40 m a side (17.5 MB); a map longer than that on an axis is planned in a 40 m window that holds the rover. Every
  frontier is a candidate for the director. The run's start logs "explore: no box (the whole map)" (a box: its numbers); `run.txt` says
  `box = none`. The other limits (time, speed cap, pack voltage, stops, off-limits rectangles) are unchanged.
- **A default box configured** (`slam_explore_box = x0,y0,x1,y1` in rover.conf, or `--explore-box`; the default is `none`): a start with no
  box asked gets the box that follows (the old rule of rover-bot#148), widened by `slam_explore_box_margin_mm` (default 3000) to the union of
  it, a margin around the robot's start pose and the same margin around the known map's extent, cut to at most 40 m a side as a window that
  still holds the robot and its margin. Without a default configured the margin setting is not used. A bare `roverslam --explore` (the
  standalone run) keeps its box (`--explore-box`, else -3,-3,3,3).
- **A box asked for** is kept exactly. If the robot is outside it the start is refused with "the robot is at (x, y), outside the explore box
  (x0 y0 x1 y1): clear the box or give one that contains it" (numbers lose decimals only if the text would pass the wire's 120 bytes).
- `MapStatus.has_box`/`box_*` carry the box in force of each run; `has_box` false = no box (the whole map). `maprun status` prints it.
- What the box costs: `Explorer` sizes the planner as a square of `max side / 5 cm + 4` cells, 27 bytes a cell plus the frontier finder's
  (0.4 MB for 6 x 6 m, 4.4 MB for 20 x 16 m, 17.5 MB at the 40 m cap), and each plan sweeps the whole box. On the host (x86, -O2; the Pi 4 is
  roughly 3 to 4 times slower), a plan over a 6 x 6 m box takes 0.8 ms with a room known and 1.0 ms with the whole box known free; 20 x 16 m: 1.7 ms
  and 11.5 ms; 40 x 40 m: 6 ms and 68 ms. A plan runs once per leg (about each second at most), not per tick. The grid is fixed-size
  for a run (allocated when it starts), so the 40 m cap is what bounds memory and time.

### Where next: the director (rover-bot#148, robo-control#122)

**For information (robo-control#124).** A run whose director is on-board publishes the same `ExploreCandidates` at every decision, marked
`for_information` (field 10), with `wait_s` 0: the console's Frontiers layer draws the frontiers and their numbers, and the explore
director (which ignores such an offer) and the rover do nothing with it. Nothing stands, no choice is read, `decision_id` counts the run's
decisions from 1 and the candidate with `own_choice` is the one taken. `unknown_m2` is 0 unless `slam_rank_gain` is on. An external run
publishes only its asked offers, as before. Needs robo-control's `for_information` field (merge robo-control#124 first; an older generated
copy decodes the offer without the flag, and an older explore director would answer it with "no time").

Which frontier to go for next may be said from off the rover. A run started with `ExploreLimits.director = EXTERNAL` (the console's command; for
`--explore` the `slam_explore_director` setting or `--explore-director external`) offers its choice: at each plan with two or more reachable
frontiers `roverslam` publishes `ExploreCandidates` on `<ns>/robot/<id>/map/candidates` (the decision, the pose, the run's time and path, the
limits, and up to `slam_offer_max` = 12 frontiers, the nearest by way and the largest: a stable id, x and y, size, the way's length, reachable,
tries, stops, the rover's own pick, and `unknown_m2`: the unseen floor a look from the standing place would show) and STANDS, in the phase
`choose`, wheels at zero and the Intent heartbeat going, for at most `slam_director_wait_ms` (8 s; the run's first decision 12 s, the model may
be cold) for an `ExploreChoice` on `map/choice` with the same `decision_id` and map. Then:

| what came | the rover | `last_choice_source` |
|---|---|---|
| a candidate id that was offered and is reachable | drives to THAT frontier (the planner builds the way from the data it already has; every stop, clearance and give-up rule applies as ever) | `DIRECTOR` |
| `end = true` | the run ends, orderly (explored, "the director ended the run") | `DIRECTOR` |
| after `wait_s`, or the right answer to another decision or map | its own pick | `ONBOARD_LATE` (some answer was heard in the run) or `ONBOARD_NONE_HEARD` |
| 0 (no opinion) | its own pick, after the wait | as above |
| an id that was not offered or is not reachable | its own pick, at once | `ONBOARD_INVALID` |
| (on-board director, or one reachable frontier: not asked) | its own pick | `ONBOARD` |

The director only selects among frontiers the planner already accepted. A frontier keeps its id for the run (a table by place, matched within
`match_r_m` 0.5 m), its `tries` and `stops` are counted by the explorer's per-frontier bookkeeping, and a chosen frontier is not changed by a rolled
leg. `MapStatus` carries `director`, `last_choice_source`, `last_choice_reason` (the director's sentence, or the words of the fallback),
`last_choice_decision_id` and `last_choice_candidate_id`. Every decision is a row of `explore-decisions.csv` in the run's directory
(`<trace>.decisions.csv` beside an `--explore-trace`): who chose, the frontier, how long the rover stood, the words; `explore-trace.csv` has the newest
decision's number, source, frontier and wait on each row; `run.txt` has the totals (decisions, by source, how often the director chose other than the
rover's own, the wait's sum, mean and longest) and `tools/run_report.py` puts the chooser and the words under each leg and the totals at the end.

`slam_explore_rank = nearest | gain` is the own rule's ranking (default `nearest`, unchanged): `gain` takes the frontier with the least cost less
`slam_gain_weight_permille / 1000` m per m2 of unseen floor (`ViewGainEstimator`, `view_gain.hpp`: from the cell the rover would stand at, looking at the
frontier, within `slam_gain_range_mm` = 750, the camera's certifying range). Details, the twin comparison and what it does and does not show are in
`docs/2026-12-09-explore-director-rover.md`.

### The tilt backstop and the push stop (rover-bot#123, [2026-12-11-tilt-stop.md](2026-12-11-tilt-stop.md))

What the camera cannot see (a low edge a wheel climbs, a thin leg the body is levered up on) leaves the body tilted, and the IMU has it. `TiltWatch`
(`tilt_watch.hpp`, header only, in the Core) takes the accelerometer, the game rotation vector and the gyro, each against its own level reference, and trips
when both leave level by 6 degrees in the same direction for 0.2 s (a time, whatever the IMU rate). The reference is taken at rest, follows a floor that
really slopes slowly (1 s while the gyro is quiet, 30 s always) and is re-taken when a forward drive begins; it is frozen while tilted. The pose carries
the flag `TILTED` (no schema number: pose flags are strings) while it holds, and `roverslam` logs each trip whoever is driving.

`slam_tilt_stop = off | watch | stop` (`pi/rover.conf`; the rover's default is `stop`):

- `stop`: in an exploring or go-home turn or drive a trip stops the rover at once and is handled like a STUCK: back off, mark the cell ahead as found by
  contact (the no-go capsule and the map's stuck layer), sweep, plan. It is counted in `run.txt` as `tilt_stops` (apart from `stucks`; both count toward
  `max_stucks`), and logged as `explore: tilted: the body left level by N deg ...: climbing onto or levered by something`. If the body is still tilted when
  the back-off ends it waits 1 s, backs off once more, harder (level 0.65 for 1.5 s: `tilt_retries`), and then ends the run ("still tilted after backing off
  twice ... a person is needed").
- `watch`: trips are counted (`tilt_trips`) and logged and the flag is on the pose; nothing is done. A person driving always gets this, whatever the setting.
- `off`: the watch does not run.

The same handling applies to the push stop (`stall_stops`): a leg commanded forward at level 0.60 or more that has made no 2 cm of new ground for 0.8 s.
The level is a PWM share, so the stop's level is 0.60 at 12.4 V scaled by 12.4 over the measured pack voltage (clamped to 11.0 to 12.6 V): 0.595 at
12.5 V, 0.661 at 11.25 V (0.050 over what the highest breakaway seen needs there).
It is active in `watch` too, as a log line only. `slam-tilt DIR...` runs the Core's IMU path over recordings and prints every trip.
On the final leg of a go-home run the first push stop holds its mark back, so that the second try can be driven; a second one marks
([2026-12-25-final-leg-push-stop.md](2026-12-25-final-leg-push-stop.md)).

### Going home (rover-bot#149, [2026-12-10-go-home.md](2026-12-10-go-home.md))

`MAP_COMMAND_GO_HOME` (robo-control#131) starts the explorer in its go-to mode: plan with the grid planner over cells known free to a map pose, drive
the legs with the same stop rules, stuck and hit handling and limits as exploring, re-plan when a leg ends short; no way through known free floor ends
the run "no known way home" (it never explores to find one). Go home is that mode in three phases, each in the status (`home_phase`) and the trace's
`home` column:

- **approach, along the driven path** (`slam_home_retrace`, default 1; docs/2026-12-12-go-home-retrace.md): the way home is the path the rover drove, backwards,
  from the mapper's trail: the staging pose is the point of it nearest the staging distance (0.85 m on the old mast, 0.62 m on the new head: `slam_home_stage_mm` 0 = from the mount) from the origin, and the legs follow it (a loop skipped, a corner cut only inside
  the 10 cm corridor). On a leg inside the corridor "no floor in the picture" and a bottom-row bound do not stop the rover; a measured foot, the push and tilt
  stops and the stuck handling do. Blocked twice at one place: the planner below takes over, and the end text says so. No trail (a new map, a restart of
  roverslam), the rover off the path, or no point of it in range: the ring below.
- **approach, by the planner**: to a staging pose 0.85 m (the old mast's; 0.62 m on the new head; `slam_home_stage_mm`, 0 = from the mount) from the origin, chosen from the map: one of 24 places round the triangle (every bearing
  equal) with a free line of sight to it, reachable over known free floor, the nearest to the rover by the straight line (the one chosen is kept while it
  stays good; one whose legs are stopped twice is given up for the next); the rover faces the triangle there, and the final leg and the last pivot (to the
  point's direction when it was read (the third of a turn nearest the map's heading, since the outline has three: [2026-12-28-park-a-third-off.md](2026-12-28-park-a-third-off.md)), else to map +x) work from whichever side that is; within 2 m
  (`slam_home_near_mm`) of the origin the rover first stands and looks all round (8 looks of 2.5 s, 45 degrees apart) before any leg, then goes on to the
  staging pose if that saw nothing. A single find while driving (a glimpse: the four sharp finds the fix needs cannot come at speed) stops the rover and
  turns it to face the triangle.
- **search**: stand (the head still, 2.5 s a look: a sweep passes the triangle too fast for the agreement rule; then the body pivots in 45 degree steps,
  `slam_home_search_pivots` of them, `slam_home_search_s` at most) until the home service has agreeing finds. A home fix moves the pose, so the staging
  pose is planned again after it. Not found: park at the origin by the pose estimate and say so (`home_seen` false), the filter's own sd as the error.
  A goto leg stopped by VISION_LOST three times at one place goes on at the creep on the wheels.
- **final**: one straight leg to the triangle's centroid (the last 0.6 m on odometry alone, the camera being blind nearer), then a pivot to the point's
  direction if the heading is off by more than 4 degrees; the park error is the finds' sigma and spread plus the odometry over the blind part.
  While the finds go on, the leg's end follows the marker's range, and the range closed over the pose's travel is the leg's scale. Pose travel over which
  the range did not close (under 0.3 of it per 0.15 m, looked at back from every find) is a stall, not a scale ([2026-12-21-final-leg-stall.md](2026-12-21-final-leg-stall.md)): counted,
  logged, the scale back to the one from before the hold (one stall window before the stretch that failed, never below the last that passed the check), and
  measured again, over at least 0.25 m, from the first find at which the range closes again (`home_stall_restore_m`,
  [2026-12-26-stall-scale-restore.md](2026-12-26-stall-scale-restore.md); the rest of a stall is no part of the next scale). At the park the explorer compares the pose with where the leg's scale says it would be on the
  marker. If they are more than 0.15 m apart, the end text says "NOT known to be on it" (not "parked on the marker") and the error includes the gap
  (`home_run_leg_stalls`, `home_run_park_off_m`). Once the picture's bottom edge cuts the triangle the finds can close less range than the rover drives, and the
  leg's scale then reads low; `slam_home_size_prior_mm` (0, off) holds the fit's size against that ([2026-12-27-find-scale.md](2026-12-27-find-scale.md)).

The tape is not a stop: floor-row pixels the home detector attributes to the marker are not a "foot" of the close approach (home maps only).
On the final leg that holds round the place where the latest find put the triangle too, so a pose that ran on in a wheel hold does not make the tape an
obstacle ([2026-12-25-held-legs-batch.md](2026-12-25-held-legs-batch.md)).
`slam_explore_return_home = 1` makes an orderly end of an exploring run (time limit, explored, give-up; never stuck, hit, lost or Stop) go home before
it reports, so each run measures its own drift. The record: `home_run_*` keys in run.txt, the `home` trace column, the "Go home" section of
`tools/run_report.py`.

## Keeping the map

The map (station graph, tiles, layers, keyframes, labels) is saved on the Pi at each station, at most every 30 s while the rover moves,
when it settles after a move and at shutdown (the start rule below says why), under `/var/lib/rover/maps`, and each saved revision is copied to the lab server.
The console can name a map, load one and start a new one.

*Status 2026-12-06 (first slice of #45): built, tiles, stations and keyframes (with ORB descriptors), not yet labels
or layers beyond occupancy: `<root>/<map_id>/objects/` (written once) and `rev-N/` (committed by a rename), the newest 5
revisions kept, saved by `rs-map` at each station and at a clean shutdown. A start is a NEW map unless `--continue-map`
(the operator's word that the rover was not moved; the pose then says `MAP_UNVERIFIED`): matching a station against the
saved ones did not exist then (2026-12-18: built offline, not good enough to start on, [2026-12-18-find-on-map.md](2026-12-18-find-on-map.md)). `make pull-maps` copies the revisions to `~/rover-data/maps/`. Measured, rule and
limits: [2026-12-06-stations-keyframes-saving.md](2026-12-06-stations-keyframes-saving.md). Still to build: matching,
the pose graph's corrections, joining maps, landmarks.*

*Off limits and loading by name (robo-control#98, built 2026-12-09, twin only).* Each revision's manifest keeps the off-limits list in
force (`offlimits 1` and an `offrect <id> <x0> <y0> <x1> <y1>` line per rectangle: `OffLimits::to_text`'s lines, under the manifest's
CRC; an empty list is kept too). A continued map restores it, and it wins over `--off-limits` and `slam_off_limits` (the log says which
list holds); a revision saved before has none, and the configured list holds. The console loads a saved map by its name
(`MAP_COMMAND_LOAD_MAP`): as for a new map, this map is saved as roverslam ends with exit code 75, and the marker
`<maps dir>/.start-load` holds the chosen map's id; the next start removes it and continues that map exactly as `--continue-map --map-id
ID` does (its poses say `MAP_UNVERIFIED`, a start from the console is refused until something confirms where the rover is). The names a
load can use are those of `<map>/name` (a save's), newest saved first; a map never named is not listed, and of two maps with one name
the newer is the one loaded.

*The camera's mount goes with the map (rover-bot#164).* A manifest says which mount the map's keyframes were taken with: a `mount <key> <value>`
line for each of the settings' mount keys (`rover_conf.hpp` `mount_keys()`, the lines a recording's meta.txt carries as `mount_<key>`), set
when the map is made and kept by every revision. The keyframes' features are pixels that the matcher makes rays of through the mount, so a saved
map is matched through its own (`pi/slam/recording_mount.hpp` `saved_map_mount`); a manifest with none is of before these lines: saved before
2026-12-14 (MST) it is the old mast's (`pi/mounts/mast-2026-12-06.conf`), after it the settings'. A map continued from one with none takes the
mount that rule gives it.

*Each station keeps its mount (rover-bot#164).* A map can hold stations of two mounts: an old map continued on the new head, or a join of an
old-mast map and a new-head map. The `mount` lines stay the map's own mount (id 0); any other mount its stations were taken with is an
`other_mount <id> <key> <value>` line per key (ids from 1), and a station not of the map's own mount has a `station_mount <station id> <mount id>`
line (`map_dir.hpp` `StationRow` `mount_id`, `mount_id_for`). A mount's identity is its PHYSICAL head (`same_physical_head`: the kind of
mount, the lens's and the pivot's height within 25 mm, the lens and the camera ahead within 10 mm), not its calibration: a calibration of the
head, or a ruler's height, adds no mount. The keeper gives this run's stations the settings' mount at its first station (the map's own head, or
an other mount it finds or adds; a run with no station adds none), the saved stations keep theirs, and a join keeps each station's (A's own mount
is the joined map's). At a continue, the live corrector matches a saved station of this run's head through the settings, calibration and all, as
before, and one of another head through its own lines (`live_correction.hpp` `restore`, `StationRec` `own_camera`), and says how many at the
start; `ROVER_MOUNT=conf` matches every station through the settings, as slam-join does. A join does the same (`station_mount.hpp`
`matching_mount`). A manifest with neither line is a one-mount map, read as before, but for the NEW-HEAD HINT (`station_mount.hpp`
`station_mounts`): when the map's own mount is the old mast's head and the settings are another, a station stamped on or after 2026-12-14 (MST)
is taken as of the settings' head; the keeper writes that into the next revision. A bad `other_mount` or `station_mount` line does not refuse
the revision (that would fall back to an older one, and leave a joined map of one revision unloadable): it is skipped with a warning
(`RevisionInfo` `mount_note`), and a station whose mount cannot be told (`kMountUnknown`) is kept and left out of matching.

An older roverslam skips the two new keys (whole lines of their own; the `mount` lines are unchanged) and reads every station through the map's
own mount. A revision it saves no longer has them, so a mixed map saved again by it says one mount (the map's own) for every station, and this
build then reads the other head's stations through that mount, except where the new-head hint applies: an old-mast map's stations stamped after
2026-12-14, with the settings on the new head, are read as the new head's. A joined map of two maps from before the head change has no such
stamps, and after an older build's save its other mount is lost for good.

*The floor model goes with the map (rover-bot#123).* Every revision carries the camera's learnt floor model as it stands
(`FloorModel::to_bytes`: its own magic and version, six prototypes, 104 bytes) in `rev-N/floor.rvfm`, written temp + fsync + rename inside
the revision before its manifest, which names it by a `floor_model <bytes> <crc32>` line; an empty model (nothing learnt yet) is not
written. A start that continues a map (verified after a clean shutdown or a power cut, at home, a load by name, `--continue-map`) gives the
mapper that model before its first frame (`pi/slam/floor_model_store.hpp`), and the start's first frames still declare the floor the rover
stands on and add it to the model, so a continued map does not start from the floor in front of it alone (a hallway's carpet driven over
in an earlier run is still floor). A new map starts from the default, an empty model declared from the first frames. A revision with no
model (saved before this, a joint or old map), a file that is missing, torn or not the one the manifest names (size or CRC-32), or bytes
this build does not read (another version) give the default; the model is advisory like the layers, so the revision still loads. The start's
log says which (`floor model: the map's, saved with map X revision N (k prototypes) ...` or `floor model: the default; the saved one of ...
is REFUSED: <why>`) and a continued map's `start-status.txt` line ends `; floor model: the map's (k prototypes)` or `; floor model: the
default (...)`. A run with no camera floor keeps the continued map's model in its revisions. Cost: one 104-byte file and one more fsync
per revision; on the lab server a 13-tile revision commits in 5.4 ms with it against 4.6 ms without (`test_floor_model_store`).

*Ending "unverified" (rover-bot#46).* A continued map refuses Explore and Go home until its pose is measured or vouched for. Two things end
it, and the poses then lose `MAP_UNVERIFIED`: the home marker's fix applied on that map (the map's origin is the marker, and N agreeing
sightings measured the pose against it: `HomeService::set_applied_sink`, nothing is told in watch mode), and the operator's word,
`MAP_COMMAND_CONFIRM_POSE` (`maprun confirm-pose`), which says the rover is where the map says. The word is the filter's pose at that moment:
a person may drive the rover by hand after the map was continued (the filter tracks the pose through that) and then confirm. It is refused while a run is on, logged
with who sent it, and changes nothing on a map that is already verified.

*Finding a LOST pose again without a restart (rover-bot#46, 2026-12-10).* A pose past the hard drift limit (sd over 1 m or 0.5 rad) refuses
Explore ("the pose is lost"); before this the only way out was a restart, which began a new map. With the rover standing still
([2026-12-10-pose-recover.md](2026-12-10-pose-recover.md) has the numbers) three things find it again, each by a `PoseFix` through the `FixSlot`:
(a) `confirm-pose` on a LOST pose sets the filter's covariance to sd 0.6 m and 0.3 rad (UNCERTAIN, not LOST: a run revisits before it
trusts the map); (b) `confirm-pose --at-home` (the Map tab's "on the home marker" tick) on a map whose origin is the marker moves the map
frame so that the pose now is the origin, heading +x, and sets 5 cm and 5 degrees (a hand placement, as `load --at-home`); (c) an applied home
fix posts its rows as before and, if they leave the pose LOST (the heading unmeasured), brings the sds down to twice the fix's sigma
(0.1 m at least) and 0.3 rad. Nothing is drawn while a pose is LOST (the mapper drops the readings and counts them), so the map holds no
cells from the lost stretch; the cells drawn before it (UNCERTAIN, smeared by the widened beams) stay where they were drawn, and a shifted
frame does not move them.

*The start rule (rover-bot#46, 2026-12-10).* A restart no longer throws the map away. `slam_map_start` is `verified` by default:

1. The newest saved map is the candidate (`pi/slam/start_rule.hpp` decides what can check it; a join's output nothing has gone on with is
   not one, rover-bot#164: below, *Joining two maps on the rover*). Every clean shutdown, every save made while
   the rover stood still, and every **settle save** writes a **rest record** beside the revision: `rest.jpg` (the newest frame taken with the
   head steady) and `rest.txt` (the head's pan, the pose and its variances, the time, the Pi's `boot_id`, what roverd said: its State count
   `header.seq`, its clock's `synced`, its `last_intent_seq`, State's rate, its `adapter_instance` and `motion_commands`; and the frame's size
   and CRC-32, so that a cut between the two files leaves no record rather than a wrong one). The record checks the map only when it is for
   the newest revision.
   *Power cuts (rover-bot#198).* The rover is switched off at the switch, so a clean shutdown is the exception. The map is saved at each
   station of a run, at most every 10 s by a hand drive's view keyframes, **at most every 30 s while the rover moves** when the map has
   changed (`kDriveCommitNs`; before this a run's legs between stations were not saved at all), and in the **settle save**: when the rover
   has stood still for 3 s after it moved and no run is on (the end of every run and of every hand drive), a revision and its rest record.
   A cut while idle therefore loses nothing; a cut while driving loses at most 30 s. A revision is complete or not there (`map_dir.hpp`), so
   a cut in mid-write leaves the previous one whole. None of these is made while the pose is unverified.
   What the start does with the newest revision:

   | newest revision | rest record for it | map begun on the marker, `slam_home_marker = fix` | the start |
   |---|---|---|---|
   | clean | yes | either | continued provisionally with the saved pose and its sd, the view check decides (below) |
   | not clean (power cut, kill) | yes | either | the same, 0.10 m and 3 degrees added to the pose's sd; the Pi rebooted, so the tight bound |
   | either | no | yes | continued provisionally; only the home marker (below) can place it |
   | clean | no | no | NEW map: "cannot be checked against the rover's view: ..." |
   | not clean | no | no | NEW map, saying which check could not be made (no saved view for the newest revision and why; not begun on the marker, or its fix off) |

   *The home marker at the start.* On a map begun on the marker with its fix on, for the first 20 s (`kHomeStartWindowS`) a cluster of
   agreeing finds that reads the point places the rover on the map whatever the saved pose was (`HomeFixer::open_start`: neither the gate
   nor the guard holds it; a cluster without the point is judged as always, and the log says so once; the detector says "point not known" unless
   the centre line it picks has tape along all of it that is in view, [2026-12-29-centre-line.md](2026-12-29-centre-line.md); another yellow thing that fits as the triangle is not kept out,
   [2026-12-29-start-fix-size.md](2026-12-29-start-fix-size.md)), and a view that differs waits for that window before it ends
   the map. The camera is blind nearer than about 0.55 m (0.30 m on the new head), so a rover parked ON the triangle does not see it: that case is the view check's,
   against the record the end of its run left.
2. The map is continued **provisionally**, as `--continue-map` does (the pose as saved, poses flagged `MAP_UNVERIFIED`; under `verified`
   the mapper draws nothing until the check has an outcome or a home fix measures the pose, as at a LOST pose: `MapWorker::hold_drawing`),
   and the first frame taken at rest with the head within 20 degrees of the saved pan is compared with `rest.jpg` (`pi/slam/rest_check.hpp`).
   Both are described with ORB (500 features); each match is two rays (`geom::ray_from_pixel`, the head's pan taken into account), and
   if the rover has not moved, every ray of the second view is the first one turned by the same small rotation. The test is
   the **consensus shift**: the rotation (azimuth and elevation) that most matches agree on, the share of matches within `tol` of it,
   and its size. A person walking through the view or a change of light spoils some matches, not the consensus; a move of the rover
   makes the matches disagree (parallax), and a turn shifts the consensus beyond the bound.
3. *Normal bound*, when roverd's evidence says the motors were not driven: at least 25 matches, 20 agreeing within 1.0 degree of the
   consensus, 40 % of the matches, the consensus within 1.5 degrees of the saved view. *Tight bound*, when that evidence is missing (roverd
   restarted, the Pi was power-cycled, a command was relayed): 30 agreeing within 0.7 degree, 50 %, a shift of at most 0.8
   degree. The frame alone then decides, so it must agree more closely.
   *roverd's evidence* (`rest_check.hpp judge_continuity`) is two numbers in State, the same now as in the rest record, on the same Pi
   `boot_id`: `adapter_instance`, a new random number at each start of roverd, and `motion_commands`, roverd's own count of the `V`, `P` and
   `S` lines it gave the board, whoever asked for them (an Intent of any sender, HOME, a Stop, a release, the deadman's stop;
   robo-control's `docs/interfaces.md`, section 1). Equal, they say that nothing that could have moved the rover got through, however short
   roverd's uptime and however long ago the save; they need no clock. A rest record without them (an older roverd or roverslam wrote it) is
   judged by State's count `seq` consistent with the time since the save at its rate, `last_intent_seq` unchanged and the clock synchronised;
   a record with them and a roverd that sends none means that roverd was replaced, so restarted: no evidence.
   *The record vouches for its own time only.* Its pose and frame are the camera's newest, and the camera can stop while States come on. So
   what roverd said, of either kind, goes into the record only when no State after the pose's time, or the frame's, whichever is older, changed
   it (`RoverdWitness::unchanged_since`: another instance or a count that went back, another `motion_commands`, another `last_intent_seq`).
   Otherwise the record is written without it: the pose and the frame still belong together, the next start has the tight bound, and the
   no-motion rule does not apply. A shutdown with no run on sends roverd nothing. One that ends a run sends HOME and a RELEASE, each a stop
   line in the count; the camera then runs on for 0.5 s (`Slam::kAfterReleaseNs`), so that the record is of a frame after the last of them.
   *The no-motion rule (rover-bot#164, 2026-12-17).* A rover standing before a blank wall gives the check no corners, and before this its
   start began a new map although nothing had moved it (seen on the twin 2026-12-16: 0 features). When the saved frame and the new one
   both have fewer features than the check needs matches (25), the few matches there are show no turn (fewer than 8 agreeing on a shift
   past 1.5 degrees), every one of the three tries was such a view, and roverd's evidence above holds over the whole time since the save,
   the saved pose is taken: that is a restart of roverslam alone (a load, a new map's exit 75, a deploy of roverslam). On a rest record
   without roverd's two numbers a roverd restart is seen only as a State count that falls short of the clock's; so there the rule also needs
   roverd's count at the save beyond twice the count's tolerance (4 % of the States since the save, at least 60): at 10 Hz, a start 8 h
   after the save needs roverd to have been up about 39 min at the save (`continuity_excludes_restart`). After a power cut, a Pi reboot or a
   roverd restart the evidence is gone and the blank view still means a new map; so does a saved view with corners that the camera no longer sees (covered, the lights off, or carried to a wall),
   and a view with corners decides as before. What the rule cannot rule out is a hand carrying the rover while everything ran: there is no
   lift or tilt sensor (the IMU is off, rover-bot#240). `rest_check.hpp view_has_nothing_to_check`, `station_keeper.hpp rest_step`.
4. Agreed: one log line and `start-status.txt` say `continuing map X, pose verified by the view check (<the numbers>)`, or, by the
   no-motion rule, `continuing map X, pose verified by the no-motion rule: roverd ran on since the save and relayed no command, and the view
   has nothing to check (<the numbers>)` (`continuing map X after a power cut
   (it was not closed cleanly), pose verified (...)` after a cut; `continuing map X at home, pose verified: the home marker was found at the
   start ...` when the marker placed it); the poses lose `MAP_UNVERIFIED`, Explore and Go home are allowed. Differed (three tries on different
   frames), or no frame at rest within 30 s: a start under `verified` ends roverslam (exit 75, as a new map does), saving nothing more into
   the map, and the next start is a NEW map with the reason and the numbers in the log and `start-status.txt`: *"NEW map: the saved pose is
   not where the rover is (...); load it with --at-home if the rover is on the marker"*. Never a continued guess. The same line is
   `MapStatus.end_text` while the mapper is idle and no run or refusal has been since the start (a hand drive's note shows over it).
5. `slam_map_start = new` always starts a new map; `continue` is the old `--continue-map` (always continues, the check only ends
   "unverified" when it agrees); `--new-map` and the console's New map stay.

A `load NAME` gets the same check, but a load that fails the check is continued unverified (as before): the operator asked for the map. A
map saved before the rest record existed has none and is continued unverified on a load, begins a new map under `verified`.

`MAP_COMMAND_LOAD_MAP` with `at_home` (`maprun load NAME --at-home`, the Map tab's "at home" box): the operator says the rover was set on
the home marker facing along its centre line. The pose is then the map's origin with `(0.05 m, 0.05 m, 5 degrees)` standard deviations (a
hand placement), verified by that word, logged with who sent it. It applies only to a map begun on the home marker.

*The start's sd (rover-bot#164, #42).* A continued map's start begins the filter's pose covariance at the sd the instance before ended with (the
manifest's `last_pose_sd`; a manifest without the line: 0). After a power cut 0.10 m and 3 degrees come on top; `load --at-home` (5 cm, 5 degrees) and a
join's carried pose (below, *Continuing map A from here*) have their own instead. So a pose saved UNCERTAIN or LOST starts so
(`start_rule.hpp place_start`, `OdomConfig::start_sd_*`), round in x and y. The frame it places (`frame_origin.hpp`, the filter's origin in the
map's) is exact and carries no sd of its own. So the PoseEstimate's covariance carries the sd from the first frame, the explorer reads it
(`ExplorePose::sd_m`, a park's error when the marker is not seen), UNCERTAIN (0.5 m or 0.25 rad) is read off it, the stations, rest records and
the home fix's gate (`0.15 + 3 sd + ...`) get it through the mapper's poses as before, and a fix (a station's match, the home marker) is gated
against it and brings it down as it does any drift. It changes no pose: no measurement of the filter is of the pose itself, and a fix moves
only the covariance (`test_odometry`). The start's log line says it (`the filter's pose starts with sd X m and Y deg`), and the shutdown stats'
`map_start` says what verified a continued map's pose (`continued, pose verified by the join`, `... by the operator (on the home marker)`,
`... after the start` for the view check, a home fix or `CONFIRM_POSE`, or `continued (MAP_UNVERIFIED)` when nothing did).

`MapStatus.map_unverified` (30) tells the console, which shows **Confirm position** only then. `make deploy` stops roverslam with SIGTERM
(clean: it saves the map and the rest record, well within `TimeoutStopSec=30`), starts it, waits for the check's verdict (up to 35 s) and
ends with `deploy: map: continuing map X, pose verified (...)` or `deploy: map: NEW map: <why>`; `make deployed` prints the same line.
The numbers on real frames and the rule's reasons: [2026-12-10-continue-map.md](2026-12-10-continue-map.md).

*Joining two maps (rover-bot#164; offline, on the lab server).* `make slam-join ARGS="[--dry-run | --out ROOT [--id ID] [--name NAME]] MAP_A
MAP_B"` (`pi/slam/slam_join.cpp`, `pi/slam/map_join.hpp`) reads two saved maps and writes a NEW one, B joined into A's frame (into B's when only B
was begun on the home marker), or refuses and says why with the numbers (exit 3); A and B are only read. The transform from B's frame to A's comes
from: the home marker (both maps begun on it: the identity, each origin good to 0.05 m and 2 degrees), `--handover` (B was begun where A ended: A's
saved last pose, used only when matching A's last station with B's first agrees), and the corrector's matcher on B's stations against the A
stations that look alike. An accepted match says the transform's heading, and a heading-only one that the cameras stood at one place (0.15 m); a
match's direction is not trusted on real pictures and is used only with `--directions`. Each map is matched through the camera mount it was
made with (its manifest's, above; `ROVER_MOUNT=conf` keeps the settings'): each station's keyframes become rays through its own map's camera,
so an old-mast map and a new-head map are matched each through its own, and written as one map with each station's mount kept (above). The matches are judged against each other, not against one rigid transform (a map's saved poses drift): two agree when their headings of the transform, and for two one-place matches their places, agree within
the drift each map's own legs allow between their stations (2 cm plus 3 % a leg, 0.6 degrees a leg: the real maps' own figure), the home being one
more such claim; the largest set that agrees is the evidence, the rest are outliers. A join is REFUSED when the home is outside that set, when a
rival set holds at least half as many claims of its own (ambiguous), when over half the accepted matches are outside it, when fewer than 3 matches
from 2 stations of B agree and there is no home or hand-over, when the matcher's placement gate (#45, with its heading test's first form: 8
degrees or 3 sd of the match, not the within-map 4.5 degrees and 2 sd) refuses over half the inter-map matches against the first solve, or when
the solved home edge's chi-square is over 14.2 (`--rigid`: one transform that every match must agree with, PR #215's test).
The join is one pose graph: both maps' stations and own edges (at the drift model, so the solve may bend each map as far as its legs allow), the
home's or hand-over's edge and every agreeing match as a match edge, solved once. The grid is re-drawn from both maps'
cells, not pasted: each cell moves with its nearest stations' corrections (joined o saved^-1), and the two maps' log-odds add; the surface layer
averages, stuck marks keep the larger, off-limits rectangles move with their nearest station. Stations and keyframes are written again with B's ids
after A's; the joined map is revision 1, not clean, so a start never takes its pose as verified by itself (a view check against the rest record it carries, below, or a continue from here does). On the real maps of 12-09 to 12-11 (8 pairs of the
lab) 6 join and 2 are refused as ambiguous; whether the joined walls agree within 10 cm these camera-only maps cannot show (their occupied cells
do not repeat between runs), and with the home marker held out the matches alone put B's origin 0.18 to 0.74 m from A's:
[2026-12-14-join-maps.md](2026-12-14-join-maps.md) section 6.

*An operator's alignment* (`--align X Y DEG`; `JoinConfig align`) says about where B lies in A: B's origin in A's frame and its heading, as the
transform is reported (A's pose = T o B's pose). It is a hand placement, taken as good to 0.25 m an axis and 5 degrees. The join is first judged
without it, then it is checked; it never has a weight in the transform or the graph, so the matches carry the precision. Where the evidence places
B alone, the join is the same join with it, or refused. Where the matches tie with no anchor, it chooses the set it agrees with when it contradicts
the other. Where they are too few, 2 that agree with it are enough, one of them a one-place match (headings alone do not say where B lies). Every
other refusal above stands. It is contradicted, and the join refused with the numbers, when B lies over a chi-square of 14.2 from it where the two
maps overlap (0.94 m, or 19 degrees, for evidence with no uncertainty of its own), when a larger set of matches agrees on something else, or when
the solve moves B out of that limit. With no match the join is refused: `--align-unchecked` takes the operator's word then, in slam-join only.
Before a join is refused because the matches leave the alignment open (too few, no one-place match, or a tie it allows both ways of), each of B's stations is
looked up on the whole of A by the finder of `map_find.hpp` (`map_join.hpp` `search_check`). The finder is not told the alignment, so a place that agrees
with it is evidence. B is placed by the largest set of places that agree with each other (0.45 m, 12 degrees) and may stand with the alignment: at least 3
stations, two of them 0.3 m apart. It is refused when a rival set that the alignment also allows has 2 places of its own and half as many as the set has (a
wall's repeated texture shifts stations together), when a rival anywhere has more of its own, or when the matcher's pairs contradict it
(`--align-no-search` leaves the look-up out). On twin maps that were not used to set these numbers it raises the joins with a rough placement from 10 to
40 %, with no new wrong one (the twin never shifted three stations alike, which would pass); on the real maps it has joined no further pair yet. Where it runs the join takes three to five times as long (minutes on the Pi,
not measured there): [2026-12-20-join-guided.md](2026-12-20-join-guided.md).
What it does not guard against: when the evidence alone refuses, a wrong one-place match within the limit of a wrong alignment can carry the join,
with B up to about 1.5 m from where the operator put it (the limit with T as uncertain as a join allows). The reply of a
join the alignment decided says to look at the walls. Measured: [2026-12-20-join-alignment.md](2026-12-20-join-alignment.md).

*Joining two maps on the rover (rover-bot#164).* The same join runs where the maps are, in roverslam's map service, when the console asks
(`MAP_COMMAND_JOIN_MAPS`, `maprun join A B [--name N] [--dry-run | --load]`; On the bus below): `pi/slam/join_service.hpp` names the maps by
their saved names, joins them with `map_join.hpp` and the corrector's settings as slam-join does, and writes a NEW map under the maps' directory
(id `join-<A id>--<B id>`, `-2` and on when taken; named by the command, default `join-<A>-<B>`), not loaded unless asked. A dry run does the same
computation and writes nothing. It takes 3 to 15 s a pair of the real lab maps on the lab server, so it runs on a worker thread of the explore
service at nice 10, and the answer comes when it is done. A name a saved map has already is refused (`REFUSAL_BAD_NAME`: a load by it would take
the newer and hide the other). The new map is built under `<maps>/.join-staging/` and renamed into place when whole; a stop of roverslam cancels
a join under way (the matching, the grid's re-drawing and the copying look at the flag: it ends within about a station's matching, well inside
systemd's 30 s) and answers it `cancelled` before the bus closes (the stop keeps the mapper's passes going, within its 8 s, until the
answer is published: `ExploreService::join_under_way`), and what a kill left in `.join-staging` is removed at the next start and before the next join. A join's output is stamped with
the time of the join, so it is the newest saved map; it carries a `joined` file (the revision the join wrote), and while that is still its newest
revision the start rule passes it by (`map_dir.hpp continuable_maps`): the next boot goes on with the map the rover was on, not the join. A load
of it goes on with it, and its first saving after that makes it a map like any other.
The joined map's last pose is the last pose of the map saved later, carried by the correction of that map's station nearest it, and so is
that map's **rest record**, when it has one for the revision the join read. The frame is copied byte for byte, with its pan, roverd's word and
the boot id as they were. The pose is carried as the last pose is, and the variances get the transform's covariance added (the heading's share
times the pose's distance from the origin too). A load of the join
(`--load`) therefore has a view to check: if the rover stands where that map left it, the check ends "unverified", the run writes rest records
of its own, and the next restart continues the joined map. Without the record, a load stayed unverified, wrote no record, and the next start
found nothing to go on with ([2026-12-21-continue-from-join.md](2026-12-21-continue-from-join.md) section 1).

*Continuing map A from here (rover-bot#164, [2026-12-21-continue-from-join.md](2026-12-21-continue-from-join.md)).*
`MAP_COMMAND_JOIN_AND_CONTINUE` (`maprun continue A [--here NAME] [--name N] [--dry-run] [--align X Y DEG]`) is for a rover standing in the map
being built (B), its pose verified, in a room that an older saved map A also holds.

1. The map service saves B (under `--here`, else its name, else its id).
2. It joins A and B on the worker as `JOIN_MAPS` joins (`JoinAsk carry`: the joined map's last pose and rest record are B's, whichever map was
   saved later).
3. When the join holds, B's save left a rest record, the carried sd is at most 0.5 m and 20 degrees, and the rover has not moved meanwhile
   (3 cm, 2 degrees by a fresh filter pose, standing; not LOST), it writes the load marker with the rover's pose at B's save, carried into the
   joined frame, and restarts. The join refuses a B saved again after the asked revision.

The marker's second line is `carried <x> <y> <heading> <sd_m> <sd_rad> <boot_id> <boot_ns> <who>` (`map_dir.hpp parse_start_load`). It holds only
in the boot it was written in and for 120 s by the boot clock (`carried_fresh`); a later start loads the map and checks it as any load. The sd is
the join transform's sd combined with the pose's own (B's rest record) and the lever arm, at least 3 cm and 1 degree. The next start places the rover there, the
filter's pose covariance starting at that sd (*The start's sd* above), and takes the pose as verified by the join: no view check and no `CONFIRM_POSE` (`start-status.txt`: "pose verified by the
join: ..."). An older roverslam reads the line as a plain load, unverified. The command is refused at once, with nothing saved:

* during a run or a join;
* with the pose LOST, UNCERTAIN or unverified (a guess carried through a join would look checked);
* while the rover moves;
* for A being B, or for the joined map's name being B's.

A dry run saves B, computes the join and says where the rover would be. A join that holds while the rover moved or lost its pose, or whose
carried pose fails the checks of step 3, is saved and listed, and is not gone on with; the answer is refused as `REFUSAL_NOT_CONTINUED`, whatever the reason, and says why. Only an answer that goes on (or, dry, would) is accepted.

## On the bus

Additive messages in robo-control's schema, none of them specific to this rover:

- `robot/<id>/pose`: the estimate, 15 Hz, best effort: pose in the map frame and in the drifting
  odometry frame, covariance, speeds, surface gains, flags (`STUCK`, `SLIP`, `VISION_LOST`,
  `LOST`). *Built (2026-12-06):* one message for each frame the filter ran on (15 a second while the camera
  runs, none when it does not: a pose the filter did not compute is not published as a fresh one, and the
  console shows one older than 2 s as stale), written by `pi/slam/pose_encode.hpp` (a hand-written protobuf
  encoder, no allocation, byte-identical to the library's) and put on the bus by the bus thread, never by
  `rs-core`. Until stations and corrections exist (#45) `map_pose` and `odom_pose` are the same pose; `map_id`
  is the live map's id (`map-YYYYMMDD-HHMMSS` of the start, or `--map-id`) and `map_revision` the revision of
  the last map message put on the bus (0 before the first). `stamp_ns` is the frame's exposure start on UTC
  (`TIME_BASE_UTC`); `Header.source_time_ns` is the moment of publication. `sources` lists what contributed
  to the frame: `camera` (a floor, far-field or no-motion measurement was used), `imu` (the gyro), `sonar`,
  `wheels` (the wheels were driven); `surface_gains` has `gain_left`, `gain_right` (m/s per volt) and
  `deadband_v`.
- `robot/<id>/map/tiles`: changed tiles only, compressed, at most once a second; the whole map on
  request. *Built (2026-12-06):* the sonar map runs live in `roverslam` (a thread `rs-map`, fed by `rs-core`
  in the order the replay uses, so the live map is `slam-replay --map`'s, cell for cell) and the bus thread
  publishes `MapTiles`: the occupancy layer (int8, log-odds x 10 uncalibrated evidence units, clamp
  -50..+100, unscaled), `TILE_NONE`, 7 tiles to a message (`parts`), changed tiles at most once a second, a
  `full` map every 60 s and as the answer to a `MapRequest` query. Measured, with the Pi's cost still to
  measure: [2026-12-06-map-on-the-bus.md](2026-12-06-map-on-the-bus.md). Not yet: saving the map (#45),
  other layers, stations, keyframes, objects. *Built (2026-12-07, twin only):* the surface and stuck layers are made, saved with the map and used by
  the planner and the explorer's breakaway ([2026-12-07-surfaces-and-breakaway.md](2026-12-07-surfaces-and-breakaway.md)), and *(2026-12-07, twin only)*
  published beside occupancy as `surface_gain` (gain / 0.01) and `stuck` (1), one revision counter for the whole map, in the incremental
  tiles, the 60 s full map and the `MapRequest` answer; a twin test holds the console's model to the mapper's cells; a continued map on the twin
  restores floors and layers ([2026-12-07-layers-on-the-bus.md](2026-12-07-layers-on-the-bus.md)). The camera floor has no layer kind: it stays inside occupancy. *Built (2026-12-09, twin only):* a fourth layer, `off_limits`
  (uint8, scale 1, no unit): 1 in each cell whose centre an off-limits rectangle covers (`OffLimits::for_each_cell` at the map's cell size),
  0 elsewhere, over the tiles the occupancy layer has (a tile the grid gains is drawn before the next batch). A change of the list is a new
  map revision whose changed tiles carry it; the full map and the `MapRequest` answer carry it like the other layers.
  A `MapRequest` that names a saved map (`saved_map`, rover-bot#164: the console's join preview draws B's grid over A's) is answered from that
  map's files, not from the live map: `pi/slam/saved_map_answer.hpp`, on a thread of its own (`rs-savedmap`; the bus thread only hands the query
  over, at most 4 waiting), reads the newest saved map of that name at the revision a load takes and sends its occupancy layer as `full` parts of
  7 tiles, each with `MapTiles.saved_map` = the name, `map_id` the saved map's id and `revision` its saved one. A name no saved map has, no maps
  directory or layers without occupancy: no answer (a line on stderr says why). `test_map_publish` and `sim/tests/test_map_wire.py` test it.
- `robot/<id>/map/command` (in) and `robot/<id>/map/status` (out): the console's requests to the mapper (explore with limits, stop
  exploring, new map, save under a name) and the mapper's answer: idle / exploring / ended and why, what it is doing, frontiers left,
  time, the limits in force, and what became of the newest request. *Built (2026-12-07):* the explore service
  (`pi/slam/explore_service.hpp`, codec `pi/slam/map_command_wire.hpp`); status on change, 1 Hz while exploring, every 2 s idle.
  A save is a revision now with the name in `<map>/name`; a new map saves, ends roverslam with exit code 75 and the next start begins
  a new map (marker `<maps dir>/.start-new`). [2026-12-07-explore-control.md](2026-12-07-explore-control.md). *Built (2026-12-09, twin only):*
  `MAP_COMMAND_SET_OFF_LIMITS` replaces the off-limits list with the command's `off_limits` rectangles, all or nothing (an empty list:
  none), applied at once, a run on or not. Each rectangle must have finite coordinates within 1000 m, min <= max and each side at least
  0.02 m once rounded to 0.1 mm; otherwise `REFUSAL_BAD_OFF_LIMITS` with "rectangle N: <why>" (counted from 1; "a coordinate is not a
  finite number", "a coordinate is farther than 1000 m", "a minimum is above its maximum", "a side is shorter than 0.02 m") or "more
  than 64 rectangles"; accepted, "N off-limits rectangles in force" (", for this run too" during a run) or "no off-limits rectangles".
  `MAP_COMMAND_LOAD_MAP` loads a saved map by `name` (Keeping the map): refused during a run (`REFUSAL_BUSY`, "stop exploring
  first"), while restarting (`REFUSAL_BUSY`), for a bad name (`REFUSAL_BAD_NAME`), without a maps directory (`REFUSAL_NO_MAP_STORE`) and
  for a name no saved map has (`REFUSAL_NO_SUCH_MAP`, "no saved map called '<name>'"); accepted, "saving this map and loading '<name>':
  roverslam restarts". `MapStatus.off_limits` is always the list in force (all of it, as the robot holds it: rounded to 0.1 mm) and
  `saved_maps` the names a load can use, newest first, at most 16 (read at the start and after each save, and after a join is saved). The codec is strict as before: a
  `MapRect` that does not parse refuses the message. `sim/tests/test_off_limits_bus.py` runs it all on the twin: set, refuse, the layer's
  cells on the bus, save, load, and the next start continuing the map with its list.
  `MAP_COMMAND_JOIN_MAPS` (rover-bot#164) joins the saved maps `join_a` and `join_b` (by name) into a new saved map called `name` (empty:
  `join-<A>-<B>`), or with `dry_run` only computes it; `load_joined` loads the result as `LOAD_MAP` does (roverslam restarts). Refused at once
  during a run (`REFUSAL_BUSY`, "stop the run first ..."), while another join runs or roverslam restarts (`REFUSAL_BUSY`), for a bad name or A
  the same as B (`REFUSAL_BAD_NAME`), without a maps directory (`REFUSAL_NO_MAP_STORE`) and for a name no saved map has (`REFUSAL_NO_SUCH_MAP`).
  Otherwise the join runs on the explore service's worker thread (`join_service.hpp`: seconds on the lab server, about five times that on the
  Pi 4) and `MapStatus.join` (a `MapJoinReport`) says `running`; meanwhile a start, a new map, a load and another join are refused
  (`REFUSAL_BUSY`, "a join of saved maps is being computed"), and a save, the off-limits list and a pose confirmation go on. When it is done the
  answer comes (`reply_to`) and `MapStatus.join` keeps the verdict: joined or not, the result's name, B's transform into A's frame (A's pose =
  T o B's) with its sd, the matches used and left out, the home used, whether the joined map is in B's frame, the stations and the seconds, and
  (`has_solved_origin`, `b_origin_*`) where the joined graph's solve put B's origin in A's frame (T is the claim that placed B; with the home, the
  home's own (0, 0, 0)). A
  refusal on the evidence is `REFUSAL_JOIN_REFUSED` with slam-join's words and numbers in `reply_text` (up to 400 bytes; the other texts stay at
  120); accepted, "joined 'A' + 'B' as 'N' (id): ..." or "would join ... (dry run: nothing saved)". With `has_align` the command carries an
  operator's alignment (`align_x_m`, `align_y_m`, `align_heading_rad`, the transform's convention; Joining two maps above); without the flag the
  numbers are ignored. Not finite, over 100 m or over a turn: refused at once (`REFUSAL_BAD_ALIGNMENT`). The report then echoes it from `running`
  on, says whether it decided (`align_decided`) or was only checked, and how far B's origin ended from it (`has_align_off`, `align_off_*`); a
  join refused because strong evidence contradicts it still has the transform (`has_transform`), so the console can show where the evidence puts
  B. `MAP_COMMAND_JOIN_AND_CONTINUE` (10) is the same join with the map being built as B, saved first, and the mapper going on with the result
  (*Continuing map A from here* above). Its report adds `continue_here`, the carried pose and its sd (`has_carried_pose`, `carried_*`) and
  `continued` (`MapJoinReport` 33 to 40), and `map_b` names what B was saved under. The mapper's end waits for a join under way
  (it may be writing the new map). `test_explore_service` (the service, a stand-in join on a real thread), `test_map_join` (`service`: the join
  in a maps' directory) and `test_map_command_wire` with `sim/tests/test_map_command_wire.py` (the bytes against robo-control's classes) test it.
- `robot/<id>/map/stations`: the station graph, so the path redraws after a correction. *Built (2026-12-06):* the
  whole graph (stations, and the chain of `odometry` edges, since no correction exists yet) at each station and every
  30 s, in parts of 150 stations.
- `robot/<id>/map/keyframe`: a keyframe exists: its id, pose, pan, capture time and where to
  fetch the JPEG (HTTP, like the cameras; images do not travel on the bus). *Built (2026-12-06):* five a station, the
  JPEG served by `roverslam` itself on port 8081 (`GET /keyframes/<id>.jpg`, nothing else). A keyframe is announced once, when it is
  taken; the keyframes of a map that was loaded, continued or joined are not announced again (a recorder would log them as new, and the
  director would take old views for the newest). A query on the same key (a `MapRequest`; `map_id` empty or the map the rover is on, any
  other is not answered) gets every keyframe of the map, one `Keyframe` a reply, 8 per pass of the bus thread (600 in about 0.4 s). In a
  reply `pose` is where the keyframe's station stands now, after the corrections, and `camera` is that of the head the station was taken
  with (none when the map does not tell). `StationPublisher::answer_keyframes`, `loaded_keyframes.hpp`; `test_station_publish`,
  `test_station_mounts` and, on the twin, `test_stations_bus.py` test it (#164).
- `robot/<id>/map/objects`: labelled objects with positions, from the labeller.
- `robot/<id>/rec/events`, `rec/frames`, `rec/table/<name>`, `rec/run`: the run's record, so that the lab's session holds what the
  recording directory holds (robo-control `docs/recording.md`, "A run's record from the robot", and `docs/interfaces.md` §15; #163).
  *Built (2026-12-13, twin only):* `pi/slam/rec_publish.hpp`, published whenever the bus is on, in a run or not (`--no-rec-publish`
  turns it off; the files are written as before either way). `rec/events`: the `events.bin` records exactly as written, in the
  recorder's order, a batch every 100 ms or 16 KiB. `rec/frames`: a row for each frame the recorder took, with the camera's
  `X-Frame-Seq` and `X-Stream-Id` (0 when the stream gives none), the exposure and arrival times, size, CRC-32 and the pan the fusion used
  (`FrameResult`'s, joined by the frame's time; `flags` bit 1 when it had none within 1 s), every second. `rec/table/odom` (every frame, in a
  run or not), `explore-trace`, `explore-decisions`, `home`, `home-fixes` and `corrections` (in a run): the CSV lines as the files hold them,
  the header line as `columns`, each row tagged with its run's id (the run directory's name), every second or 16 KiB; the run's files go
  through a `fopencookie` stream that writes the file and hands each line over. `rec/run`: `RUN_START` (run.txt's opening lines, the
  recording's meta lines) and `RUN_END` (all of run.txt, the closing meta lines), each closing the open batches first. `Header.stream` is
  roverslam's start (us, UTC) and `seq` counts from 1 on each topic. The producers (the recorder thread, the main thread, the explorer,
  the home marker, the corrector) only copy an item into a queue allocated once (1 MiB, a lock for one copy); a full queue drops and
  counts. The thread `rs-recpub` batches, encodes (by hand, byte-identical to the library's: `sim/tests/test_rec_wire.py`) and puts.
  Measured on the twin (`sim/tests/test_rec_bus.py`, 12 s, no IMU): 8.0 KB/s (events 4.0, odom 3.6, frames 0.45), `rs-recpub` 0.13 % of
  one of mira's cores. The rover adds the IMU (324 reports a second, about 12 KB/s with their record headers) and the trace in a run
  (about 2 KB/s): about 22 KB/s, against the design's 24.
- The ring, `robot/<id>/rec/status` and the `rec/replay` query (robo-control `docs/interfaces.md` §15, "The ring" and "`rec/replay`";
  #163). *Built (2026-12-13, twin only):* `pi/slam/rec_ring.hpp`, whenever the record is published. Every message `roverslam` puts on
  `pose`, `map/*` (tiles, trail, camera_view, status, candidates, stations, keyframe) and `rec/*` goes through the ring on its way out:
  it gets `Header.stream` (roverslam's start, us UTC, the record's) and `Header.seq` (from 1 on each topic; the encoders' own
  numbers are replaced, the rest of the message is unchanged) and a copy is kept before the put, so one the bus drops is still there.
  Control topics (`control/request`, `cmd/*`) and the answers to the map's and trail's queries are not ringed (`stream` 0). The ring
  holds the last 180 s, at most 16 MiB in a buffer allocated once (its pages are touched as it fills) and 32768 messages, the oldest
  dropped first; a message over 256 KiB, which no reply could carry, is numbered and put but not kept (the logger then marks it
  as a hole rather than asking forever). At a run's `RUN_START` each topic's `run_first_seq` is its first message from the start
  less the pre-roll (4 s), so the pre-roll is the ring's head; `RUN_END` clears them. `rec/status` goes out every second from
  `rs-recpub` (every topic published so far, by name: newest published, oldest held and its time, the run's first; the ring's bytes,
  capacity and seconds; the replies sent). `rec/replay` is answered on a thread of its own, `rs-replay`, one query at a time, paced
  to 2 MB/s, reading the ring under its lock for one copy: from `max(from_seq, oldest)` to `to_seq` (0: the newest published), at
  most 256 KiB of messages with `more` when cut; another stream gets `known_stream` false and nothing else. The rules are robo-control's
  `robo/record.py` and `robo/testing/record_fake.py`, and `pi/slam/test_rec_ring.cpp` checks them; `sim/tests/test_rec_bus.py` drops
  63 messages of `rec/events`, `rec/table/odom` and `pose` on the twin and robo-control's logger catch-up (`robo/logger/catchup.py`)
  gets every one back with no hole. Measured on the twin (12.4 s, no IMU, no map): the ring held 222 KB in 331 messages (17.9 KB/s,
  so about 3.2 MB at 180 s; the rover's IMU and map add to it, the design says about 6 MB), plus its index (1.3 MB, allocated once).
  The run recorder's own pre-roll and files stay until the lab's record replaces them (#163).

## Labels

Off the Pi. The labeller takes each keyframe, asks a local vision model (served by Ollama) for the
objects in it with boxes, and places each on the map: the box's bearing from the camera model, the
head's pan and the keyframe's pose; its distance from where the box meets the floor, checked
against the map along that bearing. Sightings of the same thing from several stations are merged.
The vocabulary is open. The Pi chooses the keyframes, so the model sees a few frames a minute.

## Using the whole Pi

What the hardware offers, and what each part of the design does with it.

- **NEON.** The Cortex-A72 has NEON (Advanced SIMD) and nothing newer: no SVE, no dot-product or
  half-float extensions. The image work is OpenCV's (pyramids, gradients, corner detection,
  Lucas-Kanade, descriptors). It is OpenCV 5.1.0 built from the reviewed source tarball
  (`pi/build-opencv.sh`; `make cross-opencv` builds it on the lab server and the programs link it statically), static,
  with six modules only (core, flann, geometry, imgproc, features, video), no downloads and no
  plugins. Its baseline is armv8-a NEON (`-march=armv8-a+crc -mtune=cortex-a72`) with no runtime
  dispatch, so no instruction beyond the A72's is in the binary; threads are OpenCV's own pthreads
  pool, not TBB. The code that uses it includes only `pi/vision/cv.hpp`, which holds the rules:
  the 5.x headers (`geometry.hpp`, `features.hpp`, `video/tracking.hpp`, never `calib3d.hpp`),
  `SolvePnPMethod` by name, no `putText`, `cv::setNumThreads` at most 2 on the Pi unless measured,
  `FileStorage` only on our own files, classic `RANSAC`/`LMEDS` only (never the `USAC_*` methods),
  and `BFMatcher(NORM_HAMMING)` only (no FLANN or LSH): two bugs of 5.1.0 sit behind those.
  JPEG is libjpeg-turbo's NEON code; the filter and the graph are Eigen, which vectorises with NEON.
  What is written here is built `-O3 -mcpu=cortex-a72` with link-time optimisation. That flag
  changes nothing measurable in the tracking path, whose time is inside OpenCV; it is for the
  loops written here (cone and arc updates on the grid, ray casts, the floor follower), which
  work on 8- or 16-bit cells in rows so the compiler vectorises them, and where it does not are
  written with OpenCV's universal intrinsics. Each vectorised loop has a scalar twin and a test
  that the two agree.
- **Four cores.** One thread per stage, each kept to a core: frames in and tracking; filter and
  map; graph, keyframes and saving; the fourth core is left to `roverd` and `rovercam`. Stages
  pass fixed-size buffers through queues; nothing in the per-frame path allocates.
- **Frames.** `roverslam` reads `rovercam`'s local MJPEG stream, and libjpeg-turbo decodes each
  frame straight to half-size grey: 1.2 ms a frame. The ISP could instead hand over the luma
  plane of a second, small stream with no decode at all, which needs `rovercam` to own the camera
  through libcamera rather than run `rpicam-vid`. For 1.2 ms a frame that change is not worth
  making by itself.
- **The hardware encoders.** The Pi has a hardware JPEG and an H.264 encoder. The stream for the
  console should use the JPEG one if the software encoder shows up in the budget.
- **The GPU.** The VideoCore VI does OpenGL ES 3.1 compute and Vulkan; it has no OpenCL that
  OpenCV can use, so using it means writing the tracker as compute shaders. Tracking fits on the
  CPU with room to spare (below), so the GPU is not used. It is worth another look for dense work
  on full frames (the floor follower at full resolution).
- **The budget.** A frame arrives every 67 ms. Tracking one at 324 x 243 (decode, pyramid, 150
  points forward and back, the motion fit, new corners) takes 21 ms on one core, 14 ms on
  two and 10 ms on four, measured on the Pi with the 5.1.0 build (the Pi-built tree, `make pi-bench` at the time; now the cross-built bench); most of it
  is Lucas-Kanade. `roverslam` gives OpenCV two threads: the third and fourth buy 3.5 ms and
  are the cores `roverd` and `rovercam` run on. A frame is tracked and fused within 30 ms of
  its exposure, and `roverslam` as a whole stays under one core on average, checked in the
  tests against a recorded drive. Keyframe work (ORB on a full frame, 25 ms; matching 500
  descriptors, 3 ms on two threads) happens at stations, not per frame.

## Building it without the rover

- **The twin** gets what the design depends on: the sonar as a cone that answers with one object,
  floor patches with their own friction, a second room through a doorway, things lower than the
  sonar, textured floor and walls, and its true pose on the bus.
- **Recorded drives.** The session recorder keeps 5 frames a second, too few for tracking, so
  `roverslam` can record what it is fed (frames at full rate, State, IMU, on the boot clock) to
  the Pi's disk. The replay tool runs the library over such a recording on any machine; the gate
  replays a short one and holds the result to bounds. Built: `slam-replay` (`make slam-replay`,
  `make slam-cv-test`), with the camera front end, the gyro and the head pan; what it measured on
  the first two recordings is in [2026-12-06-slam-front-end.md](2026-12-06-slam-front-end.md).
- **Ground truth** is the twin's pose in simulation and the lab cameras' pose of the rover's tag on
  the floor.

## Calibration

Kept in `/etc/rover.conf` beside the camera settings and reported in the pose message's source:
the camera's focal length, centre and distortion; its height and tilt; the head's zero and scale;
the sonar's offset from the camera's axis and its beam table; the body's radius and track.
