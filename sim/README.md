# Simulated twin

`rover_twin.py` stands in for the rover's microcontroller and the physical rover. It loads the
firmware core as a host library (`build/librover_core.dylib`, built by
`make rover-core-lib`) through its C ABI (`rc_host_*`, docs/interfaces.md section 4)
and runs it once per 1 ms of simulated time, in real time. The protocol and limits are the firmware's;
the twin only moves bytes and applies the outputs.

- **Serial port**: a pty. The adapter opens the slave (`READY pty=<path>`, or the `--pty-link` symlink).
  The twin keeps its own slave descriptor open, so the adapter may close and reopen it.
- **Physics** (`rover.xml`): differential drive, two driven wheels and a rear skid caster; a DC motor
  model per wheel (PWM to `(pack_v - 2.6 V) * |pwm|/255`, no-load speed proportional to voltage,
  torque linear in speed), the wheels matched unless `--wheel-mismatch M` makes the right wheel's gain
  `(1 - M)` of the left's (default 0; the real rover curves right, rover-bot#29), or `--wheels NAME` sets each
  wheel's gain and friction, the carpet's drag and the turn's scrub from a fit to the real rover
  (`sim/wheel_model.py`; see Nominal, fitted and measured); pan servo joint, 90 degrees = straight ahead, above 90 = left.
- **Range**: a fan of rays from the `range` site on the pan head, across the sensor's axis out to
  `--beam-half-angle` each side (default 30 degrees, measured 2026-12-04) in 1 degree steps, the nearest
  hit wins, in cm, 999 beyond 4 m, refreshed every 60 ms; `--beam-half-angle 0` is one ray along the
  axis. The axis is `--beam-axis-offset` degrees left of the pan direction (default 8, measured
  2026-12-04). Both numbers are from the head sweep at a 30 cm bin 0.87 m away
  (`docs/2026-12-04-slam-measurements.md`): the reading held across 82 degrees of pan, about 30
  degrees each side for that target at that range (the table against range and target is #39), with its
  window centred 5 degrees right of the pan's zero while the board sat 3 degrees left of the image's
  centre. Not measured: the nearest-hit rule (the real reading flipped between two objects in the
  cone, #41) and rays 1 degree apart miss an object narrower than 7 cm at 4 m.
- **Cameras**: `mast` (on the pan joint, 0.28 m above the floor) and `overview` (fixed, room corner),
  640x480 JPEG (a world: 648x486), about 15 fps, MJPEG on `http://127.0.0.1:<port>/mast.mjpg` and `/overview.mjpg`, each part
  with `X-Timestamp-Ns` (capture time, UTC ns). A camera renders only while a client is connected.
  Rendering and physics share one thread; JPEG encoding runs on another.

## Run

    make sim                       # interactive; prints READY pty=... http=...
    make sim-test                  # tests (use ROVER_CORE_LIB=path to pick another library)

    rover_twin.py [--pty-link PATH] [--http-port N] [--pack-mv 11800] [--no-render]
                  [--start X Y YAW_DEG] [--dump-pose-file PATH] [--pose-period S] [--lib PATH] [--model XML]
                  [--beam-half-angle DEG] [--beam-axis-offset DEG] [--wheel-mismatch M | --wheels NAME]
                  [--world NAME] [--range-model nearest|echo] [--echo-noise S] [--bus-pose ROBOT_ID]
                  [--pan-noise DEG] [--frame-jitter-ms MS] [--seed N]

Recording drives for `roverslam`: the mast stream carries `X-Sensor-Boot-Ns` (the capture time on the
boot clock, as `rovercam` sends it); `--truth-log PATH` writes the true pose at every mast frame keyed by that
stamp; `--jpeg-quality Q` and `--jpeg-gray` shrink the JPEGs. `slam_drive.py SCENARIO OUTDIR` runs a scripted
drive (`line_*`, `square_*`, `edge_cross`, `mismatch_*`, `kerb`; world `kerb` is the doorway rooms with a 3 cm
kerb about 0.9 m ahead of the start) through `roverd --simulated` and `roverslam --record` (`--service`: the way
the Pi's service runs it, no recording, the bus required; `run_scenario()` is the same for other scripts);
`tests/test_pose_bus.py` drives it with a robo-control Python client on `robot/rover/pose` and holds what arrives
to the truth and to `odom.csv` (real time, rendered, about 15 s each; it skips, saying why, without OpenCV for
`roverslam`), and `tests/test_pose_wire.py` holds the pose message's bytes to robo-control's generated classes;
`slam_score.py` compares a replay's odom CSV with the truth; `make slam-twin-data` cuts the committed clips.
The carpet and hard patches are speckled (`pile`, `slate`), not checkered: a periodic texture aliases in the
front end's flow.

`--dump-pose-file` rewrites a JSON file (pose, pan, range, the applied PWM, wheel speeds) every 0.1 s
of sim time, or every `--pose-period`.
`--pose-log PATH` keeps every one of them as a line of JSON: nothing is missing
when a busy host makes the twin catch up in a burst. `starved.py` tells whether a live run was short of the CPU
(docs/gate-cost.md, "The gate under load").
The tests use the firmware library if it is built, else a test double in `tests/stub/`.

## Worlds

`worlds/*.xml` are the twin's rooms for developing `roverslam` (docs/slam.md, "Building it without the
rover"), each a model of its own: `--world NAME` loads one, and its start pose (`twin_start`, in room A facing
the doorway) is the default `--start`. They are built of `worlds/parts/` (`base.xml`: options, textures,
materials; `rover.xml`: the rover, a copy of `rover.xml`'s with the real mast camera, kept the same by
`tests/test_worlds.py::test_worlds_rover_is_the_rovers`; `rooms.xml`, `patches.xml`, `clutter.xml`,
`furniture.xml`). Plain runs and `rover.xml` are unchanged.

- `doorway`: two rooms, A (3 m x 4 m, carpet) and B (3.5 m x 4 m, tiles), joined by a doorway 0.32 m wide in
  a partition 0.1 m thick (the body is 0.20 m across); a table on four legs and a couch.
- `patches`: the doorway rooms and, in room A, a carpet patch and a hard patch on two lanes (y = -1.0 and
  +1.0, x from -2.8 to -0.4). Same PWM, different speed: 0.24 m/s on the hard patch (what the unpatched floor
  gives) against 0.13 on the carpet at PWM 100, and 0.047 against 0.015 at PWM 40: the carpet's rolling
  resistance (0.006) eats a fixed torque of the motors, so its deadband is wider. The hard patch's friction is
  0.6, the carpet's 1.0; the caster keeps its own friction on both
  (`tests/test_worlds.py::test_patches_change_the_speed_for_the_same_pwm`).
- `floor_clutter`: the doorway rooms and, in room B, what the sonar's beam passes over: the board's edge
  (3 cm), a cable (6 mm), a sheet of paper (slick), a footstool (0.15 m).
- `home`: all of it.
- `lab_hall_home`: the console's simulated rover (`robo/robot.json` `launch.sim`, robo-control#153): the lab of
  `lab_2026_12_07.xml` with its furniture and the home triangle at the start, a doorway 0.80 m wide in the south wall and a hallway
  1.2 m deep beyond it with a carpet of its own (the blue-grey pile, drawn only: the wheels feel the one floor), a shoe rack, a laundry
  basket and a radiator; a bookcase and a waste bin in the room. Its sizes and places are guesses; the SLAM tests keep `lab_2026_12_07*`.

Sensors in a world, and what each is tied to:
- **Mast camera**: 648 x 486 and a vertical field of view of 42.06 degrees, so a focal length of 632 px and
  54.3 degrees across (measured 2026-12-04; the fit puts it between 625 and 646 px). The twin renders at the
  size of the model's offscreen buffer, so `rover.xml`'s own camera stays 640 x 480.
- **Textures**: procedural (speckle, checks, stripes), one look per wall and per floor, so a tracker finds
  corners (`tests/test_worlds.py::test_textures_give_a_tracker_corners` counts them against the plain room's).
  Colours and sizes are guesses.
- **Range**: the beam is the measured one (see Range). A world's range model is `echo`
  (`--range-model`): one object answers per reading, the one with the strongest echo (the strongest ray's
  gain across the beam over d^2, times a random factor, `--echo-noise`, default 0.5), at that object's
  nearest hit, so with two objects in the cone the reading flips between them while nothing moves, as the
  real one did (181-183 and 245-247 cm, motors off, 2026-12-04). That the real sensor flips is measured;
  the gain across the beam (cos^2, zero at the half-angle), the 1/d^2 law and the noise are guesses, and
  so is how often each object answers. `--range-model nearest` is the model of #35 and the default
  outside the worlds.
- **Patches, board, cable, paper, footstool, furniture, partition**: guesses, except the 3 cm board edge
  (the floor run of 2026-12-03 and #35). The speed of the unpatched floor is the nominal motor model's,
  which matches the one floor run (see Nominal, fitted and measured numbers).
- **True pose on the bus**: `--bus-pose ROBOT_ID` publishes a `LabPose` (robo-control `schemas/robo_v1.proto`)
  on `<ROBO_NS>/lab/pose/<ROBOT_ID>` every `--pose-period` over Zenoh (`ROBO_ZENOH_LISTEN` / `_CONNECT` /
  `_SCOUTING`, `ROBO_ZENOH_MODE`, as roverd): the twin's world frame, x forward / y left / z up, no tags, no
  reprojection error, `camera` "twin", `header.sim_time_ns` the sim time, `source_time_ns` the wall clock. It
  refuses to start without `ROBO_NS` set to a namespace of its own: the lab's default is never used. It
  needs `robo_v1_pb2` and `zenoh` importable (`make sim-test` generates the module and sets `PYTHONPATH`).
- **Noise, all off by default**, `--seed` (default 0) makes it repeatable: `--pan-noise DEG` makes the head's
  actual angle wander about the commanded one, rms DEG with a correlation time of 0.5 s, while the firmware
  keeps reporting the command (the real head followed the reported pan within 0.7 degrees over -20 to +24,
  2026-12-04, so 0.7 is a reasonable value; the pan is open loop at 62.5 degrees/s); `--frame-jitter-ms MS`
  spreads each frame's capture by that much (sigma): the real stream held 15.00 frames a second with no frame
  late with the motors on, so jitter is for testing a tracker's tolerance, not a measured behaviour.

## Scenario models

`tests/models/*.xml` is the room of `rover.xml` with one thing added, through MuJoCo's `<include>`,
each used by the one test that drives into it. `kerb.xml`: a kerb across the rover's path, 3 cm high and
1 m wide (the edge of a board on the carpet; nominal), below the range site. Driven into it, the twin's
wheels stop against its face with the range reading the free distance to the wall behind and the PWM
still applied; nothing in the stack notices (`tests/test_twin.py::test_low_kerb_stops_the_body_unseen`).
`posts.xml`: two posts with a gap of 0.30 m between their inner faces, 0.6 m tall, approached straight
from 2 m. With the default beam the gap reads as the posts from afar and as the wall 1.5 m behind only
within about 0.2 m of them, where the fan's outermost ray (38 degrees left of the pan: the half-angle plus
the axis offset) stops reaching a post's inner face; with one ray along the pan (`--beam-half-angle 0
--beam-axis-offset 0`) it reads as the wall behind all the way in
(`tests/test_twin.py::test_wide_beam_reads_a_gap_as_blocked_until_close`).
`bin.xml`: the bin of the 2026-12-04 head sweep, 30 cm wide, face 0.871 m from the camera and 3 degrees
left of its axis (depth and height guessed). A sweep of the head reads it over pan -41.5 to +33 degrees,
centre -4.4; the real sweep, -46 to +36, centre -5. The twin's window is 8 degrees narrower: the sensor sits
5.5 cm ahead of the pan axis and the range is 60 ms old while the head turns 3.75 degrees
(`tests/test_twin.py::test_bin_window_matches_the_head_sweep`, within 6 degrees of each edge).

`two_objects.xml`: an open floor and two objects in the cone, one 1.8 m away right of the pan and one 2.45 m
away on the sensor's axis, chosen near the 181-183 and 245-247 cm of the 2026-12-04 still reading; the nearest
model reads 179 cm, the echo model flips between 179 and 243
(`tests/test_worlds.py::test_two_objects_flip_the_reading`).

## Nominal, fitted and measured numbers

**Nominal (not measured)**: wheel radius 0.033 m, track 0.18 m, body radius 0.10 m, mass 1.2 kg (`robo/robot.json`
`measured: false` until the owner's ruler and scale, robo-control#10), the motor's 3.5 rad/s per volt and
0.025 N m per volt stall, the 2.6 V drop of the driver, the caster 0.08 m behind the axle, mast camera 0.08 m ahead of the centre at 0.28 m, range sensor on the pan head, 0.135 m ahead
of the centre at 0.28 m, room 5 m x 5 m.

With these, a forward command at 0.4 / 0.6 / 0.8 / 1.0 of PWM_MAX drives the twin at about 0.11 / 0.21 /
0.31 / 0.40 m/s, and it travels about 0.04 / 0.08 / 0.12 / 0.17 m after the command stream ends (the
firmware's 300 ms timeout included); `tests/test_twin.py::test_slows_and_creeps_into_the_wall_allows_reverse`
prints both per level. The real rover, one floor run: about 0.21 m/s at level 0.6 and about 0.07 m of
travel after the command ended.

With the right wheel 8 % weaker (`--wheel-mismatch 0.08`, the test's value, not measured), a straight
command at PWM 100 drifts about 31 degrees right over 2 m of path; with matched wheels it holds its
heading (`tests/test_twin.py::test_wheel_mismatch_curves_right`).

**Fitted** (`--wheels carpet-2026-12-06`, `sim/wheel_model.py`; `sim/floor_figures.py`, docs/2026-12-09-twin-fit.md):
on top of the nominal motor, each wheel's gain (left 0.180, right 0.146 m/s per volt: the right 19 % weaker) and gearbox
friction (left 1.52 N, right 1.64 N at the ground: the carpet's stall, deadbands 1.29 and 1.72 V, so the right wheel
starts near level 0.29 and the left near 0.22 at 12.6 V), the carpet's drag on the body (0.89 N), a small turn scrub
(0.008 N m) and a breakaway of 0.26 N m against starting a left pivot (it holds the left pivot at 0.35). They are fitted
to the real rover's straight speeds and curves and pivot rates on the carpet of 2026-12-06 and the pulses and taped legs
of 2026-12-07; they stand for the nominal wheel radius, track and mass, so they change when those are measured. With
them the twin's straight speed, its curve forward and in reverse and its pivot rates both ways at 0.35, 0.45, 0.55 and
0.70 are each within the tolerance of the recorded figure (`sim/tests/test_floor_figures.py`): at 0.45 0.10 m/s
(recorded 0.12 +- 0.045), pivots -62 / +61 deg/s (-68.5 +- 10 / 48 +- 20); at 0.55 0.20 m/s (0.17 +- 0.05),
pivots -122 / +120 (-122 +- 20 / 125 +- 20). `carpet-2026-12-07` and `-pivot` are the earlier fits, kept for the runs
that use them; `equal` (the default) is the nominal motor alone.

**Measured**: the speeds and turn rates the fit is held to (the recordings, by gyro and camera; not a constant of the
twin), and the range beam's half-angle (30 degrees) and its axis (8 degrees left of the pan), 2026-12-04, for one
target and one range (see Range).

## Map-accuracy benchmark

`map_accuracy.py` (`make map-accuracy`) is an exploring run of the real `roverslam` in the twin (the explorer's own rule, no director; the twin's
gyro; recorded; the map saved; the home marker fix on) scored against the twin's truth: the pose error at every odometry row and at the stations,
per metre and per pivot, by phase (drive, pivot, rest), the filter's stated sd against the real error (rms ratio and the share within 1 and 2 sd), the
saved grid's occupied cells against the world's true surfaces (raw and after the best rigid alignment), the share of the true surface in reach that is
mapped, the free cells inside solids, the same true point put on the map from two stations a minute or more apart (the "1.2 m apart" measure), and every
home fix's size and the error before and after it. The result is `map_accuracy.json` per run and one table per run; `summary` gives the table over seeds.

    make map-accuracy MA_WORLD=lab_home MA_SEEDS="1 2 3 4 5" MA_OUT=build/map-accuracy/baseline [MA_SECONDS=420] [MA_ARGS="--set KEY=VALUE ..."]
    python sim/map_accuracy.py summary build/map-accuracy/baseline        # the table over the seeds (the repo's Python)
    make map-accuracy-test PYTEST_WORKERS=0                                # the scorer on a run made up by hand

Worlds: `lab_home` (the lab of 2026-12-07 with the home triangle at the start, 3.8 m x 3.2 m), `lab_home_mid`, and `doorway_home` (the doorway world, two
rooms, with the triangle at its start: `worlds/doorway_home.xml`; the explorer's box covers both rooms). Options: `--profile rehearse` (default: the real
rover's odometry constants on the twin's camera, docs/2026-12-07-lab-rehearsal.md) or `twin` (the twin's profile at the real camera mount); `--range sonar`
(default: on the camera alone the twin's explorer stops after 3 to 5 m, "no floor in the picture", too short to drift) or `none`; `--sensors truth` (the
true pose in place of the filter's: what the map's own drawing costs); `--twin-arg`, `--drop-twin-arg`, `--set` (a rover.conf key) to switch one source
off or on. A run is real time, 7 to 12 minutes; count the simulators first (at most 4 machine-wide). docs/2026-12-12-map-accuracy.md has the tables.

`--carpet resolvable` (docs/2026-12-12-drive-scale.md): a floor the camera can resolve (`rover_twin.py --floor-preset resolvable-carpet-2026-12-12`: smoothed noise on every
floor material, `--floor-look blobs`, `--carpet-blob`), the twin's camera at the real rover's mount (165 mm up, 4.7 degrees up, the front end's mounted model) and the camera
shaken with the gyro's vibration (`--camera-shake`). The default `plain` is the baseline of docs/2026-12-12-map-accuracy.md. Other tools of the same record:
`make twin-floor-tune` (one short run and the floor fit's statistics, sim/floor_stats.py), `make twin-leg` (a straight drive and the fit against the truth, sim/floor_truth.py),
`make drive-scale-sweep` (the taped legs of 2026-12-07 replayed with a setting changed, sim/drive_scale_real.py), `make slam-pitch`, `make twin-geom`.
`sim/join_truth.py` (docs/2026-12-14-join-twin.md): `slam-join` on pairs of these runs' saved maps, scored against the twin's truth (stations, B's origin, walls, every match).
`make floor-gate-sweep` (docs/2026-12-14-floor-fit-gate.md): the taped legs and benchmark runs replayed with the filter's gate on the floor fit changed and scored against the
tape and the truth; sim/floor_gate_study.py tabulates what the gate refuses against each frame's true motion.
A rehearsal (`explore_run.py lab_norange`, `lab_tof`, ...) takes `--camera-shake` or `--no-camera-shake` (`make slam-rehearse REHEARSE_SHAKE=1|0`), and its result.json says
which it had (`camera_shake`). `make rehearsal-scales` (docs/2027-01-02-rehearsal-camera-shake.md) settles the rehearsal's floor scale per mount with the shake on.

## Wall thickness

`wall_thickness.py` measures how thick the camera's floor layer draws walls and the doorway's frame, on which side, and how much of it each cause makes (the lens's place, the boundary's
range, the cells, the bottom row, far marks, the pose). It replays recordings that exist (`truth.csv`, `slam.conf`, the recording) with `slam-replay --map --camera-only`; it runs no simulator.
The record: docs/2026-12-23-frame-thickness.md.

    cmake --build build/roverslam --target slam-replay
    python sim/wall_thickness.py --replay build/roverslam/slam-replay --out build/wall-thickness RUN_DIR...
