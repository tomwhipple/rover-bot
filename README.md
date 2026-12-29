# rover-cam

A floor rover with a pan camera, so Claude can watch the biped. Separate from the
`robot` repo on purpose.

Design: [docs/design.md](docs/design.md); mapping and exploring: [docs/slam.md](docs/slam.md)
The next bench and floor session, step by step: [docs/session-plan.md](docs/session-plan.md)
Assembly, power wiring: [docs/assembly.md](docs/assembly.md); the IMU holder: [docs/imu-holder.md](docs/imu-holder.md); the pan head: [docs/pan-head.md](docs/pan-head.md)
Wiring: [docs/wiring.svg](docs/wiring.svg) (PDF: [docs/wiring.pdf](docs/wiring.pdf)), exported from the KiCad 10
project in `hardware/` (`hardware/gen_schematic.py` regenerates it).

Status: runs in simulation. On hardware the sketch runs on the aLaMode and `roverd` on the Pi, and the
console receives the rover's state (2026-11-27); it has not been driven. With the drive motors unpowered,
the command path passes `make hw-check` (2026-11-28). `roverd`, `rovercam` and `roverslam` run there as
services, installed by `make deploy` (`roverslam`'s service is built and tested on the twin and the cross-build,
and has not run on the Pi yet). Firmware 2.2.0 measures and reports the board's 5 V rail
([docs/2026-12-07-rail-telemetry.md](docs/2026-12-07-rail-telemetry.md)); it compiles and passes the host's and the
twin's tests, but has not run on the board: a bench check with a meter, and the board's calibration, are still to come.

## Layout

- `firmware/rover/` runs on the aLaMode (board type: Arduino Uno). `rover_core.{h,cpp}` holds the
  serial protocol and every limit, with no Arduino dependency; `rover.ino` is the glue to the motor
  shield (`AFMotor`), the pan servo and the range sensor. Protocol: [docs/serial-protocol.md](docs/serial-protocol.md).
- `firmware/pico_i2c/` is our patch to a USB-to-I2C firmware for a Raspberry Pi Pico, for a bus of the time-of-flight
  sensor's own (#143, option C). Not built or used yet; see [its README](firmware/pico_i2c/README.md).
- `pi/roverd/` is `roverd`, the service for the Pi 4: it owns the serial port, relays commands from the
  [robo-control](../robo-control) bus to the firmware one for one, and publishes the rover's state.
  It needs robo-control checked out beside this repo. Without `ROBO_ZENOH_LISTEN` it listens on
  every interface on TCP port 7447 (a free port, with a warning, if another adapter on the machine has
  7447), so a console can reach it by address (`rover.local` in the console's Setup tab) as well as by
  multicast; its `Info` carries the machine's hostname and those endpoints. The rover's HOME state is
  motors stopped and the pan straight ahead (0): on the console's HOME, `roverd` sends `S` and then
  `P` with the home pan (`--home pan=DEG`, default 0; the launch recipe in `robo/robot.json` passes the
  description's `home`).
- `sim/` is the simulated twin: a MuJoCo rover in a room, running `rover_core` as its firmware behind
  a pseudo serial port, so `roverd` drives it unchanged. See [sim/README.md](sim/README.md).
- `robo/robot.json` describes the rover to the robo-control console. Its `launch.sim` starts the whole simulated rover for a
  console (New Connection, `make console`, the lab server's simulator service; robo-control#153): the twin in the lab world with the
  home triangle, a doorway and the hallway beyond it (`sim/worlds/lab_hall_home.xml`, rendering its mast and overview cameras), `roverd --simulated`, and `roverslam`
  with the twin's settings (`sim/slam_twin.conf`, the gyro the twin simulates) and a maps directory in the run's directory; so the
  console has the camera pictures, the pose, the map, Explore and Go home as for the real rover. `roverslam` keeps keyframes and
  serves them on a port of the run (`{port:keyframes}`, announced on loopback; a console elsewhere fetches them at the simulator's
  host), so a labeller on the simulator's bus puts objects on its map. The mapper is `optional`: where roverslam is not built (off
  Linux, #203) the launcher leaves it out and the console says the mapper is not available there. `launch.sim_core` is the twin in
  its plain room and `roverd` alone, for the tests of robo-control's bus and control (`robo.launch --core`).
- `cad/` holds the printed parts, in build123d: `imu_holder.py` is the BNO085's holder on the top
  deck ([docs/imu-holder.md](docs/imu-holder.md)). `make imu-holder` builds it into `build/cad/`.
  `pan_head.py` is the pan head: the camera and the time-of-flight carrier on the servo's horn
  ([docs/pan-head.md](docs/pan-head.md)), `make pan-head`.
- `pi/rover.cpp` is the earlier SSH command-line tool. It speaks the previous serial protocol and does
  not work with the current firmware.
  Its `rover snap` still works: it takes the picture from `rovercam` when that is running.
- `pi/build-opencv.sh` (with its patch), `pi/vision/` (the CMake glue and `cv.hpp`) and `pi/bench/` build and use the
  reviewed OpenCV 5.1.0: see "On the Pi" below.
- `pi/rovercam.cpp` is `rovercam`, the live camera: it runs `rpicam-vid` and serves its frames as MJPEG
  over HTTP (port 8080; `/snap.jpg` gives one frame), which `roverd` announces to the console as the
  `mast` camera. It holds the camera while it runs. Each frame carries `X-Timestamp` (when it reached
  `rovercam`, s UTC) and `X-Timestamp-Ns`: its capture time, the start of its exposure in ns UTC on
  the Pi's wall clock, the clock `roverd` stamps telemetry with. That is the sensor timestamp from
  `rpicam-vid`'s per-frame metadata (`--metadata` on a pipe, `pi/capture_stamps.hpp`) mapped from
  the boot clock, re-measured at least once a second so a step of the wall clock is followed within
  a second; a frame without a believable one goes out without the header (the recorder then stamps
  it on receipt), as do all frames with an `rpicam-vid` lacking `--metadata-format`,
  `stream_capture_times = 0` in `/etc/rover.conf`, or a wall clock that is not synchronised yet
  (`adjtimex` reports `TIME_ERROR` or `STA_UNSYNC`), as after power-up before NTP settles it. The
  frames also carry `X-Sensor-Boot-Ns`, the sensor timestamp itself in ns on the boot clock
  (`CLOCK_BOOTTIME`), when believable on that clock alone (not after the frame's arrival, not over
  2 s before it, and later than the previous frame's): the stamp the on-board fusion uses, which
  needs no wall clock, so it is sent even when `X-Timestamp-Ns` is not. A frame with no metadata
  record, or `stream_capture_times = 0`, has neither. robo-control's session recorder records the
  stream with these times (its `docs/recording.md`, Video).
  Each frame also carries `X-Frame-Seq`, its number from 1 for as long as `rovercam` runs (a restart of
  the camera keeps counting), and `X-Stream-Id`, `rovercam`'s start in microseconds UTC, so a restarted
  `rovercam` is a new stream (robo-control's `docs/interfaces.md` §6, "Frame numbers and catching up",
  #163). `rovercam` keeps the last 180 s of frames in a ring (`pi/frame_ring.hpp`: 2700 frames at
  15 fps, about 54 MB at the average frame, never over 96 MiB; `stream_ring_s` and `stream_ring_mib` in
  `/etc/rover.conf`). Its slot table is allocated when `rovercam` starts, the oldest frames go first,
  and the frames' bytes are shared by every reader sending them, never copied per reader. A stream is
  read two ways:
  - `GET /mast.mjpg` (the console): the newest frame each time; a reader slower than the camera skips
    frames.
  - `GET /mast.mjpg?from=<seq>&stream=<id>` (the lab's recorder after a gap): every frame from `<seq>`
    on, in order, out of the ring and then live, with no gap or repeat where the ring hands over to live
    frames. The response's head has `X-Stream-Id`, `X-Ring-Oldest` (the oldest frame held when it began),
    `X-First-Seq` (the first frame it sends) and `X-From-Status`, which says where it started:
    `asked` (at `<seq>`: in the ring, or the next frame); `older-than-ring` (`<seq>` has left the ring,
    so at the oldest frame held: `<seq>` to `X-First-Seq` - 1 is a hole); `other-stream` (`<id>` is not
    this stream, as after a restart, so at this stream's oldest frame); `future` (`<seq>` is past the
    next frame, so at the next frame). `stream=` left out means this stream; a `from` or `stream` that
    is not a decimal number gets 400. A reader that falls more than the ring behind (a Wi-Fi stall)
    jumps to the oldest frame held, and the jump in `X-Frame-Seq` is its hole; one that takes nothing
    for 10 s is closed and reconnects with `from` = its last frame + 1. No reader blocks the camera or
    another reader: each is sent from its own thread, which holds the ring's lock only to take a
    pointer.
- `/etc/rover.conf` on the Pi holds the camera settings for both (rotation, sizes, frame rate, port)
  and `roverd`'s `drive_trim`; `pi/rover.conf` is the copy `make deploy` installs when the Pi has none,
  so an existing Pi's file lacks any key added since, and a missing key keeps its default. `make deploy`
  keeps this repo's copy beside the record as `rover.conf.shipped`, and `make deployed` reports how the
  Pi's file differs from it: values that changed, keys the shipped file knows nowhere, and keys the
  Pi's file lacks.
  `drive_trim` is the wheel trim that makes the rover drive straight: tenths of a percent,
  -300..300; positive slows the left wheel, negative the right; left out, 150 on the real rover and 0
  on the twin. It applies to every controller but the explorer, which trims the wheels itself. Edit it
  on the Pi and `sudo systemctl restart roverd`; no rebuild or deploy. How to set it:
  [docs/serial-protocol.md](docs/serial-protocol.md#wheel-trim). `pi/roverd.service` and
  `pi/rovercam.service` start `roverd` and `rovercam` at boot, as `robot`: the Pi's service account,
  which cannot log in and has no sudo. The lab's Pi flashing script and its Ansible play
  `robot-pi.yml` create it (in the serial, camera and GPIO groups); `make deploy` refuses a Pi without
  it. The login accounts build and deploy; nothing of the rover's runs as one.
- `pi/flash-alamode.sh` flashes the aLaMode from the Pi: it pulses the reset on
  GPIO18 (header pin 12), then runs `avrdude` over `/dev/serial0`, and leaves the pin driven high.
  The Pi needs `avrdude` and `pinctrl`.
- `pi/board-reset.sh` (run by `make deploy`; `make board-reset`) holds GPIO18, the ATmega's reset
  line, output high at every boot and now, so noise cannot reset the controller through the coupling
  capacitor ([docs/2026-12-10-firmware-restarts.md](docs/2026-12-10-firmware-restarts.md)).

## On the Pi

The Pi compiles nothing (#56): `rover`, `rovercam`, `imu_dump` and `roverd` are built on the lab
server (mira) for the Pi's CPU and copied over ssh to `PI_HOST` (default `rover.local`), with the
sources of the units and scripts (`pi/`, `firmware/`, copied to `~/rover-cam` by checksum).

- `make deploy` runs `pi/deploy-send.sh` here: `pi/cross/cross.sh verify` (the cross image is the
  pinned one and holds the reviewed maintainer scripts), the cross-build of `rover`, `rovercam`,
  `imu_dump` and `roverd` (`--network none`; every binary through `check-binaries.sh`, so a program
  that needs a library or a symbol version the Pi lacks never leaves), and a `manifest` of the commits
  and each program's sha256. It refuses a manifest with a note ("NOT DEPLOYABLE") or built from a dirty
  tree (`ALLOW_DIRTY=1` allows it; the record then says `-dirty`). Then it sends the sources, the four
  programs and, last, the manifest, and runs `pi/deploy.sh` on the Pi, which only installs: it checks
  every program against the manifest first (not in it, not sent, sha256 different, or a library the
  loader cannot find: it refuses and installs nothing), installs each program to `/usr/local/bin`
  where its sha256 differs from the manifest's and each unit (`pi/roverd.service`,
  `pi/rovercam.service`) to `/etc/systemd/system` where it differs, and restarts a service only when
  its program, unit or record changed; with nothing changed it takes a few seconds and restarts
  nothing. No compiler, cmake or protoc is installed or called on the Pi. `make deploy-dry-run`
  prints what `make deploy` would run. The record, `/usr/local/share/rover/deployed.json`, holds both
  repos' commits, whether the built trees (this repo's `pi/`, `firmware/` and `robo/`; robo-control's
  `core/` and `schemas/`) differed from them, the image the programs were built in and their
  sha256; the manifest is kept beside it. `roverd.service` passes the rover commit
  (from `deployed.env`) as `--description-commit`, which `Info.description_commit` carries, and the
  description's home as `--home pan=0`. The Pi needs the zenoh-c, zenoh-cpp and protobuf runtime
  libraries (`libzenohc` 1.10.2, `libprotobuf32t64`), which the loader check names if missing. It also points the Pi's clock at the lab server
  (`pi/timesyncd-lab.conf`, a systemd-timesyncd drop-in: mira on the LAN, then on the Tailnet;
  robo-control#44), once mira answers with synchronised time. It also runs `pi/board-clock.sh`, which
  makes the aLaMode's battery-backed clock (a DS3231 on the Pi's I2C bus) the Pi's boot clock, so a
  power-off no longer leaves the Pi's time, and its frames' times, wrong until NTP syncs (#40);
  `make board-clock` runs it alone (`ARGS=--check` only reports). It also runs `pi/board-imu.sh`, which
  sets up the rover's BNO085 IMU (at 0x4B) on its OWN I2C bus, a software one (the kernel's `i2c-gpio`)
  on GPIO4 (header pin 7, SDA) and GPIO17 (pin 11, SCL), `/dev/i2c-3`: the hardware bus 1 (pins 3 and 5,
  shared with the clock chip) is too noisy while the motors run, and the IMU there failed its reads and
  restarted (#43, [docs/2026-12-07-imu-own-bus.md](docs/2026-12-07-imu-own-bus.md)). It puts the
  `dtoverlay=i2c-gpio,bus=3,...` and `gpio=4,17=pu` (pull-ups) lines in `config.txt` under `[all]`, once
  each, loads the bus at once if it is not there (no reboot after a deploy), makes the `i2c-dev` module load
  at boot, and reports whether the IMU answers on bus 3 (and says so when it still answers on bus 1, the old
  wiring). Bus 1 stays on for the clock chip at the kernel's 100 kHz: the deploy drops the old 400 kHz line
  (`BOARD_IMU_BAUD=400000` puts it back). The software bus's speed is one variable in the script
  (`i2c_gpio_delay_us`, 2). The deploy also removes the temporary `roverslam.service.d/imu-bus-temp.conf` of
  2026-12-07. `make board-imu` runs the script alone (`ARGS=--check` only reports). The deploy also
  installs `imu_dump` (`pi/imu/`, the BNO085 reader's tool, #43); `make imu-dump ARGS="--seconds 10
  --stats --quiet"` runs it on the Pi (it only reads the IMU: nothing moves, `roverd` is untouched;
  `--raw FILE` saves every packet for the host tests, `--read FILE` lists the IMU's restarts and their causes
  from such a file on any Linux machine). It and `tof_dump` side by side, for the bus they share:
  `docs/2026-12-09-tof-pi-side.md`, "Both readers together".
  The deploy also installs a udev rule (`pi/60-rover-i2c-tof.rules`) that names the bus of a USB I2C adapter `/dev/i2c-tof`, for a
  time-of-flight sensor on a bus of its own (#143, option C, the same document); with no such adapter it does nothing.
  The deploy also runs `pi/board-journal.sh`, which keeps the Pi's journal on the SD card across power
  cycles: Raspberry Pi OS keeps the journal in memory only, so every power-off erases what the services
  and the kernel said (the 2026-12-07 sensor burn-out left no record on the Pi). A journald drop-in
  (`/etc/systemd/journald.conf.d/50-rover.conf`) sets `Storage=persistent` with limits that protect the
  card — at most 200M of journal, at least 1G free, nothing older than a month — and
  `SyncIntervalSec=30s`, so at most about 30 s of ordinary messages are lost at a power loss.
  `make board-journal` runs it alone (`ARGS=--check` only reports). `ssh rover.local journalctl -b -1`
  then shows the previous boot.
- `roverslam` (`pi/slam/`, #38, #42) is installed by the deploy as a service, `pi/roverslam.service`: enabled at
  boot, started after `roverd` and `rovercam` (it reads their State and camera stream), run as `robot`, started
  again after a failure (`Restart=on-failure`, with no limit on tries), restarted with `roverd`, recording
  each exploring run and nothing else (`slam_record_dir`, `/var/lib/rover/recordings`: below) and exiting when it cannot open the bus
  (`--require-bus`) so that systemd starts it again. It runs the camera front end and the odometry filter and
  publishes the pose on the bus, `robot/rover/pose` (robo-control's `PoseEstimate`, 15 a second: one for each
  frame the filter ran on; docs/slam.md "On the bus"). It also builds the sonar map on a thread of its own
  (`rs-map`, #44) and publishes it as `robot/rover/map/tiles` (`MapTiles`: changed tiles at most once a
  second, the whole map every 60 s and to a query; the pose carries the map's id; `--no-map` turns it off;
  [docs/2026-12-06-map-on-the-bus.md](docs/2026-12-06-map-on-the-bus.md)). The explore service is in `roverslam` and idle: the
  console's Map tab starts and stops exploring and saves or renews the map over the bus (`map/command`, `map/status`; #46, twin only so
  far; [docs/2026-12-07-explore-control.md](docs/2026-12-07-explore-control.md); builds against robo-control's `MapCommand`/`MapStatus`:
  `ROBO_CONTROL_DIR`; `make explore-console` runs a lived world from a console-side start). `roverslam --explore` (never from
  `rover.conf`) starts a run at once; the run takes control as an agent and explores a room by itself; `make explore-twin` runs the
  twin's long exploration runs by hand ([docs/2026-12-06-explorer-twin.md](docs/2026-12-06-explorer-twin.md): the rules and their
  numbers, the runs, what the first real-floor run needs; [docs/2026-12-06-explorer-twin-fidelity.md](docs/2026-12-06-explorer-twin-fidelity.md):
  the twin's simulated gyro and true pose for `roverslam --sim-sensors` (twin only), the `*_lived` worlds, the three matrices).
  *Built (2026-12-07, twin and recordings only):* the explorer drives through the breakaway controller (a level raised while the rover is not seen to
  move, floors saved with the map), and the mapper keeps surface and stuck layers that the planner uses; `make explore-surfaces` runs the twin's
  comparison ([docs/2026-12-07-surfaces-and-breakaway.md](docs/2026-12-07-surfaces-and-breakaway.md)). Both layers are now on the bus as
  `surface_gain` and `stuck` beside occupancy (the console's Map tab has the toggles), and `make layers-continued` shows a continued map
  restoring floors and layers on the twin ([docs/2026-12-07-layers-on-the-bus.md](docs/2026-12-07-layers-on-the-bus.md)).
  `roverslam --floor` (off unless given) adds the camera's floor to the map
  ([docs/2026-12-06-floor-follower.md](docs/2026-12-06-floor-follower.md): the follower, the fusion with the sonar, by-eye counts on
  the real frames, the twin's scores and the dangerous error, the cost). It also finds stations (the body still,
  the head sweeping wide), keeps five keyframes at each with ORB descriptors, serves their JPEGs on port 8081, and
  saves the map under `/var/lib/rover/maps` (`make pull-maps` copies it to the lab server); a start goes on
  with the newest saved map when the view at rest agrees with it, else begins a new one (`slam_map_start = verified`; [docs/slam.md](docs/slam.md), "The start rule"; [docs/2026-12-06-stations-keyframes-saving.md](docs/2026-12-06-stations-keyframes-saving.md);
  keyframe matching, the sonar veto and the pose graph's solver are built as a tested library and the `slam-match` replay tool, not yet
  wired in: [docs/2026-12-06-station-matching.md](docs/2026-12-06-station-matching.md); `roverslam --corrections` applies them live, off by default until the twin's matches are right: [docs/2026-12-06-live-corrections.md](docs/2026-12-06-live-corrections.md), #45; `make match-truth` scores the matcher against the twin's truth: [docs/2026-12-07-match-truth.md](docs/2026-12-07-match-truth.md)). `make deployed` shows its state, restarts and last
  journal lines; `journalctl -u roverslam` its status every minute. `robot` joins the `i2c` group (the deploy
  does it, once) for the IMU. Only one `roverslam` may use the IMU's I2C bus: a second one refuses to start,
  saying so. That is why a recording steps the service aside: `make slam-record` stops the service, records
  with a `roverslam` of its own (which publishes the pose too) and starts the service again when that ends,
  however it ends, if it was running when the recording began.
  The recording holds what the SLAM will replay: every camera frame as the JPEG the camera sent, every IMU
  sample (the three reports), and every State, command and control message from the bus, each with
  its boot-clock time. A drive: `make slam-record REC=floor1 ARGS="--seconds 120"` (Ctrl-C ends it
  too; it needs `imu_dump` stopped, since the IMU has one I2C client), then `make slam-fetch REC=floor1`
  (rsync to `~/rover-data/recordings/floor1`, then it runs `slam-info`); `make slam-info REC=floor1`
  shows it again, `make slam-list` lists the Pi's.
  **A real drive is a run of the service, not of a script** (#46). The service records each exploring run
  (a `MapCommand` Explore that was accepted, the console's Map tab or `python -m robo.maprun explore --wait`
  in robo-control) into its own directory under `slam_record_dir` (default `/var/lib/rover/recordings`, made by
  the deploy), named by the UTC stamp, from 4 s before the start (the recorder holds 6 MB of the latest frames
  and IMU in memory) to 4 s after the end, and records nothing while it idles. The directory holds the replay
  files, `run.txt` (the limits asked and in force, the map's directory name, how it ended and the counts),
  `explore-trace.csv` and `odom.csv`. `slam_record_keep_mb` (4000) is the budget: before a run's recording
  opens, the oldest run directories this recorder made (they carry a `.rover-run` marker; a directory
  without it, or a symlink, is never touched) are removed until the rest fit. A recording that cannot open
  does not stop the run: the answer to the start says "NOT recorded: why" and the log says it too. It costs
  about 19 MB a minute (the camera's JPEGs as they come; 15 a second) and, measured on this machine, 0.14 ms of
  CPU for each second of input on the recorder's thread, none on the map's or the core's: docs/slam.md
  "A recording of each exploring run". From mira: `make slam-runs` lists them, `make slam-fetch REC=last`
  (or a stamp) fetches one, `make slam-report REC=<stamp>` reports on it (`tools/run_report.py`), from the lab's
  sessions when they hold the run and from the fetched copy only as a fallback that says so. `--record DIR`
  still records the whole process and `--no-record` nothing, as before.
  The recording is `pi/vision/recording.hpp`'s
  format; its events are described in `pi/slam/messages.hpp`. `meta.txt` holds the counts (frames
  received, written and dropped, queue high water marks, IMU restarts and gaps, bytes a minute); a
  full disk drops and counts, it never stalls the camera. Its keys in `/etc/rover.conf`:
  `slam_stream_url`, `slam_imu_dev`, `slam_imu_addr`, `slam_imu_hz`, `slam_imu_poll_ms` (the reader's poll period, 4 ms: the software bus costs CPU per bit, and 10 made the hub reset at motor starts), `slam_record_dir`, `slam_record_keep_mb`, and for the
  camera front end (tracking, floor motion, gyro, head pan; built when OpenCV 5.1.0 is, `make opencv`)
  `slam_cam_focal_px`, `slam_cam_height_mm`, `slam_cam_tilt_decideg` (the last two are the owner's
  ruler measurement, 165 mm and level; a second calibration, rover-bot#39, is to come; outputs say "measured
  by hand, not calibrated"), `slam_cam_calibrated`, `slam_gyro_sign`,
  `slam_pan_sign`, `slam_gyro_gap_ms`, `slam_pan_lag_ms`, `slam_cv_threads`, and for the odometry
  filter (`pi/slam/odometry.hpp`: pose, speeds, motor gains, deadband, gyro bias; STUCK and SLIP flags)
  `slam_wheel_lag_ms`, `slam_track_mm`, `slam_cam_ahead_mm`, `slam_wheel_gain_milli` and `slam_wheel_gain_band_permille` (the
  floor's wheel gain, the filter's prior, and the band the learned gains stay in; docs/2026-12-07-false-stuck.md),
  `slam_odom_profile` (`rover`, or `twin` for the simulated
  twin's values; docs/2026-12-06-slam-odometry-real-floor.md). `make slam-replay REC=name
  ARGS="--csv out.csv --odom odom.csv --summary out.txt"` runs the same library over a recording (a row
  per frame; byte-identical on every run; the odom columns are documented in `pi/slam/odom_csv.hpp`, and
  `roverslam --record DIR` writes `DIR/odom.csv`); `make slam-cv-test` is its test, including the twin
  clips in `pi/slam/testdata/twin/`, which `make slam-twin-data` regenerates from the simulated twin
  (sim/README.md; docs/2026-12-06-slam-odometry-twin.md). `tools/board_truth.py` finds the printed calibration board and the
  floor tag in a recording's frames and gives the camera's pose against them (ground truth for the odometry, the camera's tilt
  and the station matcher; docs/2026-12-06-board-ground-truth.md). `slam_cam_mount = pan` (the default; `level` for a level camera) with the
  `slam_mount_*` keys puts the camera on its head's tilted pan axis in the floor fit, the far-field turn and the floor
  follower (docs/2026-12-07-measured-camera.md; docs/2026-12-07-pan-mount.md). `make head-calibration REC=...` measures those keys from a
  recording of the board during a pan sweep ([docs/head-calibration.md](docs/head-calibration.md)).
- `make pi-remove-build-tools` is a dry run that prints what removing the build dependencies this
  project put on the Pi would do: `cmake`, `protobuf-compiler`, `libprotobuf-dev`, the zenoh `-dev`
  packages, `libeigen3-dev`, `libtbb-dev`, `libturbojpeg0-dev` and Debian's OpenCV 4.10 (`libopencv-*`);
  `ARGS=--apply` does it (`pi/remove-build-tools.sh`). The Raspberry Pi OS image's own toolchain
  (`build-essential`, gcc, binutils, `libc6-dev`, the kernel headers, `rpi-eeprom` and friends) stays;
  a simulation that would remove any of it is refused by name. It works out the libraries the four
  programs and `rpicam-vid` load (`ldd`, `dpkg -S`), marks those packages manual (a dry run simulates
  as if they were, without marking), simulates `apt-get remove --autoremove`, and refuses if that
  would remove one of them or anything outside its allow-list; after removing it re-runs the `ldd`
  check and the services' states. It leaves `/opt/rover/opencv-5.1.0` alone and says how big it is (`make deploy` removes that tree).
- `make deployed` prints what the Pi runs: for each program (`rover`, `rovercam`, `imu_dump`,
  `roverd`) the commit it was built from and whether the installed file matches the manifest it was
  deployed with (its sha256; `DIFFERS` or `NOT INSTALLED` otherwise), the image it was built in,
  the record, `roverd --version` and its arguments,
  the firmware's last hello, the services' states, whether the clock is synchronised, and to what,
  the board's clock (`board-clock.sh --check`), the IMU (`board-imu.sh --check`), the journal kept across power cycles (`board-journal.sh --check`), whether `imu_dump` is installed and the OpenCV build's
  manifest (or `no OpenCV build`).
- OpenCV 5.1.0, for the SLAM work ([docs/slam.md](docs/slam.md)), is built from source: the reviewed
  tarball (`OPENCV_TARBALL`, default `~/rover-data/opencv-src/5.1.0/`; its sha256 is checked first),
  static, with six modules, no downloads and no plugins, by `pi/build-opencv.sh`. `make opencv`
  builds it on this machine (10 to 20 minutes, in `~/.cache/rover-bot/opencv/<version>-<flags
  hash>-host`, where the pre-push gate's sandbox reads it; quick when already built).
  `make cross-opencv` builds the same tree for the Pi on this machine in two minutes; the programs
  link it statically, so the Pi needs no OpenCV tree: `make deploy` removes the old Pi-built
  `/opt/rover/opencv-5.1.0` when it finds one (#56), and `make pi-opencv` is retired. A program links it through `pi/vision/CMakeLists.txt`
  (`find_package` exact, `rover_cv`) and includes OpenCV only through `pi/vision/cv.hpp`, whose
  comment is the list of rules for code. `make opencv-test` checks the numbers (Lucas-Kanade, RANSAC
  affine, homography, PnP, ORB with the Hamming matcher) and is skipped with a message until
  `make opencv` has run; the pre-push gate runs it. `make bench` runs the tracking benchmark
  (`pi/bench/bench.cpp`) here; `make pi-bench` copies the cross-built one (`build/pi/bench`, after
  `make cross-opencv` and `make cross-build`) and the two frames to the Pi and runs it there.
- The cross-build (#56) compiles what runs on the Pi on this machine, in a container of `pi/cross/`:
  Debian 13 (the Pi's release) pinned by digest, Debian's arm64 cross compiler 14.2 and the arm64
  `-dev` packages (protobuf 3.21.12, turbojpeg, Eigen) at exact versions from a dated snapshot of the
  archive, signatures checked, the full install set in `pi/cross/install-plan.txt`. `make cross-image`
  builds it (the only step with network, with `make cross-fetch` for the zenoh 1.10.2 release zips,
  pinned by sha256 in `pi/cross/zenoh.pins`, kept in `~/.cache/rover-bot/cross-dl` so every checkout
  and worktree shares them; each is checked against its pin on every build). `make cross-build` then compiles `rover`, `rovercam`,
  `roverd` and `pi/vision`'s test and benchmark with `-march=armv8-a+crc -mtune=cortex-a72`, in a
  container with `--network none`, an unprivileged user and the checkout read-only, checks every file
  (AArch64, only libraries the Pi has, no symbol newer than the Pi's glibc and libstdc++) and writes
  `build/pi/` with a `manifest` naming the commits and each file's sha256. `make cross-opencv`
  builds OpenCV 5.1.0 the same way (`pi/build-opencv.sh ... pi-cross`: the Pi's flags and checks) into
  `build/pi/opencv-5.1.0`, the tree for `/opt/rover/opencv-5.1.0`. `make deploy` runs the build (see
  above) with the same cached OpenCV cross tree as `make cross-gate` (built once if missing), so
  `roverslam` has its camera front end; the manifest says `roverslam_front_end=1`, and
  `make deploy` and the Pi's install refuse a `roverslam` without it (`make deployed` shows it); the pre-push check runs `make cross-gate` where the image with the pinned ID exists: the
  same build of every program and test (with the vision tests, against the OpenCV cross tree cached by
  key in `~/.cache/rover-bot/opencv/`, built once) and `check-binaries.sh`, so a change that does
  not compile for the Pi fails before a deploy; without the image (the scheduled runs, a Mac) it
  prints `skipped: no cross image` and passes. `make cross-test` checks the parts that need no
  container.
- `make upload` compiles the sketch with `arduino-cli` and flashes the aLaMode from the Pi, with
  `roverd`, which owns the serial port, stopped meanwhile. Where `arduino-cli` is on PATH (the lab
  server, mira: #24) it compiles here and copies the hex to the Pi, which then needs only `avrdude`
  and `pinctrl`; elsewhere (`FW_HERE=0`) it compiles on the Pi (run `make firmware-deps` once
  first). Arduino's avr-gcc runs on Linux (x86_64 and the Pi's arm64) but has no Apple Silicon build.
- `make hw-check` (`tools/hw_check.py`) checks the command path on the real rover from this machine,
  over the bus, as an agent: Info, take, pan moves and their rate, a range scan across the pan, the
  low-pack refusal of a drive command, HOME, a Stop from another identity, lease expiry, State timing
  and the clock offset, the mast camera; `ARGS=--restart` also restarts `roverd`. It pans the head
  across `--pan-min`..`--pan-max` (default -60..+60, inside the firmware's 75 degree edges). The
  drive motors must be unpowered: it sends nothing unless the firmware reports `LOW_PACK`, aborts if
  that clears, and ends with HOME and a release.
- `make drive-check` (`tools/drive_check.py`) is its powered counterpart, for the rover with its wheels off
  the ground and a person watching them: `make drive-check ARGS=--wheels-up` (it sends nothing without
  that flag). The drive motors must be powered: it refuses when a human or anyone holds control, the
  firmware reports `NO_LINK` or `LOW_PACK`, or the pack is outside 10.5..12.9 V, and aborts if `LOW_PACK`
  or `NO_LINK` appears or a wheel is applied while zero was commanded. It sweeps the head 0, -60, +60, 0
  (`--no-pan` skips it), then drives forward, reverse, spin left and spin right for `--seconds` (1.5) at
  `--level` (0.3, 0.1..1.0) with `--pause` (1.0) between, comparing the PWM the firmware applied with
  what roverd's mix gives, and ends with HOME and a release. A forward move the approach limit slows is
  reported SLOWED, not failed: point the head at open space. It cannot see the wheels: the person
  watching confirms each wheel's direction and the head's sweep. The result is in
  `build/drive-check/result.json`.

## Pre-push hook

`make hooks` once per clone turns on `.githooks/pre-push` (`git config core.hooksPath .githooks`; it
holds in every worktree). Before a push goes out it runs `make prepush` (`tools/prepush.sh`), which
checks that [AGENTS.md](AGENTS.md)'s common rules are the ones the robot repos share (`make
common-rules`) and that every tracked picture is listed in `tools/tracked_images.tsv` (`make image-guard`,
[docs/privacy.md](docs/privacy.md)), builds step 1 one after another, then runs the gates of steps 2 and 3 side by side, each with its
log in `build/prepush-logs/<stamp>-<pid>/` (`PREPUSH_SERIAL=1`: one at a time), and fails the push if
any failed:

1. Compile: `pi/rover` and `pi/rovercam` (`-Wall -Wextra -Werror`), the firmware core host library and
   host test (`-Wall -Wextra -Werror`), `roverd` (`-Wall -Wextra -Wshadow -Wconversion -Werror`). The
   Arduino sketch too, if `arduino-cli` is on PATH; otherwise it prints `skipped: arduino-cli not
   installed` (mira has it, #24; on a Mac the sketch builds on the Pi).
2. Tests: `make test` (the firmware core's host test, the twin, `roverd`, the Pi programs, `rovercam`
   against a stand-in `rpicam-vid` and its capture-time logic under ASan/UBSan, `roverslam-test`, and
   `slam-cv-test`: the front end, the odometry filter and the mapper on the twin's recorded clips, about a
   minute, SKIPPED with a message where OpenCV 5.1.0 is not built); the
   Python suites run in `PYTEST_WORKERS` pytest-xdist workers (default 8, 0 = one process).
3. Static analysis: `cppcheck` (warning and portability findings, `firmware/` and `pi/`), `clang-tidy`
   (`bugprone-*` and narrowing conversions, set in `.clang-tidy`), and `mypy` over `sim/`,
   `pi/roverd/tests/` and `firmware/pan_cal/` (settings in `mypy.ini`; it runs from the robo-control
   venv, `$(PY) -m mypy`). A missing tool fails the step with an install hint
   (`brew install cppcheck llvm`; with Homebrew's llvm the hook finds `clang-tidy` even though it is
   not on PATH).

`ROBO_CONTROL_DIR` and `PY` are as for `make test`. `ROVER_HOOK_SKIP=cppcheck,clang-tidy,mypy,arduino
git push` skips those steps for one push and says so loudly. `ROVER_CHECK_WRAP='cmd args'` runs the whole
check under a wrapper command (a lock, a sandbox: the bus tests open zenoh sessions on the network).
`git push --no-verify` skips the hook.

On the lab server (host mira) the hook runs the gate only through `~/code/claude-runs/bin/rover-gate`
(or the wrapper `ROVER_GATE` names, which is also how to use the sandbox elsewhere) and refuses the
push if it is missing. The wrapper runs `make prepush` in a private network namespace (loopback only,
with loopback multicast so zenoh scouting works), with ESP-IDF's cmake on PATH, `CMAKE_PREFIX_PATH`
set to the reviewed native prefix, `CI=1`, Qt offscreen and CPU only, and takes one of robo-gate's
slots, so rover and robo-control gates together never exceed two. Python checks use robo-control's
reviewed venv (`ROBO_CONTROL_DIR`, default `../robo-control`); nothing here installs into it. Run a
gate by hand with `rover-gate -C <checkout>`. `make lint` runs all the analysis; `make cppcheck`, `make tidy` and `make mypy` run one each.

## Pins (aLaMode)

| Pin | Use |
|---|---|
| D0/D1 | serial to the Pi, 115200 |
| D4, D7, D8, D12 | motor shield latch |
| D5, D6 | PWM for M3 (left) and M4 (right) |
| D9 | pan servo signal (shield header S2) |
| D10 | Ping))) ultrasonic sensor, trigger and echo on one pin (shield header S1) |
| A0 | pack voltage, 10k over 4.7k divider, read against the 5 V rail (AVcc, the ADC's reference) |
| AVcc | the board's 5 V rail, on no header: the ADC's reference, which the firmware measures through the chip's internal bandgap and reports. Each board's `BANDGAP_MV` and `BANDGAP_CALIBRATED` (`rover.ino`) are set from a meter once (see Use) |
| D2, D3 | reserved for wheel encoders (odometry, for self-driving and SLAM later) |
| A1 / A2 | free (a 4-pin HC-SR04 would use them: trigger / echo) |

## Use

Drive the simulated rover from the console (`make console` calls the robo-control repo):

```
make console            # the rover's console on its local simulation
make console SIM=0     # the real rover
```

Here: `make robo-control` builds `roverd` and the twin's firmware library, `make test` runs the
tests on this machine (firmware core, twin, `roverd`, the Pi programs), `make sim` runs the twin
alone. `make` lists every target.

robo-control builds `roverd` once per robo-control checkout (the main one, each worktree), into a
directory of that checkout it passes as `ROBO_CONTROL_BUILD` (`make robo-control` and `make test`; the
default is `build/`), so gates in two of its worktrees run from this checkout at the same time. The
adapter in `robo/robot.json`'s simulated stack is `{build}/roverd/roverd`: the `roverd` of the build
its launcher names. What does not depend on the robo-control checkout (the firmware core library,
`pi/rover`, `pi/rovercam`, the test binaries) is shared, and renamed into place when it is rebuilt.

## Limits (in firmware)

PWM is capped at 150, a drive command lasts 300 ms unless refreshed, forward speed falls from 150 at 80 cm to 60 at 10 cm
and stays at 60 below that (the range never stops the rover), and nothing drives below 10.5 V on the pack. With no divider on A0 the pack check fails, so wire
it (or lower `MIN_PACK_MV`) for bench tests.

The 5 V rail is reported: the last field of the firmware's status line, the `rail` sensor on the bus. `RAIL` is set
while a calibrated board's rail stays outside 4750 to 5250 mV for 200 ms. That is a report only: it stops nothing, and the
low-pack rule stays the only one that refuses to drive.

**An uncalibrated board** (`BANDGAP_CALIBRATED` false in `rover.ino`, as shipped; its hello says `rail_cal=0`) reports
the rail but judges nothing: `RAIL` is never set, the pack reading is scaled by 5000 mV exactly as before, and `roverd`
marks the `rail` sensor not valid and logs one line. To calibrate it, once per board:

1. Flash the firmware.
2. With the rover idle on the bench, put a meter on the 5 V pin.
3. Read the reported rail: the status line's last field, or the `rail` sensor.
4. Set `BANDGAP_MV = 1100 * meter_mV / reported_mV` and `BANDGAP_CALIBRATED = true` in `rover.ino`, in one edit.
5. Flash again.
6. Check that the reported rail now equals the meter within 20 mV and the pack reading is within 1 % of a meter on the pack.

Details and what is not verified: [docs/2026-12-07-rail-telemetry.md](docs/2026-12-07-rail-telemetry.md).
