# The pose on the bus, and roverslam as a service

2026-12-06 · issue #42 step 4 and the service part of #38. Code: `pi/slam/pb_encode.hpp`,
`pose_encode.hpp`, `pose_publisher.hpp`, `single_owner.hpp`, the bus thread in `main.cpp` and
`bus_source.hpp`, `pi/roverslam.service`, `pi/deploy.sh`. Tests: `pi/slam/test_pose_encode.cpp`,
`test_single_owner.cpp`, `sim/tests/test_pose_wire.py`, `sim/tests/test_pose_bus.py`, `pi/test_deploy.sh`.
Everything below is the simulated twin on the lab server (x86-64, rendering at the same time) or the
cross-build; **nothing ran on the Pi** (it was off).

## What `roverslam` publishes

`robot/<id>/pose`, robo-control's `PoseEstimate` (docs/interfaces.md section 9), best effort and dropped
on congestion as that topic is, once for each frame the filter ran on: 15 a second while the camera
runs. The design says 15 Hz, which is what this does; it is the camera's rate, not a timer, so the
pose stops when the camera does (a pose the filter did not compute is not published as a fresh one; the
console draws one older than 2 s as stale). If the bus thread falls behind and several results are
waiting, only the newest is put and the rest are counted (`pose_skipped`: 0 in every run below).

| Field | What it holds |
|---|---|
| `header` | `source_time_ns` UTC at publication, `synced` (the kernel's NTP flag, read once a second), `seq` from 1 |
| `stamp_ns`, `stamp_clock` | the frame's exposure start on UTC: its boot-clock time plus the offset of the two clocks read together; `TIME_BASE_UTC` |
| `map_pose`, `odom_pose` | the filter's pose, the same until a map corrects one; x ahead, y left, yaw counter-clockwise, from where the filter started |
| `map_id`, `map_revision` | the live map's id and the revision of the last map message put on the bus (empty, 0 before the map was published or with `--no-map`; see 2026-12-06-map-on-the-bus.md) |
| `covariance` | the filter's 3 x 3 of (x, y, yaw), nine floats |
| `forward_mps`, `turn_radps` | the filter's speeds |
| `surface_gains` | `gain_left`, `gain_right` (m/s per volt), `deadband_v` |
| `state`, `flags` | LOST, else STUCK, else SLIPPING, else TRACKING; `STUCK`, `SLIP`, `VISION_LOST`, `LOST` |
| `sources` | `camera` when a floor, far-field or no-motion measurement was used, `imu` the gyro, `sonar`, `wheels` when the wheels were driven |

A second message type (map tiles, #44) is a small addition: `pb_out::Writer` has the field writers a tile
message needs (varints, floats, strings, packed floats, length-prefixed sub-messages), a new
`encode_*` function beside `encode_pose`, and a publisher declared in `ZenohBus::open` beside the pose's
(`robo::bus::declare_robot_publisher` gives it the topic's QoS). Map tiles carry zlib-compressed bytes:
the writer would need a `bytes_field` for them (not written: nothing uses it yet).

## No protobuf library

`roverslam` links no protobuf and still does not. The encoder is 130 lines in the style of
`state_decode.hpp`'s reader and writes into a 512-byte buffer on the stack (the largest message, every flag and
source with a 64-byte map id, is 315 bytes). Why not link protobuf: the Pi needs `libprotobuf32t64` for
`roverd` anyway, so linking costs nothing in installation, but it brings generated code, a runtime that
allocates on every `SerializeToString`, and a second place for the schema's version to drift; for a message with
fifteen fields the hand-written writer is shorter than the build glue.

**Proof of byte-compatibility** (`sim/tests/test_pose_wire.py`): `test_pose_encode --emit` prints 309 cases (all
zero, a typical frame, every flag and source with the largest numbers and a 64-byte map id, each flag alone,
300 random frames from a fixed seed) with the inputs in exact hex floats and the bytes the encoder made. For
each, the test builds the same `PoseEstimate` in Python from robo-control's generated class and checks that (1) the C++
bytes parse with the library to an equal message (C++ encodes, Python decodes) and (2) they are identical, byte
for byte, to what the library serialises (`deterministic=True`). All 309 pass. The reverse direction is not needed
for this message: `roverslam` only publishes it; the messages it reads (State, Intent) are decoded by
`state_decode.hpp`, tested in `test_inputs.cpp`.

## Cost

Nothing on the hot path allocates or waits. `rs-core` copies each frame result (608 bytes) into a second
fixed single-producer queue (`pose_rows`, 64 deep: 4 s at 15 Hz; a full queue drops and counts) in addition
to the one it already fills for `odom.csv`; that is the whole of its added work. The bus thread (`rs-bus`)
wakes every 5 ms, pops what is queued, encodes into its stack buffer and puts it; zenoh copies the bytes once
inside the put (the bus thread's allocation, off every hot path). `test_pose_encode` counts allocations
with a replaced `operator new`: the encode and the publisher's drain make none.

Measured on the lab server (x86-64), not the Pi:

| | mean | largest |
|---|---|---|
| `encode_pose` alone, `-O3`, 200000 calls | 0.05 us | |
| the encode inside the publisher (two clock reads included), live, 180 poses | 1.4 to 2.0 us | 2.7 to 23 us |
| the zenoh put, live, loopback, 180 poses | 11 to 19 us | 30 to 57 us |
| the frame's exposure to the put returning | 27 ms | 52 ms |

The last row is the whole of rs-front end's decode, tracking and filter plus queueing (the twin's rendering
shares the machine), not the pose's own cost; the design's budget is a frame tracked and fused within 30 ms.
On the Pi the encode will cost several times the first row and the put perhaps 50 to 100 us; neither is
measured, and `test_pose_encode` (cross-built, runs there) prints the encode's cost when run on the Pi.
`roverslam` itself prints `pose_encode_*_us`, `pose_put_*_us` and `pose_frame_to_bus_*_ms` in its exit
summary and in `meta.txt` of a recording.

## On the twin: the pose on the bus against the truth

`sim/tests/test_pose_bus.py` runs the rover's own chain (`sim/slam_drive.py`: the twin, `roverd --simulated`,
`roverslam`) in real time, rendered, with a robo-control `Bus` client subscribed to `robot/rover/pose`, and scores
what arrives against `truth.csv` in the first pose's frame. `roverslam` is given the twin's camera
(`slam_cam_height_mm=267`, calibrated, as the odometry record does: with the rover's placeholders it drifts 600 mm
over the same 1.6 m line, which `slam_cam_calibrated = 0` says). Bounds are 3 to 4 times the odometry
record's full runs (18 mm and 2.2 deg on the bare line, 24 mm and 0.2 deg into the kerb; its gate's cuts are held to
40 and 55 mm).

| Run | Poses | Rate | Path | Max position error | End heading error | Bound |
|---|---|---|---|---|---|---|
| `line_bare`, recording on, three runs | 179 to 180 over 12.0 s | 14.91 Hz | 1.62 to 1.63 m | 16.6, 17.2, 18.9 mm | +2.1, +2.2, +2.4 deg | 60 mm, 4 deg |
| `kerb`, as the service runs (no recording), five runs | 183 over 12.2 s | 14.91 Hz | 0.87 m | 24.2, 39.0, 39.7, 41.8, 43.8 mm | +0.05 to +0.22 deg | 100 mm, 2 deg |

* Every frame the twin rendered between the first and last pose has its pose on the bus (179 of 179, 183 of
  183), the `Header.seq` has no gap, and the 15 Hz is the twin's frame rate (`rover_twin.py` renders 14.91/s here).
* `stamp_ns` converted to the boot clock lands on the truth log's frame time to within the test's
  resolution: the largest difference over a run is under 0.01 ms (the test allows 2 ms). A pose reached the
  client 27 ms after its frame's exposure on average (the first pose of a run took 130 ms in the gate's sandbox;
  the test allows 450 ms).
* **The gate's sandbox found a topology fact.** In `rover-gate`'s private network namespace (loopback only) the
  test's client first received nothing: peers are meshed by gossip, which advertises only addresses on real
  interfaces, so a client that connects to `roverd` alone never learns where `roverslam` is. The twin now gives
  `roverslam` a loopback listen port and the test client connects to both. On the Pi's LAN scouting and gossip find
  each other, as for every other adapter; not tested there.
* With a recording (the `line_bare` run) the bus pose equals the filter's own `odom.csv` row for the same frame to
  0.0005 mm and 0.00005 deg at worst, i.e. float32 and the csv's rounding: the encoder and publisher lose nothing.
* **STUCK reaches the bus** in the kerb run: first at 7.24 to 7.31 s of the 12.2, which is 0.5 s after the body
  stopped against the kerb as the record says (it was driven from 1.5 s), once (one contiguous episode of 63 to 64
  poses, `state` = `POSE_STUCK` on each, `sources` `camera` and `wheels`), ending 4.2 s later when the script
  stops the wheels. No STUCK, no flag at all on the free line. In four of the five kerb runs a `SLIP` was
  raised for three poses (0.2 s) at the kerb's first touch, just before STUCK; the odometry record does not list
  it (it lists STUCK events); the test therefore allows SLIP and holds the `state` to the worst flag on every
  message.
* The console's Map model (`robo.console.mapmodel.MapModel`, no Qt) takes every pose without switching map, gives
  the uncertainty ellipse (32 x 20 mm at the end of a kerb run) and puts STUCK first among the flags.

Flakiness: the twin runs in real time and varies run to run (the kerb error ranged 24 to 44 mm). The bounds are
set so none of the nine runs came within a third of them; if one fails under load, rerun it and report it.

## As a service

`pi/roverslam.service`: `After=` and `Wants=` `roverd` and `rovercam`; `PartOf=roverd.service` (a deploy
that restarts `roverd` restarts it too: a fresh bus session and a pose from the origin); `User=robot`;
`ExecStart=/usr/local/bin/roverslam --no-record --require-bus --status 60`; `Restart=on-failure`,
`RestartSec=2`, `StartLimitIntervalSec=0` (try forever: after a hand-run `roverslam` ends, the service takes
the IMU over); `Nice=5`; enabled at boot. `make deploy` installs it, enables it, starts it after `roverd` and
`rovercam`, restarts it only when its program or unit changed, and puts `robot` in the `i2c` group (once) so
that it can open `/dev/i2c-1`. `--require-bus` makes a missing bus an exit 1, so systemd starts it again; the
camera stream and the IMU already reconnect or run without. `make deployed` lists the three services with
`roverslam`'s restart count and last two journal lines. All of it is tested in `pi/test_deploy.sh` against a
fake root (first deploy, no change, each program alone, the unit alone, a Pi with no `i2c` group, a robot that
lost the group).

**roverd restarts.** On the twin, with `roverslam` running, `roverd` was stopped and started again 2 s later (a
crash and Restart=always, not a `systemctl restart`, which the unit's `PartOf` answers by restarting
`roverslam`): `roverslam` resumed receiving State after 4 s with no restart (22 messages a second again, pose
publication never stopped, as the camera does not depend on `roverd`).

**Recording and the service.** Only one process may own the IMU's I2C bus and the tracking, so a recording steps
the service aside: `make slam-record` stops the service (`sudo systemctl stop roverslam`), runs a `roverslam
--record` of its own over ssh, and starts the service again when that ends, whatever ends it (the script's
`EXIT` trap; SIGINT, SIGTERM and SIGHUP end it through `exit 130`, so Ctrl-C finishes the recording and then
restarts the service), but only if it was running when the recording began. The recording run publishes the pose
as well, so the console loses it only while the service stops and the recorder starts. `single_owner.hpp`
guards the case where it is forgotten: the process that opens the IMU takes a lock on the device (a record lock on
the bus's device node at the IMU's address, rover-bot#240) and a second is refused with "`/dev/i2c-3` at 0x4B is in
use by another program: roverslam (the service: systemctl stop roverslam), imu_dump or tof_dump", exit 1.
The kernel drops the lock when the holder dies. (`test_single_owner.cpp`: a second lock in the process, a second
process, and a holder killed without releasing it.) The alternative, asking the running service to start
recording, would need the recorder to open files while running and a control message to ask it; it was not
needed to get a recording and was left out. `make slam-record`'s stop, record and restart is tested against stand-ins for ssh,
sudo, systemctl and `roverslam` in `pi/test_deploy.sh`, not on a Pi.

## What needs the real Pi

* A real `make deploy` of the units, on a Pi that has the `robot` account and an `i2c` group: the install
  order, `usermod`, the `After=`/`PartOf=` behaviour, the first boot with no step by hand.
* `roverslam` under systemd as `robot`: access to `/dev/i2c-1`, the cost per frame next to `roverd` and `rovercam`
  (the design's budget: under one core, a frame fused within 30 ms), whether `Nice=5` is needed, the
  encode and put costs above.
* The IMU in a live drive with the pose published (the gyro's sign, #42 step 1): the twin has no IMU, so `imu` has
  never been seen in `sources` here.
* Ctrl-C through ssh into `make slam-record`, and the console's Map tab drawing the real rover's pose.
* The console's Map tab against the twin was not rendered: the rules allow console renders only through
  `robo-gate`'s `console-shots` target, which draws a fake session, not this chain. The pose is checked
  against the tab's model instead (above); a rendered picture of the real pose has to come from a Mac console or the
  Pi.
