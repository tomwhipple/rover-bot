# The time-of-flight sensor read by roverslam, for the console (2026-12-15, #228)

The console (robo-control#190) shows the VL53L8CX's zones over the video, in its status line and on the map. It reads the frames
from the run's record on the bus (`rec/events`, kind 19, `pi/slam/tof_record.hpp`) and the sensor's place from `robo/robot.json`.
This is what the rover's side gives it. Code and host tests only: nothing here has run on the rover. The sensor's bench work is #143.

## What changed

1. **Every frame is recorded, whatever the map does with it.** `SlamApp::push_tof` (`pi/slam/slam_app.hpp`) queues the `kEvTof`
   event for the recorder first, then gives the frame to the mapper only if the map has a time-of-flight layer
   (`slam_range_sensor = tof`). Before, it returned at once without a layer, so a sensor read for the console alone was never
   recorded. The map's use of a frame is unchanged. The twin's `--sim-tof` reader now runs whenever the file is given, for the same
   reason.
2. **The description places the sensor.** `robo/robot.json` `geometry` has the keys robo-control's `docs/interfaces.md` section 3
   reads. Each is a default on main (the head's design, not yet measured on the fitted head):

   | key | value | from |
   |---|---|---|
   | `tof_fov_deg` | 45 | `TofMount::fov_deg` (`pi/slam/tof_geometry.hpp`; ST DS14161 table 2) |
   | `tof_x_m` | 0.023 | `slam_tof_ahead_mm` 23 (design 23.2) |
   | `tof_y_m` | 0.021 | `slam_tof_left_mm` 21 (design 20.8) |
   | `tof_height_m` | 0.114 | `slam_tof_height_mm` 0 = the lens's height, `slam_mount_height_mm` 114 |
   | `mast_lens_x_m` | 0.027 | `slam_mount_lens_ahead_mm` 27 |
   | `tof_camera` | `mast` | the camera it stands beside |

   `pi/roverd/tests/test_robot_json.py` checks the numbers against `pi/rover_conf.hpp`, so a change to the defaults has to move the
   description too. The owner's ruler gave 118.5 mm for the lens on 2026-12-14 and the rover's `/etc/rover.conf` says 119. Main's
   default stays 114 until #226 moves it, and the description follows main. robo-control's loader (`RobotDescription.load`) and the
   console's parser on robo-control#194 (`tof.mount_from`) read all six with nothing assumed.
3. **roverslam reads the real sensor** when `slam_tof_read = on` (default **off**): a thread of its own (`rs-tofrd`) steps the reader
   `tof_dump` uses (`pi/tof/vl53l8cx.hpp`) and hands each frame to `push_tof`. The thread is `pi/slam/tof_read_loop.hpp` and the
   sensor behind it is `pi/tof/tof_source.hpp`. `slam_tof_dev` (default `/dev/i2c-3`, address 0x29) and `slam_tof_hz` (default 5,
   8x8) go with it. roverslam links ST's driver for this (`pi/slam/CMakeLists.txt`, compiled as C the way `tof_dump`'s is).

## Why a setting of its own, and why off

Reading the sensor and using it are separate decisions. The bench steps and a first floor run should show the sensor in the console
while the camera alone stops the rover. So `slam_tof_read` turns the reader on, and `slam_range_sensor = tof` still decides whether
the map and the stop use the frames. `auto` does not count the real reader as a source (it does count the twin's `--sim-tof` file).

The default is off, so a deploy changes nothing on the rover until the owner turns the reader on at the bench. `slam_range_sensor = tof`
with the reader off and no `--sim-tof` logs a warning (the map would get no frames). `slam_tof_read = on` with `--sim-tof` is ignored,
with a line saying so: there is one producer of frames at a time.

While roverslam reads the sensor, `tof_dump` must not run. Each would start the sensor over (`vl53l8cx_init` reboots its MCU and
uploads the firmware). The bench already stops roverslam for its reads.

## Sharing bus 3 with the IMU

Bus 3 is the kernel's bit-banged `i2c-gpio`. A transaction holds it from start to stop and busy-waits every bit, at about 150 kbit/s.
The IMU's reader polls it every 4 ms on roverslam's `rs-imu` thread. The bench on #143 (2026-12-14, `tof_dump` with 128-byte chunks
beside `imu_dump`) saw the IMU's longest gap go from 17 ms alone to 28 to 34 ms with both reading, over the IMU record's 25 ms mark. One
run of four, with the two readers started in the same second, had 15 IMU read errors and an unsolicited reset; the cause was not found.

What roverslam's reader does about it (`SharedBus` in `pi/tof/tof_source.hpp`):

- **One chunk at a time.** No transaction carries more than 128 bytes, the length the bench ran. That holds the bus about 8 ms: the
  longest an IMU poll waits behind the sensor, a third of a 452-byte frame read (27.5 ms), the firmware upload included.
- **A 1 ms pause after every transaction.** The kernel's bus lock is not a queue: the thread that just let it go may take it again
  before a waiting one wakes, so without a pause a frame's four chunks, or the firmware's 670, can go out back to back. The host test
  shows it: without the pause the firmware upload holds the simulated bus for over a second, with it no stretch is longer than one
  transaction. The pause costs about 4 ms a frame and 0.7 s on a start of about 7 s.
- **The first start waits 2 s** after roverslam starts (`TofLoopConfig::start_delay_ns`). The IMU's own start (its reset and the
  report set-up) is then done before 84 KB of firmware go over the bus. That avoids the one overlap the bench saw go wrong, without
  claiming it was the cause.
- **5 Hz at 8x8 by default**, the rate the bench ran clean beside the IMU (about 41 kbit/s against the IMU's 74). The SLAM side's
  twin runs used 15 Hz: three times the bus, untried beside the IMU.

The pause and the 2 s wait apply only while `slam_tof_dev` and `slam_imu_dev` are one bus (`same_bus`, a symlink followed); on a bus of its own the sensor needs neither.

The chunk and the pause are constants in `pi/slam/main.cpp` (`kTofChunkBytes`, `kTofYieldMs`), not settings. Make them settings if
the bench shows the IMU still hurt: `--chunk 64` in `tof_dump` halves the wait.

## Faults

The reader starts the sensor over by itself, backing off 0.2 s and doubling to 5 s (`vl53l8cx.hpp`). The loop adds:

- **It never blocks or ends roverslam.** A missing device node, or one that cannot be opened, is a warning at start: the sensor is reported
  absent ("its bus (slam_tof_dev) is not there") and the node is looked for again every 5 s. One that goes away while the sensor ranges (an unplugged USB
  adapter, rover-bot#143 option C) is closed and looked for again (`pi/tof/tof_node.hpp`).
  A sensor that does not answer, answers wrongly, stops answering or errs on the bus is retried. roverslam goes on.
- **It stops within one transaction.** `SlamApp::stop` sets the stop flag. `SharedBus` then refuses every call (ECANCELED) without
  touching the bus, and the driver's waits end, so a start in the middle of its firmware upload returns at once. Then, if the sensor
  was ranging, the stop command is sent (bounded by the reader's 2 s call timeout).
- **It logs changes, not every failure:** ranging (again), a restart with its counts, and a failed start at the 1st, 2nd, 4th, 8th...
  time. A missing sensor writes about seven lines in its first ten minutes. At the end there is one line of counts. The run's `meta.txt`
  says `tof_read` (off, on with the sensor and bus, or why it is unavailable).

A bus held low by a device (SCL, as the bench saw on 2026-12-14 with the IMU's breakout) stalls every reader of bus 3 inside the
kernel, the IMU's too. Nothing in user space can end that call: the kernel's timeout returns it, or it does not return.

## Tests (host)

- `pi/slam/test_recorder.cpp`, `tof_reader_test`: roverslam's threads with no map and a fake sensor at 50 Hz on the reader's thread.
  Each frame comes back from the recording as a `kEvTof` event at its time, the map took none, the first start waited its delay,
  and the stop sent the sensor's stop command. `tof_reader_stop_test`: a start that would take seconds does not hold `stop()`
  (under 0.5 s), and a sensor that never ranged is sent no stop.
- `pi/tof/test_tof_source.cpp`: the loop over the real reader, platform layer and ST's driver on the simulated sensor, in virtual time.
  It checks frames at 5.0 Hz with none lost; nothing on the bus before the delay; no transaction over 128 bytes, at least 1 ms
  between transactions, and the longest hold one transaction (8.0 ms against a frame read's 27.5); without the pause, over a second
  held; a missing sensor retried with backoff and logged at powers of two, then ranging once plugged in; bus errors while ranging
  giving one restart and frames again; a stop in the middle of the upload ending with nothing more on the bus.
- `pi/test_rover_args.sh`: the three settings' accepted and refused values.
- `pi/roverd/tests/test_robot_json.py`: the description's sensor keys equal main's defaults.

## Not done here

- The bench turn-on (`slam_tof_read = on` in `/etc/rover.conf`, then the IMU's gaps and errors with both read by roverslam, wheels
  still and turning) and the orientation check (#228 Next 5, #143 step 6) are the owner's bench session on #143.
## The simulated stack carries frames (#228 Next 3)

The default `launch.sim` recipe's twin now has `--sim-tof {run_dir}/sim_tof.bin` (the file is opened before the twin says READY, so it
is in `ready_file`) and the mapper has the same `--sim-tof`. There is no second recipe: robo-control selects only `sim` or `sim_core`.
The twin has no `--range-model tof`, so its sonar answers as before. The mapper stays off the sensor because `sim/slam_twin.conf` sets
`slam_range_sensor = none`: with `auto`, `range_sensor_is_tof` is true whenever a frame source is present, which would move the map
and the stop onto the sensor. Its startup line still says `range sensor: none, the camera's floor boundary is the range`. With
`--no-record` the frames still reach `rec/events` as kind 19: the record is published whenever the bus is on.
