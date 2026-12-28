# The time-of-flight sensor, Pi side (rover-bot#143)

Written 2026-12-09, before the part (Pololu 3419, a VL53L8CX 8x8 time-of-flight carrier) arrived. Everything
here is computed from ST's and Pololu's documents and from the numbers of the IMU's bus
(`2026-12-07-imu-own-bus.md`); what only the part can say is listed at the end, and the bench steps are how
it gets said. Nothing here has run on the rover.

## What was built

| | |
|---|---|
| `pi/tof/vendor/` | ST's VL53L8CX Ultra Lite Driver 2.0.0 (BSD-3-Clause), byte for byte, five files, hashes in `SHA256SUMS`, checked by `pi/tof/test_vendor.sh`. Review: `~/code/claude-runs/reviews/rover-bot-143-vl53l8cx-uld.review.md` (approved with conditions; the conditions are met in `pi/tof/` and listed in `vendor/README.md`) |
| `pi/tof/vl53l8cx_port.*`, `tof_transport.hpp` | the driver's platform layer on Linux `i2c-dev` (`I2C_RDWR`, one transaction per read or write, cut into chunks), with the review's guards (frame sizes and block headers checked before the driver parses a frame) |
| `pi/tof/vl53l8cx.hpp` | the reader: starts the sensor (firmware upload with progress and a deadline, 8x8, ranging frequency, sharpener and target order settable), polls for frames, decodes into `rover::slam::TofFrame` (`pi/slam/tof_frame.hpp`), counts bus errors, timeouts, restarts, refused and lost frames, restarts a sensor that goes away with a back-off. One `step()` call, no thread of its own, as the IMU reader |
| `pi/tof/sim_sensor.hpp` | a simulated sensor on virtual time (the firmware upload, the data-ready word, frames, faults) for the host tests |
| `pi/tof/test_vl53l8cx.cpp` | host tests, ASan and UBSan, in `make pi-test` |
| `pi/tof/tof_dump.cpp` | the tool: `make tof-dump ARGS="--seconds 60 --stats"` |
| `pi/tof/tof_node.hpp` | the device node with the sensor's lock, for a bus that can come and go ("Option C" below) |
| `pi/board-tof.sh` | looks for the sensor, on the bus `slam_tof_dev` names, at `make deploy` and `make deployed`; changes nothing; no sensor fitted is one plain line, not a failure |

The frame's valid statuses are 5 and 9, as the shared header says (UM3109 table 4: 5 is "range valid", 9 is
"range valid with large pulse, may be a merged target"; ST rates 5 as fully confident and 6 or 9 as 50 %). Status 6 is
therefore not marked valid here; the code is in the frame's `status` for a consumer that wants it.

## Which bus

The candidates, with what the sensor needs. The sensor's firmware (86 016 bytes) is sent at every power-up.
A frame is 452 bytes at 8x8 (164 at 4x4). Wire bits count 9 per byte plus the address, start and stop.

| Per second | Wire bits |
|---|---|
| firmware, once | 86 016 x 9 = 774 kbit, plus the register address of each chunk |
| 8x8 frame at 10 Hz | 452 bytes = 4.1 kbit, with the polls around it (about 13 of 4 bytes, 75 bits each) 5.2 kbit a frame = **52 kbit/s** (the host test counts 5198 bits and 17 transactions a frame) |
| 8x8 at 15 Hz | 78 kbit/s |
| 8x8 at 5 Hz | 26 kbit/s |
| 4x4 at 10 Hz (164 bytes) | about 20 kbit/s |
| the IMU, polling every 4 ms | about 74 kbit/s (757 transactions a second, measured; the bits are estimated) |
| the IMU, every 10 ms | about 51 kbit/s |

How fast is bus 3? It is bit-banged by the kernel (`i2c-gpio`, 2 us delay). The overlay's nominal figure is
100 kHz; the IMU document guesses 200 kHz for a delay of 1. The one measurement there is the IMU's own: about 74 kbit/s of estimated wire bits took 49.9 % of the run
inside the kernel, so the bus runs at about **150 kbit/s** (an inference from an estimate: it could be 100 to 150).

Share bus 3 with the IMU:

| Case | Load | Busy at 150 kbit/s | Busy at 100 kbit/s |
|---|---|---|---|
| IMU 4 ms + 8x8 at 10 Hz | 126 kbit/s | 84 % | does not fit |
| IMU 10 ms + 8x8 at 10 Hz | 103 kbit/s | 69 % | does not fit |
| IMU 4 ms + 8x8 at 5 Hz | 100 kbit/s | 67 % | does not fit |
| IMU 4 ms + 4x4 at 10 Hz | 94 kbit/s | 63 % | 94 % |
| IMU 10 ms + 4x4 at 10 Hz | 71 kbit/s | 47 % | 71 % |

The start: the firmware alone is 5.2 s of the bus at 150 kbit/s (7.7 s at 100), shared with the IMU's polls.
Each transaction holds the bus: the IMU's poll waits for a chunk of 128 bytes (1161 bits, 8 ms at 150 kbit/s)
at worst, twice its 4 ms period. That waiting is the real risk to the IMU, more than the average load. The
chunk size is `--chunk` in `tof_dump` (default 128); 64 halves the wait and adds the register address to
every chunk (2 bytes in 64).

The other candidates:

* **Bus 1 (pins 3 and 5), beside the clock chip.** A hardware bus could run at 400 kHz and carry all of it
  at 13 % busy; the DS3231 and the aLaMode allow it. Rejected: the motors broke the IMU's link there and corrupted the clock chip's bytes only
  while the motors ran, with a short shielded twisted cable (`2026-12-07-imu-own-bus.md`). The sensor needs
  the firmware upload to be bit-perfect; an error mid-upload is a failed start.
* **A second software bus.** It needs two free pins. GPIO18 (pin 12) was thought free; it is the ATmega's
  reset line (`pi/flash-alamode.sh`), so no pair is free among pins 1 to 12.
* **SPI.** The VL53L8CX has it (3 MHz) but its pins (MOSI/MISO/SCLK/CE: GPIO10, 9, 11, 8) are on header pins 19, 21, 23, 24, under the aLaMode: not reachable.

**Recommendation: bus 3, shared, at the weaker setting first**: 8x8 at 5 Hz with the IMU as it is (or
4x4 at 10 Hz), chunks of 128 bytes, then measure (bench steps 3 and 4) the bus's real rate and the IMU's
gaps. The rate is 10 Hz at 8x8 only if the measured bus rate allows it (load at most about 60 % of it), if it does not, `i2c_gpio_delay_us=1` (untried on this
rover, `BOARD_IMU_DELAY_US=1` in `pi/board-imu.sh`; it changes the IMU's bus too, so it is tried with the IMU's counts watched) and the IMU at
10 ms (`slam_imu_poll_ms` in `/etc/rover.conf`; tried on 2026-12-07, it saved little CPU) come next, in that order.

Fallback: the weakest setting, 4x4 at 5 Hz, about 10 kbit/s, which fits whatever the bus rate is; and a sensor
that makes the IMU's error counts worse is switched off (the process is not started) before anything is moved. No board change is needed
for any of this: `board-tof.sh` changes nothing, so today's rover (no sensor) is as it was.

What the bench must show before the floor: the sensor answers (step 2) and ranges for a minute with no error (3),
the same with the wheels spinning (4), ranges correct (5), the picture the right way round (6), and the IMU's counts
unchanged with both running (7).

## The cost of reading a frame

Per 8x8 frame at 10 Hz (host test, counted by the simulated device): 452 bytes of frame in 4 reads of up to 128
bytes, about 13 polls of the 4-byte data-ready word (the reader sleeps for 70 % of the period after a frame, then
polls every 2 ms; an INT line is not wired, no pin is free), 17 transactions, 5.2 kbit. At 150 kbit/s that is
35 ms inside the kernel's busy-wait, **about 35 % of one core at 10 Hz** (18 % at 5 Hz): the bit-banged bus is the cost. The reader's own work
is a swap of 452 bytes (the driver does it) and the decode of 64 zones into 4 small arrays: microseconds,
not worth NEON; a block read is already used (the frame in as few transactions as the chunk allows, and nothing is read twice).
What would save time is fewer bits: 4x4, a lower rate, or a faster bus. No thread is added; `step()` runs from
the caller's loop and says when it wants to run next.

## The supply

VIN is **3.3 V from header pin 1**, where the IMU breakout also takes its power (`assembly.md`). Never
5 V: the carrier's I2C lines are at VIN's level (Pololu), and 5 V on SDA/SCL is 5 V on the Pi's GPIO4 and GPIO17. On 2026-12-07
the sonar, a part on the 5 V rail, failed (it is why this sensor is being added); the same care
here means: the wires checked before power, pin 1 to pin 6 measured at about 3.3 V before the carrier is plugged in, and the carrier
never wired while the rover is powered.

Pololu: VIN 3.2 to 5.5 V; below about 3.4 V the carrier's own 3.3 V (AVDD) falls under 3.3 V, and the
sensor accepts 3.13 V, so 3.3 V on VIN works. ST's current (DS14161 table 14): AVDD 43 mA typ, 50 mA max, CORE 50 mA typ, 80 mA max,
peaks 10 mA over each, so about 100 mA typical and up to 140 mA at the carrier's input if the 1.8 V is made without a
step-down; the exact figure is unknown. Whether the Pi's 3.3 V rail has that to give beside the IMU is not established here; the Raspberry Pi
documents give a limit I could not confirm. Bench step 1 measures the rail with the sensor ranging. If it sags, the carrier takes a
small 3.3 V regulator of its own from the 5 V rail, with only its output reaching the carrier (its ground shared), never 5 V to VIN.

## Wiring

Rover switched off. The carrier's pins (Pololu 3419): VIN, GND, SDA/MOSI, SCL/MCLK, INT, SPI/I2C, LP, CS, MISO, SYNC, AVDD, CORE/IOVDD.
Figure: `img/tof-wiring.svg`.

| # | From (carrier) | To (Pi header, physical pin) | Suggested wire | Note |
|---|---|---|---|---|
| 1 | VIN | pin 1 (3V3) | red | **3.3 V only** |
| 2 | GND | pin 6 (GND) | black | |
| 3 | SCL/MCLK | pin 11 (GPIO17, SCL of bus 3) | yellow | the IMU's SCL is on the same pin |
| 4 | SDA/MOSI | pin 7 (GPIO4, SDA of bus 3) | blue | the IMU's SDA is on the same pin |
| 5 | SPI/I2C | the carrier's neighbouring GND pin | none: a shorting block or a solder bridge on the carrier | **must be low for I2C**; the carrier starts in SPI mode (this pin is pulled high) |
| - | INT, LP, CS, MISO, SYNC, AVDD, CORE/IOVDD | nothing | | LP is pulled high (I2C stays on); INT is not read (polled) |

The IMU's wires meet these four at pins 1, 6, 7, 11; join at the header (two wires on a pin) or use a small
distribution block close to the header; do not daisy-chain through the IMU board.

Length and shielding. Pololu: the carrier's level shifter is sensitive to load; keep the wires under about 8 cm
(3 in) and limit other devices on the bus; a few tens of picofarads at most on SDA and SCL. The sensor sits on the pan head, further from the
header than that; so the cable is the thing to find out (bench step 3 at the real length). Twist SDA with a ground wire and SCL with a ground wire (the IMU's advice,
`assembly.md`), as short as the pan's travel allows with slack for the whole pan, routed away from the motor shield's terminals,
the motor leads and the servo lead; the pan head's cable must not be pulled at the end of its travel. A shield braid, grounded at the header end only, if the counts
rise when the wheels spin (step 4). The sensor's face is clear of the protective liner Pololu says some units ship with; remove it.

## Bench steps, one at a time

Each step says what its reading decides. Do not go on past a step that fails.

1. **Supply, motors off, carrier unplugged.** Pin 1 to pin 6 on a meter: about 3.3 V. Plug the carrier's four wires and the strap, switch on.
   Decides: whether the wiring is safe. Then with the sensor ranging (step 3) read pin 1 to pin 6 again: 3.25 V or more is fine; lower
   means the rail is too weak for the sensor and the IMU together (fix: the supply note above).
2. **It answers.** `make board-tof` (or `make deploy`, which runs it): "the VL53L8CX answers at 0x29 on I2C bus 3". Motors off.
   Decides: wiring, address, strap low, 3.3 V. "Answers on bus 1" means it is on pins 3 and 5: move it. Nothing: the strap, the
   wires, the protective liner, the supply.
3. **A minute, wheels still.** `make tof-dump ARGS="--seconds 60 --stats --quiet --hz 5"` (stop `roverslam` first if you want the whole bus to this
   measurement: `sudo systemctl stop roverslam`). Read: the start time (firmware: about 5 to 8 s), `frames` and the rate (5 Hz asked), `missed by the clock`, `errors`,
   `restarts`, and the bus line: kbit/s on the wire and the share of the run inside the kernel. The wire kbit/s divided by that share is the bus's real
   rate. Decides: whether the bus rate is 100 or 150 kbit/s, and so which row of the table above you are in. Zero errors and zero missed is the pass.
4. **The same with the wheels spinning, wheels up.** As step 3, `--hz 5`, while the wheels are driven (the rover on a stand, the pan moved by hand through its travel
   too). Decides: whether the motors' noise reaches this cable. Errors that appear only now mean the cable's routing or shield, not the bus choice.
5. **Both together.** Run `roverslam` (the IMU) and `tof_dump` at once, a minute, wheels still, then spinning. Read `imu_dump --stats`-style counts
   in roverslam's journal: IMU errors, resets and the longest gap against a run with no sensor (the counts of `2026-12-07-imu-own-bus.md`). Decides:
   whether the IMU is hurt (its longest gap over about 25 ms, or more resets, means a smaller `--chunk`, a lower rate or 4x4).
   Then step it up: `--hz 10`, then 8x8's 10 Hz against the measured rate. Rate the bus can carry: the load at most about 60 % of it.
6. **The picture the right way round.** Hand over the left half of the sensor's view: the left columns (as seen from behind the sensor)
   must go near, in the picture's columns 0 to 3 and rows top to bottom as the scene. If they are mirrored, `--flip-cols` (and `--flip-rows` for upside down) show it: set it in
   the reader's config. The shared header says row 0 is the top and column 0 the left, seen from behind; the reader assumes the sensor's zone order
   is turned that way (documented in `vl53l8cx.hpp`) and this step is the only check of it.
7. **A tape check at 0.3, 1.0, 2.0, 3.0 m.** A flat light wall square to the sensor: the centre zones' centimetres against a tape, at each distance, with `status` 5 or 9.
   Decides: the range's offset and scale (a few percent is ST's own figure), whether 3 m is usable indoors on this wall, and how many zones are
   valid at each distance (`--every 1` shows the `?` for those the sensor does not vouch for).
8. **The IMU's counts, with the sensor running.** Repeat the IMU's own check (`make imu-dump ARGS="--seconds 40 --stats --quiet"` with the sensor
   ranging at the same time): its error and restart counts equal to a run without the sensor. Decides: that the shared bus is acceptable to leave in.

## Both readers together: the run for the pass table

The run of rover-bot#143, Next 1 ("the table that passes"): `imu_dump` and `tof_dump` side by side for 15 minutes. Two commands do it. Each tool
locks its own device, not the bus (`pi/slam/single_owner.hpp`; `pi/test_dump_lock.sh` holds it). The programs on the rover must be of a commit that has
`--yield-ms` and `--read` (`make deployed` names it). Wheels up; stop the mapper first, on the rover: `sudo systemctl stop roverslam`.

Terminal 1, the IMU, first (it outlasts the sensor's run, and `--raw` overwrites: a new name for each run):

    make imu-dump ARGS="--seconds 940 --stats --quiet --raw /tmp/pair-rest-1.raw"

Terminal 2, within about 20 s:

    make tof-dump ARGS="--seconds 900 --stats --quiet --hz 5 --yield-ms 1"

5 Hz, 128-byte transactions and the 1 ms pause are how roverslam reads the sensor (`slam_tof_hz`, `kTofChunkBytes`, `kTofYieldMs`). Without the pause
a frame's four transactions can follow each other with no room for the IMU's poll; the runs of 2026-12-14 had none, and their longest gyro gap was 28
to 34 ms with no error on the bus. Whether the pause brings it under 25 ms is for this run to say.

Each tool ends with one line, `PASS TABLE`, with the table's numbers, its limits at rest, and "within" or "OUTSIDE". "The asked rate" is read as no more
than 2 % under it. The IMU's gyro gap is between packets and includes a silence at the end of the run.

With the wheels turning (the table's second half): the same two commands with `--seconds 340` and `--seconds 300` and another file name, and in a third
terminal, with the wheels off the ground and a person watching, five times `make drive-check ARGS="--wheels-up --no-pan --level 0.6 --seconds 5"`.
The limits printed are those at rest; with the wheels turning compare the numbers with `2026-12-07-imu-own-bus.md`.

**Supply or bus.** `imu_dump --stats` lists every restart of the IMU with its time and the hub's own reset cause (1 power on, 2 internal reset, 3
watchdog, 4 external, 5 other: SH-2 Reference Manual 6.4.5, as `pi/imu/bno08x.hpp` quotes it). Cause 1 points at the supply, 3 at the bus, and so does
2 unless it follows a soft reset of the reader's own: the hub answers 2 after that as well (`pivot-0.6-floor.raw`, 2026-12-07, 3.87 s), so those are counted
apart. The same from a file, a run that was killed included: `make imu-dump ARGS="--read /tmp/pair-rest-1.raw"`, or
`pi/imu/imu_dump --read FILE` on any Linux machine. A restart whose "reset complete" was lost on the bus and that the reader ended with its own soft reset has lost its
cause; the list shows it as "after our soft reset".

Afterwards: `sudo systemctl start roverslam`.

## Option C: the sensor on a bus of its own, over USB

For the bench only if options A and B of rover-bot#143, Next 1, fail. A Raspberry Pi Pico in one of the Pi's USB ports is the sensor's I2C bus; the
IMU stays alone on bus 3. The Pi's half is on main and does nothing until an adapter is plugged in and `slam_tof_dev` is changed:

* `pi/60-rover-i2c-tof.rules`, installed by `make deploy`, names the adapter's bus **`/dev/i2c-tof`** whatever number the kernel gives it. It matches the
  i2c-dev node whose USB interface is bound to the kernel's `i2c-tiny-usb` driver. That driver binds two USB ids, `0403:c631` and `1c40:0534`
  (`i2c_tiny_usb_table`, `drivers/i2c/busses/i2c-tiny-usb.c`, read on raspberrypi/linux rpi-6.12.y). udev loads the driver by the id; `i2c-dev` is loaded at
  boot by `pi/board-imu.sh` already.
* `make board-tof` looks on the bus `slam_tof_dev` names, and says which link is missing when the name is absent.
* roverslam and `tof_dump` follow the name. Absent at the start: the sensor is reported absent, and roverslam looks again every 5 s. Unplugged while ranging:
  the node is closed and looked for again. Closing it matters: the kernel's USB worker waits for the last open descriptor before the adapter can come back
  (`i2c_del_adapter`; `pi/tof/tof_node.hpp`).

**The Pico's firmware.** From the reading of its source, with our patch. It is built (`firmware/pico_i2c/README.md`, "The build": where the UF2 is and its sha256), and nothing in this table has been seen on a Pico.

| | |
|---|---|
| repository and commit | https://github.com/Nicolai-Electronics/rp2040-i2c-interface, `b46ae69a74c5b985fd07bb00ddfeebca6c0d586e` (MIT), **with `firmware/pico_i2c/rover-i2c.patch`**. Never the UF2 files that project publishes: without the patch the pins are wrong and a stuck bus hangs the Pico |
| review | `~/code/claude-runs/reviews/rover-bot-143-rp2040-i2c-interface.review.md`. The patch and the build tools are reviewed too (`firmware/pico_i2c/README.md`) |
| USB id | `1c40:0534`, which the kernel's driver binds; one vendor interface, serial number of 16 hex digits |
| SDA | GP2, physical pin 4 (set by the patch) |
| SCL | GP3, physical pin 5 (set by the patch) |
| bus clock | obeys the driver's `delay`: 10 us, its default, is 100 kHz; 2 us is 400 kHz, the most it does. **We stay at 100 kHz** (below) |
| longest message | 1024 bytes, the register's two included; a longer one is refused (errno 5). Ours are a write of 130, and a write of 2 with a read of 128 |
| when something fails | the patch ends every message within about 0.25 s. No answer at the address, a refused data byte and a stuck bus all come back as errno 6; errno 5 is the USB transfer itself |

**The clock stays at 100 kHz, so no module option is installed.** The review's 320 ms a frame is for every output the sensor has (3 364 bytes). `pi/tof/uld_config.h` turns most of
them off: a frame at 8x8 is 452 bytes, and `vl53l8cx.hpp` refuses to start with any other size. With the addresses that is about 4 200 clocks in four reads, 42 ms at 100 kHz; with the
polls for a new frame the host test counts 5 198, 52 ms, or 26 % of the 200 ms between frames at 5 Hz. The upload of the sensor's firmware takes about 8 s, of the 30 s allowed. The USB
adds a time to each message that is not known until step 4. Bus 3 is not proof of 100 kHz: it ran at about 174 kbit/s (2026-12-14, 5.03 Hz). The slower clock is also the kinder one to a cable
over Pololu's 8 cm and to pull-ups of unknown strength. 10 Hz would take 52 % of the bus, still inside the 60 % rule above; 15 Hz would not fit. Then, or if step 4 shows a rate under 5 Hz,
try 400 kHz by hand, with `tof_dump` and roverslam stopped: `sudo modprobe -r i2c_tiny_usb && sudo modprobe i2c_tiny_usb delay=2`. It lasts until the next boot.

**Pull-ups.** Pololu's page says that the carrier's level shifter pulls its I/O pins up to VIN, which here is the Pico's 3.3 V. It gives no value. The Pico's own are on as well, but weak (tens of
kilohms). So start with **no added resistors**. That the carrier's are enough is not shown: on bus 3 the IMU board's were in parallel. Steps 3 and 4 decide. With the carrier not connected
(checks B to E below) there are only the Pico's weak ones, so the EEPROM needs its own.

**Checks before the sensor is connected, with the Pico on mira's USB, not on the rover.** One at a time; do not go on past one that fails. Needs `i2c-tools`; add `sudo` if `/dev/i2c-N` refuses.

A. **What it says it is.** Pico plugged in, nothing on its pins. `lsusb -v -d 1c40:0534`. Decides: whether it is our firmware and only that. Pass: one interface, class 255, a serial number of 16 hex
   digits; no keyboard, serial port or disk.
B. **The driver.** `sudo dmesg | tail`: "connected i2c-tiny-usb device". `i2cdetect -l | grep tiny` gives N, the bus number used below; `i2cdetect -F N` lists what it can do. Decides: whether
   the kernel accepts it.
C. **The idle bus.** Meter, GP2 (pin 4) to GND (pin 38), then GP3 (pin 5) to GND: about 3.3 V on both. Then `time i2ctransfer -y N r1@0x50`: "No such device or address", at once. Decides: whether
   the pins are pulled up and an empty address is an answer. After about 0.25 s: a line is low. After 2 s: the firmware hangs, not the patched one. "At once" alone does not prove a free bus: SDA held low
   may give the same answer as fast. The meter does.
D. **A stuck bus.** Four runs, each with a 1 kOhm resistor to GND (pin 38), then the same command once more with the resistor off:

   | Resistor from | Command, with `time` | With the resistor | Without it |
   |---|---|---|---|
   | GP3, SCL (pin 5) | `i2ctransfer -y N r1@0x50` | "No such device or address" after about 0.25 s | the same error, at once |
   | GP3, SCL (pin 5) | `i2ctransfer -y N w1@0x50 0` | the same | the same error, at once |
   | GP2, SDA (pin 4) | `i2ctransfer -y N r1@0x50` | the same error, at once or after about 0.25 s: write down which | the same error, at once |
   | GP2, SDA (pin 4) | `i2ctransfer -y N w1@0x50 0` | the same error, at once or after about 0.25 s: write down which | the same error, at once |

   After each, the meter on both lines again: about 3.3 V. Decides: whether a stuck line ends as an error and leaves no hang. About 2 s, or a replug needed: not fit for the rover. With nothing on
   the bus an error is all there is to see, so that transfers work again afterwards is shown only in E.
E. **Real transfers, on a spare part.** A 3.3 V I2C EEPROM with 128-byte pages (24LC512 or like it), its address pins and WP to GND, and 4.7 kOhm from each line to 3.3 V:

   | From (EEPROM) | To (Pico) |
   |---|---|
   | VCC | pin 36, 3V3(OUT) |
   | GND | pin 38, GND |
   | SDA | pin 4, GP2 |
   | SCL | pin 5, GP3 |

   Write 130: `i2ctransfer -y N w130@0x50 0 0 0x10+`. Read back 128: `i2ctransfer -y N w2@0x50 0 0 r128`, counting up from 0x10. The longest: `i2ctransfer -y N w2@0x50 0 0 r1024` works, and
   `r1025` fails with "Input/output error" and the next `r128` works. Then the four runs of D with the EEPROM in place: an error with the resistor, and without it the read back of 128 right the first time, with no replug. Then an hour of the write, `sleep 0.01` (the EEPROM answers nothing while it stores) and the read, compared each time.
   Decides: whether our lengths pass without an error. No such part at hand: say so in rover-bot#143 and go on; step 4 is then the first real transfer.
F. **The signals, if there is a logic analyser**, during E: the clock about 100 kHz, a repeated start between the write of 2 and the read, and how long SCL is held low between them (whether the sensor
   accepts that wait is not known). Decides: nothing by itself; it is what to compare with if step 4 fails.

**The steps on the rover**, one at a time. Do not go on past one that fails.

1. **The Pico alone, no wires on it.** The Pico that passed A to D (and E), its USB cable in a Pi USB port, the rover on, main deployed. Run
   `ssh rover.local 'ls -l /dev/i2c-tof; lsusb; /usr/sbin/modinfo -n i2c_tiny_usb'`.
   Decides: whether the Pi's half works. `/dev/i2c-tof -> i2c-N` is the pass. No name: the id is not in `lsusb` = the firmware or the cable; the id is
   there and `modinfo` finds nothing = this kernel lacks the driver, stop; both there = `ssh rover.local journalctl -k -n 30`.
2. **The wires, everything off.** Rover off, the Pico's USB plug out. The IMU's four wires stay where they are. Move the sensor's four:

   | # | From (carrier) | Off (Pi header) | To (Pico) | Wire |
   |---|---|---|---|---|
   | 1 | VIN | pin 1 | pin 36, 3V3(OUT). **Never pin 40 (VBUS) or 39 (VSYS): 5 V** | red |
   | 2 | GND | pin 6 | pin 38, GND | black |
   | 3 | SCL/MCLK | pin 11 | pin 5, GP3 | yellow |
   | 4 | SDA/MOSI | pin 7 | pin 4, GP2 | blue |

   Pins 1 and 2 (GP0, GP1) stay empty. The carrier's SPI/I2C strap to GND stays on. Meter, unpowered: VIN to GND, SDA to GND and SCL to GND at the carrier, none a short (kilohms or more).
   Decides: whether it is safe to power. A short: find the misplaced wire first.
3. **Power.** Rover on, the Pico's USB plug in. Meter, VIN to GND at the carrier: 3.2 to 3.4 V. Decides: whether the sensor may stay on. About 5 V: pull the plug at once, wire 1
   is on the wrong pin. Read it again during step 4: under 3.2 V means that the Pico's regulator does not carry the sensor.
   Then SDA to GND and SCL to GND, nothing reading: both within 0.2 V of VIN. Decides: whether the lines are pulled up. Lower: rover off, 4.7 kOhm from pin 4 to pin 36 and from pin 5 to
   pin 36, and read again.
4. **The sensor alone on its bus, wheels still.** `ssh rover.local sudo systemctl stop roverslam`, then
   `make tof-dump ARGS="--dev /dev/i2c-tof --seconds 60 --stats --quiet --hz 5"`.
   Decides: whether the adapter carries the sensor. Pass: `PASS TABLE` within, and no `WENT AWAY` line. "Never started" with errno 6 from the first message: SDA and SCL swapped, or
   the strap. Errno 6 after it had begun: bytes refused or a stuck line, the signals; add the two 4.7 kOhm resistors of step 3 and repeat once, then shorten the cable. Errno 5: the
   transfer failed on USB. A start over 30 s, or under 5 Hz with no errors: too slow; try the 400 kHz above. Write down the start time and the rate.
5. **Both, wheels still, 15 minutes.** "Both readers together" above, with `--dev /dev/i2c-tof` added to the `tof-dump` command and `--yield-ms 1` left out (there is no IMU on
   that bus). Decides: whether separate buses cure the fault. Pass: the table at rest. The IMU outside it: the bus was not the only cause; go back to the supply (step A's readings).
6. **Both, wheels turning.** The second half of "Both readers together", with the same change. Decides: whether motor noise reaches the new cable or the USB. `WENT AWAY` is the
   adapter dropping off USB: its cable, away from the motor leads.
7. **The plug pulled.** During a run as in step 4 but `--seconds 120`, pull the Pico's USB plug, wait 5 s, put it back. Decides: whether the sensor comes back by itself. Pass: `WENT AWAY 1 time(s)`
   and frames to the end. This was reasoned from the kernel's source and has not been tried.
8. **Keep it.** In `/etc/rover.conf` on the rover: `slam_tof_dev = /dev/i2c-tof`. Then `make board-tof`: "answers at 0x29 on its own bus". Switch the rover off and on, and run
   `make board-tof` again. Decides: that it survives a boot with no step by hand. `sudo systemctl start roverslam`. Reading the sensor in roverslam (`slam_tof_read = on`) is #228's step.

To go back: delete that line, rover off, the four wires to header pins 1, 6, 11 and 7.

What changes when the sensor is alone on its bus, looked for in the code: roverslam drops the 1 ms pause after each transaction and the 2 s wait before the first start (both are for the
IMU's polls), and a hung bus 3 no longer keeps the sensor from being read. The 128-byte transactions stay: it is the length the bench ran, and longer ones have not been tried on any
adapter. The locks are per device and need no change. The kernel's driver gives up on a USB transfer after 2 s, so a wedged Pico ends as errors and retries; a stop of roverslam waits for its
thread at most `slam_bus_join_ms` (4 s) and then goes on without it. The driver knows one failure, "address refused" (errno 6). The unpatched
firmware reports only that; the patch reports a byte refused later in a write and a stuck bus the same way, so an upload cut short is a bus error and not only a failed start.

## The stream count

The first byte of a frame was taken to count frames, 0 to 254, and the reader's `frames_lost` counts its jumps. On the real sensor it does not go up by one a
frame: clean runs of 302 frames gave the same 1919 "lost" at 5 Hz in 60 s (2026-12-14) and at 10 Hz in 30 s (2026-12-26), 629 in 25 s and 120 in 8 s,
with the asked rate and no gap longer than a period and a poll. 1919 frames really lost would mean 74 made a second, over the sensor's 15. Another place for the
wrap does not explain it either: each wrap would add the same number, and 120 and 629 have no common divisor but 1. What the byte does instead is not
known. `tof_dump --stats` therefore gives the loss by the clock (`missed by the clock`: periods without a good frame) and, on a line of its own, how often the byte
went up by one and the first 24 steps that were anything else, from which the next bench run can read the rule. `frames_lost` stays in the
reader, and roverslam's log still prints it ("lost by the sensor's count"): not a loss on this sensor.

## What could not be established without the part

* the bus's real bit rate (an inference of about 150 kbit/s from the IMU's numbers; 100 is the overlay's nominal);
* whether the IMU's polls survive the sensor's chunks (the kernel's lock is not fair, and the wait per chunk is up to 8 ms);
* the supply: the sensor's real current, and the Pi 3.3 V rail's limit;
* the cable: Pololu's 8 cm is a warning about the level shifter's load, and the real length is longer;
* the zone order of a frame (the conversion to scene rows and columns is the documented assumption of step 6);
* the real data-ready timing (the stream count was read later: "The stream count" below);
* that the simulated sensor behaves as the real one: it is built from ST's driver and documents, not from a device.

`board-tof.sh` and `make deployed` report the sensor as "not fitted" on today's rover, and change nothing.
