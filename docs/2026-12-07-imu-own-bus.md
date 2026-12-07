# The IMU on its own I2C bus (2026-12-07, #43)

## Finding

The BNO085 sat on the Pi's hardware I2C bus 1 (`/dev/i2c-1`, header pins 3 and 5), shared with the
aLaMode board's DS3231 clock chip (0x68). Whenever the motors ran, the hub's reads failed and the
reader restarted it. The noise is on bus 1 itself.

| Run (two 3 s pivots at level 0.6, rover on the floor) | Failed reads | Hub restarts |
|---|---|---|
| IMU on bus 1, original wiring (`pivot-0.6-floor.raw`) | 91 | 4 |
| IMU on bus 1, short twisted shielded cable (`pivot-0.6-floor-cat5.raw`) | 87 | 4 |
| IMU on its own software bus, GPIO4 and GPIO17 (`pivot-0.6-floor-swbus.raw`) | 0 | 0 |

The captures are in `~/rover-data/imu/2026-12-07/` on the lab server. Two more facts point at the bus,
not the sensor or its cable:

* With the IMU idle, the clock chip on bus 1 returned corrupted bytes only while the motors ran.
* A cable change did nothing (87 against 91 failed reads).

## What was done

The owner moved the IMU's SDA to header pin 7 (GPIO4) and SCL to pin 11 (GPIO17). By hand on the Pi:

    sudo dtoverlay i2c-gpio bus=3 i2c_gpio_sda=4 i2c_gpio_scl=17 i2c_gpio_delay_us=2
    pinctrl set 4 pu
    pinctrl set 17 pu

The IMU answers at 0x4B on `/dev/i2c-3`. The same two pivots gave 0 failed reads, 0 restarts, a gyro
rate of 99.8 Hz and a longest gap of 23 ms. The clock chip stays on bus 1 (0x68).

GPIO18 (header pin 12) is the ATmega's reset line (`pi/flash-alamode.sh`) and is never used for I2C.

## Cost, and what the reader does about it

The software bus busy-waits in the kernel for every bit. Measured on the rover with the reader polling every
4 ms: `roverslam` went from about 20 % to about 68 % of a core, system time about 78 % of one core;
`imu_dump --stats` said "bus: 30284 transactions [in 40 s], syscall time 49.9 % of the run" with half of the
polls empty. The INT pin is not wired and no reachable header pin is free for it, so the reader polls.

30284 transactions in 40 s is 757 a second: 252 visits a second, each a header read (4 bytes), the packet
read again from its start, and the empty header read that ends the drain. The hub batches what accrued
since the last visit into one packet, so a visit costs about the same whatever it carries.

| Poll period | Visits per second | Transactions per second | Wire bits per second (estimate) |
|---|---|---|---|
| 4 ms (before) | 252 | 757 (measured) | about 74 000 |
| 10 ms (the report interval at 100 Hz; not the default, see below) | 100 | about 300 to 350 | about 51 000 |

The wire-bit figures are estimates, not measurements: packets of about 22 bytes at one visit in 4 ms and
about 45 at one in 10 ms (the 4-byte header, the 5-byte timebase and the reports that accrued, 10 to 14
bytes each), 9 bits a byte plus the address byte, start and stop: a third fewer bits, 55 to 60 % fewer
transactions. Expect `roverslam` to fall from about 68 % to roughly 45 to 50 % of
a core on this change alone; the rest is the samples' own bytes. The fake-hub test
(`test_poll_period_cost` in `pi/imu/test_bno08x.cpp`) counts 600, 350 and 217 transactions a second at 4, 10
and 30 ms, with the same 2000, 2000 and 2500 samples of the three reports in 20 s, none lost by sequence
number, no restart, no arrival gap over 40 ms.

What the longer poll costs: the sample's stamp is late by half a poll period on average (5 ms against
2 ms), as `bno08x.hpp` says; a consumer regresses the stamps against the sequence numbers.

Not done: reading the header and the cargo in one transaction (a guessed length on the first read). What
the hub does with a read longer than its packet is not documented in the repository and was not tried on
the device. Other levers, not taken here: a lower rate for the reports that do not need 100 Hz
(`--imu-grv-rate`, `--imu-accel-rate`), and `i2c_gpio_delay_us=1` (about 200 kHz, half the busy-wait per
bit). The latter is one variable in `pi/board-imu.sh` (`BOARD_IMU_DELAY_US`), left at 2 because it has not
been tried on the rover.

## Set-up in the repository

`pi/board-imu.sh`, run by `make deploy` (and alone by `make board-imu`, `ARGS=--check` to report only):

* `config.txt`, under `[all]`, exactly once each:
  `dtoverlay=i2c-gpio,bus=3,i2c_gpio_sda=4,i2c_gpio_scl=17,i2c_gpio_delay_us=2` and `gpio=4,17=pu`.
  The overlay has no pull-up parameter of its own; the firmware applies `gpio=4,17=pu` at boot.
* The same for the running boot: the overlay is loaded when the bus is not registered, the pull-ups are
  set with `pinctrl`, so no reboot is needed after a deploy.
* `i2c-dev` loads at every boot.
* Bus 1 stays on for the clock chip. Its 400 kHz setting (`dtparam=i2c_arm_baudrate=400000`) was only for
  the IMU and is dropped: bus 1 carries the clock chip alone, which needs no speed, and a slower bus is the
  less sensitive to noise. The kernel's 100 kHz applies from the next boot.
* It says whether the IMU answers on bus 3, and says so plainly when it answers on bus 1 (the old wiring) or
  nowhere.

`pi/deploy.sh` removes `/etc/systemd/system/roverslam.service.d/imu-bus-temp.conf` (the temporary
`--imu-dev /dev/i2c-3` drop-in) by that exact path and restarts roverslam. The defaults now are
`slam_imu_dev = /dev/i2c-3`, `imu_dump --dev /dev/i2c-3` and a poll period of 4 ms
(`slam_imu_poll_ms`, `--imu-poll-ms`, `imu_dump --poll-ms`); the poll period was 10 ms for a while after
that change and is not (the next section).

## On the rover after the deploy

Two 3-second pivots at drive level 0.6, on the rover, after the change above was deployed:

| run | poll period | pack voltage | failed reads | hub resets (cause "internal") | longest gyro gap |
|---|---|---|---|---|---|
| 1, by hand before the deploy | about 4 ms | 12.2 V or more | 0 | 0 | 23 ms |
| 2, deployed e8f00c2 | 10 ms | about 12.0 V | 20 | 2 | 316 ms |
| 3, minutes after run 2 | 4 ms | 12.2 V or more | 1 | 0 | 22 ms |
| 4, deployed 440fa3e, about 16:00 | 4 ms | about 12.0 V | 25 | 1 | about 300 ms |

The CPU cost of the 10 ms poll was smaller than estimated: about 530 bus transactions a second and
`roverslam` at 58 % of a core, against 757 a second and 68 % at 4 ms. At rest both are clean.

The poll period is not shown to be the cause of the hub's resets: they happened 0, 2, 0 and 1 times
across the four runs, at both poll settings. The two clean runs were at 12.2 V or more and the two
with resets at about 12.0 V; that the pack voltage may matter is a guess from four runs. What is known
is that an occasional reset at a motor start remains, and the reader recovers from one in about
0.3 s. Levers not tried here: a capacitor at the IMU, routing the cable away from the motor wires,
`i2c_gpio_delay_us=1`, and lower accelerometer and rotation-vector report rates.

The default poll period is 4 ms again. It is the setting with more clean runs, not a proven fix.
