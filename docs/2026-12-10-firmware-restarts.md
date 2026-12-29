# The controller restarts while the rover drives (2026-12-10)

The owner: "At times when I drive it manually it will stop and the head will twitch to the right."
This is what the lab server's record says (the bus, `~/lab-sessions/robo/20261208-231756Z-biped_rover-5`,
13:57 to 15:11 local), what firmware 2.3.0 and roverd now say when it happens, and what to look at on the
bench. Part of #46.

## When: 60 restarts, all with the wheels turning

A restart shows in the record as a gap of 594 to 684 ms (median 623) in the State stream, roverd's
`NO_LINK` then `LINK_OK` at once, and the firmware's millis() starting over. Today's boot had 60 (the 61st
gap, 13:59:33, is roverd itself being restarted: `SHUTDOWN`). They fall in minutes 14:02 to 14:24 (explorer
and one hand drive), 14:31 to 14:41 (explorer, then hand drive: 9 in 70 s at 14:40 to 14:41), 14:49,
14:58, and 15:01 to 15:03 (hand drive: 22 in 90 s). The last telemetry before each gap:

| | |
|---|---|
| wheels turning (`MOVING`) | 60 of 60. The rover stood still for about 57 of the 73 minutes and never restarted then |
| who was driving | the person 34, the explorer 26 |
| applied PWM, larger wheel (limit 150) | 67 to 120 |
| started from rest in the 2 s before | 15; reversed a wheel 4; pivot (wheels opposite) 11; **steady (no start, no reversal, command change under 20) 41** |
| pan moved in the 2 s before | 0 |
| pack at the last telemetry | 11.98 to 12.45 V; the largest fall inside the 2 s window 0.36 V |
| 5 V rail at the last telemetry | 4.87 to 4.91 V; no `RAIL` and no `LOW_PACK` flag |

The rate against the level the wheels were driven at (moving minutes are the time the larger applied PWM
was in the band; baseline = the 12-09 session `-2` and this morning's `-4`, 0 restarts):

| who, level | today: moving min, restarts | per min | baseline: moving min, restarts |
|---|---|---|---|
| explorer 60 to 79 | 12.9, 13 | 1.0 | 32.1, 0 |
| explorer 80 to 99 | 1.2, 13 | 10.9 | 1.7, 0 |
| person 1 to 79 | 0.2, 0 | 0 | 0.6, 0 |
| person 80 to 99 | 1.8, 28 | 15.9 | 1.5, 0 |
| person 100 to 120 | 0.3, 6 | 20.9 | 0.3, 0 |

Starts, reversals and pivots, today against the baseline: today 438 starts from rest, 21 reversals, 261
pivot entries; this morning 592, 94, 312; yesterday 543, 98, 255. The baseline had as many or more of each,
and no restart. Under load the baseline pack sagged further (moving, minimum 11.28 and 11.54 V) than today's
(11.74 V, median 12.28); the rail's lowest reading while moving was 4.85, 4.77 and 4.85 V (yesterday, this
morning, today).

**What it is tied to.** The wheels turning, and more steeply the harder they are driven: about once a
minute at 60 to 79, ten to twenty times a minute at 80 and above, never at rest. Not to a start or a
reversal (41 of 60 were in steady driving, and the baseline did more starts and reversals with none), not
to the pan, and not to a dip that the telemetry can see: the pack and the rail read normal in the last
telemetry before every gap, and the sessions with the lowest packs restarted nothing. That points to
something that rides on the motors' running (their brush noise or current) reaching the controller's reset
pin or its supply, not to a command pattern. A 20 ms pack reading and a 1 Hz rail reading cannot show a dip
of microseconds, so a supply glitch is not excluded; the data cannot tell reset-line pickup from a glitch on
the 5 V at the chip. Something also changed between this morning's session (12:42) and 14:02: the same
commands at the same levels (a person at 77/90 for 1.5 min before) gave 0 restarts then and 34 in two
minutes now. The pack was fuller (12.5 V at the start of the boot, 12.0 to 12.4 earlier), which the
numbers do not make a cause: the pack read 12.0 to 12.45 at the restarts, and the baseline ran at 12.0 as
well. It is not time of day: the clusters follow driving.

**How long it is silent.** 594 to 684 ms of no telemetry (the T line is every 50 ms), where the one reset
forced at 15:15:03 (below) was silent for 1847 ms. The two are not the same length, so the motor-time
restarts are not simply the bootloader's external-reset path run through, and the timing says nothing sure
about their kind; firmware 2.3.0's reset cause is the way to read it, if the bootloader passes it on (below).

## Result of the live test (15:15 to 15:23, from the coordinator and the same record)

Setting GPIO18 to output driven high at 15:15:03 reset the controller once, at rest (a 1847 ms gap, the
61st restart of the boot): switching the pin is an edge, and the coupling is edge-sensitive.
Then the owner drove by hand, fast and continuously, 15:19:34 to 15:23:01 (3.5 minutes with the wheels
turning, up to PWM 120, to the far bedroom and back): **0 restarts**, against 22 in 90 seconds of the same kind
of driving at 15:01 to 15:03 with the pin an input. So the way in was the reset line, left a high-impedance
input after boot, picking up the motor noise. The record has `SERIAL_BAD_LINE` events through the drive as
before: noise still reaches the serial line, it just no longer resets the board. Bad lines (lines the Pi
could not read, whole boots, by the level of the larger applied wheel at the time of each report):

| level | today, min / bad lines (per min) | this morning | yesterday |
|---|---|---|---|
| at rest | 65.4 / 25 (0.38) | 70.5 / 10 (0.14) | 59.4 / 7 (0.12) |
| 60 to 79 | 13.0 / 18 (1.4) | 17.4 / 15 (0.9) | 15.0 / 20 (1.3) |
| 80 to 99 | 5.3 / 26 (4.9) | 2.0 / 14 (7.1) | 1.2 / 2 (1.6) |
| 100 and over | 0.7 / 6 (8.2) | 0.2 / 0 | 0.1 / 0 |

(Today's row includes the drive after the pin was set; the bad lines of a report are attributed to the level
at its time, so they can be a few seconds off.) Bad lines also rise with the level, in the baseline sessions
too, so the motors' noise has always reached the UART and the reset line just now crossed the threshold or
was disturbed in some way that had not happened before: the noise itself is not new. The remaining noise
wants the motor's own suppression: a 100 nF ceramic across each motor's terminals (bench list, 5).

## Stop (HOME) or restart: how to tell them apart

The console's Stop button sends a stop that roverd turns into a HOME (`stop, pan 0`): the wheels stop
and the head goes to centre, which can look the same. The record tells them apart:

| | Stop / HOME | controller restart |
|---|---|---|
| bus events | `STOP` or `HOME roverslam-explore: stop, pan 0` (and the console's own `STOP SENT`), then `HOMED` | `NO_LINK`, `LINK_OK` (and, with this change, `FIRMWARE_RESTART` with the cause) |
| telemetry | continuous, 20 per second, millis() keeps rising | a gap of 0.6 s, millis() starts over from 0, `T`'s seq field back to 0; with 2.3.0 the `BOOT` flag for 2 s |
| control | released or latched (`CONTROL_RELEASED`, a latched stop) | still held by whoever drove |
| head | moves to centre at 62.5 deg/s (up to 1.2 s from the edge) | snaps to centre at once, when the servo's pulse starts over |
| wheels | stop, command refused until control is taken again | stop, and an Intent still arriving restarts them about a second later |

So: no `HOME`/`STOP` event just before, a `NO_LINK` after, control still held. roverd's journal on the Pi
logs the same `event` lines and its stats line has had `clock restarts N` all along, and now also
`firmware restarts N, last reset: <cause>`. The Pi's journal for the boots before today says
`clock restarts 0` at the end of 2026-12-09 13:35, 16:24 and 2026-12-10 10:56 (80, 88 and 103 minutes), so
an earlier stop and twitch was a HOME or something else, not this.

## What changed

- **Firmware 2.3.0** (`firmware/rover`). It reads why it started and says so: the hello now ends
  `reset=<names> mcusr=<hex> r2=<hex>` (names `PWR`, `EXT`, `BOR`, `WDT`, or `none`), and `T` carries a `BOOT`
  flag (128) for the first 2 s. The sketch saves the two raw values before `main()` (r2 in `.init0`, where
  Optiboot 5 and later leaves what it read from MCUSR; MCUSR itself in `.init3`, which it then clears with
  the watchdog off, so a watchdog reset cannot loop). The raw bytes are sent as they are so a bootloader that
  says nothing is not mistaken for an answer: with `reset=none`, nothing could be read.
  - What the bootloader hands over: the Arduino AVR core 1.8.8, which this repo builds with, carries Optiboot
    4.4, which **clears MCUSR and passes nothing** (`ch = MCUSR; MCUSR = 0;`, no r2). If the aLaMode's is that
    one, every restart reads `reset=none`, and that is itself the finding that the cause cannot be read on
    this board without changing the bootloader. The sketch cannot tell which is on the board; the repo does not
    say (`flash-alamode.sh`: "Optiboot", no version). Read the first hello after flashing: `EXT`, `BOR`,
    `WDT` or `PWR` is a real answer (the bootloader passes MCUSR on); `none` with `r2=00` is Optiboot 4.x.
  - What each answer means: `EXT` the reset pin (a pulse on it: noise through the coupling capacitor or a
    loose contact, or a flash), `BOR` the supply fell under the brown-out level, `WDT` the watchdog (the
    firmware never turns it on; it would need the bootloader to have left one running), `PWR` the supply
    was removed and returned (a connector that makes and breaks). A restart after a power-on of the rover is
    `PWR`, possibly with `EXT`.
  - **Fuses:** the repo documents none. The Uno-style set the AVR core writes (`efuse 0xFD`) has brown-out
    at 2.7 V; the aLaMode's own are not recorded here and cannot be read over the bootloader (avrdude needs
    the ISP header). The 5 V rail would have to fall under 2.7 V for that: far below anything the rail
    reading showed.
  - **Watchdog:** the firmware uses none, and does not start one: an application watchdog needs a bootloader
    that turns it off at start (old Optiboot does not, and a board with it would reset every time), and which
    one is on the board is unknown.
  - **Size:** 8212 to 8738 bytes of flash (25 % to 27 %), 684 to 802 bytes of RAM (33 % to 39 %): 64 of them
    the queue growing from 160 to 224 bytes for the longer hello, the rest the strings and the saved bytes.
    The longest hello is 171 bytes framed (133 before).
- **roverd.** A clock restart (millis() back or too far ahead) or `BOOT` rising on a link that was already
  up is a restart: it is counted, the pan target the firmware lost is sent again at once, and the hello is
  asked for if one did not come with it. It publishes `FIRMWARE_RESTART` (warning): "the controller restarted
  (cause: external reset), restart 3 since roverd started"; with no hello from the boot it says the cause is
  unknown, after 1.5 s. Info's limits carry `firmware_restarts` (count since roverd started) and
  `last_reset` (the last cause; before any restart, why the running boot began). Firmware without the new
  fields (2.2.0) is found by the clock alone, cause "unknown (this firmware does not say)". The stats line has
  `firmware restarts` and the last cause. `BOOT` is not an event of its own.
  What the controller loses at a restart is its RAM: the pan target (sent again), the drive command (valid
  300 ms; the next Intent, 20 per second, restores it), the stop latch of `S` (nothing to restore) and the
  `?`-hello state. No trim or setting is held in the firmware; the trims are roverd's.
- **Console (robo-control, robo-control#124).** `FIRMWARE_RESTART` is a red strip above the tabs for a minute
  (or until dismissed) with the cause and the count, and an error row in the Events tab.
- **The reset line.** `pi/board-reset.sh` (run by `make deploy`, `make board-reset`) puts GPIO18 (header
  pin 12) at **output, driven high** at every boot (`gpio=18=op,dh` in config.txt, which the Pi's firmware
  applies before Linux starts) and now (`pinctrl set 18 op dh`), idempotent, with
  `pi/test_board_reset.sh`. `pi/flash-alamode.sh` puts it back there when it ends, also when avrdude
  fails.
  Why high and not an input with a pull-up. The ATmega's reset is capacitor-coupled to GPIO18 (the flash
  script's header: "like an Uno's DTR line"), so only a change of the pin's voltage reaches RESET. An input
  with a pull is a 50 kOhm node that noise on the wire can move, and each move is an edge through the
  capacitor; the pull-down the pin has after a boot, or a pull-up, leaves it that free. An output driven high is a 3.3 V source of tens of ohms: the capacitor sees a fixed
  voltage and the wire cannot be moved by what couples onto it. It is also the state the flash script has
  always left behind and the one yesterday's session partly ran in (it saw no restart; it also had 4 `RAIL`
  flags). Driving it low would hold the chip in reset as the capacitor
  leaks. The only edge left is the one at power-up, input to output high: a rising step, which pulls RESET
  up, not down. What is **not known** from the repo: the capacitor's value, a series resistor or diode
  between it and RESET, the board's own reset pull-up (WyoLum's aLaMode schematic is not in this repo and
  nothing was downloaded). It is a choice by reasoning, not by measurement: if the line turns out not to
  be the way in, restarts go on, and the bench checks below say where.
  This is the state the live test ran in (above): 0 restarts in 3.5 minutes of hard driving. The pin is
  set by config.txt, before Linux, so before roverd, and a pin already right is never switched again (the
  switch resets the ATmega once). The one switch left is the first `make deploy` on a Pi whose config.txt
  lacks the line: it resets the controller once, which roverd now reports as a `FIRMWARE_RESTART`.

## What to look at on the bench

Nothing here is an issue; it is the list.

0. **Whether it was really the reset line** is answered (live test above). What is left is the noise that
   caused it: item 5 below. If a restart ever recurs, `FIRMWARE_RESTART` and the firmware's cause are how it is
   read.
1. **Flash 2.3.0 (`make upload`), drive, and read `FIRMWARE_RESTART`.** `EXT` says reset-pin noise or
   contact; `BOR` the supply; `PWR` a connector breaking; `none` with `r2=00` that the bootloader is Optiboot
   4.x and tells nothing (then 3 and 4 below are how to tell). After the first hello, roverd's log has
   it (`journalctl -u roverd -b`: `firmware: ... reset=...`), and roverd's Info has `last_reset`; `make deployed` shows only the version.
2. **With the Pi and the aLaMode off,** meter the aLaMode's RESET (the reset pin of the ATmega, or the
   pad that goes to it) to ground: it should read the 5 V rail through the board's pull-up, steady. Then
   power on and watch it while the motors run (the rover on blocks, wheels free): a scope or a meter on min/max
   shows a dip below about 1.5 V as a restart. A meter alone: min/max capture on the 5 V rail at the shield's
   5 V pin while driving, for the supply side.
3. **The wire from header pin 12 to the aLaMode** (the Pi's pin 12 reaches it through the stacked headers):
   a pin that is bent, oxidised or only touching at times would let the reset line float exactly when the
   rover is shaken by the motors. Reseat the Pi on the aLaMode and look at pin 12 and its neighbours; the
   IMU cable on pins 7 and 11 runs beside it, so look at its routing: the cable's foil shield is far from pin
   12 (checked by the owner 2026-12-10), but pickup on the wires themselves is not ruled out.
4. **The shield's motor supply.** The assembly (`docs/assembly.md`, step 8) has the PWR jumper on the
   motor shield removed and the pack on the EXT_PWR terminals, so the motors do not share the controller's
   5 V (which the buck brings in through the Pi's USB-C port and the stacked headers). Confirm by eye that the
   jumper is not fitted: with it in, the brushes' spikes ride on the 5 V the controller runs on. A loose
   EXT_PWR screw, or a fuse holder or switch that makes and breaks, shows as a restart under load.
5. **Decoupling at the motors:** a 100 nF ceramic across each motor's terminals, soldered at the motor (and the
   two motor leads twisted), is the standard cure for brush noise; check whether they are there, and add them
   if not. A 100 to 470 uF capacitor across the shield's motor supply terminals takes the spikes at the
   pack end.
6. **The 5 V supply:** the buck converter's output under load at the 5 V pin (min/max on a meter), and its
   input terminals (a loose one resets everything on the rail, `PWR`/`BOR` in the record).

## Method

`~/lab-sessions/robo/20261208-231756Z-biped_rover-5` (today), `-4` (this morning, 10:58 to 12:42), `-3` (3
minutes, no driving) and `-2` (2026-12-09 16:21 to 17:53), read with `robo/logger/reader.py`. A restart is a
gap of 500 to 1500 ms between telemetry States that are not `NO_LINK` (60 in `-5`, none in the others; the
other gaps in them were 2.7 s and longer, roverd stopped, and four of 300 to 750 ms that no `NO_LINK` event
goes with). The level is the larger of the two applied PWM values; the controller of a moment is the
`controller_id` of the last Intent (a person's console is `human-...`). Moving time is State time with an
applied PWM, summed over gaps under 0.3 s.

### The 60 restarts

| # | time | driver | wheels L / R | pack V | rail V | in the 2 s before | silent ms |
|---|---|---|---|---|---|---|---|
| 1 | 14:02:28 | explorer | 69 / 97 | 12.43 | 4.89 | steady | 641 |
| 2 | 14:02:48 | explorer | 65 / 85 | 12.41 | 4.89 | steady | 640 |
| 3 | 14:04:34 | explorer | 65 / 90 | 12.45 | 4.91 | steady | 632 |
| 4 | 14:06:57 | explorer | 60 / 82 | 12.33 | 4.87 | steady | 618 |
| 5 | 14:08:04 | explorer | 55 / 81 | 12.43 | 4.89 | steady | 632 |
| 6 | 14:08:26 | explorer | 77 / 88 | 12.38 | 4.89 | steady | 622 |
| 7 | 14:08:43 | explorer | 60 / 78 | 12.31 | 4.87 | start, pivot | 602 |
| 8 | 14:09:05 | explorer | 57 / 79 | 12.36 | 4.89 | start, pivot | 636 |
| 9 | 14:09:55 | explorer | 75 / 90 | 12.38 | 4.89 | start | 621 |
| 10 | 14:09:56 | explorer | 68 / 82 | 12.36 | 4.89 | start | 623 |
| 11 | 14:12:49 | explorer | 60 / 75 | 12.35 | 4.89 | steady | 609 |
| 12 | 14:13:05 | explorer | 67 / -67 | 12.39 | 4.91 | start, pivot | 633 |
| 13 | 14:13:44 | explorer | 56 / 83 | 12.27 | 4.87 | start, pivot | 630 |
| 14 | 14:13:50 | explorer | 64 / 92 | 12.34 | 4.89 | steady | 636 |
| 15 | 14:14:25 | explorer | 57 / 76 | 12.41 | 4.89 | steady | 637 |
| 16 | 14:14:46 | explorer | 57 / 79 | 12.41 | 4.89 | steady | 598 |
| 17 | 14:15:29 | explorer | 57 / 71 | 12.36 | 4.89 | steady | 623 |
| 18 | 14:16:47 | explorer | 60 / 77 | 12.29 | 4.89 | steady | 629 |
| 19 | 14:16:52 | explorer | 57 / 81 | 12.30 | 4.89 | steady | 600 |
| 20 | 14:18:56 | explorer | -68 / -67 | 12.35 | 4.89 | start | 600 |
| 21 | 14:19:27 | person | 8 / 120 | 12.28 | 4.87 | start, reversal, pivot | 615 |
| 22 | 14:19:30 | person | 77 / 90 | 12.34 | 4.89 | steady | 620 |
| 23 | 14:19:37 | person | 77 / 87 | 12.30 | 4.89 | start | 640 |
| 24 | 14:21:47 | explorer | 65 / 85 | 12.28 | 4.89 | steady | 610 |
| 25 | 14:24:36 | explorer | 59 / 76 | 12.28 | 4.89 | steady | 643 |
| 26 | 14:31:13 | explorer | 71 / 94 | 12.27 | 4.87 | start, pivot | 620 |
| 27 | 14:35:08 | explorer | 71 / 79 | 12.26 | 4.89 | steady | 606 |
| 28 | 14:40:36 | person | 77 / 90 | 12.24 | 4.89 | steady | 643 |
| 29 | 14:40:49 | person | 77 / 90 | 12.17 | 4.89 | steady | 610 |
| 30 | 14:40:50 | person | 77 / 90 | 12.22 | 4.89 | start | 622 |
| 31 | 14:41:08 | person | 73 / 92 | 12.16 | 4.87 | steady | 606 |
| 32 | 14:41:17 | person | 77 / 90 | 12.19 | 4.89 | steady | 622 |
| 33 | 14:41:18 | person | 71 / 94 | 12.17 | 4.89 | steady | 594 |
| 34 | 14:41:21 | person | 77 / 90 | 12.20 | 4.89 | start | 622 |
| 35 | 14:41:25 | person | 57 / 104 | 12.17 | 4.89 | steady | 636 |
| 36 | 14:41:28 | person | 77 / 90 | 12.19 | 4.89 | steady | 605 |
| 37 | 14:49:15 | explorer | 67 / -67 | 12.12 | 4.87 | pivot | 642 |
| 38 | 14:58:42 | explorer | 67 / -67 | 12.17 | 4.91 | pivot | 639 |
| 39 | 15:01:55 | person | 63 / 100 | 12.04 | 4.87 | steady | 650 |
| 40 | 15:01:56 | person | -5 / 120 | 12.17 | 4.89 | reversal, pivot | 630 |
| 41 | 15:01:57 | person | 77 / 90 | 12.07 | 4.89 | steady | 623 |
| 42 | 15:02:04 | person | 77 / 90 | 11.98 | 4.87 | reversal, pivot | 600 |
| 43 | 15:02:08 | person | 77 / 87 | 12.05 | 4.89 | steady | 600 |
| 44 | 15:02:10 | person | 80 / 83 | 12.08 | 4.89 | steady | 633 |
| 45 | 15:02:17 | person | 77 / 90 | 12.04 | 4.87 | steady | 606 |
| 46 | 15:02:19 | person | 77 / 90 | 12.07 | 4.89 | steady | 627 |
| 47 | 15:02:20 | person | 77 / 90 | 12.05 | 4.89 | steady | 598 |
| 48 | 15:02:21 | person | 77 / 90 | 12.03 | 4.89 | steady | 643 |
| 49 | 15:02:23 | person | 72 / 93 | 12.08 | 4.89 | steady | 643 |
| 50 | 15:02:25 | person | 77 / 90 | 12.08 | 4.89 | steady | 597 |
| 51 | 15:02:39 | person | 71 / 94 | 12.05 | 4.89 | steady | 620 |
| 52 | 15:02:42 | person | 77 / 90 | 12.03 | 4.89 | steady | 598 |
| 53 | 15:02:57 | person | 77 / 90 | 12.09 | 4.89 | steady | 596 |
| 54 | 15:02:59 | person | 77 / 90 | 12.03 | 4.89 | steady | 625 |
| 55 | 15:03:07 | person | 77 / 90 | 12.05 | 4.89 | start | 628 |
| 56 | 15:03:11 | person | 65 / 98 | 12.12 | 4.89 | steady | 614 |
| 57 | 15:03:17 | person | 77 / 90 | 12.08 | 4.89 | steady | 684 |
| 58 | 15:03:19 | person | 77 / 90 | 12.07 | 4.89 | steady | 638 |
| 59 | 15:03:22 | person | 8 / 120 | 12.05 | 4.89 | start, reversal, pivot | 643 |
| 60 | 15:03:24 | person | 48 / 109 | 12.00 | 4.87 | start | 642 |
