# The 5 V rail in the firmware's telemetry (2026-12-07)

Firmware 2.2.0 measures the board's 5 V rail and reports it. Once the board is calibrated against a
meter (section 3) it also judges the rail and stops letting the pack reading depend on it; until then
it only reports. `roverd` passes the rail on as a `rail` sensor and a `RAIL` flag. Tested on the host
(`make host`, `make roverd-test`, `make pi-test`, `make sim-test`) and compiled for the ATmega328P
(section 6): **nothing here has run on the real board**.

## 1. What happened

On 2026-12-07 the rover's ultrasonic sensor failed. For 70 seconds before it burned it drew heavy
current from the 5 V rail, which sagged about 2 %. Nothing reported that. What the telemetry showed
instead was a pack voltage 0.35 V too high: 12.75 V, where a meter read the pack at 12.4 V. The owner
saw the high reading, went in with a meter to check the pack, and found the smoke.

The cause is in the sketch. The pack is read on A0 through a 10 k over 4.7 k divider, and the ADC
measures it *against the 5 V rail* (AVcc is its reference). The sketch took that reference for exactly
5000 mV:

```
(long)analogRead(PIN_VBAT) * 5000 / 1023 * 147 / 47
```

A count means `divider voltage / reference`, so when the reference sags every count stands for fewer
volts and the same divider voltage gives more counts: the reading comes out as
`true pack * 5000 / rail`, high by the sag's own share.

Two things were wanted: the sag itself on the bus, where it can be seen and alarmed on, and a pack
reading that does not move with the rail.

## 2. What changed

**Firmware core (`firmware/rover/rover_core.{h,cpp}`, `ROVER_VERSION` 2.2.0)**

- `Inputs` has `rail_mv` (0 = not measured) and `rail_trusted`, and the `T` line an eleventh field
  after `seq`: the rail in mV, 0 when it is not measured. It is reported whether trusted or not. Ten-field
  lines are no longer sent; `roverd` still takes them.
- Flag bit 64, `F_RAIL`: set while a measured, **trusted** rail has read outside `RAIL_MIN_MV` to
  `RAIL_MAX_MV` (4750 and 5250) for `RAIL_HOLD_MS` (200), and cleared once it has read inside for as
  long, or has stopped being trusted for as long. A change of the input shorter than the hold never
  reaches the flag; what the hold does with the sketch's one measurement a second is in section 5.
  A rail of 0, or an untrusted rail, is never outside the limits. **It is a report only**: it stops no
  motor and changes no output. The pack's low-voltage rule stays the only one that refuses to drive.
- The hello line carries `rail_min=4750 rail_max=5250 rail_cal=0|1`. The hello is queued by the
  core's constructor, before `setup()` runs, so the sketch gives the core its `BANDGAP_CALIBRATED` as
  the constructor's argument (`rover::Core core(BANDGAP_CALIBRATED)`): a setter called in `setup()`
  would come after the hello was queued.

From the host test (`firmware/host/test_rover_core.cpp`, `make host`), the payloads it compares with in
full (the hello of an uncalibrated board, and a state line):

```
H rover 2.2.0 pwm_max=150 slow_cm=80 creep_cm=10 creep_pwm=60 min_mv=10500 timeout_ms=300 rail_min=4750 rail_max=5250 rail_cal=0
T 1650 12000 999 0 0 0 0 0 0 4987
```

The calibrated board's hello is the same with `rail_cal=1`. The hello is 133 bytes framed (the 2.1.0
hello was 94); the core's line buffer is 160 bytes, the transmit queue 160, and roverd's line reader
takes 256 (section 7).

**Sketch (`firmware/rover/rover.ino`)**: the measurement, once a second (section 4), and two per-board
constants, `BANDGAP_MV` and `BANDGAP_CALIBRATED`. `packMv()` is scaled by the measured rail only when
`BANDGAP_CALIBRATED` is true and a measurement exists; otherwise it uses 5000, exactly as before.

**Host library and twin**: `rc_host_tick` takes `rail_mv` and `rail_trusted` after `pack_mv`, and
`rc_host_new_calibrated(on)` makes a core whose hello says `rail_cal=1` (`rc_host_new()` makes `rail_cal=0`).
`sim/rover_twin.py` passes its `--rail-mv` (default 5000; 0 is not measured; below 4750 or above 5250 raises
`RAIL` after 200 ms), trusted 1, and builds a calibrated core: its rail is exact. The test double of the
core in `sim/tests/stub/` follows the same interface.

**roverd (`pi/roverd/src`)**: an eleventh field on a `T` line is read when present; a line of ten
fields (firmware 2.1.0) still parses, with the rail unknown. `State` has a sensor `rail` in volts,
like `pack`, when the rail is known (the field present and not 0), and `RAIL` among the flags, which
makes a warning event at its rising edge as the other fault flags do. When the hello says
`rail_cal=0` the `rail` sensor is still sent with its value but with `valid` false, and roverd logs
one line at start saying the rail is uncalibrated and where this document is. A hello without
`rail_cal` (firmware before 2.2.0, which sends no rail) leaves the sensor valid. The pack's value
is the firmware's: roverd corrects nothing. `tools/hw_check.py` and `tools/drive_check.py` print the
flag with the others and act on `LOW_PACK` only, so neither refuses for it.

## 3. An uncalibrated board, and the calibration

The bandgap is 1.0 to 1.2 V from chip to chip and `BANDGAP_MV` is a per-board constant that can only be
set after the first flash, from a meter reading. Until then the reported rail is off by up to 10 %. So
the sketch has a second constant, `BANDGAP_CALIBRATED`, false as shipped. **While it is false the board
reports the rail and judges nothing**:

- the rail is measured and is the `T` line's last field, so the calibration can be done from it;
- `RAIL` is never raised (the sketch tells the core the rail is not trusted);
- `packMv()` uses 5000, so the pack reading, and the refusal to drive below 10.5 V, are what they were
  before this work: an unset constant cannot drag a healthy pack under the cutoff;
- the hello says `rail_cal=0`, and roverd marks the `rail` sensor not valid and logs one line.

The calibration, once per board:

1. Flash the firmware (the owner does this; nothing in this change flashes it).
2. With the rover idle on the bench, put a meter on the 5 V pin.
3. Read the reported rail: the last field of the `T` line, or the `rail` sensor in `State`.
4. In `rover.ino` set `BANDGAP_MV = 1100 * meter_mV / reported_mV` (with the constant still 1100; if
   it is not, `BANDGAP_MV * meter_mV / reported_mV`), and `BANDGAP_CALIBRATED = true`, in the same edit.
5. Flash again.
6. Check that the reported rail now equals the meter within 20 mV, and the pack within 1 % of a
   meter on the pack. The hello now says `rail_cal=1` and the `rail` sensor is valid.

## 4. How the rail is measured

The ATmega328P can measure its own supply. The ADC's reference stays AVcc (the rail), and its input
becomes the chip's internal bandgap (`ADMUX = REFS0 | MUX3 | MUX2 | MUX1`: reference AVcc, channel
1110, the 1.1 V bandgap; ADLAR is 0), so the count is `bandgap / rail`:

```
rail_mv = BANDGAP_MV * 1023 / adc
```

**Timing: a step per loop pass, nothing blocks.** The measurement is a small state machine in
`serviceRail()`, started right after a pack reading so the next is 20 ms off and the ADC is the
measurement's for the about 5 ms it takes:

| Step | What | How long |
|---|---|---|
| select the bandgap | `railBegin()` writes `ADMUX` | one register write |
| settle | no conversion runs; the loop goes round | at least `RAIL_SETTLE_US` (2000) |
| first conversion | taken and thrown away | 104 us, one loop pass |
| eight conversions | one per loop pass, summed | 104 us each, eight passes |
| back to A0 | `analogRead(A0)`, taken and thrown away | the same, one pass |

Why not one blocking read: the settle time alone is 2 ms, more than the 1 ms a blocking wait may take,
so the loop has to go round meanwhile. The Ping's edges are caught by interrupt either way, but the
status period and the serial service are not held up by this. No pass waits longer than a pack-reading
pass already does: a conversion is 13 ADC clocks, 104 us at the 125 kHz the Arduino core sets (its
`wiring.c`, core 1.8.8: prescaler 128 at 16 MHz; the 13 clocks is the datasheet's figure for a normal
conversion). While the rail is measured a pack reading that falls due is skipped.

The datasheet's facts the sketch relies on, as reviewed: the bandgap is selected by MUX3..0 = 1110 with
REFS = 01 (AVcc); it has a high source impedance and its first conversion after the mux change is
unreliable, hence the settle and the discarded conversion; ADCL is read before ADCH (reading ADCL locks
the pair until ADCH is read); `analogRead()` writes ADMUX again with the pin's channel, so the pack is
read on A0 afterwards, and the one conversion thrown away in `RAIL_RELEASE` is for the disturbed first
reading after the bandgap. The Ping's interrupt, the pan's Timer1 and the motor code are untouched.

With `BANDGAP_CALIBRATED` true, `packMv()` uses the measured rail in place of 5000: `adc * rail / 1023 *
147 / 47`. Between two measurements (a second) a sag still shows in the pack reading, by the sag of
that second and no more.

The products, in 32 bits: `BANDGAP_MV * 1023` is at most 1,125,300 and, by a count of one, so is the
quotient; `1023 * 65535` is 67,043,505 and `65535 * 147` is 9,633,645; the sum of eight conversions is at
most 8184.

## 5. Resolution: what it can and cannot show

- **A change of the rail, to about 5 mV.** Near 5 V the bandgap reads about 225 counts. One count is
  1/225 of the rail: 0.44 %, 22 mV. The average of eight conversions shows a change to about 5 mV. It
  is an eighth of a count, 2.7 mV, only if the noise dithers the count across a step; that is the
  figure to expect, not a bound. None of this is measured: it is arithmetic on the count.
- **The level, only as well as `BANDGAP_MV` was set.** The measurement is the ratio of the bandgap to
  the rail, so a constant 2 % off reports a rail 2 % off, and, once calibrated, a pack 2 % off with
  it. That is why an uncalibrated board judges nothing (section 3).
- **The limits are wider than the sag of the incident.** A 2 % sag of a 5.00 V rail is 4900 mV, inside
  4750 to 5250, so `RAIL` would not have risen. The rail itself would have been in every `State`,
  about 100 mV below its resting value, and the pack reading would have been right. 4750 to 5250 is
  the band `docs/design.md`'s build order accepts at the buck's output. Whether the flag should trip
  on less is a decision for after the bench check shows the reading's noise: at about 5 mV there is
  room.
- **The hold does not filter what the sketch sends.** The sketch measures once a second and each
  measurement stands for the next second, so any measurement outside the limits is outside for
  longer than `RAIL_HOLD_MS`: the flag rises 200 ms after it arrives and stays up for about a
  second. A deep, brief dip at a motor start that falls inside the few milliseconds the eight
  conversions take would raise `RAIL` for that second. The hold shapes the flag's edges and filters
  a rail that changes faster than that (the twin's, fed every tick), not one sample a second. If the
  bench check shows `RAIL` flickering on motor starts, the sketch should want two measurements in a
  row before it reports a change.

## 6. Build, size and what is not verified

The sketch compiles for the Uno's ATmega328P (`make sketch-compile`, the frozen arduino-cli, offline):
8160 bytes of flash (25 %) and 684 bytes of static RAM (33 %), leaving 1364 bytes for the stack; the
sketch of `origin/main` before this change was 7390 and 628: 770 bytes more flash and 56 more static
RAM (the rail's state in the sketch, a few flags in the core, and the compiler's own padding; the
core's buffers are unchanged: receive 41, transmit 160). The line buffer is a stack local in
`send_state` and `send_hello` (161 bytes, 64 more than before), one at a time, which the 1364 bytes carry.

Nothing here has run on the real board. One bench check with a meter, after the first flash:

1. **The constant.** Meter on the 5 V pin. With `BANDGAP_MV` 1100 the reported rail may be anywhere
   in about 4.6 to 5.5 V on a healthy rail. Calibrate as in section 3 and read again: it should agree
   with the meter within 20 mV. Compare the pack reading with a meter on the pack too.
2. **The bandgap timing and the settle time.** Whether 2 ms and one discarded conversion are enough
   is a first value from the brief, not a measurement. One doubt to settle there: the ADC's sampling
   capacitor may see the bandgap only during each conversion's own sampling window, in which case the
   wait does little and the discarded conversion does the work. Watch the rail for a minute and
   through motor starts: the reading's spread, and whether `RAIL` flickers on a healthy rail.
3. **The discard on A0.** Whether the first pack reading after the bandgap is disturbed without it.
   `T`'s pack field, read against the meter, at the readings just after each measurement.
4. **The loop.** `loop_time_ms` in `State`: no pass longer than a pack-reading pass plus about
   110 us. The measurement's "about 5 ms" assumes 0.3 to 0.4 ms a loop pass; the loop's own period
   on the board has not been measured.
5. **The flag.** That `RAIL` rises 200 ms after a trusted rail leaves 4750 to 5250 mV and clears 200 ms
   after it is back is tested on the host. On the board it needs a rail that can be moved a few
   percent, which the bench check has to arrange: the buck holds 5 V against an ordinary load.

## 7. Line lengths

An eleventh field and three more hello keys make the hello 133 bytes framed and the `T` line at most
about 75. Checked: the core's line buffer (160) holds the hello, and the host test compares every hello
in full (a line that did not fit would be cut without a sign); the transmit queue (160) holds the hello
alone, but not a hello and a `T` line together, so a `?` that arrives while a `T` line is still
queued has its hello dropped whole (the 94-byte hello of 2.1.0 had the same fault) and `roverd`'s hello retry asks again; roverd's line reader takes 256; the twin's buffer is 512; the
tools talk to roverd's bus messages, not the serial line, and `pi/rover` (`rover status`) reads
a line of any length.

## 8. Left as it was

- `robo/robot.json` does not list a `rail` sensor, so the console's State tab does not show it (the
  agent's state summary lists it, with no unit). Section 4 of robo-control's `docs/interfaces.md`
  repeats the host ABI of `docs/serial-protocol.md` and is in the other repository.
- The bus schema is unchanged: a `State` can carry the sensor and the flag as they are.
