# Rover serial protocol (v2)

Between the Pi and the aLaMode. 115200 8N1, ASCII lines ending `\n` (a `\r` is ignored). The logic is
`firmware/rover/rover_core.{h,cpp}`; `firmware/rover/rover.ino` is only glue.

## Framing

Every line, both directions: `$<payload>*HH`. `HH` is the XOR of the payload's bytes (the bytes between
`$` and `*`) in two upper-case hex digits; the firmware also accepts lower case. Payload fields are
single-space-separated decimal integers.

The firmware ignores a line that has a bad or missing checksum, is not `$`-framed, is longer than 40
bytes after the `$`, or is cut off by a new `$`. Each sets `BAD_LINE` until the next `T`. A line with a
good checksum but a malformed command gets an `E` reply.

## Pi to firmware

| Payload | Meaning |
|---|---|
| `V <left> <right> <seq>` | Drive. PWM -255..255 per side (sign = direction), `seq` 0..4294967295. Values beyond ±150 are clamped to ±150. Valid for 300 ms; with no newer `V` the motors stop. |
| `P <deg>` | Pan target in degrees: 0 is straight ahead, positive is to the left. Clamped to the pan's edges. Initial 0. The pan moves there at 62.5 deg/s. |
| `S` | Stop now: the motors stop and the pan stays where it is. |
| `?` | Send the hello line. |

Arguments are exact: one space between fields, no trailing text. A `V` whose PWM is outside ±255, or that has a fourth field, is
malformed.

## Firmware to Pi

| Payload | Meaning |
|---|---|
| `H rover 2.3.0 pwm_max=150 slow_cm=80 creep_cm=10 creep_pwm=60 min_mv=10500 timeout_ms=300 rail_min=4750 rail_max=5250 rail_cal=0 reset=EXT mcusr=00 r2=02` | Hello, at boot and on `?`. `rail_cal` is 1 on a board whose rail constant is set. `reset`, `mcusr` and `r2` (firmware 2.3.0, the sketch only) say why the chip started: see "Restart cause" below. |
| `T <ms> <mv> <cm> <left> <right> <pan> <flags> <loop_us> <seq> <rail_mv>` | State, every 50 ms. |
| `E <code> <text>` | A command was malformed or refused. |

`T` fields: `millis()`; pack mV; range cm (999 = no echo); PWM applied per side after the limits; pan
degrees; flags; the longest loop iteration since the previous `T`, in us; `seq` of the last well-formed
`V` (0 before any); the 5 V rail in mV as the sketch last measured it (0 = not yet; firmware 2.2.0, before it
a `T` had nine fields after the `T`). On a board with `rail_cal=0` it is reported but not to be believed.

`T` is scheduled on a 50 ms grid (no drift); with a loop slower than 1 ms it goes out at the first
loop pass at or after each grid time. The longest line is under 160 bytes (the hello, 133 framed).

Flags (bit mask):

| Bit | Name | Set while |
|---|---|---|
| 1 | `MOVING` | either applied PWM is non-zero |
| 2 | unused | |
| 4 | `LOW_PACK` | pack below 10500 mV |
| 8 | `CMD_TIMEOUT` | the last motion ended by timeout; cleared by the next `V` or `S` |
| 16 | `BAD_LINE` | a line was rejected since the previous `T` |
| 32 | `SLOWED` | the range cap is scaling the applied PWM below the command |
| 64 | `RAIL` | a calibrated board's 5 V rail has read outside 4750 to 5250 mV for 200 ms (a report only: nothing stops) |
| 128 | `BOOT` | the controller started less than 2 s ago (firmware 2.3.0, the sketch only; see below) |

## Restart cause

The ATmega can restart under the rover (docs/2026-12-10-firmware-restarts.md). Firmware 2.3.0 says why,
twice, so a Pi that missed or did not ask for one still learns of it:

- the hello, queued at boot before anything else, ends `reset=<names> mcusr=<hex> r2=<hex>`. `reset` is
  the reset flags of the chip's MCUSR register, each set one named and joined by `+`: `PWR` power-on,
  `EXT` external reset (the reset pin: flashing, or noise on it), `BOR` brown-out, `WDT` watchdog; or
  `none` when there is nothing to read. `mcusr` and `r2` are the two raw bytes the sketch saved before
  `main()`: MCUSR as the bootloader left it, and register r2, in which Optiboot 5 and later hands over
  what it read from MCUSR before clearing it. Optiboot 4.x, the version the Arduino AVR core ships, clears
  MCUSR and passes nothing, so on a board with it every reset reads `none` (mcusr=00 r2=<junk>): the
  cause is then not known from the chip, and the `reset` field says so rather than guess. `r2` counts
  only when it holds nothing but flag bits (0x01 to 0x0F). A `?` after boot repeats the same fields.
- the `BOOT` flag (bit 128) is set in `T` for 2 s from the core's first loop pass.

A host sees a restart as: the hello with `reset=`, `T`'s `ms` starting over, and `BOOT` rising. A hello
and a `T` from a firmware without these (2.2.0 and before) carry none of them.

Error codes: 1 unknown command, 2 bad arguments, 3 unused, 4 refused for low pack.
Code 4 is sent once when a refusal begins, not on every `V`.

## Wheel trim

The motors rarely turn at the same rate, and the rover has no encoders to notice. `roverd` mixes an
intent into `left = (linear - angular) * pwm_max`, `right = (linear + angular) * pwm_max` (both scaled
down together when either exceeds `pwm_max`), then applies the static trim `drive_trim` from
`/etc/rover.conf` and sends the result in `V`; the `commanded` values it publishes for `left_wheel`
and `right_wheel` are the trimmed ones.

- `drive_trim` is a whole number in tenths of a percent, -300..300, or `auto`. `auto`, which a missing
  key means, is 150 on the real rover (its right wheel is the weak one: the carpet's,
  [2026-12-09-drive-trim.md](2026-12-09-drive-trim.md)) and 0 under `--simulated` (the twin's default
  wheels are equal). A number in the file always wins.
- Positive slows the left wheel, negative the right, by `|drive_trim| / 1000`: that wheel's value is
  multiplied by `1 - |drive_trim| / 1000` and rounded to nearest (a nonzero value stays nonzero); the
  other wheel is untouched. A trim only slows a wheel, so no output exceeds what the mix produced and
  `pwm_max` still holds.
- It applies to that wheel in both directions and to pivots. One factor is a first-order
  correction: a motor pair can need a different trim forward and in reverse, and at a different level
  (the weak wheel's start threshold is not a gain), and the setting does not distinguish them.
- **It applies to every Intent except one that carries the channel `own_trim` = 1** (over 0.5): a
  controller that corrects the wheels itself. `roverslam`'s explorer does (its learned steer trim,
  `pi/slam/explorer.hpp`), and every Intent it sends says so, so roverd relays its mix untrimmed and
  the two trims never stack. Everything that drives open loop (the console, robo-control's agent
  interface and autonomy runner, scripted drives, `make drive-check`) is trimmed. `own_trim` is the
  adapter's channel, not the robot description's: the console never shows or sends it.
- `roverd` reads it at start, logs `drive trim N (what decided it)` in its first line and reports it
  in Info's `limits` as `drive_trim`.

To change it: drive straight for a fixed time at the cruise level (2 s at `linear = 0.6`) on the floor
the rover will use, as the console does (not the explorer, which ignores it). Curving left means the
left wheel is the slower, so slow the right: lower the trim (negative slows the right wheel). Curving
right: raise it. Set `drive_trim` in `/etc/rover.conf` on the Pi, run `sudo systemctl restart roverd`,
and repeat with the same drive until it holds a line, in steps of 10 to 20.

## Limits

Enforced in the firmware; nothing upstream can override them.

- PWM per side is clamped to 150.
- Approach limit: the forward speed depends on the range, in integer arithmetic. It only limits the
  speed of approach: the firmware does not prevent contact with an obstacle, and no range refuses or
  stops forward motion. Whatever drives the rover (a person, the wander) decides when to stop. It applies to a
  command whose clamped `left + right` is positive; reversing and pivoting are not limited.
  - Range at or beyond `slow_cm` (80), or 999 (no echo): no cap beyond 150.
  - From `creep_cm` (10) up to `slow_cm`: cap = `creep_pwm` + (150 - `creep_pwm`) * (range - `creep_cm`) /
    (`slow_cm` - `creep_cm`), integer division (60 at 10 cm, 72 at 20 cm, 111 at 50 cm, 148 at 79 cm).
  - Under `creep_cm` (range 0, a blinded sensor, included): the cap is `creep_pwm`, so a forward
    command keeps the rover driving slowly.
  - If the larger wheel's magnitude exceeds the cap, both wheels are multiplied by cap / larger (integer
    division, towards zero), so the turn ratio is kept. `T` reports the scaled PWM and sets `SLOWED`.
  - The check runs every loop, so driving into range slows the rover to the creep, and it speeds up
    again if the obstacle clears while the command is still valid.
  - The values are provisional.
- Low pack: below 10500 mV nothing drives and `LOW_PACK` is set.
- Command timeout: 300 ms after the last `V` the motors stop.
- Pan edges: the pan stops at -75 and +75 degrees (`PAN_EDGE_RIGHT`, `PAN_EDGE_LEFT`). Further out
  the camera's ribbon cable is strained; the servo's own travel is wider.
- Pan rate: the pan moves towards its target one degree every 16 ms (62.5 deg/s), so a full sweep takes
  2.9 s. `T` reports where the pan is (signed), not the target. The sketch turns the angle into a
  servo pulse from two calibration constants (`PAN_CENTER_US`, `PAN_US_PER_90` in `rover.ino`).

## Host library

The same source builds as a host library (`make rover-core-lib` gives
`build/librover_core.dylib` or `.so`) with this C ABI:

```c
void*  rc_host_new(void);                       /* an uncalibrated board: the hello says rail_cal=0 */
void*  rc_host_new_calibrated(uint8_t on);      /* on=1: the hello says rail_cal=1 (the twin's rail is exact) */
void   rc_host_free(void* rc);
void   rc_host_rx(void* rc, const uint8_t* data, size_t n);
void   rc_host_tick(void* rc, uint32_t now_ms, uint16_t pack_mv, uint16_t rail_mv, uint8_t rail_trusted,
                    uint16_t range_cm, uint32_t loop_us,
                    int16_t* left_pwm, int16_t* right_pwm, int8_t* pan_deg);
size_t rc_host_tx(void* rc, uint8_t* buf, size_t cap);
```

`rc_host_tick` runs once per loop pass; `loop_us` is the previous pass's duration and the core reports
the maximum since the last `T`. A new instance has the hello line queued. A command takes effect, and
its 300 ms window starts, at the next `rc_host_tick`. The transmit queue holds 160 bytes; a line that
does not fit is dropped whole.

`make host` builds and runs `firmware/host/test_rover_core.cpp` under
ASan and UBSan.
