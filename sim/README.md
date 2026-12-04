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
  `(1 - M)` of the left's (default 0; the real rover curves right, rover-bot#29); pan servo joint,
  90 degrees = straight ahead, above 90 = left.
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
  640x480 JPEG, about 15 fps, MJPEG on `http://127.0.0.1:<port>/mast.mjpg` and `/overview.mjpg`, each part
  with `X-Timestamp-Ns` (capture time, UTC ns). A camera renders only while a client is connected.
  Rendering and physics share one thread; JPEG encoding runs on another.

## Run

    make sim                       # interactive; prints READY pty=... http=...
    make sim-test                  # tests (use ROVER_CORE_LIB=path to pick another library)

    rover_twin.py [--pty-link PATH] [--http-port N] [--pack-mv 11800] [--no-render]
                  [--start X Y YAW_DEG] [--dump-pose-file PATH] [--pose-period S] [--lib PATH] [--model XML]
                  [--beam-half-angle DEG] [--beam-axis-offset DEG] [--wheel-mismatch M]

`--dump-pose-file` rewrites a JSON file (pose, pan, range, the applied PWM, wheel speeds) every 0.1 s
of sim time, or every `--pose-period`.
The tests use the firmware library if it is built, else a test double in `tests/stub/`.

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

## Nominal numbers (not measured)

Wheel radius 0.033 m, track 0.18 m, body radius 0.10 m, mass 1.2 kg, motor 3.5 rad/s per volt and
0.025 N m per volt stall, mast camera 0.08 m ahead of the centre at 0.28 m, range sensor on the pan head, 0.135 m ahead
of the centre at 0.28 m, room 5 m x 5 m.

With these, a forward command at 0.4 / 0.6 / 0.8 / 1.0 of PWM_MAX drives the twin at about 0.11 / 0.21 /
0.31 / 0.40 m/s, and it travels about 0.04 / 0.08 / 0.12 / 0.17 m after the command stream ends (the
firmware's 300 ms timeout included); `tests/test_twin.py::test_slows_and_creeps_into_the_wall_allows_reverse`
prints both per level. The real rover, one floor run: about 0.21 m/s at level 0.6 and about 0.07 m of
travel after the command ended.

With the right wheel 8 % weaker (`--wheel-mismatch 0.08`, the test's value, not measured), a straight
command at PWM 100 drifts about 31 degrees right over 2 m of path; with matched wheels it holds its
heading (`tests/test_twin.py::test_wheel_mismatch_curves_right`).

The range beam's half-angle (30 degrees) and its axis (8 degrees left of the pan) are measured, 2026-12-04, for
one target and one range (see Range); they are not nominal.
