# The explorer on a twin with a gyro (rover-bot#46, follow-up)

The first record ([2026-12-06-explorer-twin.md](2026-12-06-explorer-twin.md)) reached 27 to 76 % of the reachable floor on the
twin and ended every unattended run on a lost pose. The cause was the twin, not the explorer: the real rover has a gyro
(BNO085, quiet at low motor power) and rooms with things on the walls; the twin had neither. This record adds both to the
twin as options, bounds the explorer with the twin's true pose, makes losing track recoverable, and runs the matrix three ways.
Nothing here touches the real I2C path or makes the real rover move.

## What was added

**The true-pose bound.** `roverslam --sim-sensors FILE --sim-true-pose` replaces the filter's x, y and heading (not its flags)
by the twin's true pose, interpolated to each frame's time, for everything downstream (the mapper, the explorer, the pose on the
bus). It separates faults of the explorer from faults of the pose.

**A gyro for the twin** (`sim/rover_twin.py --sim-sensors PATH`, class `SimSensors`). The twin appends 40-byte records
(boot ns, gyro z, flags, true x, y, yaw in the start frame) at about 100 Hz; roverslam's `rs-sim` thread (`slam_app.hpp`,
`sim_sensors_main`) turns them into report 0x02 samples that go where the real IMU's go (the core and the recorder, so a
recording of a twin run replays with its gyro), and the true pose into a report 0xF0 that only the core reads, and only with
`--sim-true-pose`. Noise figures are from the real recordings (read-only, 2026-12-06; `gyro_stats.py` logic: windows of 1 s
at rest, range under 0.03 rad/s):

| recording | white noise rms | bias across rest windows | sample interval |
|---|---|---|---|
| floor-02 (low power, the clean case) | 0.0026 rad/s | mean +0.0001, sd 0.0003 | median 10.5 ms, sd 2.4 ms, p99 13.5, max 28.5 |
| floor-03 | 0.0037 | -0.0003, sd 0.0003 | sd 5.9 ms, 5 gaps over 50 ms (max 306 ms) |
| floor-05-straight | 0.0016 | -0.0001, sd 0.0002 | 12 gaps over 50 ms (max 6.5 s) |
| floor-04-pivots | 0.0013 | -0.0001, sd 0.0002 | 12 gaps (max 6.5 s) |
| floor-06-wander50 | 0.0035 | -0.0002, sd 0.0003 | 23 gaps (max 6.5 s) |

The twin uses 0.0026 rad/s white noise (floor-02; `--gyro-noise`), quantised to the hub's 1/512 rad/s, a start bias drawn
within +-0.0005 rad/s that wanders by 0.00005 rad/s per square-root second, and sample times of 10 ms with 2.4 ms rms jitter.
Dropouts growing with motor power (the 0.3 to 6.5 s gaps of floor-04 and -06) are a separate option, `--gyro-dropouts RATE`
(per second at full power, each 0.3 to 3 s), **off by default and not used in any run below**.

**The service cannot select it by accident.** `--sim-sensors` and `--sim-true-pose` are command-line only (never read from
`rover.conf`) and `main.cpp` refuses them (exit 2, a message) unless `slam_odom_profile = twin` is set and `--no-imu` is given:
a real IMU and a simulated one never share a run. `sim/tests/test_sim_sensors.py` checks the three refusals, the record
format, the noise and timing against the numbers above, the start-frame pose and the dropout flags, none of it in real time.

**Walls the camera can track.** Frames from the twin and from the recordings were looked at (`~/rover-data/maps/2026-12-06/explore/`
holds only the matrix pictures; the frames were viewed in the session). The real frames (floor-02, floor-06) show carpet, a
dark skirting line where the wall meets the floor, furniture legs and their edges, a paper bag, a binder, cables: edges and
texture everywhere, nothing flat. The twin's walls already have textures, but a close wall fills the frame with either big
brick-colour blocks (the brick wall: a few straight edges, almost nothing to track) or a fine speckle (the plaster wall: easy),
and none has a skirting line or anything standing at its foot. `sim/worlds/parts/walldetail.xml` adds skirting boards
(8 cm, dark) along every wall and posters, boards and a door (checks, stripes, panels, brown) on them, visual only (contype 0).
**To select them: use the worlds `doorway_lived` and `patches_lived`** (`rover_twin.py --world doorway_lived`,
`explore_run.py ... --lived`, `slam_drive` scenarios by their `world` key). The plain worlds keep their walls as they were: the
blank-wall case stays the hard one. The tracker was not changed.

**Losing track is recoverable.** On LOST or VISION_LOST the explorer already stopped and swept once; now, still lost after
that sweep, it sweeps the head again (`lost_resweeps` 2) before giving up, and the time it waits grew (`lost_wait_s` 8 to 16 s
from the first sweep). `max_blind_legs` is now **0**: VISION_LOST that does not clear within 3 s ends the run, and the explorer
does not drive on the wheels alone. `roverslam --explore-blind N` keeps the old behaviour (N legs at the creep) for the twin's
blank-wall case; it is used in the plain matrix below and nowhere else. Unit tests: `lost_test` (the head sweeps again, no
wheels-only legs by default) and `blind_option_test`.

**A fault of the explorer, found by the true-pose bound.** With the true pose, `doorway_south_east` ended at 83 % with
"no leg could be driven": a frontier behind the table's legs was planned as a short leg, the sonar stopped it at 31 cm, the
no-go mark went on the reading, and the planner planned the same frontier again from a few centimetres further back, five
times, until six aborted legs in a row ended the run. The sonar's stop distance (32 cm) is larger than the planner's clearance
(the body's radius plus a margin), so a thin leg or a wall nearer than that is "free" to the planner and "blocked" to the sonar.
Now the second sonar stop in a row (no leg driven to its end in between) gives up the frontier it was for (`range_in_row_`:
the frontier's cells within 0.8 m are marked looked-at). The same pattern ended four of the gyro runs ("no leg could be
driven" at 94 to 97 %). With the fix the truth run reached 99.8 %.

## The matrices

Real-time runs on mira, one start in the doorway or patches world, scored against the world's truth as in the first record
("coverage" = the share of the reachable floor the map knows; "floor" = the same over all the room's floor); limit 420 s of
simulated time; **contacts** = the twin's truth says the body touched a wall or furniture. Three matrices: the true pose with
the gyro and `*_lived` walls (**truth**); the filter's pose with the gyro and `*_lived` walls (**gyro**); the filter's pose with
no gyro, the plain walls and `--explore-blind 4` as before (**plain**). Pictures: `~/rover-data/maps/2026-12-06/explore/`
`fid-{truth,gyro,plain}-NAME.png` (and `fid-fix-*` for the re-runs): the map (white free, black occupied, grey unknown), the
true path in red, the filter's in blue, start green, end blue ring.

Rows marked * were re-run after the explorer fix above (the first value is in the note); the others are from before it, run
with the explorer as it was then except for the lost-handling changes.

| start | truth | gyro | plain (no gyro, blank walls, blind 4) |
|---|---|---|---|
| doorway, east | 99.8 % in 276 s | 98.2 % in 241 s | 81.7 % in 178 s, pose lost |
| doorway, south-east | 99.8 % in 236 s * | 96.2 % in 311 s | 66.8 % in 225 s, pose lost |
| doorway, north-west | 99.4 % in 200 s * | 95.7 % in 212 s | 28.7 % in 126 s, pose lost |
| patches, east | 99.6 % in 318 s | 96.6 % in 362 s | 59.1 % in 146 s, pose lost |
| patches, south-east | 99.7 % in 216 s | 93.9 % in 257 s * | 56.4 % in 162 s, pose lost |
| patches, north-west | 99.8 % in 280 s | 93.7 % in 269 s * | 29.9 % in 91 s, pose lost |
| doorway, east, 8 % mismatch | 99.9 % in 276 s | 94.5 % in 208 s * | 65.9 % in 150 s, pose lost |
| kerb world | 99.8 % in 185 s | 96.4 % in 277 s * | 57.5 % in 132 s, pose lost |

Notes on the starred rows (before the fix): truth doorway south-east 83.0 % in 112 s, "no leg could be driven"; truth doorway
north-west 99.9 % in 245 s with **one contact** (a graze of a table leg, clearance -0.8 mm, at 0.16 m/s, at 36.8 s; not seen again
in the re-run, but the cause is not understood); gyro patches south-east 96.9 % (no leg could be driven), north-west 95.8 %,
mismatch 99.1 %, kerb 83.4 % (no leg could be driven).

- **Contacts:** none in 24 runs except the one above. Every run ended on its own: "explored: no frontier left", or "no
  reachable frontier left (1 to 3 frontiers)" for the gyro runs that ended at 94 to 96 %, or the plain runs' lost pose. The
  times are simulated seconds; 90 % was reached after 40 to 100 s (truth) and 40 to 140 s (gyro) in the runs before the fix
  (the `reach_times` in each `result.json`).
- **What the true pose says:** the explorer itself explores a room: 99.4 to 99.9 % in all eight starts and worlds, after the fix.
  What is left of the gap between truth and gyro (94 to 98 %) is the pose: the filter's path in the gyro runs is still not the
  true path (the blue and red lines in the pictures part by tens of centimetres after a few legs), and 10 to 25 % of the cells the
  map calls free are not free in the world (`false_free` in each `result.json`; truth 9 to 20 % because the sonar's wide beam
  marks free floor past thin things).
- **What the gyro does:** every plain run ended on a lost pose after 91 to 225 s; none of the gyro runs did. The doorway
  start with the most trouble (north-west, facing the blank west wall) went from 28.7 % to 95.7 %.
- **The 8 % mismatch** and the kerb are no longer a special case: 94.5 % and 96.4 % with the gyro. In these runs the explorer
  routed round the kerb (3 cm, below the sonar) and raised no STUCK (0 in the matrix); the STUCK, back-off and no-retry path
  is the one of the first record (`kerb_test`, 2 STUCK episodes and 2 no-go marks; the twin's first-record kerb run) and
  was not exercised again here.
- **Not re-run for this record:** the interrupt runs (a second agent taking control, a person's TAKE, Stop). The control
  code did not change; the explorer's phases did, so the first record's numbers stand for the code at that time.

## The filter and the sonar map with the gyro

Recordings of `tour_a` and `tour_b` (`sim/slam_drive.py ... --sensors`, whole runs, 61 and 46 s) replayed through the
filter with and without the gyro; `slam_score.py` for the pose, `test_mapper_twin` over the same recordings for the map (the
committed gate clips are unchanged, so these are not those clips' numbers):

| | pose, end error (of the path) | heading error at the end (of the turn) | readings used / total | axis recall 10 cm | false occupied |
|---|---|---|---|---|---|
| tour_a, no gyro | 668 mm (15.5 %) | -17.3 deg (6.4 %) | 417 / 1246 | 34.8 % | 7.7 % |
| tour_a, gyro | 256 mm (5.8 %) | 8.9 deg (3.3 %) | 1231 / 1233 | 56.4 % | 10.3 % |
| tour_b, no gyro | 959 mm (37.1 %) | -7.0 deg (4.0 %) | 486 / 928 | 36.8 % | 26.5 % |
| tour_b, gyro | 42 mm (3.1 %) | -1.7 deg (1.0 %) | 942 / 943 | 68.4 % | 20.0 % |

(The true-pose rows of those maps: tour_a 91.1 % (no-gyro recording) and 89.1 % (gyro recording), tour_b 68.4 % both: the
mapper itself is unchanged.) With the gyro the filter's uncertainty stays small, so the mapper keeps 99.9 % of the readings
instead of 33 to 52 %; the end error falls by a factor of 2.6 to 23, axis recall rises 20 to 32 points, false occupied rises
by 2.6 points in tour_a and falls by 6.5 in tour_b. The gate's bounds were not changed (`test_odometry_twin`,
`test_mapper_twin`'s committed clips have no gyro and the gate runs them as before).

## The 0.05 s stop: the firmware or the log's rate?

Both, in that order. A person's TAKE (preempting a lease) and Stop make roverd call `send_stop()` at once (`roverd.cpp`
`on_request`); the firmware's `S` command sets both wheel commands to 0 in the command handler, and the next 1 ms tick applies
PWM 0 (`rover_core.cpp`: `have_cmd_ = false; cmd_l_ = cmd_r_ = 0`), with no ramp. So the command is zeroed within a few
milliseconds of the message. The 0.04 to 0.05 s of the first record is the time until the body is at rest in the truth log,
which is written at the frame rate (about 15 Hz, 67 ms): the wheels' own coasting and the log's resolution, not a delay in the
control path. A finer log was not run.

## Stations

The explorer's end-of-leg sweep (head across +-70 degrees at rest) is the sweep `station.hpp` recognises: no second sweep
is made. In a gyro kerb run the explorer counted 26 stations and the station keeper found 19 plus 7 repeats of earlier ones
(`station_repeats = 7`, `station_stops_without_sweep = 0`). So nothing in the explorer duplicates the keeper's work; the
explorer's `--no-save` is passed by `sim/explore_run.py` so the twin runs save no map.

## Cost on mira

Planning is unchanged: 0.7 to 1.3 ms a plan on this machine for a room, off the camera path. The simulated-sensor thread
reads a file at 100 records a second and pushes into the same rings as the real IMU reader; with the options off it is not
started. With `--sim-true-pose` the core adds an interpolation per frame (a scan of at most 256 samples, under 2 us). Nothing
here runs on the Pi.

## What the first real-floor run now needs

- A person there, a hand on the power switch (unchanged).
- The IMU wiring fix, rover-bot#43: the explorer's heading is only as good as the gyro; the twin's gyro here is the
  floor-02 figure, a low-power best case. At motor power the real hub dropped out for up to 6.5 s (floor-04, -06);
  `--gyro-dropouts` exists to try that on the twin, and it has not been run with the explorer.
- The stall floor checked on the carpet (unchanged), and the pan limits.
- `--explore-box` set to the room. `--explore-blind` left at 0.
- Not needed any more: nothing new on the Pi. Nothing in the service sets `--sim-sensors`.

## Where it is still short, and why

- 94 to 98 % with the gyro, not 99: the filter pose still drifts in the explorer's runs far more than in the tours (the
  pictures show the filter's path well off the true one after pivots and lost stretches; the cause was not run down: the
  explorer pivots and stops more than the tours, and the filter flags LOST in some stretches), so the map is a little
  misplaced where legs overlap.
- The twin's camera on the plain brick wall loses track close up; the `*_lived` walls are an assumption of what a real room
  looks like (skirting, posters), checked against two recordings' frames only by eye.
- The matrix is one run per cell, in real time on a shared machine; a run's coverage varies by a few points between runs
  (gyro patches south-east: 96.9 % before the fix, 93.9 % after; the re-runs are single runs too).

## Unsure

- Whether the single table-leg graze of the truth run was the sonar's fan missing a 4 cm leg at 0.16 m/s; it did not recur.
- The 0.8 m radius that marks frontier cells as looked at (also used now to give up a frontier after two sonar stops).
- Whether the twin's gyro noise at motor power is as quiet as floor-02's. It is the best case in the recordings.
