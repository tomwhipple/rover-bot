# The rover explores a room by itself, on the twin (2026-12-06, rover-bot#46, first slice)

`roverslam --explore` takes control of the robot as an agent, plans over the sonar map, drives legs on the odometry
filter's pose, stops and sweeps, and ends with HOME and RELEASE. This slice is **twin only**: nothing in it runs unless
asked, and the real rover has not been driven by it. Doorways and other rooms, the console's start and stop controls,
and saving are not in it.

**Status in one line:** the control client, the planner and the safety rules work and are tested (a brute-force
reference, scripted control, a kinematic stand-in, and the twin for hand-over and Stop). The explorer does **not** yet
reach a useful coverage on the twin: 27 to 76 % of the reachable floor in 11 runs, and every run that was left to
itself ended when the camera lost track (the twin's filter pose has no gyro). Numbers below, failures included.

## What was added

| Part | File | What it is |
|---|---|---|
| Control messages | `pi/slam/explore_wire.hpp` | ControlRequest, Intent, Home, Stop written by hand (`pb_encode.hpp`); ControlState, Event, State's flags read. Byte-checked against robo-control's Python classes (`pi/slam/test_explore_wire.cpp --emit`, `sim/tests/test_explore_wire.py`). |
| Planner | `pi/slam/grid_planner.hpp` | Dijkstra over the grid, no allocation after construction; frontier cells from `frontier.hpp` (which gained a `skip` of looked-at wedges). Brute-force reference on random grids: `pi/slam/test_planner_accept.cpp` (4000 random cases, 56 743 checks, 0 failures; the reference relaxes every cell to convergence, scans every occupied cell for distances, and floods frontiers with a `std::set`). |
| Explorer | `pi/slam/explorer.hpp` | The state machine: control, stations, planning, pivots, driving, every safety rule. Plain logic, no clock, no bus. `pi/slam/test_explorer.cpp`. |
| Service | `pi/slam/explore_service.hpp` | Runs the explorer on the existing `rs-map` thread (it reads the grid lock-free there); inputs and outputs are SPSC rings. `bus_source.hpp` publishes `control/request`, `cmd/intent`, `cmd/home` only when exploring. |
| Harness | `sim/explore_run.py`, `sim/explore_matrix.sh`, `make explore-twin` | One run on the twin, scored against the truth log and the world's shapes. Opt-in, by hand. |
| Gate tests | `sim/tests/test_explore_twin.py` | Hand-over and Stop on the twin (about a minute each, limits in simulated seconds). |

Changes to shared files are small: `slam_app.hpp` (an optional third ring and `explore_->step()` after the map step),
`bus_source.hpp`, `main.cpp` (options), `mk/*.mk`.

### Off by default, how it is asked for

`roverslam` does not explore unless started with `--explore`; `rover.conf` cannot enable it, and it needs the bus and the
map (exit 2 otherwise). The schema has no start/stop request message, so there is no bus request yet.
Options: `--explore-box X0,Y0,X1,Y1` (map frame, metres from where it started; each side 2 to 10 m; default is 6 m
square around the start), `--explore-time S` (600), `--explore-path M` (40), `--explore-speed` (0.15 m/s, 0.03 to 0.4),
`--explore-leg M` (1.0), `--explore-first-leg DEG,M` (twin tests: the first leg is this one, in the map's frame, not the planner's choice; it is driven by the same code, rover-bot#44), `--explore-exit` (leave when the run ends), `--explore-trace FILE` (a csv at 10 Hz).

**What console support needs:** a `robo_v1.proto` request (start with the box and limits, stop), roverslam answering it
and publishing the explorer's state (phase, legs, reason it ended), and a button in the console that sends the request
only while the person is holding nothing. Taking control, giving it up and a Stop already work with the console's
existing controls (below).

## Control: taken, held, lost

- It is taken **only when free**: a holder (any) or a latched Stop before the TAKE ends the run before it starts; it is
  never taken from anyone. One ACTION_TAKE; not granted within 3 s ends the run (it never asks twice).
- An Intent every 50 ms while it holds control (the lease lapses after 3 s; the firmware drops a command after 300 ms).
- Lost: a ControlState whose holder is not it, a latched Stop (in ControlState or as an Event) ends the run on the next
  tick: **no Intent is sent after the change was seen, no RELEASE, no HOME** (the robot is not its to release), and it
  never retakes. It does not fight for control.
- A run that ends by itself zeroes motion with the head centred for 0.3 s, sends HOME (waits up to 4 s for HOMED), then RELEASE.
- A person's TAKE preempts an agent (an agent cannot take from an agent: an `agent_asks` run shows roverd refusing it and the
  explorer carrying on).

Measured on the twin (`doorway`, start east, the second controller fires while the body is driving, truth log):

| Second controller | Explorer's Intents after it | Body at rest (PWM zero in the truth log) after | Explorer's requests after |
|---|---|---|---|
| a human TAKE | none | 0.05 s (sim) | none |
| Stop | none | 0.04 s (sim) | none |
| an agent TAKE | carried on (604 more) | not stopped (refused by roverd) | RELEASE at the end only |

The gate test holds this to 1.5 s (body) and 0.6 s (last Intent). The 0.05 s is the firmware's immediate zero on a take or
Stop; the explorer's own contribution is that it does not undo it.

## The rules and their numbers

All are fields of `ExploreConfig` / `PlanParams` (`pi/slam/explorer.hpp`, `grid_planner.hpp`), on top of the firmware's
own limits (PWM clamp 150, slow zone from 80 cm down to creep 60 at 10 cm, command timeout 300 ms, pan edges 75 deg).

**Planning.** Occupied: log-odds at or above 8, or inside a no-go capsule. Driven cells: free (at or below -8), more than
body radius 0.10 + margin 0.08 m from every occupied cell, and no unknown cell within 0.10 m (the body's footprint);
outside the box is unknown; unknown cells are never driven through. A cell within a further 0.10 m of an occupied cell costs
12 more. The floor within 0.15 m of the rover counts as free (it is standing on it); a start inside the cleared distance may
leave by cells farther from the wall each step. Steps: 8 neighbours, 10 and 14, no diagonal between occupied corners.
A frontier is looked at from a reachable cell within 0.60 m of it (cost + 14 per cell of distance). Legs: at most
1.0 m, the furthest path cell reachable in a straight line over driven cells. Frontier cells of at least 4; a station's sweep
(radius 0.8 m, within 70 + 15 deg of the heading) takes the frontier cells in it out for the rest of the run.

**Driving.**
- Cruise 0.15 m/s; creep 0.06 m/s. Speed is asked as a speed and made a command through the filter's gains, deadband and the
  pack voltage, held to 60 to 110 PWM per wheel (60 is the firmware's creep and above the carpet's stall), mixed back as roverd mixes it.
- Pivots at level 0.45 for turns over 20 deg, else the learned floor (0.40 at the start); a pivot that turns under 3 deg in 0.8 s
  raises the floor by 0.05, per direction (the real rover pivots right twice as fast as left), up to the cap 0.55 (the camera loses track above about that);
  stalled 3 s at the cap abandons the leg. Heading tolerance 6 deg, 5 tries.
- Heading hold: turn rate 1.5 x error, at most 0.5 rad/s, aimed at the leg's heading minus 1.0 rad per metre of cross-track
  error (at most 0.26 rad); an error over 30 deg stops the leg and pivots again. The head stays centred (within 12 deg) while driving.
- A station is the stop (0.6 s settle), a head sweep of +-70 deg at 55 deg/s, and 0.5 s for the mapper; a leg that ends far from
  the frontier's bearing (over 25 deg) is turned to face it first.

**Safety.**

| Rule | Number |
|---|---|
| Sonar stop (head within 12 deg of centre, two Intents in a row) | under 32 cm: stop, back off 1.2 s at 0.40, mark a 0.3 m no-go across it, sweep, plan again |
| Slow | under 55 cm ahead: creep |
| Unknown floor ahead | any cell 0.15 to 0.45 m ahead on the line not known free: creep |
| Last stretch of a leg, and SLIP | creep for the last 0.25 m; creep while SLIP is set |
| STUCK | stop, back off 1.2 s at 0.40, mark a no-go capsule 0.14 m ahead, 0.5 m each side, radius 0.05, for the rest of the run, sweep, plan; over 8 STUCKs ends the run |
| Map changed under the leg | every 0.2 s, the body's width up to 1.2 m ahead; an occupied cell or no-go in it abandons the leg |
| LOST or VISION_LOST | stop and sweep; with a wall under 80 cm ahead back off 1.2 s first (at most twice); still lost after the sweep: the head sweeps again, twice (2026-12-06 fidelity record); LOST not cleared 16 s after the first sweep ends the run; VISION_LOST alone not cleared 3 s after ends the run (until 2026-12-06 fidelity: it went on at the creep for 4 legs; now `--explore-blind N`, default 0) |
| Pose or State | no pose for 0.4 s or no State for 0.5 s zeroes motion; 5 s of either ends the run |
| Limits | 600 s of run time and 40 m of path (options); the box: nothing outside it is planned |
| Aborted legs | 6 in a row end the run |
| No progress | a leg that has gone under 5 cm in 4 s is abandoned |
| Control | above |

## Tests

- Host (in `make pi-test`, ASan/UBSan, `-Wconversion -Werror`): `test_explore_wire`, `test_planner_accept`, `test_explorer`. The
  explorer's test drives it against a kinematic rover with the 8 % wheel mismatch, a curve to the right, a static-friction stall floor
  on pivots, a kerb, a bookcase the sonar sees and the map does not, a LOST flag, stale pose and State. Results: a room is explored
  completely and never touched in three setups (133, 106 and 170 simulated seconds); a 1.0 m leg with the 8 % mismatch and the curve
  stays within 0.12 m of its line (bound 0.15) and ends 0.12 m from its end; the kerb gives 2 STUCKs, 2 no-go marks and the body
  never crosses the kerb line (it goes round its end); the pole is stopped by the sonar (closest 0.064 m); the pivot floor rises
  and never passes 0.55. Everything is in simulated time.
- Twin, in the gate (`sim/tests/test_explore_twin.py`, about two minutes): hand-over and Stop above.
- Twin, by hand (`make explore-twin`, `sim/explore_matrix.sh`; the numbers below).

## Exploration runs on the twin

Real time, rendered on the CPU, `roverslam --explore --explore-box <room A in the start frame>`. Starts: **east** (-2.5, 0, 0 deg,
facing the partition), **south-east** (-1.0, -1.2, 90 deg), **north-west** (-0.9, 0.9, 180 deg), in the `doorway` and `patches`
worlds; room A is x -3 to -0.05, y -2 to 2 (the partition at x = 0 is not driven through). Coverage = the share of the cells the
body's centre can be in (0.10 m from every shape, connected to the start; 1 311 to 1 380 cells) that the map holds as free
(log-odds at or below -8); "floor" is the share of all room floor. Contacts: the true body closer than 5 mm to a wall (truth log at
15 Hz). Pictures: `~/rover-data/maps/2026-12-06/explore/<run>.png` (map, walls in magenta, true path red, filter path blue,
start green, end blue ring), with `<run>.json`.

| Run | Ended | Sim time | Coverage | Floor | False free | Contacts | Path (true) | Legs done/started | Stations | Time to 50 % |
|---|---|---|---|---|---|---|---|---|---|---|
| doorway, east | pose lost | 130 s | 65.8 % | 60.3 % | 0.6 % | 0 | 3.8 m | 4/10 | 13 | 10 s |
| doorway, south-east | pose lost | 101 s | 51.5 % | 47.5 % | 3.1 % | 0 | 2.9 m | 2/6 | 10 | 10 s |
| doorway, north-west | pose lost | 110 s | 27.5 % | 25.0 % | 0.0 % | 0 | 2.9 m | 0/6 | 12 | never |
| patches, east | pose lost | 105 s | 56.0 % | 50.3 % | 2.2 % | 0 | 3.6 m | 3/7 | 10 | 30 s |
| patches, south-east | pose lost | 158 s | 56.7 % | 52.2 % | 5.6 % | 0 | 6.1 m | 5/12 | 14 | 10 s |
| patches, north-west | pose lost | 129 s | 29.2 % | 26.9 % | 0.2 % | 0 | 3.5 m | 1/9 | 13 | never |
| doorway, east, 8 % wheel mismatch | pose lost | 97 s | 75.8 % | 68.9 % | 0.4 % | 0 | 3.3 m | 4/6 | 9 | 10 s |
| kerb, east | pose lost | 416 s | 70.6 % | 66.4 % | 11.1 % | 0 | 13.1 m | 3/8 | 11 | 20 s |

(the first sweep alone gives about 50 % where the start looks into the room; coverage then stalls: the series are in the json files.)

**The stated target was not met.** Neither a coverage target nor a time was reached in any run; what is stated: no contact in any
of the 8 runs (smallest body-to-wall clearance 0.092 m, in the north-west start); coverage 27 to 76 %.

What limits it, from the traces and the pictures (I looked at the doorway east, kerb and north-west ones, and read the logs and traces of all of them):
1. **The camera loses track on the twin**, near blank walls (VISION_LOST, then LOST), and every run that was left alone ended on
   it; the explorer's responses (back off from a wall, then go on at the creep on the wheels) were added during this work and help
   only a little. The north-west starts face a wall within 0.5 m and lose track at once.
2. **The filter's heading drifts** with no gyro: after three or four legs the filter path (blue) and the true path (red) are 20 to
   40 deg apart (see `kerb.png`), the map smears, and the explorer's legs are planned on a wrong pose. The planner and the hold
   work against the pose they are given (the unit tests use a true pose and hold 0.12 m on a 1 m leg with the 8 % mismatch); on
   the twin the filter pose is what limits coverage. **No run used the twin's true pose**, so I cannot say what coverage the explorer
   would reach with a good pose; there is no mechanism for feeding it the truth yet and it would be a test-only path.
3. The sonar sees walls at a grazing angle badly (the south wall of room A is mostly missing from the map), so frontier cells along
   it stay "free next to unknown" and are dropped only when a sweep has looked at them. "False free" (free cells that are outside the
   room or inside a shape) is 0 to 6 %, 11 % in the kerb run: the drifted pose smears the map.
4. The kerb run: STUCK was raised twice, it backed off and marked the cells, and the run went on, taking 2 STUCKs in 416 s with the body not crossing the kerb in the picture (the filter
   path, blue, does cross it: the drift). The 8 % mismatch run did as well as any (it reached 75.8 %, the best): the explorer holds its legs by the pose, and
   the mismatch is in the filter's gains. The twin runs did not measure leg-holding by the truth (only the unit test does).

## Cost on mira

Planning is on the map thread, off the camera's frame path, with no allocation after start-up (test_planner_accept counts them) and no lock shared with it. One plan over the room's box (120 x 120 cells) takes 0.3 to 0.8 ms in the runs (the `plans` line of the `explore:` summary);
over 200 x 200 cells (10 m) 2.4 ms mean, 3.6 ms worst on mira's x86 with the machine busy (`/tmp` bench, not kept); the Cortex-A72 is
perhaps 3 to 5 times slower: 10 to 20 ms for the largest box, every 5 to 20 s. The explorer's `tick` is called each 5 ms by the map thread
and does not touch the camera path. Memory: the planner holds about 20 bytes per cell of the largest box, plus the finder's one (200 x 200: about 1 MB).

## What the first real-floor run needs

- A person there, with the power switch in reach and the room cleared (the sonar sees only straight ahead and the kerb is below it).
- The IMU wiring fix, rover-bot#43: the twin's weakness (no gyro) is the real rover's today until it is done; exploring on a pose that
  drifts 20 deg is not safe.
- The stall floor checked on the carpet: `min_pwm` 60 and the pivot levels 0.40 to 0.55 are from robo-control#110's numbers
  (stall at 0.35, useful from 0.5, the camera loses track above 0.55); run a pivot and a straight leg at each level first.
- The real pan limits and rate (75 deg, 62.5 deg/s) checked with the sweep, and `--explore-box` set to the room (the rover does not
  know where the walls are).
- Start it by hand on the Pi (`roverslam --explore ...`) with the service stopped (only one roverslam may use the IMU), watching the console;
  taking control from the console or pressing Stop ends it (measured above only on the twin).

## What I was unsure of

- Whether the stop times (0.04 to 0.05 s) are the firmware's zero on a take or Stop, as I believe, or only the truth log's rate; the
  gate test allows 1.5 s.
- The look radius (0.8 m) and the wedge that drops frontier cells: too small and it revisits unresolvable cells, too large and it
  leaves floor unseen; set by a few runs.
- Whether continuing on the wheels after VISION_LOST (4 legs at the creep) is acceptable on the real rover; it is conservative in speed but
  not in position. It is a number to change (`max_blind_legs`). (Answered in 2026-12-06-explorer-twin-fidelity.md: the default is now 0.)
