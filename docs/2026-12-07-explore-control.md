# 2026-12-07: the console starts and stops exploring (rover-bot#46, robo-control#98)

Before this, `roverslam` explored only when started with `--explore` (as a service: an edit to the unit file). Now the explore
service is always in `roverslam`, idle, and the console's Map tab starts and stops it over the bus. The contract (messages, control
rules, new map and save) is robo-control's [interfaces.md section 10](https://github.com/tomwhipple/robo-control/blob/main/docs/interfaces.md);
robo-control's own record is its `docs/2026-12-07-explore-control.md`. This records the rover's side.

## Landing order and how rover-bot picks up the schema

1. **robo-control's pull request first** (tomwhipple/robo-control#113, "Part of #98"): the schema (`MapCommand`, `MapStatus`), keys, the
   console, the fake publisher.
2. This pull request (Part of #46).

rover-bot has no copy of the schema. It builds against a robo-control checkout, `ROBO_CONTROL_DIR` (default `../robo-control`):
`pi/slam/CMakeLists.txt` links robo-control's `core/` (the bus session; the topics are plain strings in `bus_source.hpp`, so the
build does not need the new core), `make` generates `robo_v1_pb2.py` from `$(ROBO_CONTROL_DIR)/schemas/robo_v1.proto` and puts
`$(ROBO_CONTROL_DIR)` on PYTHONPATH for the sim tests (so `robo.mapcontrol`, `robo.console.mapmodel` and the generated classes come from
there). The hand-written C++ codec (`pi/slam/map_command_wire.hpp`) is held to those classes by `sim/tests/test_map_command_wire.py`.

Against a robo-control **without** the new messages (today's main): everything builds and runs; the roverslam host tests pass; the two new
Python tests, `test_map_command_wire.py` and `test_console_explore.py`, **skip, saying why** (`MapStatus` absent). So this branch's gate
passes either way, and the new tests only run once robo-control's PR has landed. Developed and gated here with `ROBO_CONTROL_DIR` set to
the robo-control branch's worktree.

## What was built

- `pi/slam/map_command_wire.hpp`: the codec, by hand like `explore_wire.hpp` (no protobuf library, no allocation): reads `MapCommand`,
  writes `MapStatus`. `test_map_command_wire.cpp` (limits, truncation, long names) and `sim/tests/test_map_command_wire.py` (bytes
  against the library's, both directions).
- `pi/slam/explore_service.hpp`, rewritten as the always-present service: caches the newest State, ControlState and pose; on a
  `MapCommand` answers, and on a start makes a fresh `Explorer` for the run (`explorer.hpp` gained one accessor, `frontiers()`;
  nothing else of it changed); ticks the run that is on; encodes the `MapStatus` into the same ring as the control messages
  (`ExploreOut`, kind `kOutStatus`). `test_explore_service.cpp` drives it with scripted messages and simulated time.
- `bus_source.hpp`: a subscriber on `map/command` and a publisher on `map/status`, only when the explore service exists (bus and map on).
  The command goes to the explore service's ring alone: not the recorder, not the core, never the camera's path.
- `station_keeper.hpp` / `map_service.hpp` / `slam_app.hpp`: `StationHandler::on_save`, `MapWorker::save_now`, `Keeper::on_save`;
  `Slam::Actions` (the service's `MapActions`) on rs-map's thread.
- `main.cpp`: the service exists when the map is on; `--explore` sets "start at once"; the `.start-new` marker; exit code 75.
- `sim/console_run.py` and `sim/tests/test_console_explore.py`: the twin tests below; `make explore-console` (opt-in, long).

## How a start is granted or refused

The run's `Explorer` is the same one as before: it asks for control **as an agent**, once, only when free, and never takes it from a holder.
A start request is first checked against what the bus said last, and refused (the answer and the status say why; no Take is sent) when:

| refusal | when |
|---|---|
| `REFUSAL_BAD_LIMITS` | a box under 0.5 m, over 40 m or not holding the robot; time limit over 3600 s; speed cap outside 0.03 to 0.5 m/s |
| `REFUSAL_ROBOT_UNFIT` | no ControlState yet, no fresh State (0.5 s), no link, low pack, not IDLE/MOVING, no fresh pose (0.4 s) |
| `REFUSAL_STOP_LATCHED` | `ControlState.stopped` (checked before the holder: the controller that was driving keeps its lease for a few seconds) |
| `REFUSAL_CONTROL_HELD` | someone else holds control (a person, or any other controller), named in the text. The explorer's own lease from the run that just ended is waited out instead (2026-12-22) |
| `REFUSAL_POSE_LOST` | the pose has the LOST flag |
| `REFUSAL_MAP_UNVERIFIED` | the map was continued (`--continue-map`) and nothing has confirmed where the rover is (see "unsure" below) |
| `REFUSAL_ALREADY_EXPLORING` | a run is on (the run goes on; only the answer says no) |
| `REFUSAL_BUSY` | roverslam is shutting down or restarting for a new map |

A refusal that comes from the Explorer itself after the check (control taken by someone between the check and the Take, or not granted
within 3 s) ends the run as `END_REFUSED` with `REFUSAL_CONTROL_HELD` or `REFUSAL_CONTROL_NOT_GRANTED`. `--explore` on the command line skips the
request-time checks (the Explorer waits for what it needs, `ready_wait_s`, as it always did) and the unverified rule.

A person's TAKE, a latched Stop or control going to another holder ends the run at once (`END_STOPPED_BY_PERSON`): no Intent after the
message was seen, no RELEASE, no HOME (the robot is not ours to release), nothing is retaken, and the ended run is never taken up again:
only a new `MapCommand` begins another. A stop request ends it with zero, HOME and RELEASE (`END_STOPPED_BY_REQUEST`).

## Measured: the stops on the twin

`sim/tests/test_console_explore.py` (about 40 s real time). Twin seconds from the request to the first truth-log row with both wheels at 0
(the log has a row for each camera frame, 15 a second, so the resolution is about 0.07 s), each with the body driving in the 0.3 s before:

| request | measured (two full runs) | held to |
|---|---|---|
| console's stop request (MapCommand STOP_EXPLORING) | 0.04, 0.07 s | 1.5 s |
| a person's TAKE while it drives | 0.07, 0.07 s | 1.5 s |
| the console's ordinary Stop (cmd/stop) | 0.05, 0.05 s | 1.5 s |

After a person's TAKE: no TAKE from the explorer in the 6 s after the person let go, no Intent more than 0.6 s after the TAKE, the status
stays ENDED. After a Stop the next start is refused `REFUSAL_STOP_LATCHED` until a person takes control. A start while a person holds
control: refused `REFUSAL_CONTROL_HELD` with "control is held by person", the status ENDED/REFUSED, and no ControlRequest from the explorer.

## Measured: a lived world from a console-side start

`make explore-console` (doorway_lived, start east, the room's box sent from the console): status IDLE, then EXPLORING at 0.4 s, then
the cycle PLANNING, TURNING, DRIVING, (BACKING_OFF), SWEEPING for 12 legs and 15 stations, frontiers left 5, 6, 7, 6, 5, 4, 6, 5, 5, 4,
and ENDED at 169 twin seconds, `END_POSE_LOST` ("the pose is lost", 4 frontiers left), roverslam still up and idle afterwards. The map
covered 87 % of the reachable floor with 2.6 % of its free cells false (the old gyro-less filter's usual end: the same reason as
the `explore-twin` runs without the twin's gyro, docs/2026-12-06-explorer-twin-fidelity.md; the explorer's own drive is another
builder's work). So the **console path works to the end of a run**; whether the run ends "done" is the explorer's, not this change's.
The full sequence with the twin's seconds is in the run's `result.json` (`build/explore-console/<stamp>/console_doorway_lived/`).

## Saved maps and a new map

- **Save:** `MapWorker::save_now` on rs-map's thread between two passes: `Keeper::on_save` commits a revision as the mapper stands (flag
  not clean), then writes the name to `<maps dir>/<map id>/name` (atomic) so that no revision's format changes. The status then has
  `map_name` and `saved_revision` (the map's tile revision, the one `MapTiles.revision` carries, at the newest save, a station's or
  a request's). Names: 1 to 64 characters, no control characters.
- **New map:** done by restart, not live. Swapping the mapper, keeper, station detector, correction graph and the three publishers under
  the running threads was too invasive for tonight. The request writes `<maps dir>/.start-new`, roverslam ends as for a signal (the
  map is saved clean) with **exit code 75**, and the next start reads and removes the marker and begins a new map whatever
  `--continue-map` or `slam_map_start` say. `roverslam.service` has `Restart=on-failure`, so a nonzero exit restarts it. Without a
  supervisor roverslam just ends; the answer says so. Refused while a run is on (`REFUSAL_BUSY`) and without a maps directory
  (`REFUSAL_NO_MAP_STORE`).

## The camera's path and allocation

The camera's per-frame path is untouched: the command goes to the explore ring from the bus callback, the service runs on rs-map
(where the explorer already ran). The drive tick allocates nothing: the run's `Explorer` and planner arrays are made at the start
(once a run), the status is encoded into fixed buffers (`std::string` is used only on the save and new-map paths).

## With the breakaway controller and the layers (#95)

Each run makes a fresh `Explorer`, so the service hands it what #95 gave a single, long-lived one: the layers (`set_layers`, read by the
planner), the stuck-mark sink (a STUCK or blocked leg marks the mapper's stuck layer) and the breakaway floors. The floors live in the
service (`floors()`): they start from the map's (or the last saved ones, `ExploreParts::floors`), are copied out of the running Explorer
at every tick, and so outlive it: a second run from the console starts from what the first learned, and the keeper saves them with the
map after a run has ended. A console-started run drives through the breakaway controller exactly as `--explore` does (the same code).
A stop request, a person's TAKE or a Stop ends the run as before; the Explorer's own command goes to zero (which resets the controller's
level) and the next run's controller is new. A leg ended by `blocked()` is not a run end: it is a stuck (the phase `backoff`, so the
status's activity is "backing off"), and only when stucks pass the limit does the run end with "stuck too often", which the status
reports as `END_BLOCKED` as before.

## Not proved

The real console window, the real rover, a run that ends "done" with the console's start in a lived world (the twin without a gyro
ends on `POSE_LOST` first), and the restart under systemd (only the exit code and the marker are tested: the next start's reading of
the marker is checked by reading the code, and by the host test of the service, not by a second start).

## Unsure

- **MAP_UNVERIFIED:** the design says a continued map is only "taken to be" right; I refuse a start from the console on it until a new
  map is made (new map restarts into a fresh one). `--explore` on the command line is not refused. If the owner wants console starts on a
  continued map, the rule to relax is `ExploreParts::map_unverified` (main.cpp).
- `saved_revision` is the tile revision saved, not the save count (`seq`); a console can only compare it with `MapTiles.revision`.
- Conflicts: none with the other builders so far (`explorer.hpp` has one added accessor; rebased onto origin/main with nothing to resolve).
