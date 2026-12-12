# 2026-12-12: Go home follows the path the rover drove (rover-bot#149)

Trigger: three real Go home runs (2026-12-11 twice, 2026-12-12 09:57) failed from a corner 3.3 m from the marker where the floor model does not describe the carpet. Go home chose staging places on a ring round the marker and planned legs over the map's free cells; every leg was stopped 0 to 0.06 m in by "no floor in the picture", and the run ended "no known way home". The rover had driven into that corner minutes before, over that floor. The owner's question: "shouldn't stage points be on the prior path somewhere?"

## What it does (`slam_home_retrace`, default 1; 0 gives the earlier behaviour)

1. **The way home is the trail, backwards** (`pi/slam/retrace.hpp`, planned once per run or per fallback, fixed arrays). The trail is the mapper's driven path (`trail.hpp`, kept poses 5 cm / 5 degrees apart, in memory only: it is gone after a new map or a restart of roverslam). A graph over its points: consecutive points are joined (not across a segment start), and any two points within the corridor (`slam_home_retrace_corridor_mm`, 10 cm, about the body's half width) are joined, which skips loops and bridges a jump whose two sides lie within the corridor in the current frame. Dijkstra from the rover's nearest trail point (within `slam_home_retrace_join_mm`, 0.6 m, else the ring planner) to the staging point. The path is cut into legs of at most 1 m, cutting corners only where the chord stays inside the corridor. Hand-driven stretches count the same.
2. **The staging pose is on the driven path**: the trail point nearest 0.85 m from the marker, within 0.62 to 1.3 m, with a free line of sight and the marker ahead (ties within 3 cm go to the shorter way). The log says "staging pose on the driven path, 0.88 m from the marker" or "no point of the driven path in range: a ring place" (today's ring of 24, unchanged).
3. **Floor the rover drove over is floor.** On a retrace leg inside the corridor (plus 5 cm), in a go-home run only: "no floor in the picture", the bottom-row bound that comes from the same model rejection, and the uncertified-floor rule do not stop the leg; the leg counts as certified (as `home_near_cert_m` does near the marker) and runs at the creep. Still stopping it: a foot the camera measures, the push and tilt stops, the stuck detector and its escalation, the map-changed abandon, a range sensor when fitted.
4. **Blocked**: a leg that ends more than 0.15 m short of its waypoint with a stop is a block (so is a leg that ends where it began). Two at one place (0.30 m), or four in all, hand over to the ring planner from where the rover stands; the log and the end text say so ("; the driven path was blocked at (x, y), the planner took over").
5. Outside go-home runs nothing changed: not the exploring camera stops, the floor model, what it learns, or the map's persistence.

The retrace plans over the trail, not a rectangle of the grid; its fallback is the existing planner, which uses `goto_rect` (since #194, the whole map in a go-home run).

## A leg begun again and again (found on the real rover, 2026-12-12)

Real run 2 logged "goto leg 0.66 m to heading 131 deg" four times in a row with no stop line, then a no-floor stop, the same four legs again, then "no leg could be driven" after 0.31 m. Reading the code: a leg that is thrown back to the plan without a log line is begun again from the same place. The silent paths are the frame change (`on_frame_change`: a home fix or a correction during a turn or a drive sets the phase back to plan and counts only in `frame_replans`) and the quick-station re-plan. I could not tell which of them it was from the journal alone; both end the same way. Guard (`act_on_plan`): the third identical leg (same place within 4 cm, heading within 3 degrees) begun in a row is given up, logged ("the same leg ... begun three times from one place without moving: given up"), counted (`goto_same_leg_guards`), the ring place marked bad in go-home, and the leg ends as a stuck leg, so the run goes on to another place instead of repeating. It applies to the retrace's fallback planner as well. Host test: `same_leg_guard_test` (frame changes forced every 0.4 s for 8 s). The frame-change replan itself is not changed and not logged: it is needed after a fix. Not found: why the frame changed so often in run 2.

## Evidence

Host tests (`pi/slam/test_retrace.cpp`, `test_explorer_home.cpp`, all pass): the retrace over a trail with a loop and a jump; the staging pose on the trail; a no-floor patch on the way (main: "no known way home", 0.2 m driven; retrace: parked, error 0.08 m); a loop skipped; a pole on the path (a seen foot) stops the leg, blocks, falls back to the planner and parks; a foot the camera cannot see in the patch ends "no known way home (the driven path was blocked ..., the planner found none)"; no point of the path in range: a ring place; the same-leg guard. These are the evidence for the trusted-floor rule.

The real trail (explore trace of the runs of map-20261211-202136, poses only; `make retrace-run`): 11020 poses offered, 1183 kept, 16.9 m driven. From (3.25, -1.62) the rover stands on the trail; staging point (0.87, 0.13), 0.87 m from the marker; the retrace is 3.65 m in 7 legs (4.31 m over the graph, straight line 3.63 m); backing the whole trail out would be 15.9 m. Waypoints (3.25,-1.62), (2.79,-1.38), (2.47,-0.83), (2.31,0.04), (2.05,0.23), (1.78,0.00), (0.87,0.13).

### The twin stand-in does NOT reproduce the real failure

The twin's floor model is never wrong the way the real one is in the corner, so a stand-in was used: `slam_twin_nofloor_beyond_mm` = R (twin odometry profile and go-home runs only): camera frames taken farther than R from the map origin are answered "the model does not describe the floor". It is a stand-in: it forces the answer, it is not a floor model failure. The twin's exploring stays within 0.1 to 0.8 m of the marker (the run of 100 s; `--first-leg 0,3` did not take it farther), so R = 150 mm and 400 mm put the rover outside it, but the staging pose is only 0.85 m away and main usually gets there. True park error m (by the twin's truth), world `lab_2026_12_07_home_mid`, seeds 1 to 5, 100 s of exploring, camera only:

| R | | seed 1 | 2 | 3 | 4 | 5 | within 0.15 m |
|---|---|---|---|---|---|---|---|
| 400 mm | main (`slam_home_retrace=0`) | 0.338 | 0.064 | 0.048 | 0.048 | 0.164 | 3 of 5 |
| 400 mm | retrace | 0.108 | 0.180 | 0.055 | 0.166 | 0.055 | 3 of 5 |
| 150 mm | main | 0.118 | 0.714 (blocked) | 0.181 | 0.100 (pose lost) | 0.133 | 3 of 5 |
| 150 mm | retrace | 0.033 | 0.209 | 0.162 | 0.227 | 0.103 | 2 of 5 |

Neither run reproduces "no known way home" in the twin: main parks nearly as often as retrace. The retrace took the path for the staging pose in only some of the runs (the rest had no trail point in range or the rover already stood close) and drove retrace legs in at most two. So the stand-in shows no benefit and no harm of the trusted-floor rule; the host tests carry that evidence. A reproducing world (darker corner carpet, hallway carpet, objects by the door) is being built on feat/123-doorway-unknown-floor; Go home with and without retrace is to be run there. NOT DONE until then.

### The existing batches (`sim/home_runs.py --explore-min 1.67 --record`, rebased on a296e9d)

True park error m, within 0.15 m in the last column. Main's numbers in the issue: wall 5 of 6, open 3 of 5 (an earlier commit). The same build with `slam_home_retrace=0` is the like-for-like.

| world | | seed 1 | 2 | 3 | 4 | 5 | 6 | within 0.15 m | mean |
|---|---|---|---|---|---|---|---|---|---|
| wall | retrace on | 0.135 | 0.219 | 0.211 | 0.163 | 0.026 | 0.065 | 3 of 6 | 0.137 |
| wall | retrace off | 0.132 | 0.223 | 0.155 | 0.062 | 0.071 | 0.147 | 4 of 6 | 0.132 |
| open | retrace on | 0.173 | 0.151 | 0.363 | 0.071 | 0.058 | | 2 of 5 | 0.163 |
| open | retrace off | 0.210 | 0.045 | 0.106 | 0.173 | 0.128 | | 3 of 5 | 0.132 |

Not better than main, and slightly worse by one seed in each world (several misses are 0.151 to 0.163 m, at the bound; one is 0.363). Runs are noisy seed to seed and batch to batch (docs/2026-12-11-park-error.md); the cause of the difference was not looked into. Not tuned. With the owner's design the default is on; if the owner prefers, `slam_home_retrace = 0` until the doorway world shows the gain.

## Not done

- A world that reproduces the real failure (feat/123); Go home with and without retrace there; the real rover.
- The retrace trusts the trail in the frame it was driven in: a large frame change (home fix, correction) resets the plan and the rover ends in the ring planner. The trail is not saved with the map, so after a restart there is none.
- Why the frame changed so often in the real run 2 (the repeated leg).
- Exploring's camera stops and the floor model are untouched (waiting for the owner's design discussion).

## One predicate for "this leg can be driven" (rover-bot#149, the real runs of 2026-12-12 afternoon)

**What happened.** In the third Go home of the afternoon (recording 20261212-212816, mapper log of the whole boot) the log from the retrace's second leg on holds 19 `goto leg` lines, 16 "the map changed under the leg: abandoned", 7 "the same leg ... begun three times", 5 "the path has no leg to drive" (in the next run, -213434), 3 "6 legs in a row could not be driven"; the parking leg of about 1 m to heading 171 deg was begun about ten times, each ended in its first tick, and the run ended "no leg could be driven" 1.3 m from home.

**Cause.** Two predicates for one question. The leg maker (the planner's `leg()`: a chord over cells it calls passable, or escape cells when the rover starts inside the cleared distance of an occupied cell or a stop's mark: grid_planner.hpp "a way out") and the abandon check (`corridor_blocked`: three lines along the leg, 0.10 m either side, any occupied cell, no-go capsule or off-limits area) are not the same test. The check also looked at the rover's own footprint at the start, and the planner lets a rover leave exactly there. The leg maker never learnt from an abandon, so the identical leg from the identical place was offered again, until the same-leg guard and then the abandon count ended the run. The retrace did not ask the map at all before a leg. Evidence: reproduced on the host without the twin (`leg_loop_test`, a rover 0.10 m from an occupied row, going east): the old rules abandon each leg in its first tick ("the map refuses it at (0.61, 1.52), 0.00 m along"), the guard fires, the run ends "no leg could be driven", 0.1 m driven; with one predicate it arrives, no abandon. What I could not recover is which cells were the blocking ones in the real run: the stops' marks are in memory only and not in the recording, the saved map is the end-of-afternoon one, and `slam-replay` replays the mapper, not the explorer (so the recorded run was not replayed through the explorer; the log counts above are the numbers). The abandon line now prints the blocking point, so the next real run tells.

**Fix.**
- `corridor_blocked(..., leg_rules)` is the one predicate; `leg_refused()` asks it with the leg's own check length (the rest of the leg and 5 cm; a final leg's last 0.35 m not looked at). Not looked at: the rover's own footprint at the start (body radius + 5 cm round the start pose) and, in a go-home run, the triangle's cells (within 0.35 m of the marker). Both the abandon check in `drive()` and the leg maker (`act_on_plan`, the retrace's `retrace_step`) use it.
- A leg the check would refuse is never offered: the leg is shortened along the planner's path while that helps; else a small mark is put at the blocking point (`mark_refused`, forgotten with the stops' marks at a second look) and the planner is asked again, so it finds a way round; an abandon in `drive()` marks the same way, so the next leg is never the same leg over the same map. When the planner has no way, the run says so once and ends: "no way to the marker on the map from here: the leg of ... is refused by the map at (x, y) and the planner has no way round" (a plain go-to: "no way to the goal on the map from here: ..."). The ring tries its next place first. Parking by the pose estimate is a goto and goes the same way. A retrace leg the map refuses ends the retrace (the planner takes over from there, the log says where).
- A first leg under 0.12 m (the path bends at once: the five "first leg 0.07 m" lines of -213434) is merged with the next steps of the path (`GridPlanner::leg(..., min_len)`), checked by the same predicate, and driven as a creep down to 0.03 m when the check refuses the merged leg; it no longer counts as an undrivable leg.
- Go home with the pose within 0.15 m of the origin and no sighting of the marker elsewhere: "home: already home: ...", parks (turns to the parked heading at most), nothing driven out and back (`already_home_test`; `slam_explore` service test updated: an empty map at the origin is home).
- The 17-second Explore (recording 20261212-211324, started on the triangle right after a Go home that parked): a new Explorer per run, so no stop mark was left over (the run had none). The decision file says 29 frontiers offered and one reachable, and after the look at it (0.54 m away) none. Mechanism, reproduced in `unknown_start_patch_test`: the camera does not call tape floor, so the start cell and its neighbours are unknown; the planner makes only cells within 0.15 m of the rover free, every cell beyond is "near an unknown cell" and not passable, and the escape rule needs a strictly rising distance to an occupied cell, which does not exist on open floor: a start on an unknown patch of 0.2 to 0.4 m reaches 12 cells and one frontier, whatever the room. Fix: when the rover stands within 0.35 m of the map's origin on an unknown start cell and the map has 1 m2 of known free floor beyond, the unknown cells within 0.40 m of the start count as free (`PlanParams::start_unknown_m`): 2204 cells reachable in the same test. NOT checked against the real map as it was at 14:13: the saved revisions are of 14:31 on; from the end map the same start plans fine (49 frontiers, 2014 cells reachable, `map_plan_probe`), so the cause rests on the mechanism and on the "29 offered, 1 reachable" decision row, not on the grid of that minute.

**Tests.** `test_explorer_home`: `leg_loop_test` (old rules loop: 4 legs begun, map abandons, "no leg could be driven"; one predicate: arrives, 0 abandons, 0 guards; no way round: ends in 10 s with the text, 0 m driven), `already_home_test` (0.0 m driven); `test_explorer`: `merge_leg_test` (30 first legs under 0.12 m in 2127 plans, all merged), `unknown_start_patch_test`; all the existing home, explorer, planner (accept: 25910 checks), sonar, camera and service tests pass.

**Twin batches** (`sim/home_runs.py --explore-min 1.67`, retrace on, true park error m, seeds 1 to 5; the table above is the earlier build, retrace on, seeds 1 to 5 of it):

| world | | seed 1 | 2 | 3 | 4 | 5 | within 0.15 m | mean |
|---|---|---|---|---|---|---|---|---|
| wall | before (table above) | 0.135 | 0.219 | 0.211 | 0.163 | 0.026 | 2 of 5 | 0.151 |
| wall | this branch | 0.023 | 0.134 | 0.194 | 0.162 | 0.047 | 3 of 5 | 0.112 |
| open | before (table above) | 0.173 | 0.151 | 0.363 | 0.071 | 0.058 | 2 of 5 | 0.163 |
| open | this branch | 0.112 | 0.036 | 0.156 | 0.041 | 0.086 | 4 of 5 | 0.086 |

No worse; batches are noisy (the twin does not reproduce the real loop: its marks and map do not put the rover in the planner's way-out zone), so this shows no regression, not a gain.

**Not done.** The recorded failing run was not replayed through the explorer (no tool does that; `map_plan_probe`, `make build/test/map_plan_probe`, reads a saved map). The real blocking cells are unknown (see above). The real rover was not touched. The 17-second Explore's fix is unverified on the real rover.
