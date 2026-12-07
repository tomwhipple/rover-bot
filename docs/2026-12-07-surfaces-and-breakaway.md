# Surfaces and breakaway (rover-bot#44, #46), 2026-12-07

Requirement: "surfaces may vary causing differences in motion ability." On the real carpet the old wander behaviour, asked for
level 0.35, did not move (about 0.5 does; a left pivot needs more than a right one), turn pulses did not turn the rover, and once
it backed onto a board and sat there (#44, #46, robo-control#110). `pi/slam/breakaway.hpp` (#92) and `pi/slam/surface_layer.hpp`
(#89) landed with no caller. This change calls them. **Everything here is on the twin and on recordings; the rover was off.**

## 1. Breakaway in the explorer's drive path (`pi/slam/explorer.hpp`)

The explorer turns a wanted speed or turn into a command level as before (the old fixed stall floor is gone), and every level, for
the four kinds of move (forward, reverse, pivot left, pivot right), goes through `Breakaway::tick` once a drive tick.

* **Moving** (from the odometry filter's state): speed over **0.03 m/s** for forward and reverse (half the 0.06 m/s creep, under the
  floor fit's 0.04 m/s "stuck" speed), turn rate over **0.07 rad/s** the right way for pivots (the 3 degrees in 0.8 s of the
  old pivot check), on **two pose frames in a row** (0.13 s: one noisy frame neither starts nor clears it), and the STUCK flag not set
  (the filter zeroes v and w while STUCK). The camera sees motion within a frame or two; the gyro at once when healthy. On the real
  floor-03 stall the filter read v = 0.075 m/s on one frame at 99.9 s while the rover did not move: two in a row kills most of those, not all (below).
* **Caps**: straight and reverse 0.733 (PWM 110 of the firmware's 150, `max_pwm`), pivots 0.55 (`pivot_cap_level`: the camera loses track above it).
  The applied level is never above them. A forward raise adds to both wheels; a reverse or pivot raise replaces the level.
* **Ending a leg**: `blocked()` (at the cap and still for 1 s), or STUCK while the level is at the cap, or STUCK for 4 s (a backstop), ends the leg
  the way a STUCK leg ended before: back off 1.2 s, a hard no-go mark for the rest of the run (at most 8), re-plan. STUCK below the cap does not
  end the leg: the filter says STUCK after about 0.75 s of drive and the ladder needs about 1 s to get from 0.35 to 0.50, so a rule "STUCK ends
  it" would stop the rover before breakaway could finish. A blocked pivot ends the same way. Counts: `breakaways`, `blocked_legs`, `pivot_stalls`.
* **Floors** are saved with the map: the manifest of each revision has `floors f0 f1 f2 f3` (forward, reverse, left, right), restored on
  `--continue-map`. **A new map starts from the newest saved map that has floors** (`last_saved_floors`; `roverslam` prints which): the floors
  belong to the rover and the floor it lives on, and the controller's relax (-0.02 per easy start) takes a too-high floor down again. Chosen, not
  asked for; a map with floors 0 (never raised) saves none.
* No allocation in the drive tick (a counting test), nothing on the camera's per-frame path (the explorer runs on the map thread).

## 2. Surface and stuck layers (`pi/slam/mapper.hpp`, `grid_planner.hpp`, `map_dir.hpp`)

* **Surface layer**: the filter's gain under the body (`stamp_surface`, `quantise_gain` 0.02..0.20 -> 1..127, 0 = unknown), only on a *healthy*
  frame: valid, driven, both gains known, |v| at least 0.03 m/s, none of LOST, VISION_LOST, STUCK, SLIP, heading sd at most 0.15 rad, gain sigma at most 0.03.
* **Stuck layer**: `stamp_stuck` ahead of the body where a leg ended STUCK or blocked (+40 a mark, saturating at 127); a healthy drive over it
  removes 6 a frame (`unstamp_stuck`), and a loaded map halves it.
* **Planner** (`PlanParams`): a stuck cell costs `stuck * 60 / 127` extra, so at most **60** (about a 1.2 m detour) however many marks: a doorway is never
  walled off. The surface adds 0..6 a cell for known grip (worse grip costs more) and 2 for floor nobody has driven on: known-good floor is preferred.
  With no layers the planner is unchanged (the 1500-case acceptance test). The explorer's hard no-go mark of the run stays, which is what keeps it from
  retrying the same spot from the same side within a run; the soft cost is what carries to the next run.
* **Saved**: `surface.rvmap` and `stuck.rvmap` in each `rev-N/` (advisory: a damaged one leaves that layer empty, the revision loads), counts in the manifest
  (`layers S K`). `--map-dump` writes them as `surface/` and `stuck/` beside `tiles/`.
* **On the bus: not in this change; done in [2026-12-07-layers-on-the-bus.md](2026-12-07-layers-on-the-bus.md), and no robo-control change was needed.** `robo_v1.proto` already has the layer kinds `surface_gain` (uint8, scale 0.01 m/s/V,
  0 unknown) and `stuck` (uint8, 1 = obstacle found by getting stuck), and `robo/slam.py` has their `layer_spec`. What is missing is on the roverslam side:
  `map_publisher.hpp` / `map_encode.hpp` (`MapTileMsg`, `MapSink::on_tile`) carry only the `occupancy` layer. They need a layer name in the tile message, a
  second and third publish pass (and a layer in the `MapRequest` answer), and a conversion of the saved byte to the wire byte (gain / 0.01). A later change.

## 3. Twin evidence

World `sim/worlds/surfaces_lived.xml` (room A as the patches world, with the lived walls): a **stiff** lane (y -1.4..-0.6, the whole south side; rolling resistance 0.0095:
PWM 52 (level 0.35) creeps at 0.016 m/s, 0.45 at 0.029, 0.50 at 0.034, 0.60 at 0.055 m/s, so "not moving" by the 0.03 m/s rule below about 0.45),
a **deep** patch (x -2.0..-1.2, y 0.6..1.4; rolling 0.03: at the caps it creeps at 0.01 m/s and turns at under 4 deg/s, so both straight and pivot read blocked) and a
**3 cm board** (x -1.57, y -0.45..0.45; the sonar's beam passes over it). The thresholds were set with a scripted ramp (`make`-free: a Twin and `drive_for`), they are guesses.
**The twin cannot make a patch that blocks pivots and not straight driving**: both wheels fight the same resistance, so at one level a pivot is "seen" at a wheel
speed of 6 mm/s and a straight drive at 30 mm/s. What the real rover must settle is whether its carpets do that (the left pivot's higher need suggests so).

8 runs each (4 starts, twice; gyro on, true poses scored as the explorer records are; 420 s sim limit), `build/surfaces-runs` / `make explore-surfaces`. "base" is a roverslam built
from origin/main before this change. A stall is a stretch of 0.6 s or more where a wheel is driven and the true body moves under 6 mm and 1.5 degrees in 0.25 s.

| | base (8) | new (8) |
|---|---|---|
| coverage, mean (floor only) | 96.5 % (94.4 %) | 94.1 % (91.6 %) |
| contacts | 0 | 0 |
| stalls a run, mean | 14.75 | 10.6 |
| stall time a run, mean | 29.6 s | 19.6 s |
| longest stall | 8.3 s | 9.0 s |
| repeat stalls within 0.35 m of an earlier one (>= 1 s), a run | 4.4 | 2.4 |
| legs a run | 15.4 | 17.1 |
| STUCK legs a run (summary line) | 2.1 | 1.25 |

Per run: `~/rover-data/maps/2026-12-07/surfaces/runs/{base,new}/*/result.json`, the table as printed by `sim/surfaces_analyze.py`.

What it shows, honestly:

* Stalls down by about a quarter, stall time by a third, repeats at one spot by almost half, learned floors seen (below). It is **not** a clean win: mean coverage is 2.4 points
  lower, the longest stall is not shorter (9.0 s in `new_stiff_2`: the rover pushed at the board on a stiff lane at levels up to 0.73), and `new_deep_2` ended at 159 s with 80 %
  ("no leg could be driven": two blocked pivots and the hard marks left no leg from a start on the deep patch's edge), `new_stiff_1` ended 87 % after a long run of breakaways. Eight
  runs of a noisy real-time sim: coverage differences of this size are within the spread of the base arm itself (90.7 to 99.6 %).
* **Learned floors** (new arm, last line of each run): forward 0.54 in one run (0 in the others: never raised, or relaxed back to nothing), reverse 0.41 to 0.60 in six runs, left 0.43 once. True thresholds of the twin: the stiff lane starts to read "moving" at about
  0.45 straight. So the one forward floor (0.54) is 0.09 high (the filter's speed lags and the ladder overshoots), the reverse ones are noisy, the left and right pivot floors say little because the
  pivots on the stiff lane move at 8 deg/s at 0.35 already. Breakaways were seen as "broke away at level 0.55 (asked 0.45)".
* **Blocked** fired on the deep patch (`new_deep_2`: 2 blocked legs, max pivot level 0.55) and on the board (`blocked` and STUCK-at-cap, 1 to 4 a stiff run). The unit tests (`test_explorer`) cover each deterministically
  (carpet: 21 breakaways, 0 stucks, longest stall 0.60 s; both wheels stalled pivot: blocked, 4 marks, max level 0.55; board: 2 marks, max level 0.733).
* **Stuck marked and avoided**: the stuck layer holds marks at the board's ends and the deep patch's edge in the new runs (22 to 43 cells; pictures); the repeated stalls at one place went from 4.4 to 2.4 a run.
  Not demonstrated: a second run on a **continued map** (the runs use `--no-save`); the floors' and layers' round trip is the `test_map_dir` and `test_explorer` tests.
* **Surface layer separates the floors**: mean saved byte on the stiff lane 14.4 (957 cells) against 25.7 off the patches (1904 cells), and lower in every one of the 6 runs that drove on both: the filter's gain
  sees the stiff lane (deeper deadband, lower gain). The deep patch was driven too rarely (76 cells, 24.4) to say.
* **Pictures** (`~/rover-data/maps/2026-12-07/surfaces/pictures/new_new_*.png`; blue = low gain through green = high, red = stuck marks, dashed outlines are the TRUE patches: blue stiff, purple deep, orange board):
  I looked at `new_new_stiff_2.png` and `new_new_deep_2.png`. The surface layer follows the path (it is only stamped where the rover drove) and is bluer inside the blue outline; the red marks sit at the
  board's end and at the deep patch's edge, and the marks inside the stiff lane are legs that stalled there.

### Offline what-if on the real stalls (NOT a closed-loop run)

`slam-replay --odom` over `floor-03`, `floor-04-pivots`, `floor-02` (read-only), the filter's v, w and STUCK flag fed to the real `Breakaway` with the explorer's moving rule (a 100-line scratch tool, `whatif.cpp`, kept with the run output in `~/rover-data/maps/2026-12-07/surfaces/`, not in the repo; the recording
did not respond to a raised level, so "moving" stays false where the rover really stood still: the ladder shows what the controller would have asked, not what the floor would have done):

* `floor-03` stall (PWM 52 = level 0.35 forward from 98.6 s, the rover did not move): level 0.40 at 99.06 s, 0.45 at 99.26 s (a spurious v = 0.075 m/s frame at 99.86 s delayed the ladder, and it even
  taught floor 0.45 offline: a false "moving"), 0.50 at 100.66 s, the filter's STUCK at 100.3 s with the level at 0.45, the cap 0.73 at 101.66 s, blocked at 102.66 s. Against the real rover (which started rolling at 1.7 to 1.95 V = level about 0.5 to 0.55), the ladder passes 0.5 about
  1.5 s after the start. The old behaviour pushed at 0.35 for 10 s.
* `floor-04-pivots`, the 0.35 left pivot (5.5 s, driven about 1 s): 0.40 at 5.93 s, 0.45 at 6.13 s, 0.50 at 6.33 s, 0.55 at 6.53 s: a left pivot that needs 0.6 V (about 0.15 level) more reaches its need in the first second.
* `floor-02` reverse at 0.35 (39.1 s): 0.40 at 39.5 s ... 0.73 at 40.9 s: the "two new STUCKs I believe are right" would climb to the cap in 1.8 s; whether the rover would then move, the recording cannot say.

## What the real rover must settle

* whether 0.03 m/s and 0.07 rad/s "moving" thresholds, and two frames, fit the real filter on carpet (the false v frames above say a longer streak, or a 0.04 threshold, may be needed);
* the ladder's speed (0.05 every 0.2 s overshoots a forward floor by about 0.09 on the twin) and the 4 s STUCK backstop;
* a real pivot cap: does a carpet exist where 0.55 does not turn it while straight 0.73 does?
* the surface layer's gain range (0.02..0.20 is the twin's and the floor-03 recording's range) and the stuck mark's size on a real board;
* the layers on the bus (the publisher extension above) and the console's drawing of `surface_gain` and `stuck`.

## Tests (in the gate)

`test_explorer` (carpet breakaway, floors restored, blocked pivot, board, layer cost of the planner), `test_mapper` (layers: healthy frames only, fading, no allocation), `test_map_dir` (floors, layers,
damaged layer file, out-of-range floors, `last_saved_floors`), `test_planner_accept` (unchanged behaviour without layers), `sim/tests/test_worlds.py::test_surfaces_stiff_deep_and_board`.
Long runs: `make explore-surfaces` (opt-in; `SURFACES_BASE=path` for the "without" arm).
