# The map already drawn follows a correction: the re-anchor (2026-12-15, rover-bot#45 Next 4)

Result in one paragraph: when an applied correction moves the stations, what the mapper drew between them now moves with them. The mapper keeps a
ledger of what it drew between each two stations (an epoch), and the corrector's move of the two stations at an epoch's ends moves the epoch, blended
along the leg. On the five real home-map runs, replayed through the service's own map side with corrections on, each later run's drawing agrees with the
first run's on 51 to 73 % of the cells both know, against 19 to 58 % as drawn. With nothing moved the ledger gives the grid back bit for bit, and with
corrections off or in shadow (the real rover's setting) nothing changes: the published grid, the frame, the stations and the fixes have the digests of
main. A re-anchor took 4 ms on average and 8 ms at most on mira (81 stations). It is the default way an applied correction moves the map
(`slam_corrections_redraw = reanchor`); corrections themselves stay in shadow on the real rover until the bar of Next 3.

## 1. What the record designed, and what was built instead

The design is section c of [2026-12-10-landmark-matching-real.md](2026-12-10-landmark-matching-real.md): (1) keep, for every drawn thing, the station
it was seen from and its pose relative to it; (2) when a solve moves a station by more than 5 cm or 3 degrees, re-anchor every cell batch and object seen
from it by the station's move; (3) redraw the floor layer from the keyframes' own floor findings and the camera-as-range sweeps in the new poses; (4) record
the stations moved in `corrections.csv`.

Two of its premises do not hold in the code:

* **The camera's floor is not drawn at stops only.** The record says "the camera's floor and the objects are drawn at stops, from the station's
  keyframes". The floor feed (`floor_feed.hpp`) offers the mapper a frame every `period_s` (0.1 s on the real rover, `main.cpp`) whenever the frame is
  sharp, driving or not; the keyframes are five a station (405 of the 29310 frames of the five home-map runs). Redrawing the floor layer from the
  keyframes (step 3) would keep the stops and lose the legs. That is the failure the sweeps' redraw already had: drawn again from the stations' sonar
  sweeps, the camera-built map went from 41 % coverage to 0.2 % after one correction ([2026-12-08-pose-corrections.md](2026-12-08-pose-corrections.md)),
  which is why it is off with no range sensor.
* **Objects are not drawn by roverslam.** The labelled objects of `map/objects` come from the labeller on a lab machine (robo-control), not from this
  repo's mapper. Nothing here places them, so nothing here can move them (section 4).

So steps (1) and (2) were built for everything the mapper draws, and step (3) is not needed: nothing is drawn again, what was drawn is moved.

## 2. How it works

**The ledger** (`pi/slam/map_ledger.hpp`). An epoch is what the mapper drew from the end of one station's work to the end of the next's: the leg and the
stop with its sweep. When the keeper finishes a station (`station_keeper.hpp`, before the corrector solves), the mapper's grids are compared with the
ledger's copy of them as they were at the last station, and the differences are kept, sparse (4 bytes a changed cell), with a tag: the two stations at
the epoch's ends (graph nodes) and their poses in the frame the epoch was drawn in. The grids kept are the sonar's grid (where the time-of-flight
sensor's evidence also goes) and the camera's layer; the published grid is their fusion (`floor_fuse`). The sum of all epochs' differences is the grid
itself, clamps included, because the differences telescope. A continued map's tiles are the first epoch (the base) and never move.

**The re-anchor** (`Mapper::reanchor`, `LiveCorrector::reanchor`). When a solve moves a station by `redraw_move_m` (5 cm) or `redraw_turn_rad` (2 degrees),
each epoch's ends are moved from where the drawing had them to where the graph has them now (`MapLedger::end_move`, conjugated by the worker's own frame
shift if there was one). A cell at p of an epoch goes to (1 - s) Ta(p) + s Tb(p), s being p's place along the leg (clamped to 0..1): the cells of a stop's
sweep follow their station exactly, a leg's cells part of each end. The moved differences are resampled by looking each target cell up in its source (no
holes on a turn), summed and clamped; the sonar grid and camera layer are rewritten in one revision with every tile stamped, the published grid fused
again from them, and the map publisher sends a full set (the existing redraw flag). The live input pending in the old frame is dropped, as after the sweeps'
redraw. The move is always from the drawing, not from the last re-anchor, so resampling never compounds. An end that moved less than 5 mm and 0.06 degrees
is left as drawn.

**Bounds.** The ledger stops at 8 M cells (32 MB) and gives its memory back; later corrections then move the frame only, counted as
`corr_reanchor_failures`. The five home-map runs kept 17 to 19 thousand cells (0.1 MB). A moved map that needs more tiles than the grid has is refused with
nothing changed.

**Switch.** `slam_corrections_redraw` (`pi/rover_conf.hpp`, documented in `pi/rover.conf`): `reanchor` (default), `sweeps` (the old redraw from the
sonar's arcs, still off with no range sensor) or `none` (the frame moves only). The mapper gets a ledger only when `slam_corrections = on` and the mode is
`reanchor` (`main.cpp`); with `shadow` (the real rover) or `off` nothing is kept and nothing is moved. `run.txt` gains `corr_reanchors`,
`corr_reanchor_failures`, `corr_reanchor_epochs_moved`, `corr_reanchor_cells` and `corr_reanchor_max_move_m` only where the re-anchor can happen, and the
log says `roverslam: station N: the map re-anchored: ...` for each.

**Not moved:** the surface and stuck layers (as before: the sweeps' redraw did not touch them either), the off-limits layer (rectangles a person set in
the map frame), and the explorer's own no-go marks.

## 3. Evidence

**Host test** `test_map_ledger` (`make test`):
* nothing moved gives the grid back bit for bit, over a base and four overlapping, clamped epochs;
* a whole-cell move of an epoch's station moves its cells by exactly that; moved back, the grid is the drawing again (no compounding);
* a 7 degree turn about the station keeps a 20 x 20 block's 400 cells (within 5 %) with no holes inside;
* an epoch between two stations: cells at the first stay, half way they move half, at the second and beyond (its sweep) they follow it;
* a continued map's cells never move; two overlapping epochs separate and sum back to the clamp; no room, or a full ledger, refuses and changes nothing;
* a mapper's own sonar sweep drawn at a pose and re-anchored by six and three cells equals the same sweep drawn at the moved pose, cell for cell;
* end to end through the corrector (the drifting square tour of `test_live_shadow`, a matcher that knows the truth): the loop closure re-anchors the map,
  moving a station by more than two cells, and every station's mark ends within 1.5 cells of where the graph has that station.

`test_live_shadow`, `test_keeper_anchor`, `test_map_anchor` and `test_mapper` pass unchanged.

**Replays of the five real home-map runs** (`slam-live`, the service's own map side with the shipped settings, camera only, recordings
`20261210-001129` to `-004214`; one process over the five runs in order, as one map):

| mode | published grid | frame, stations, fixes | as on main |
|---|---|---|---|
| corrections off | 6189456856e1aab5 | 08ade906..., 36c04ad6..., 14ac5ebf... | the same |
| corrections shadow | 6189456856e1aab5 | the same as off | the same |
| on, `--redraw none` (with the ledger kept: `--ledger-check`) | b2687d5f2a65dafe | 19e511dc..., 400cadbd..., 72d97202... | the same as main's on |
| on, `--redraw reanchor` | 601e4df2464f5b69 | 19e511dc..., 400cadbd..., 72d97202... | (new) |

* Keeping the ledger changes nothing drawn (on with `none`: main's grid), and the grid made again from its 82 epochs with nothing moved is that grid bit
  for bit (`ledger check: ... the same`).
* With the re-anchor the stations, the frame and the fixes are those of `none`: the re-anchor moves only the drawing. 24 re-anchors, none refused, 995
  epoch moves, 24523 cells rewritten, a station moved by up to 0.49 m. Each took 4.1 ms on average and 7.9 ms at most on mira (about 0.04 s on the Pi
  at the 5 times of [2026-12-10-landmark-matching-real.md](2026-12-10-landmark-matching-real.md); the cost grows with the epochs a correction moves).
  The station work's mean is 154 ms with it and 152 ms without.

**Do the runs agree once re-anchored?** Each run's own drawing (its epochs), against the first run's: of the cells both call free (-8 or below) or
occupied (+8 or above), the share where they agree. Drift between the runs shows as disagreement (by the 2026-12-10 record the pose was 0.55 to 1.76 m off the
triangle in runs 2 to 5 without corrections). From the `--redraw none` run, its ledger summed as drawn and moved to the graph's last poses:

| run against run 1 | as drawn (the correction in force when drawn) | re-anchored |
|---|---|---|
| run 2 | 47 of 249 (19 %) | 277 of 400 (69 %) |
| run 3 | 102 of 177 (58 %) | 193 of 283 (68 %) |
| run 4 | 22 of 110 (20 %) | 95 of 185 (51 %) |
| run 5 | 55 of 163 (34 %) | 161 of 222 (73 %) |

In the run that re-anchored as it went the same measure gives 34 / 64 / 50 / 30 % as drawn and 73 / 78 / 58 / 78 % re-anchored (what was drawn after a
re-anchor sits on the moved map, so its "as drawn" is already partly moved). More cells overlap after the move (249 -> 400 for run 2) because the same
floor is drawn in the same place. The counts are small (a camera-only map is sparse at these thresholds) and the measure has no truth in it: it says the
runs come together, not that they come to the right place; that is bounded by the corrector's own matches, which are not at the bar (Next 3).

**slam-replay** on the twin's recordings `map_a` and `map_b` (`pi/slam/testdata/twin`, with `--map` and `--truth`): the CSV, the summary and the saved
map are byte for byte main's (the replay keeps no ledger). The matcher is unchanged, so `slam-match --truth` was not re-run.

No twin was run for this record.

## 4. What is left

* **The twin's measure with truth**: the map scored against the twin's world with the re-anchor and without, corrections on (daytime, commands in #45).
* **Objects**: the labeller (robo-control) places objects in the map frame of their time; to follow a correction it needs the station each was seen
  from (a keyframe carries its station and pan) and the `map/stations` corrections, which roverslam already publishes.
* **The epoch's cut at a frame shift**: a person's word (`declare_pose`) or a home fix that shifts the map frame in the middle of an epoch is recorded with
  the shift at the epoch's end; with corrections applied the home fix is an anchor of the graph and does not shift the frame, so only a person's word
  can, and the part of that epoch drawn before it is moved as if drawn after.
* **`corrections.csv`** does not list the stations a re-anchor moved (step 4 of the record): `run.txt` and the log carry the counts.
