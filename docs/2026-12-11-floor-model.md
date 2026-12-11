# The floor model under sun, shadow and white balance (rover-bot#123)

Part of #123. Written 2026-12-10 evening. Short version first.

## In short

- We built a labelled set from our own recordings, with no hand labels: what the rover then drove over is floor; the feet it stopped for are not.
- Appearance alone cannot tell a sunlit or new carpet from a laundry pile, a door or a wall. Every way we loosened brightness let 28 to 42 % of the not-floor patches in.
- What does help: take out the white-balance shift (the picture's own grey against the grey the model was learned in). Floor under shifted white balance goes from 61 % to 93 % accepted.
- It also gives a third state, "unknown, floor-like" (soft), for a carpet the model has never seen. It is a flag on a foot band. The stop, the map and the range still treat that band as a foot. The explorer is not touched.
- Sun-stripe floor (3 to 4 times as bright) is NOT solved. Brightness is still tight. A real fix needs a height test (parallax with the pose), which we did not build.
- `slam_floor_model = v1|v2`. Default stays **v1**. v2 is built and selectable. Why: see "The default".

## The set

Tools: `tools/floor_set_rebuild.sh WORKDIR` rebuilds it from `~/rover-data/recordings/` (read only). Steps: `slam-replay --floor-dump` (new, `pi/slam/floor_dump.hpp`) writes the frame features, model and follower columns of every third frame; `floor_set_label.py` labels; `floor_set_build.py table|pack`. The committed small set is `pi/slam/testdata/floor-set/floor_set.bin` (1198 patches, 300 kB: 12 cells of statistics each, plus the models) and `floor_set_crops.npz` (6x32 pixel crops). `pi/slam/test_floor_set.cpp` runs the cell rule on it.

A patch is 4 bands x 3 rows of the follower's 8x2-pixel cells.

- FLOOR: all 12 cells covered by the body footprint (-8 to +10 cm ahead, 11 cm half width) within 20 s, no camera stop and no stuck frame in between. Patch range 0.45 to 2.0 m.
- FOOT: the cells at the foot of a foot-rule camera stop, never driven over, seen again as a foot in at least 3 later frames from other places.
- NOFLOOR: "no floor" stops, only from run 214519 (checked by hand against the afternoon-faults doc: pile, tray, door).
- HORIZON: random cells above the horizon line (walls, ceiling, furniture).

46 recordings (44 explorer runs, 2 hand drives). Full counts (stride 3):

| class | surface | patches | normal | sun | shade | wb shifted |
|---|---|---|---|---|---|---|
| floor | lab | 5269 | 4619 | 540 | 3 | 107 |
| floor | hallway | 128 | 119 | 0 | 9 | 0 |
| foot | lab | 740 | 251 | 1 | 372 | 116 |
| nofloor | hallway | 19 | 0 | 19 | 0 | 0 |
| horizon | - | 1213 | 369 | 139 | 526 | 179 |

Lighting is judged against the nearest prototype the model then held: sun = at least 1.5 times as bright (or near clipping), shade = at most 0.67, wb = chroma 20 or more off.

Hand drive 20261210-230641 gave 87 floor patches. The other hand drive (230737) is only 10 dump frames and gave none.

**What is missing, plainly.** There is no driven-over sunlit-room floor and no bedroom floor: nobody drove there. The hallway positives are one 10 s window (run 214519, about 1.5 m of hallway). The no-floor class is only 19 patches. So "sunlit floor of a known carpet accepted in 80 %" is judged on the lab's sun stripes (540 patches), not the bedroom. The 2026-12-07 taped legs were not used.

**Eye check.** 100 patches in contact sheets (`build/sheets/`, not committed): floor 40 (0 to 2 doubtful: patch on a cable or tape), foot 40 (about 9 doubtful: cables, wall base, carpet next to the object), nofloor 10 (0 wrong), horizon 10 (0 wrong). About 11 % doubtful overall, nearly all in the foot class (about 20 % there). So foot false-acceptance below about 1 % cannot be resolved; the 4 extra foot patches the best candidate accepted were checked (`build/sheets/diff_g24.png`): all carpet.

## The present model (v1) on the set

Follower decision on the patch (FLOOR when the column reaches 3 rows past the patch in 3 of 4 bands):

| | declared at start | after drive-over learning |
|---|---|---|
| lab floor, all | 92.5 % | 97.6 % |
| lab floor, sun stripes | 89.3 % | 94.6 % |
| lab floor, wb shifted | 60.7 % | 78.5 % |
| hallway floor (model of that run) | 99.2 % | 99.2 % |
| hallway floor under the lab's model | 0 % | - |
| foot accepted as floor | 0.9 % | 0.0 % |
| no-floor marks accepted | 0 % | 0 % |
| horizon patches accepted | 12.8 % | 13.1 % |

The row "hallway floor under the lab's model: 0 %" reproduces the doorway fault. The sun-stripe numbers here are mild (stripes in the lab are not the bedroom's 3 to 4 times as bright).

## Candidates (follower decision, declared model; F floor, U unknown)

| candidate | lab floor | lab sun | lab wb | hallway | foot as F (U) | nofloor as F (U) | horizon as F |
|---|---|---|---|---|---|---|---|
| v1 (today) | 92.5 | 89.3 | 60.7 | 99.2 | 0.9 (0) | 0 (0) | 12.8 |
| a: chroma vs picture's grey, brightness weak (0.25..4.5x) | 96.0 | 91.7 | 76.6 | 100 | 32.6 (39.5) | 0 (89.5) | 32.6 |
| b: illuminant hypothesis (scale and shift) | 96.2 | 91.7 | 76.6 | 100 | 28.4 (43.6) | 42.1 (47.4) | 31.1 |
| c: continuity / shadow edges | 92.7 | 89.3 | 61.7 | 99.2 | 1.8 (0.4) | 0 (0) | 12.9 |
| d: clipping as unknown | 92.5 | 89.3 | 60.7 | 99.2 | 1.5 (0) | 0 (0) | 12.8 |
| n24: chroma offset from the nearest rows | 93.5 | 89.3 | 76.6 | 99.2 | 2.0 (53.5) | 0 (47.4) | 13.4 |
| g24: grey-world offset, v1 brightness | 92.7 | 89.3 | 64.5 | - | 1.6 | 0 | 13.4 |
| **v2 as built** (grey shift, wb_c 24, v1 brightness, soft flag) | 94.9 | 89.6 | 92.5 | 99.2 | 2.6 (52.8) | 0 (42.1) | 13.6 |

After drive-over learning, v2: lab floor 98.1, sun 95.0, wb 94.4, foot 1.5, nofloor 0, horizon 13.5.

Under the lab's model (new carpet, before any drive-over): v1 calls 100 % of the hallway floor "no floor"; v2 calls 100 % of it unknown-floor-like, 0 % floor, and 26 % of the no-floor marks unknown (none of them floor).

Reading the table:

- a and b (loosen brightness) fail the bar: not-floor false acceptance 28 to 42 %. A laundry pile, a door, a wall have a floor's chroma and grain.
- c (shadow edges with no height) and d (clipping unknown) change nothing on this set: the set has no shadow-edge or clipped case where they matter. We could not measure their value, so we did not build them. c needs real parallax tests and a sunlit set.
- Region growing up to the horizon does not separate classes either: floor patches and object patches both end below the horizon in most cases (only 12 % of feet cross it).
- The soft state is not selective by itself. About half of the foot patches, a quarter of the pile and door patches and a third of the horizon patches are soft too. So "soft" means "look closer", not "drive on". That is why it stays a flag on a band that remains a foot.

## What was built

`pi/slam/floor_follower.hpp`, model 2 (`FloorParams::model`, default 1):

- The frame's grey estimate (median cu, cv of all cells) is kept per frame and learned into each prototype (`gu`, `gv`, running average).
- Per prototype the white-balance shift is `clamp(grey_now - proto.grey, +-40)`. A cell is in the model if v1 holds it or if, with the shift taken out of its chroma, it is within 24 in cu and cv and passes v1's brightness and texture limits. Brightness is not loosened.
- Soft cell: not in the model, shifted chroma within 48, texture within 20, brightness 0.2 to 5 times the prototype's, not clipped (y < 900). A foot band whose first 3 cells from the foot are all soft carries `soft = 1`. `FloorColumns::soft[]`, `n_soft`; `FloorStats::bands_soft`; `BandPoint::soft` in `camera_range.hpp`. The creep-and-learn probe (`slam_floor_seam`) can read `BandPoint::soft`.
- Setting `slam_floor_model = v1|v2` in `rover.conf` (`pi/rover_conf.hpp`, `pi/slam/main.cpp`). Replay: `--floor-param model=2`, also `wb_c`, `wb_max`, `soft_*`.
- Saving what the model learned: `FloorModel::to_bytes` / `from_bytes` (104 bytes, version 1, little-endian, layout in `floor_follower.hpp`). All the state is the prototypes with their grey estimates and weights. A wrong size, a newer version or too many prototypes is refused and leaves the model as it was. `test_floor_set` checks that a saved and loaded model classifies the whole set identically. It is not wired into the map store: that is the next builder's job.
- Fast loop and scalar reference agree exactly (test), no heap work per frame (test).

Cost on the host (20261210-004214, per frame taken, mean): the follower alone 25.6 us (v1) to 50.4 us (v2); the cell features 40.8 to 41.4 us. About 25 us more per taken frame (10 frames a second). The Pi 4 is about 4 to 6 times slower on this kind of integer loop, so about 0.2 to 0.3 ms for the follower, about 0.3 % of one core at 10 Hz. NEON is left to the compiler as before; the v2 loop is the v1 loop plus two more compares per cell and per prototype, and was not hand-vectorised. Not measured on a Pi.

## Replay of all recordings (46), before and after

`tools/camera_stops_run.sh` and `tools/floor_stops_compare.py`; the stand-in for the explorer's stop is camera_stops.py's "replayed rule".

- Service stops in these runs: 207. Replayed rule: v1 452 stops, 159 of them the same as a service stop; v2 449, 157 the same.
- Right stops lost with v2 (v1 same, v2 not): 4: 20261209-204602 at 699 s, 20261210-184219 at 2763 s, 20261210-185312 at 3437 s, 20261210-224504 at 6528 s. Pictures `build/sheets/lost_pairs.png` (v1 left, v2 right): the foot is the same in both; the count of two judged frames in a row flipped on a frame or two (one stop is a yellow-legged table at the stop distance). Gained: 2 (20261209-205533 at 1298 s, 20261209-205925 at 1485 s).
- "Model does not describe the floor" triggers (3 sharp head-centred frames in a row): 340 to 324; frames refused 8918 to 8307 of 47386 (7 % fewer). Biggest changes: 20261210-184015 from 2 to 0 triggers, 20261210-212102 from 20 to 16.
- The bins frame of 2026-12-09 (20261210-004214, 466.6 to 470.4 s) still reads "model does not describe the floor", identically under v1 and v2.

## What the extra foot acceptance of v2 is worth

Since about 20 % of the foot labels are doubtful, I looked at every foot or no-floor patch that v2 accepts as floor and v1 refuses (model as held): 11 patches, in `build/sheets/diff_g24.png` (the file name is from an earlier candidate; the sheet is v2). Result by eye: 0 clear feet. 9 are plain carpet (a patch in front of a table leg, a desk, a cable run), and 2 are carpet right at the base of a backpack, where a cautious reader might still call it a foot. So most of v2's "2.6 against 0.9" is label noise, and the true added false acceptance is between 0 and 2 patches of 740, about 0.3 % at most. This was a look at 11 pictures by one reader, not a measurement; the declared-model difference (about 12 patches) was not sheeted separately.

## What the set lacks for the sun case (to collect on purpose)

Next floor session, recorded, by hand drive (`started_by "hand drive (no run)"`), slow, camera level as always:

1. One slow hand drive through the bedroom doorway into the sun stripes and back, twice: once in the morning sun, once with the sun off the floor (shade). Gives driven-over sunlit bedroom carpet and the same carpet in shade.
2. A drive across a single sun stripe in the lab or hallway, from shade into sun and out, at creep speed. Gives the brightness ratio at the edge, and the shadow edge that has no height (needed for candidate c).
3. The hallway, end to end and into the lab, past the first 1.5 m that the set has (driven-over hallway beyond the doorway; both directions).
4. One drive past a laundry pile and a door panel in sun, stopping at each (they are labelled by the stop), so the not-floor class has sunlit negatives (it has 19, all from one run).
5. The same carpet under automatic white balance swings: a drive that passes a window and a dark corner.

Without 1 and 2 there is no driven-over sunlit floor and no bedroom carpet, so the 80 % bar for the sun case cannot be judged on the bedroom.

## The default

v1. The bar was "not-floor false acceptance no worse than today's". v2 is slightly worse on the foot class (0.9 to 2.6 % declared, 0.0 to 1.5 % after learning; part of that is label noise, but we cannot say how much), and it costs 4 right stops in replay for 2 gained. It helps what it was built for: wb-shifted floor 61 to 93 %, and the new carpet reads unknown instead of an obstacle. But that gain only matters once something reads the soft flag (the seam probe), and the sunlit bedroom is not fixed. Turn v2 on (`slam_floor_model = v2`) when the seam probe lands and has been tried on the real rover. Nothing was run on the real rover.

## What remains wrong

- Sun stripes 3 to 4 times as bright, and clipped carpet, are still refused (brightness is tight on purpose). The set has too few of them; the bedroom has none. The next step is a height test: an edge on the floor plane moves in the picture as the floor does under the pose trace; a thing with height does not. Drive in a sunlit room first to get positives.
- A new carpet shows as "unknown, floor-like", but so do about half the feet, a quarter of piles and doors, and a third of wall cells. It cannot, alone, tell the rover to drive on.
- The foot labels are about 20 % noisy; the no-floor class has 19 patches; the hallway positives are one 10 s window.
- The replay's stop count is a stand-in; the real explorer was not run.

## Files

`pi/slam/floor_follower.hpp`, `floor_layer.hpp`, `camera_range.hpp`, `floor_replay.hpp`, `floor_dump.hpp` (new), `slam_replay.cpp` (`--floor-dump FILE N`), `main.cpp`, `pi/rover_conf.hpp`, `pi/rover.conf`; tests `test_floor_follower.cpp`, `test_floor_set.cpp`; tools `floor_set_*.py`, `floor_set_rebuild.sh`, `floor_dump_run.sh`, `floor_stops_compare.py`; data `pi/slam/testdata/floor-set/`.
