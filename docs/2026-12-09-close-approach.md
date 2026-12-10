# 2026-12-09: the close approach, gaps the body fits, and the bins (rover-bot#123)

Owner, during the real floor session of 2026-12-09: "reduce the stop distance to a minimum number, no greater than 10cm. If the rover fits through a gap
it should explore there." A second case came from the floor the same night (recording `20261210-004214`, the bins, below) and is part of this change.

Read with `docs/2026-12-07-camera-range.md`, `docs/2026-12-08-camera-explore-rate.md` and `docs/2026-12-09-camera-stops-real.md`.

## Summary

- The rover has no range sensor; the camera's floor boundary is the range. It cannot see the floor nearer than about 0.55 m from the lens (the blind
  strip), and a floor end (a "foot") is good to about +-0.10 m inside 1.0 m. The old rule acted on the current frame only and so stopped the rover about
  0.7 m from anything.
- Now (`slam_camera_stop = near`, the default): a foot seen at 0.55 to 1.0 m is **remembered in the world**, in the leg's own line, and carried by the
  odometry through the blind strip. The leg may go on over floor a frame certified until the body's **front** is the **rest gap** (`slam_rest_gap_mm`,
  default 80 mm, refused above 100 mm) from the remembered foot, less the run-on: the stop fires when the gap is 0.08 m + 0.33 s of the speed it really
  drives (0.146 m at 0.20 m/s). The rover then stands still 0.4 s so that the wheels' run-on is not cut short by the back-off, and backs off as before.
- A leg is **never driven onto floor no frame has certified**: it may go as far as the certified point less the trigger, and with nothing certified it
  stands (up to 0.6 s) for a first frame that certifies and then ends. The old "0.30 m since a frame last vouched" is gone from this mode (it stays in `far`).
- **A picture with no floor in it** (the bins) is taken as something close: three frames in a row with "model does not describe the floor" stop the leg,
  mark the way ahead and turn the rover away (see "The bins").
- The planner keeps **half-width + margin = 0.083 + 0.017 = 0.100 m** from an occupied cell (was 0.10 + 0.08 = 0.18), and the stop's corridor is as wide
  (0.20 m). One setting pair (`slam_body_half_mm`, `slam_body_margin_mm`) serves both.
- The old far stop is still there: `slam_camera_stop = far` or `--camera-stop far`.

## The body: what figure, where from

| figure | value | source |
|---|---|---|
| widest half-width, `slam_body_half_mm` | **83 mm** | **the owner's tape measurement of 2026-12-09: 6.5 in = 165 mm at the widest, half 82.5 mm, rounded up** |
| margin, `slam_body_margin_mm` | 17 mm | chosen: it makes the clearance 0.100 m, two 5 cm cells (see "Gaps"); the owner's 0.02 to 0.03 m aim is not reachable on a 5 cm grid without a different grid |
| front of the body ahead of the axle, `slam_body_front_mm` | **100 mm** in the code and the twin; **95 mm** on the real rover (shipped `pi/rover.conf`) | the code's figure is the twin's chassis cylinder radius in `sim/rover.xml` ("nominal, none of it measured"). **Measured on the real rover by the owner's tape, 2026-12-10: "wheel axis is about 3.75 in from front of rover" = 95 mm** |
| lens ahead of the axle | 130 mm | `slam_cam_ahead_mm` (existing) |

The twin's chassis is a cylinder of radius 0.10 m, wheels at y = +-0.09. The twin's geometry is **not changed** by this work, so **every twin run below used
`slam_body_half_mm = 100`** (clearance 0.117 m) and the real defaults (83) were used only by the host tests that say so. `slam_track_mm` (180, nominal)
disagrees with a 165 mm width; it is not used by this change, but somebody should measure it.

## Gaps the body fits (planner)

`GridPlanner` keeps `body_radius_m + margin_m` from an occupied cell centre. On the 5 cm grid, 0.100 m is two cells: two wall cells `n` cells apart leave a
gap that is driven when n >= 4 (the middle cell is then two cells from each wall), so a gap is driven when it is **0.20 m or wider** between the marked
cells, always; at exactly the body's width (0.165 m) it is driven in 1 of 5 phases of the wall against the grid; at 0.15 m, never. The soft cost
(`soft_extra_m`, 0.10 m) is a cost on the way, never a bar: a gap that fits stays passable and the cost prefers the middle of it.

`test_planner_accept` (the gap table, body 0.165 m, wall cells at 5 phases of the grid):

```
gap of 0.150 m (body 0.165): driven at 0 of 5 positions across a cell
gap of 0.165 m (body 0.165): driven at 1 of 5 positions across a cell
gap of 0.200 m (body 0.165): driven at 5 of 5 positions across a cell
gap of 0.225 m (body 0.165): driven at 5 of 5 positions across a cell     (body + 6 cm: driven through)
gap of 0.250 .. 0.350 m:                                                   5 of 5
```

Other settings checked:

- `unknown_near_m` (the footprint's reach into unknown cells) is now the half-width (it was the nominal 0.10).
- `self_free_m` (0.15 m, the floor under the rover is free) is unchanged: it is larger than the half-width and is the rover's own place.
- **Off-limits (operator fences) keep 0.18 m**: `PlanParams::off_margin_m` (0.08) is independent of the margin, so a fence is never a gap to squeeze through
  (`off_clear_` = `body_radius_m + off_margin_m`). With the real body (0.083) that is 0.163 m from a fence, and it is never below the body.
- `lim2()` had a rounding trap (a distance of exactly r read as not clear for some r); fixed with an epsilon and covered by the gap test.

### How thick does the mapper draw walls (the twin)

Measured on the eight "after" runs of the twin (`/tmp`, `wallthick.py`: the saved map's cells at or above the planner's `occupied_min` (8) against the
world's true surfaces), 1904 occupied cells in all: **thickness is not the problem; placement is.** Cells are 5 cm and a wall is marked one cell deep; what
spreads the marks is the camera's foot (+-0.10 m inside 1 m, and later beyond): 34 % of the marked cells lie beyond the room's boundary, and of those inside
the room only 26 % are within 5 cm of the true surface; the rest are 5 to 30 cm in front of it. So a real gap of 0.20 to 0.30 m between two surfaces can
close on the twin's map from the foot's error alone, whatever clearance the planner keeps. The clearance change gives the planner the freedom; the camera's
foot decides how often the map leaves a real gap open. That limit is not removed by this change.

## The close approach (the rule)

All distances from the body's front unless said. `lens_ahead 0.13`, `body_front 0.10`: the lens is 0.03 m ahead of the front, so a foot at range r from the
lens is r + 0.03 from the front.

1. **Memory per leg** (`ApproachMemory`, `camera_stop.hpp`): in the leg's own line (s along the leg from its start), because a leg is a straight line and
   the odometry's progress along it is what carries a place through the blind strip. Chosen over map cells because it needs no new map layer, replaces a
   foot by a nearer one in one comparison, and is testable without the mapper. It holds (a) the nearest trusted foot in the corridor, seen by **two frames
   in a row**, as a place; (b) how far the corridor's floor was followed clear (`clear_s`), from the nearest-to-farthest certifying frame. A foot nearer or
   within `err_m` (0.10) beyond the remembered one replaces it; one farther replaces it only when the remembered one is in the camera's view again
   (0.60 m or more from the lens) and the new frame certifies floor past it. A foot on the picture's bottom row is "at or inside the blind strip", a bound
   and not a place, and only counts when nearer than what is remembered. A rolled leg keeps the places (`shift`).
2. **Frames are put where the body was when they were taken** (`AlongHistory`): a frame is 0.15 to 0.3 s old when the explorer sees it; the progress at
   the frame's time is used, not the progress now.
3. **The stop**: gap from the front to the remembered foot <= `rest_gap + runon_s * v_eff`, with `runon_s` 0.33 s (`lead_s` 0.5 less the 0.17 s the frame
   pipeline adds, which the placement of frames already accounts for) and `v_eff` the speed it really drives, never under 0.20 m/s: **0.146 m** at 0.20 m/s.
   Then 0.4 s hold (`hold_s`), then the back-off.
4. **Certified floor only**: the front may go to `clear_s` less the trigger. Nothing certified: stand (`certify_wait_s` 0.6 s), then the leg ends as one the
   camera could not vouch for. No allowance, no creep, no wheels-alone leg in `near` mode (`--explore-blind` legs end at once for the same reason: nothing
   certifies them).
5. **The corridor** is the body's half-width plus the margin (0.100 m each side), not 0.16; the capsule marked at a stop is as wide, so an object beside
   the path no longer stops a rover that fits past it and the floor beside the object is the next leg's to certify.
6. **Backstops** are as before (the hit rule, STUCK, off-limits, the run's limits); a camera stop marks the cells ahead (`mark_range`), a hit marks them
   (`give_up_here`). A contact at this speed is acceptable to the owner.
7. The speed cap is still 0.10 m/s asked; the rover really drives 0.14 to 0.30 m/s (breakaway floor), and the rule is for that speed.

### The rest gap and its limit

`slam_rest_gap_mm` is the distance the **rule aims** the body to rest from the object. The owner's limit is on the setting: 100 mm, enforced in
`rest_gap_valid`, `roverslam --rest-gap` (exit 2), the `rover.conf` validator, and the explorer constructor (clamped, with a test). The actual rest also
depends on the foot's error and the run-on; see the next section, which says how often it comes out over 10 cm or touches.

## Host tests: where it rests, and how often it touches

`test_explorer_camera` (simulated time, a kinematic plant with a 0.28 s coast, a 0.15 s frame delay and the 0.55 m blind strip; 4000 Monte Carlo
approaches to a wall from 1.0 m, run-on varied +-30 %):

| foot error | rests under 0.10 m | rests over 0.10 m | touches | mean rest gap |
|---|---|---|---|---|
| lens model, 0.10 r^2 m (0.10 m at 1 m, 0.03 m at 0.55 m) | 81.3 % | 18.7 % | **0.0 %** | 0.079 m |
| flat +-0.10 m (the pessimistic reading of the real error) | 38.4 % | 58.0 % | **3.6 %** | 0.105 m |

Said plainly: with the foot's error at the flat +-0.10 m, the rover rests **under 10 cm only 38 % of the time** (mean 10.5 cm) and **about 1 approach in 28
touches**. With the lens model's error (small at the near range where the last frames come from) it rests under 10 cm in 4 of 5 approaches and does not
touch. The truth for the real camera is between the two and is not measured: the real-floor numbers of `2026-12-09-camera-stops-real.md` give the foot's
error at 0.55 to 0.77 m, not the error of a foot remembered across the strip. The 10 cm figure is the aim the setting enforces, not a promise.

Also in `test_explorer_camera` (12 runs each, `near_wall_test`, the explorer driving at a wall): lens-model error: 12 of 12 stopped on the camera, 9 of 12
rested inside 0.10 m, none touched, closest 0.062 m, farthest rest 0.122 m. Flat +-0.10 m: 5 of 12 inside 0.10 m, none touched, closest 0.013 m, farthest
0.192 m (the rest is farther when the remembered foot is late; the limit on the check is "at most 3 of 12 touch").

Other tests of the rule: the memory (replacement, the bottom-row bound, the blind strip, no vouching beyond `trust_m`), `AlongHistory`, the rest-gap
validator (0.10 accepted, 0.1011 refused; an Explorer given 0.15 m clamps it and says the setting was refused), the far stop pinned for comparison, and the
gap tests above. There is **no host test of the corridor width on its own** (the plant's corridor is set to 0.10 m half-width in the near tests, and the
mapper's `corridor_half_m` is set from the same two settings in `main.cpp`); that part is untested beyond the twin runs.

## The bins: a picture with no floor (recording `20261210-004214`, 466.7 to 470.4 s)

**What happened.** The last leg of the run: the rover stood about 0.4 m from two storage bins (a dark and a clear plastic one) that fill the picture; no
floor is in view (`pi/slam/testdata/real-bins-nofloor/bins-*.jpg`). The trace has `cam_foot_cm` 0, `cam_vouch` 0, `cam_n` 0 the whole leg. The old rule
(`blind_travel_m` 0.30 m without a vouching frame) let it drive 0.27 m by the estimate at the bins, ending nose-on; no STUCK was raised and the run ended
"blocked (no leg could be driven)".

**What the layer reports today.** Replaying the whole run with the service's settings (so the floor model is the run's own, learned over 466 s) gives, for
every frame from 466.6 s to 470.4 s, the status **"model does not describe the floor"**: the frame is sharp (it is not "blur (turning)") and there is a pose
and a model, but fewer than `mismatch_min` (0.4) of the bands' nearest rows are in the model, which is what a picture with no floor in it, or new floor, or
no light, gives. The frame does not answer (`answered` false), so nothing vouches and nothing is a foot. The explorer used to read that as "no news".
(`status.csv` in the testdata has the statuses; `test_camera_range` decodes the four kept frames and checks that each is lit and sharp: mean grey 76 to 96 of 255 (limit: 40 to 215), mean horizontal gradient 3.4 to 4.9 grey levels a pixel (limit: at least 1.0). The brightness limits
are loose because they are only there to show the frames are not black or blown out; the half-size grey decode is what the layer sees.) A clip alone does not reproduce the statuses (the model is the run's, learned at
its start: a cut from 456 s learns the bins' own colours from its first frames and says "used"), so the explorer test replays the **layer's recorded
statuses**, one per frame, and the camera test checks the recorded frames.

**What the rule does now.**
1. Nothing certified ahead: the leg is not driven (it stands up to 0.6 s for a certifying frame, then ends).
2. Frames with "model does not describe the floor" are counted per leg (a followed frame resets the count; a blurred one does not count either way): three
   in a row, with the head centred, are a **no-floor stop**: `camera_nofloor_stops` is counted, the way ahead is marked occupied (an object at 0.30 m from the
   lens, inside the strip, in a capsule as wide as the corridor), the leg does not advance, and the planner, which now has the mark, turns the rover to
   another frontier (the same quick station and the same back-off as any camera stop). It applies whatever the leg had certified: something that fills the
   picture is closer than any floor remembered.
3. Test `bins_test` (`test_explorer_camera`): the recorded statuses with a leg planned along the bins: the rover goes **0.000 m ahead** (the real rover
   0.27 m), one no-floor stop, one no-go mark, no leg done, the log says "no floor in the picture"; an all-blur camera never moves the rover (path 0.000 m,
   6 blind legs); a leg that had 0.30 m of certified floor and then no-floor frames goes 0.056 m more and stops.

**The price (and why it is small on the real floor).** Not every "model does not describe the floor" is a wall: new floor and a lit-up or dark carpet give
it. Replaying the three real recordings with the service's settings, **18 of 100 legs had three such frames in a row, and all 18 ended in a real camera stop
of the old rule 0.56 to 0.71 m from a real object** (the bins' recording 6 of 44, 233118 4 of 21, 234020 8 of 35; 12 of them within 0.6 s of the leg's start).
The new rule stops those legs at the same places, not earlier ones, on this floor. On a floor where the picture often fails for another reason it would add
no-go marks that the second look (`second_looks`) forgets and the per-object count gives up; it is the cautious direction.

**`far` is the old rule** and keeps its 0.30 m allowance and neither of these two. It is for comparison, and should not be used on the floor.

## Repeated objects

From the two recordings (`tools/camera_repeats.py`, the stops' feet joined within 0.35 m): 15 stops at 11 objects (233118) and 27 stops at 8 objects
(234020): **8 stops at one object, 7 at another, 4 at a third, 3 at a fourth.** Why:

- A camera stop fired at any time a foot was inside about 0.72 m of the lens, **whatever the leg's own end**. 28 of the 42 stopped legs had travelled under
  0.2 m, 16 of them 0.02 m or less (they stopped where they started): the rover had backed off to 0.7 m and swept, the planner, whose map holds only the
  foot's one cell, sent it to the frontier beside the object (which lies within 0.7 m of where it stood), and the next leg stopped at once.
- The planned end of 35 of the 42 stopped legs was **short of the object** (their end farther than 0.146 m from the foot, `camera_repeats.py --replay`
  below): the stop took legs that would not have gone near it.
- The existing guard, "two range stops in a row give the frontier up" (`range_in_row_`), never fired: a leg completed between two stops resets it.
- The floor beside and behind an object never got certified, because a rover that stops 0.7 m away has the object between the lens and it.

Fixed in the same area: (a) the close approach itself removes the first two causes (the legs run to their planned end, the rover reaches 0.10 m and the
sweep from there sees beside the object), (b) the corridor is the body's width, so an object beside the path is not an object in it, and (c) a **per-object
count** (`ExploreConfig::object_giveup` 2, `object_r_m` 0.35, `ExploreStats::object_giveups`): the second camera stop within 0.35 m of the same place gives
up the frontier that sent the rover there, whether or not a leg was completed in between. Test `repeat_test` (a pole the map does not know, every frontier
past it): the count fires (2 frontiers given up by it) and nothing touches; **it does not reduce the number of stops in that scenario (9 stops either way)**
because the existing guard also ends it there. The twin cannot show more (its walls are not the real floor's chairs). I could not establish that (c)
helps on the real floor; (a) and (b) are what the replay supports.

## Replay on the two real recordings

`python3 -I tools/camera_repeats.py REC... --replay`: for each recorded camera stop, from the foot the rover stopped at (the nearest view the recording has;
the rule remembers it from the first frame that sees it, so the place it acts on is the same or better), where the new rule would have stopped the leg and
how much farther it would have let it go. **A replay cannot show the new driving**: the rover would be elsewhere, the frames different, and the second leg
unknowable. It shows the rule's limit on the leg as it was planned.

- Trigger 0.146 m from the front (rest gap 0.08 + 0.33 s of 0.20 m/s), body front 0.10 m ahead of the axle.
- **20261209-233118: 13 of 15 stopped legs would have been driven to their planned end; 20261209-234020: 22 of 27.** The other 7 would have gone 0.11 to
  0.73 m farther (the foot's near side less the trigger) and stopped there.
- The legs' extra travel over the old stop: +0.08 to +0.73 m, median +0.30 m. Where a leg completes (35 of 42), the object's near side is 0.16 to 0.67 m
  (median 0.40 m) beyond the planned end: the planner, not the stop, then decides how close the rover gets, so a leg planned to a frontier 0.4 m short of
  the object ends there. The 10 cm rest happens when a leg's own target is at the object, and the new rule no longer cuts the legs that were aimed
  past or beside it.
- The 16 legs that the old stop ended within 0.02 m of their start (they went nowhere) all complete or go 0.11 to 0.73 m on in the replay.
- Full tables are the tool's output (`tools/camera_repeats.py`, new, prints them).

## Twin: before and after (camera-only, `lab_norange`, 420 s, eight seeds, the same as `2026-12-09-camera-stops-real.md`)

Before: `origin/main` at this change's base (far stop, planner clearance 0.18), `slam_body_half_mm` not present. After: this change, `near`, **half-width 100
(the twin's chassis), margin 17** (clearance 0.117 m), rest gap 80, front 100. The twin is real-time and not repeatable: expect about +-5 points of coverage
between identical runs. Contacts are the harness's (clearance <= 0 of the 0.10 m body circle against the world's surfaces), with the speed at the contact.

Means over the eight seeds (`python3 -I tools/explore_rate_table.py DIR...`; "legs done" is the explorer's own count of legs driven to their end):

| | before (far stop, 0.18 m clearance) | after, first version (near, remembered floor, no bins rule) | **after, final (near + certified floor only + no-floor stop)** |
|---|---|---|---|
| coverage, % of the reachable floor | 45.0 | 44.1 | **47.8** |
| path, m (true) | 6.79 | 5.47 | **5.83** |
| legs | 30.2 | 26.5 | **35.8** |
| legs completed | 11.9 | 14.1 | **11.1** |
| range stops per run (camera) | 8.6 | 2.4 | **11.0** (of which no-floor stops 5.4, from the logs) |
| contacts | **1** (seed 2, 0.094 m/s, clearance -0.7 mm) | 0 | **0** |
| nearest approach to a wall, cm (the closest seed) | -0.1 | 15.3 | **13.3** (seed 2) |
| false free, % of free cells | 6.7 | 6.9 | **6.8** |
| runs ended early | 1 (seed 3, 249 s: "open floor the camera could not certify") | 1 (seed 8, 160 s, same reason) | **0** |

Final, per seed (sim s, coverage %, path m, legs, contacts, false free %, nearest cm): 1: 421, 45.8, 6.36, 37, 0, 4.0, 34.7; 2: 420, 48.4, 5.74, 35, 0, 11.0, 13.3;
3: 420, 39.9, 4.40, 38, 0, 3.6, 44.7; 4: 421, 52.6, 5.69, 33, 0, 7.4, 41.0; 5: 421, 46.5, 6.02, 35, 0, 6.8, 35.5; 6: 421, 49.4, 5.71, 40, 0, 4.8, 36.0;
7: 421, 52.4, 7.05, 38, 0, 1.2, 25.8; 8: 420, 47.4, 5.67, 30, 0, 15.7, 19.5. Before, per seed: coverage 41.5, 49.4, 36.7, 50.1, 47.3, 48.5, 47.0, 39.3.

What it says, and what it does not:

- **Contacts did not rise: 1 before (one scrape of a wall at 0.094 m/s), 0 after.** One contact in eight runs and none in eight is not a difference the
  twin can resolve.
- **Coverage is up by 2.8 points, which is inside the +-5 points the twin varies between identical runs.** The path is shorter (5.8 vs 6.8 m) and the
  legs are more numerous and shorter (36 vs 30). I do not claim an improvement in coverage; I claim no loss, and no early ending of the kind seen in
  seeds 3 (before) and 8 (first version).
- **The number of legs completed did not rise in the final version (11.1 vs 11.9).** The first version raised it (14.1) with a quarter of the stops;
  the final one adds the no-floor stop, which fired 5.4 times a run on the twin (1 to 13), and each is a stop that ends a leg; the legs are more numerous
  because each such stop ends one and the planner starts another. I did not look at which twin pictures they were (close blank walls are my guess, not
  something I checked), nor whether they were right to stop.
- **The nearest approach to a wall is 13.3 cm, not 10 cm or less.** On the twin the legs end where the planner puts them (it keeps 0.117 m from a marked
  cell with the twin's 0.10 m body) long before a stop's trigger is reached, so the 10 cm rest gap is hardly exercised: the 10 cm number is tested in the
  host tests (where the leg is aimed at the wall), not here. The twin's marked cells also lie 5 to 30 cm in front of the real surface (see the wall
  thickness above), which keeps the rover farther from the true wall than the rest gap.
- False free is unchanged (6.7 to 6.9 %). It was not made worse by driving closer.
- The twin cannot show the real objects (chair legs, boxes, a tub); that is the replay's and the floor's.

## The first real run, 2026-12-10

`slam_camera_stop = near` from the home marker (recording `20261210-175939`): three legs, each ended at once by a camera stop at 0.00 m ("nearest floor end
-0.04 m", "-0.03 m": negative), then "open floor the camera could not certify: 2 frontiers looked at and given up". It never left home.

**Cause** (suspect 2 of the brief; not the tape, which is not in these frames). `ApproachMemory::observe` took a foot on the picture's bottom row
(`at_bottom`: "at or inside the blind strip", a bound and not a place) seen by two frames in a row as a foot AT THE BODY (`foot_s = front_s`) whenever nothing
was remembered, which is every leg's start. The bottom row is not reliable at the rover's own feet: at the leg-2 start (+29.4 s, heading +37 deg) the frames
at 201.31 to 202.0 s boot time (`camera-stop01.jpg`, open carpet and the chair's caster at the lower left) have 9 to 12 bottom-row feet at x = 0.57 to 0.59 m
beside bands clear out to 2.2 m; the stop was born at 201.578 s with range 0.57 m, bearing +3 deg, rover at (0.00, -0.03), pan 0, and the gap to the body's front was
0.000. At +19.2 s (heading +132 deg, `camera-stop03.jpg`) a dark cable crosses the whole bottom of the picture: 21 bands at row 0, no clear band, born at 190.913 s,
range 0.55 m, bearing -8 deg. The stops' negative "floor end" is that placement (the foot is put at the body, the lens is 0.03 m ahead of the front).
The chair leg stop (leg 2 in the report, `nofloor`) is right and unchanged.

The same replay of yesterday's seven recordings (corridor 0.10 m, the stop judged as the explorer does) shows the pattern everywhere: stops at
less than the body's front into a leg that had not moved (the rule `near` would have made; yesterday's runs were `far`): 24 of 34 stops.

**Fix** (`camera_stop.hpp`, `ApproachMemory::observe`). A bound is a stop only where it contradicts floor a frame certified on this leg (the bound is inside the
certified span): the body is at it there. (1) With clear bands in the same corridor it is an object narrower than the corridor beside floor that was followed:
it is no foot, and those bands certify their floor as far as they were followed (a clear gap is taken). (2) Blocked across the whole corridor with nothing
certified out to it, it is a stop only when it holds for `bound_frames` (3) frames in a row (a wall or cable in the blind strip marks and ends the leg as
before); fewer is no foot and certifies nothing, and the leg's own rule applies (stand `certify_wait_s`, then end it as a blind leg: nothing is ever
driven onto floor no frame confirmed). A foot with a place (not on the bottom row) is as before, so the rest gap holds. The foot's place is never inside the body at
birth otherwise: a non-bottom foot is at least 0.55 m from the lens (the blind strip), so no further "inside the footprint" rule was needed.

**Before and after, the stop rule over the recordings' own frames** (a scratch harness, not committed: `tools/camera_stops_run.sh` for the layer's frames, then each leg's frames from the trace's drive phases fed to `ApproachMemory`; per leg, frames from the leg's start, memory reset):

| recording | stops before | after | of which "foot at the body on a leg that had not moved" before / after |
|---|---|---|---|
| 20261210-175939 (today) | 1 (leg 1 of 3 only reproduced; see below) | 0 | 1 / 0 |
| 20261209-233118 | 1 | 1 | 0 / 0 |
| 20261209-234020 | 7 | 2 | 6 / 0 |
| 20261210-001129 | 4 | 2 | 3 / 1 (held 3 frames) |
| 20261210-001645 | 7 | 4 | 5 / 2 (held 3 frames) |
| 20261210-002726 | 5 | 0 | 5 / 0 |
| 20261210-003452 | 1 | 1 | 1 / 1 (2.3 cm in, held 3 frames) |
| 20261210-004214 | 9 | 6 | 4 / 1 (held 3 frames) |

All 10 stops that came after the rover had moved are kept; one is added (`234020` leg 28, a true foot, gap 0.14 m). (With `bound_frames` 4 instead of 3 only
2 unmoved stops remain, but the twin's home-staging test, a real wall in the blind strip, then loses its stop and ends "no leg could be driven".)

**Not established.** The replay's layer statuses differ from the live ones by a frame here and there (the +19.2 s leg's second frame is "model does not describe the
floor" in the replay and "used" live), so that stop is not reproduced by the harness; its frames (190.913 and 191.047 s) show the whole-width bottom foot above.
Why the bottom row reads as foot across half the picture on carpet is the camera layer's and is not touched here. A whole-corridor bottom foot that
does not hold 3 frames ends the leg as a blind leg (no cells marked); one that does still stops at the body: the cable of `camera-stop03.jpg`, if its frames
hold (a real thing across the whole bottom of the picture), may still stop that leg, at 0.00 m. The camera cannot tell it from a flicker except by persistence.
A gap narrower than the body between bottom-row feet is not looked for. The 3 is chosen from these recordings and the twin's wall, not measured on the floor.

## What I could not establish

- The foot's real error across the blind strip (only the lens model and the flat +-0.10 m are tested): so the real rest gap, and how often it touches, is
  between the two rows above.
- The body's length (the front at 100 mm is the repo's figure), and the real chassis width at the wheels (`slam_track_mm` says 180, the owner measured 165).
- The new driving on the real floor: nothing here was run on the rover (it was in use on the floor).
- Whether the per-object count helps on the real floor (only that it fires in the host test).
- How often "model does not describe the floor" is not a wall on other floors (the three recordings: never in 18 legs).

## Settings

| key / option | default | note |
|---|---|---|
| `slam_camera_stop` / `--camera-stop near\|far` | near | far = the old stop, for comparison |
| `slam_rest_gap_mm` / `--rest-gap` | 80 | 0 to 100; over 100 is refused (exit 2 / the conf validator) |
| `slam_body_half_mm` / `--body-half` | 83 | the owner's tape measure of 2026-12-09 (165 mm wide), rounded up; the twin needs 100 |
| `slam_body_margin_mm` / `--body-margin` | 17 | planner clearance and stop corridor are half + margin = 100 mm |
| `slam_body_front_mm` / `--body-front` | 100 (code, twin); 95 shipped for the real rover | the owner's tape, 2026-12-10: 3.75 in from the axle to the front |

In code (not conf): `CameraStopConfig::runon_s` 0.33, `hold_s` 0.4, `certify_wait_s` 0.6, `nofloor_frames` 3, `nofloor_mark_m` 0.30, `see_near_m` 0.60;
`ExploreConfig::object_giveup` 2, `object_r_m` 0.35.

## Deviations from the brief, stated

- Margin 17 mm, not 20 to 30 mm: on the 5 cm grid the clearance is compared with cell centres; 0.100 m admits a cell exactly two cells from a wall, and
  **anything over 0.100 m blocks it**, which closes every gap under 0.25 m. With the owner's half-width 0.083 + 0.017 the planner sits exactly on that edge
  (hence the epsilon in `lim2`). If the real half-width is re-measured above 83 mm, `slam_body_margin_mm` must come down so that the sum stays at 100 mm, or
  the gaps of 0.20 to 0.25 m close again. (The twin runs, 0.100 + 0.017 = 0.117, are over the edge: the twin does not pass gaps under 0.25 m, which is its
  own body plus 5 cm.)
- The rest gap is a setting limit, not a measured outcome (see the touches table).
- The old far stop is selectable and unchanged (its allowance included).
