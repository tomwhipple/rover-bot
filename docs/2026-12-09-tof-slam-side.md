# The time-of-flight sensor, SLAM side (rover-bot#143), 2026-12-09

The Pi side (driver, bus, wiring, the shared `TofFrame`) is `docs/2026-12-09-tof-pi-side.md`, already on main (#145). This is the other half: what the
SLAM does with eight-by-eight ranges, written and proven on the twin before the part arrives. Nothing here has run on the rover. Every number that
comes from the datasheet says so; every number that comes from the twin is the twin's.

## 1. The sensor and where each number comes from

ST VL53L8CX, datasheet DS14161 rev 12 (July 2025) and user manual UM3109 rev 7, read on 2026-12-09.

| What | Value | Source |
|---|---|---|
| zones | 8 x 8 or 4 x 4 | DS14161 features, UM3109 |
| field of view | 45 x 45 degrees (65 diagonal): a zone is 5.625 degrees at 8 x 8, 11.25 at 4 x 4 | DS14161 table 2 (88 % target at 1 m) |
| frame rate | 8 x 8: 1 to 15 Hz; 4 x 4: 1 to 60 Hz | DS14161 |
| range | 2 cm to 4 m | DS14161 |
| range in the dark, 8 x 8, 15 Hz | 4000 mm on 88 %; 1300 to 1500 mm minimum on 17 % | table 19 |
| range in 5 kLux (a window in daylight) | 1100 mm on 88 %; 700 to 900 mm on 17 % | table 19 |
| accuracy, 2.7 sigma | +-11 to 14 mm from 20 to 200 mm; +-5 % from 200 mm to 4 m (+-6 to 8 % on grey in 5 kLux); corner zones up to 4 % worse; 1 to 2 % more for a mounted part | table 20 |
| target status | 5 valid; 6 and 9 half-confident (9: "may be a merged target"); 255 no target; the rest below 50 % | UM3109 table 4 |

The twin's valid flag follows the Pi side's contract: valid is status 5 or 9. Range sd is taken as 1.85 % of the range, floor 4 mm (5 % is 2.7 sigma).

## 2. Geometry (`pi/slam/tof_geometry.hpp`)

Mount (since 2026-12-14, rover-bot#226): the new pan head's design, `docs/pan-head.md`: 0.114 m above the floor (the lens's height), level, 0.023 m ahead of the
head's axis and 0.021 m to its left (the head's own axis is 0.08 m ahead of the axle), yaw offset from the camera a parameter (zero), pitch and roll parameters; the
settings are `slam_tof_ahead_mm`, `slam_tof_left_mm`, `slam_tof_height_mm` (0: the lens's). The record below was written for the old mast's place (0.165 m up,
0.055 m ahead of the axis, on it sideways), and its tables are that place's: the new head's are in
[2026-12-14-new-head-geometry.md](2026-12-14-new-head-geometry.md). The zone (row, column) has its ray at the zone's centre angle; a column's bearing follows the pan.

Where the rows meet the floor at 0.165 m (the old mast; the new head: 0.32, 0.45, 0.77 and 2.3 m), level, 8 x 8 (rows 0 top, 7 bottom; centre angles 19.7, 14.1, 8.4, 2.8 degrees down):

| Row | Depression | Floor at (horizontal) | Slant | Lever of 1 degree of pitch |
|---|---|---|---|---|
| 7 | 19.7 | 0.46 m | 0.49 m | 4.9 % of the range |
| 6 | 14.1 | 0.66 m | 0.68 m | 12 % |
| 5 | 8.4 | 1.12 m | 1.13 m | 12 to 35 % |
| 4 | 2.8 | 3.4 m | 3.4 m | 35 % |
| 0 to 3 | level or up | never | | |

(The twin reproduces these to a few mm: `test_tof.cpp`, "geometry".)

Meaning of a return, `classify()`: **floor** (the slant range is the floor's within a tolerance of 2.7 sigma plus the pitch lever of one degree: the floor
is where it should be: free, never a wall), **obstacle** (nearer than the floor, or a level ray's return below 0.30 m height: something stands on the floor),
**overhead** (a level or rising return above 0.30 m: a desk top, a shelf: dropped, it says nothing about the floor), **drop** (the floor is farther than it
should be, or below: a step down), **none** (status 255), **bad** (not valid). A pitch error enters as s * cot(depression) per radian: 1 degree of
nose-down mis-mount moves the lowest row's floor intercept 4.9 %, the next 12 %, the fourth row's 35 %; so the tolerance widens by that and the
far rows are never used as a cliff check. A mount that is 2 degrees nose-up makes the lowest row see floor 0.51 m, not 0.46 m: this is the first thing to measure on the bench.

## 3. The twin (`sim/tof_model.py`, `sim/rover_twin.py --sim-tof PATH --range-model tof`)

A zone is a cone: 5 x 5 sub-rays through `mj_multiRay`, nearest hit the floor or a geom. A target in the zone answers when
`r / sqrt(share)` (the range at which a target filling the zone would give the same signal) is inside the datasheet's maximum range for its reflectance and
the light (table 19, 17 / 54 / 88 %, dark and 5 kLux, mean of typical and minimum), with a logistic edge so that about 90 % are detections at the maximum. Noise sd
max(4 mm, 1.85 %), 20 % more in 5 kLux; status 5, or 9 when a second target is within 0.2 m or the target fills under half the zone; 255 and range 0 for none.
Shiny geoms (names with mirror, glass, window) answer only within 20 degrees of the normal; dark materials have their own range; the carpet is 0.3.
Modes: 8 x 8 at 15 Hz (the default), 8 x 8 at 5 Hz, 4 x 4 at 10 Hz. Frames are written 400 bytes to a record file, read by `roverslam --sim-tof`, recorded
as `kEvTof` and replayed by `slam-replay` like the sonar and the camera (a recorded run replays to the same map: test).

## 4. The mapper (`pi/slam/tof_map.hpp`)

* A column of 8 zones is folded to one ray (the map is flat): the nearest **obstacle** ends it; failing that a **drop**: free to the last floor zone, and the place
  the floor should be marked lightly (a step down is a wall for the rover); failing both, free as far as the farthest floor zone saw.
* **Free is certified**: a column that saw the floor where it should be at 1.12 m, or a level wall at 3 m with nothing in front of it, frees to there.
  This is what the camera cannot do beyond 1.0 m.
* **Occupied** at the end of an obstacle: the cone's width at that range (so a chair leg a third of a zone wide marks the whole cone: the cone is what is known),
  thickness 2 sigma (at least 0.03 m). Free is written in 0.7 of the cone's half width, so a mark is never cleared by its own neighbour (this took the
  false-free share from 17 to the figure in the table).
* **Floor rows paint no wall**: kFloor never marks.
* **No-target zones**: clear at most 0.30 m (inside which even a 3 % target answers) and nothing beyond: silence at range is an absorbing or shiny
  surface or a window in the sun, and is not free floor. A frame with 90 % or more of the zones silent is "blind" (sun, a mirror at the face): it clears only near.
* Written into the sonar's grid, so the camera's fusion (floor_fuse) applies unchanged. Frames wait (a 16-deep ring) for the pose at their stamp
  (middle of the read: -33 ms at 15 Hz); a beam turning faster than 60 degrees a second marks nothing, faster than 150 frees nothing.

Cost: 64 zones are folded to 8 columns (about 0.6 ms for 8 columns including the wedge on mira: measured 17 us a frame from the unit
benchmark) and the wedges are integer segment loops over the cone's cells. On the Pi, the repo's ratio (mira to Pi 5 about 8 to 12 times: the frame
renderer 0.4 ms on mira, 3 to 5 ms on the Pi) puts a frame at about 0.2 ms, 15 frames a second at about 3 ms per second: 0.3 % of a core. NEON would not pay at this
size (64 lanes of u16, one pass; the wedge is a scatter), so none is used; a frame of 64 zones is 400 bytes and the ring is 6.4 kB. Not measured on the Pi.

## 5. The explorer and the two instruments (`pi/slam/tof_stop.hpp`, `explorer.hpp`)

`slam_range_sensor = tof`, or `auto` when the sensor's reader reports a source; the real rover's default stays the camera until the part is fitted and proven.

**Stop and slow.** The sensor ranges from 2 cm: it has no blind strip. The trigger is `rest_gap + sensor lead + run-on`: the rover is to come to rest 0.08 m
from the obstacle's face (the owner's rule: not over 0.10 m, clamped), the sensor sits 0.035 m ahead of the body's front, the run-on is the close approach's `runon_s`
(0.33 s of the speed it really drives: 0.066 m at 0.20 m/s): **0.18 m from the sensor at 0.2 m/s**. Since the close approach merged (3cef229, #123) the numbers are main's,
not the sensor's own: `main.cpp` sets the sensor's rest gap from `slam_rest_gap_mm`, its front from `slam_body_front_mm`, its run-on from the camera's `runon_s`, and the mapper's
corridor and the explorer's stop corridor from `slam_body_half_mm + slam_body_margin_mm` (the planner's clearance); the sensor's lead over the bumper (0.035 m) and the drop's 0.45 m stay the sensor's. Two frames in a row must say stop. A slower sensor adds its period: 8 x 8 at 5 Hz and 4 x 4 at 10 Hz
widen the run-on by the extra frame periods, measured from the frames' own spacing (without it a 5 Hz sensor hit a wall in the first run of the old binary).
The sensor's error near is +-11 mm and 5 % farther: +-2.5 cm at 0.5 m: inside the 0.08 m gap.
**A drop** in the body's corridor (0.16 m wide) stops at 0.45 m plus the run-on (the lowest row first sees the floor at 0.46 m): a stop and a no-go mark.

**Who certifies what, and how the two stops combine.** The nearer of the two stops wins, and each decides what only it can see:

| What is in the way | Whose stop | Distance |
|---|---|---|
| a wall, a box, a leg wide enough for a zone, anything standing in the corridor and in a zone | the sensor | 0.18 m (at 0.2 m/s) from the sensor |
| the same thing, as the camera's "foot" (a camera foot with a sensor return no farther than the foot plus 0.20 m) | the sensor: the camera's 0.62 m foot stop is not applied (the same object seen twice; the nearer and surer instrument decides how close the rover goes) | as above |
| a cable, a flat dark patch, a board's edge, a thin leg that falls between zones or under the lowest row's reach | the camera | the camera's, 0.72 m |
| the floor's end where the sensor had no target | the camera | the camera's |
| a step down in the corridor | the sensor | 0.45 m + run-on |
| the sensor silent (no frame, blind, no pose) | the camera alone, as before | |

The camera's "cannot vouch" rule is unchanged. **Leg length** comes from what the rays certified (the farthest certified free along the leg, up to the planner's
limits); **station sweeps** shrink: the sweep is a plus and minus 30 degrees fan (half-width <= 30; 45 degree field certifies a wedge at once) and the look-ahead 0.6 to 0.7 m,
not the camera's full circle of short views. "Explored" and the end reasons keep their meaning (frontiers none, no evidence; "open floor the camera could not certify" is
still the camera's phrase and is not said when the sensor certified it).

## 6. The matcher's veto

The sonar vetoed a picture match at a station when its range at the matched heading disagreed with the picture's pose. The depth grid can do it
(an 8 x 8 sweep over a station is a coarse depth panorama: compare the sensor's column minimums at each heading with the matched pose's predicted ones in the map
built so far), but a useful veto needs a chosen tolerance (the pose's error in 5 % of a range) and a measured false-veto rate from real frames. It is **not built**.
Design: at the station, for each matched candidate, rebuild the expected column ranges from the map at the candidate's pose (raycast over the existing log-odds grid),
take the 8 x 8 sweep's nearest-obstacle per column, and veto when more than a third of the columns that both see a wall disagree by more than 0.10 m + 8 % of the range.
Build it when the real sweep has been recorded on the floor (section 8).

## 7. The twin results (lab world, real filter profile, eight seeds, two runs at a time, `nice -n 10`)

Means over eight seeds. Camera only and the sonar: today's main binary (`build/runs/main3`, the old stand-off, run before the camera-stops change landed on
main); the three ToF modes: this branch (`build/runs/final2`, rest gap 0.08 m, period-aware run-on, free cone scale 0.7). Twin runs are real time, not repeatable:
five points of coverage between two runs of one seed. The sim stops at 420 s or when the run ends by itself, so a shorter "sim" is a run that ended (explored, or no leg left).

| | sim s | coverage | path m | contacts | nearest cm | false-free | standing | legs (mean m) | pose error at end cm |
|---|---|---|---|---|---|---|---|---|---|
| camera only (today) | 392 | 44.9 % | 6.5 | 0 | 25.9 (min 8.9) | 4.4 % | 68 % | 26.0 (0.38) | 43 |
| sonar | 348 | 88.1 % | 11.8 | 2 | 8.9 (min -0.1) | 10.5 % | 59 % | 28.5 (0.63) | 47 |
| ToF 8x8, 15 Hz | 330 | 81.7 % | 8.8 | 2 | 11.7 (min -0.0) | 15.0 % | 56 % | 28.2 (0.56) | 43 |
| ToF 8x8, 5 Hz | 383 | 77.0 % | 11.7 | 1 | 10.4 (min -0.0) | 13.5 % | 54 % | 30.9 (0.60) | 73 |
| ToF 4x4, 10 Hz | 405 | 89.2 % | 9.6 | 0 | 11.6 (min 4.7) | 16.2 % | 58 % | 35.1 (0.50) | 45 |

(The 15 Hz row of an earlier binary, before the rest-gap stop and the 0.7 free cone, was 85.3 % coverage, 0 contacts, false-free 17.3 %, nearest 15.3 cm: `build/runs/main3`.
The final binary stops 0.07 m nearer to a wall and so touched twice.)

What it says:
* The sensor roughly doubles the camera's coverage in the same time (45 % to 82 to 89 %) with the legs half again as long and a fifth less time standing; it is as good as the sonar's coverage
  and not better than it. The camera's wall of "nothing nearer than 0.72 m" is gone: the nearest approach is 0.10 to 0.12 m from the body, the camera's 0.26 m.
* **Contacts: three in two runs, all grazes of a thin thing**: ToF 8x8 15 Hz seed 2 twice on the tripod (2 mm and 0 mm deep, 0.02 and 0.05 m/s), 5 Hz seed 5 once on a chair leg
  (0.2 mm, 0.06 m/s). The legs are thinner than a zone and the stop rule has a rest gap of 0.08 m: a leg between two columns at 0.3 m is seen by a column whose cone is 3 cm wide
  there, and the rover's body edge is 0.08 m from it only if the cone caught it. Not fixed here; the camera still marks a leg it sees. The sonar made 2 contacts too.
* **False-free is higher than the camera's** (13 to 16 % against 4 %): the sensor frees along its rays to 4 m where the camera certifies only to 1 m, so more cells are
  freed, a few wrongly (a cone's edge past a leg, a corner). The sonar (10.5 %) is the nearer comparison. Note that these cells are freed, not driven.
* **8 x 8 at 5 Hz** has the worst pose error (73 cm): fewer frames per metre, the same time in the head sweeps. **4 x 4 at 10 Hz** has the best coverage (89 %): a 11 degree zone sees a thin
  leg more often but a wall less sharply; in the twin the sensor's range does not fall with the coarser zone (not established for the real part).
* Stand-off: the five rows above were run BEFORE the close approach merged: the ToF rows with a 0.08 m rest gap and a 0.5 s run-on but the planner's old clearance (0.10 + 0.08 m), the
  camera and sonar rows with the old 0.25 m stop. So those ToF rows stood off the old planner's distance, over 0.10 m.
* **Re-check on main's close approach** (`build/runs/recheck`: 3 seeds per mode, the sensor's stop, corridor and certification tied to main's settings; camera and sonar not rerun):

| | n | sim s | coverage | path m | contacts | nearest cm | false-free | standing | legs (mean m) | pose error cm |
|---|---|---|---|---|---|---|---|---|---|---|
| ToF 8x8, 15 Hz | 3 | 267 | 81.4 % | 6.2 | 0 | 14.0 (min 5.5) | 15.6 % | 59 % | 24.3 (0.57) | 54 |
| ToF 8x8, 5 Hz | 3 | 257 | 78.5 % | 6.2 | 0 | 33.6 (min 6.6) | 9.3 % | 55 % | 21.7 (0.65) | 35 |
| ToF 4x4, 10 Hz | 3 | 346 | 87.4 % | 5.6 | 0 | 14.9 (min 6.7) | 13.6 % | 64 % | 33.3 (0.51) | 34 |

  Coverage did not move from the eight-seed means (81.7 / 77.0 / 89.2 %), contacts are 0 of 9, but this is three seeds: the same seeds in the first table had the contacts in seeds 2 and 5. One run
  ended early: 5 Hz seed 2 at 57 s, coverage 59.7 %, three legs, "13 frontiers, none with a way to them": the new, wider clearance closed the way out of the start in that run (not investigated).
  Runs end earlier than before (267 s against 330 s for 15 Hz): more of them end with "open floor the camera could not certify" or "no leg could be driven" rather than at the time limit.
* **Open: the three graze contacts** (tripod twice, chair leg once, in the eight-seed table). They did not repeat in the re-check, but three seeds cannot show that they are gone; with a 0.10 m clearance
  a thin leg that falls between two zones matters more. Not fixed. To do: a run on the thin-leg world at several seeds, and a look at what the cone caught.

## 8. What the real part must confirm

On the bench:
1. Range and sigma by reflectance (black cloth, grey card, white card, a mirror, glass) at 0.2, 0.5, 1, 2, 4 m, in the lab's light and with a window in sun: table 19 and 20 against the twin's.
2. Valid share by status (5, 6, 9, 255), and what a carpet gives at 0.46 m (the lowest row's floor), 0.66 m, 1.12 m.
3. Pitch and height of the mount from the floor rows' ranges (the pitch is read off the lowest row: 4.9 % a degree); the yaw offset to the camera from one edge.
4. The minimum range (does a wall at 0.05 m, 0.10 m answer valid?), and the sensor's lead over the bumper (0.035 m assumed).
5. The stamp: the frame's end against the head's pan (the -33 ms offset), by sweeping the head across a vertical edge and finding the edge's bearing from each direction.
6. The 5 Hz and 4 x 4 modes: whether the 15 Hz maximum range table applies, and the period they really give on the shared bus.
7. Crosstalk and warm-up: the first frames after power, the temperature drift at 20 minutes.

On the floor: a drive at 0.2 m/s into a wall and a box (the rest gap, against 0.08 m); a chair leg 3 cm and a table leg 4 cm at 1 m (do they answer, with which status); a cable
(the camera must still stop); a step (the drop rule at 0.45 m); a sunlit floor (blind share); a dark rug and a glass door; whether the lowest row's floor
return is stable on the carpet's pile.

## 9. What is not established

* Real ranges for 4 x 4 and 5 Hz modes (the twin takes table 19's 15 Hz figures for all three).
* The cause of the false-free share being higher than the camera's: the cone and the 0.7 free scale reduce it; part of it is a cone's edge (a leg at the edge of a zone), part the twin's
  corner geometry. Not separated.
* The mount's real pitch and height; the floor rows' use as a cliff check depends on it.
* Cables near walls: a cable within 0.2 m of a wall is hidden by the corroboration rule (the sensor's return is the wall's, within the foot plus 0.20 m): not established, the unit tests cover a cable in the open.
* Twin runs are real time and not repeatable run to run: five points of coverage between two runs of the same seed.
* Tied to main's close approach in the code: the sensor's rest gap, front, run-on and corridor. Not re-tied: `drop_stop_m` (0.45 m, the lowest row's floor intercept), the sensor's lead (0.035 m), `corroborate_m` (0.20 m).
* The eight-seed table is from before the close approach and is not repeated; only the three-seed re-check is on main's settings. The camera and sonar columns were not rerun on them at all (the camera alone now comes
  to the rest gap as well: `test_explorer_tof.cpp` "near"): what the sensor adds on main is the certification beyond the camera's 1 m and the stops for what the camera cannot see, and the twin comparison of that is owed.
