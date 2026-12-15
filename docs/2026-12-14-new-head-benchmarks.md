# The new pan head against the old mast on the twin (rover-bot#226, second part)

The twin wears either the old mast (lens 165 mm up, 4.7 degrees up, 50 mm ahead of the pan axis) or the new pan head (114 mm up, level, 27 mm ahead; the VL53L8CX 21 mm to
its left) with `--mount old|new`. The first part (docs/2026-12-14-new-head-geometry.md) made the derived distances follow the mount; this part measures what that
does. Everything below is the simulator: nothing here is the real head, and the real rover is off limits while it is rebuilt.

Read the tables with three cautions.

* The spread between seeds is large (the simulator runs in real time and its threads are not repeatable), and these are 3 to 5 seeds each. A difference of a few
  points of coverage is nothing; the ones that matter below repeat in every seed.
* The twin's front end tracks its plain carpet only just: in a replay of one run the floor fit's frames go from 1396 (old mast) and 2024 (new head) to over 4000 each when
  the corner threshold (`corner_min_eig`, 5.0 on the level model the twin uses) is lowered to 3. Both mounts sit on that cliff; VISION_LOST stops are therefore in every
  table, for both mounts, and say little about the lens's height.
* The exploring runs use the rehearsal profile (`lab_norange`, `lab_tof`): the real rover's constants, the carpet's unequal wheels, the gyro's faults, the floor scale
  1000 that the twin's floor is read with (docs/2026-12-08-pose-corrections.md). That scale was made for the twin's own 0.28 m camera. At the old mast the explorer's path
  reads 1.4 to 2.2 of the true path, at the new head 0.69 to 0.73. Neither is calibrated; see "Retuning".

## The probe's length follows the mount

The known problem of the first part: with the new head's sensor and the probe's lengths "as they are" the sensor certified 0.76 m ahead and the probe needed 0.87 m, so
a clean floor change was never certified and the probe could not begin. `begin_probe` makes the probe (the foot's last range, which in the blind strip is the strip's far
edge, less the lens's lead) + 0.40 m. That already follows the mount: on the new head the strip's edge is 0.297 m, not 0.55 m. The finding came from the test, which gave the
new head the old mast's 0.55 - 0.13 m. With the new head's own numbers (strip 0.297 m, lens 0.107 m and sensor 0.103 m ahead of the axle) the probe is 0.59 m and needs 0.67 m
from the sensor, which is within the 0.76 m it certifies (`probe_tof_new_head_test` in pi/slam/test_explorer_camera.cpp prints "nothing standing (certified 0.76 m, the
probe needs 0.67 m)" and checks `kClear`; with the old strip's length on the new head it checks `kNotCertified`, needs 0.90 m, so the reason stays in the test). The old mast's
tests are unchanged (they use the old numbers by default). No explorer code changed in this part. Main's commit f8fe6d8 (rover-bot#123, merged while this was being
built) then started the sensor's probe 0.40 m past the remembered foot (`mem_.foot_s`), the fix proposed in docs/2026-12-14-probe-tof.md; with the sensor and a measured foot
the length no longer reads the strip's edge at all. The benchmarks below were run on 579dc9d, before that commit: the sensor arms of (b) and (c) did not have it, and
with it the probe may well begin there (it was never offered in my 16 sensor runs). That is the first thing to rerun.

In the twin the probe begins on the new head by the camera alone in 3 of 8 doorway runs (4 probes, 3 crossed, 0 ended by contact) and in 1 of 8 on the old mast (0 crossed);
with the sensor in none of 16 runs, and none was refused by it ("probe not begun, the time-of-flight sensor" never appeared): with the sensor the probe is never offered,
see (c).

## (a) Exploring on the camera alone, lab world, 300 simulated seconds

`explore_run.py lab_norange OUT --mount old|new --seed N --sim-limit 300` (`make explore-run`), one row per run by `sim/mount_bench_row.py`. Stop kinds are counted from
roverslam's log: floor = "nearest floor end", no-floor, bottom row = "something at or inside the blind strip", VL = VISION_LOST (stop and sweep), other = the rest (a
push stop, STUCK, the map changing under the leg, a carried leg). Legs: begun / done.

| mount | seed | coverage % | true path m | legs / done | floor | no-floor | bottom row | VL | other | contacts | end |
|---|---|---|---|---|---|---|---|---|---|---|---|
| old | 1 | 34.4 | 2.1 | 21 / 12 | 0 | 3 | 1 | 1 | 4 | 0 | time |
| old | 2 | 44.5 | 3.2 | 21 / 8 | 0 | 2 | 1 | 8 | 2 | 0 | time |
| old | 3 | 57.6 | 4.1 | 19 / 14 | 0 | 2 | 2 | 2 | 0 | 0 | time |
| old | 4 | 52.4 | 4.1 | 19 / 12 | 0 | 1 | 0 | 6 | 0 | 0 | time |
| new | 1 | 30.1 | 3.8 | 25 / 2 | 2 | 3 | 3 | 11 | 4 | 2 | time |
| new | 2 | 36.2 | 4.4 | 25 / 3 | 1 | 2 | 2 | 14 | 3 | 0 | time |
| new | 3 | 41.2 | 5.0 | 27 / 4 | 0 | 7 | 1 | 6 | 9 | 1 | time |
| new | 4 | 42.2 | 6.5 | 20 / 6 | 1 | 2 | 2 | 4 | 5 | 1 | time |

Means: old 47.2 % coverage, 3.4 m, 80 legs of which 46 done, 0 contacts; new 37.4 %, 4.9 m, 97 legs of which 15 done, 4 contacts. The contacts are grazes (clearance
0 to 3 mm, 0.05 to 0.10 m/s) of the lab's tripod legs, thin objects whose foot is a few pixels wide.

The reference run named in the task (new head, seed 1: 51.7 %, 7.6 m, 24 legs of which 5 done) was not reproduced: the same seed here gave 30.1 %, 3.8 m, 25 legs, 2 done.
Its conditions are not recorded anywhere I could find, and the twin is not repeatable to that degree.

**What stopped the legs that were not done** (new head, all four seeds: 82 of 97 legs; seed 1: 23 of 25): VISION_LOST 35 (43 %), other 21 (the push stop after a
"broke away at level 0.45 to 0.66 (asked 0.40)": 26 and 19 breakaways in seeds 1 and 2 against 0 and 1 on the old mast; STUCK; the map refusing a leg), no-floor 14, bottom row 8, floor end 4.
On the old mast 34 of 80 were not done: VL 17, no-floor 8, other 5, bottom row 4. The camera's own rules (floor end, no-floor, bottom row) account for 26 of the new
head's 82 and 12 of the old mast's 34: the lower camera stops more often by its rules per leg (0.27 against 0.15) but the larger part is the pose. The chain, in the
recordings: the pose reads the new head's travel short (explorer's path over the true path 0.69 to 0.73), so a drive that really moves looks like a drive that does not, the
breakaway rule raises the drive level, and legs end on the push stop or on VISION_LOST (the floor fit refused: 523 of 792 forward measurements in the replay of seed 2).

The same four seeds for the new head at floor scale 1430 (the rehearsal's scale that looked better in two 200 s runs; see "Retuning"):

| new, scale 1430 | seed | coverage % | true path m | legs / done | floor | no-floor | bottom row | VL | other | contacts |
|---|---|---|---|---|---|---|---|---|---|---|
| | 1 | 38.5 | 2.8 | 25 / 2 | 0 | 1 | 3 | 17 | 2 | 0 |
| | 2 | 43.7 | 5.1 | 22 / 5 | 2 | 9 | 0 | 4 | 2 | 0 |
| | 3 | 26.8 | 2.9 | 26 / 3 | 0 | 0 | 2 | 17 | 4 | 0 |
| | 4 | 41.5 | 6.3 | 24 / 5 | 2 | 6 | 3 | 0 | 8 | 0 |

Mean coverage 37.6 % (37.4 % at scale 1000), 15 of 97 legs done (15 of 97): no change. The 200-second runs that had looked better (42.6 and 36.0 % in 200 s, seeds 1
and 2) were the spread of the runs, not the scale. **Not kept.**

## (b) Exploring with `slam_range_sensor = tof`, lab world (`lab_tof`), 300 s limit

The run ends when the explorer has nothing left to do, so the simulated seconds differ.

| mount | seed | sim s | coverage % | true path m | legs / done | no-floor | bottom row | sensor stops | VL | other | contacts | end |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| old | 1 | 300 | 86.3 | 5.0 | 27 / 10 | 1 | 0 | 1 | 10 | | 0 | time |
| old | 2 | 59 | 45.0 | 1.4 | 3 / 2 | 0 | 1 | 1 | 0 | | 0 | open floor not certified, no way to the frontiers |
| old | 3 | 202 | 90.5 | 3.7 | 17 / 4 | 5 | 2 | 1 | 5 | | 0 | open floor not certified |
| old | 4 | 300 | 96.5 | 5.3 | 29 / 6 | 6 | 2 | 1 | 3 | | 0 | time |
| new | 1 | 201 | 79.4 | 6.2 | 17 / 3 | 2 | 2 | 2 | 0 | | 0 | no leg could be driven |
| new | 2 | 177 | 93.0 | 2.1 | 20 / 1 | 0 | 1 | 1 | 7 | | 0 | no leg could be driven |
| new | 3 | 143 | 81.2 | 5.2 | 13 / 1 | 6 | 1 | 1 | 0 | | 0 | no leg could be driven |
| new | 4 | 267 | 85.6 | 4.0 | 27 / 4 | 0 | 0 | 4 | 11 | | 0 | no leg could be driven |
| new, 1430 | 1 | 194 | 93.5 | 3.1 | 22 / 3 | 13 | 2 | 1 | 1 | 2 | 0 | open floor not certified |
| new, 1430 | 2 | 123 | 85.6 | 2.2 | 13 / 1 | 6 | 1 | 1 | 0 | 3 | 0 | no leg could be driven |
| new, 1430 | 3 | 301 | 78.9 | 9.6 | 27 / 3 | 3 | 2 | 2 | 3 | 14 | 0 | time |
| new, 1430 | 4 | 300 | 80.6 | 5.6 | 33 / 4 | 6 | 0 | 3 | 11 | 9 | 1 | time |

(The "sensor stops" column counts log lines of the time-of-flight stop; "other" was added to the row tool after the first eight rows were made and is left empty there.)

Means: old 79.6 % (86.3, 45.0, 90.5, 96.5), new 84.8 %, new at 1430 84.7 %. With the sensor the coverage is the sensor's, a room's worth seen from where the rover
stands, and the mount makes no difference to it; what differs is that all four of the new head's runs (and one of four at scale 1430) ended "no leg could be driven"
(a number of legs in a row stopped by the camera's rules or the push stop) against none on the old mast. The sensor's own stops were 1 to 4 a run on both.

## (c) The doorway and hallway, `lab_hall_home`, `slam_floor_seam = cross`, floor model v2

The command is rover-bot#123's Next 1c (start `-2.4 -0.55 -90`, the doorway's middle 1.2 m before the seam at y = -1.75) with `--mount` added. Two boxes: the narrow
one of #123 (start frame `-0.30,-0.50,2.00,0.50`, 1 m wide: runs often end in the first minutes because the rover turned out of it, "the planner cannot plan" or "no
frontier left") and a wider one (`-0.30,-1.20,2.00,1.20`). Floor scale: old 1000, new 1430. "Hallway" is the twin's truth: the axle south of y = -1.75.

| box | arm | mount | hallway reached | lowest axle y m (4 seeds) | probes begun / crossed / contact | refused by sensor | contacts |
|---|---|---|---|---|---|---|---|
| wide | camera | old | 0 of 4 | -1.24, -1.31, -1.40, -1.36 | 1 / 0 / 0 | 0 | 0 |
| wide | camera | new | 0 of 4 | -1.59, -1.52, -1.38, -1.36 | 3 / 2 / 0 | 0 | 1 |
| wide | sensor | old | 0 of 4 | -1.48, -1.39, -1.34, -1.35 | 0 | 0 | 0 |
| wide | sensor | new | 1 of 4 (seed 1: -1.90) | -1.90, -1.06, -1.44, -1.42 | 0 | 0 | 2 |
| narrow | camera | old | 0 of 4 | -1.21, -1.23, -1.12, -1.21 | 0 | 0 | 0 |
| narrow | camera | new | 0 of 4 | -0.55 (63 s), -1.38, -1.50, -1.42 | 1 / 1 / 0 | 0 | 0 |
| narrow | sensor | old | 0 of 4 | -1.23, -1.16, -1.18, -1.07 | 0 | 0 | 0 |
| narrow | sensor | new | 0 of 4 | -1.61, -1.05, -1.54, -1.06 | 0 | 0 | 0 |

Per run rows (seeds, simulated seconds, vision-lost stops, end reasons) are in `sim/hall_row.py`'s output; the table keeps what the question asks. Together: on the old mast 0
of 16 runs reached the hallway (it did not this morning either, 0 of 8); on the new head 1 of 16 did, by the sensor (seed 1, axle to y = -1.90; one other run of that arm had 2
contacts, not examined). The new head gets 0.15 to 0.2 m nearer to the seam (the blind strip is 0.30 m, not 0.57) and the probe begins in 3 of 8 camera runs (against 1 of 8);
3 of the 4 probes crossed. What keeps the rover out of the hallway is not the probe's length any more: the leg ends on the no-floor rule or a VISION_LOST stop before the
probe is offered (rover-bot#123 Next 1c: a no-floor stop is never offered the probe), which is the same on both mounts, and the sensor arm never offers it at all.

## (d) Go home, `home_runs.py --mount old|new`, wall world, 5 seeds

`make home-runs HOME_RUNS_OUT=... HOME_RUNS_ARGS="--world lab_2026_12_07_home_wall --mount M --seeds N --explore-min 4 --record"`, camera alone, the twin profile (floor scale
1650), exploring 4 minutes then GO_HOME. "Parked within 0.15 m" is the truth. Range = the home detector's range from the lens at the first detection of the triangle
(`sim/home_first_seen.py` over home.csv of the recordings; the first column is the detection in the exploring recording, if any, the second is in the Go home recording).

| mount | seed | Go home ended | marker seen | true error m | heading error deg | within 0.15 m | first seen m (exploring / Go home) | nearest detection m |
|---|---|---|---|---|---|---|---|---|
| old | 1 | DONE | yes | 0.119 | 1.7 | yes | 0.84 / 0.90 | 0.55 |
| old | 2 | DONE | yes | 0.040 | 1.5 | yes | 0.94 / 1.09 | 0.62 |
| old | 3 | DONE | yes | 0.214 | 0.8 | no | 0.90 / 1.07 | 0.59 |
| old | 4 | DONE | yes | 0.048 | 3.0 | yes | 1.30 / 0.78 | 0.55 |
| old | 5 | DONE | yes | 0.051 | 1.6 | yes | 0.89 / 1.06 | 0.55 |
| new | 1 | BLOCKED | yes | 0.476 | 155.6 | no | 0.64 / 1.08 | 0.38 |
| new | 2 | DONE | yes | 0.281 | 1.1 | no | none / 0.96 | 0.27 |
| new | 3 | REFUSED: the pose is lost (drift passed its gate) | not in Go home | | | | 0.61 / none | |
| new | 4 | DONE | yes | 0.249 | 1.1 | no | none / 1.00 | 0.28 |
| new | 5 | BLOCKED | yes | 0.388 | 167.3 | no | none / 0.85 | 0.29 |

Found: yes in 9 of 10 (the new head's seed 3 never reached Go home's search). Parked within 0.15 m: old 4 of 5, new 0 of 5. The triangle is first seen at about the same range
(0.64 to 1.08 m new, 0.78 to 1.30 m old), and the new head sees it nearer (down to 0.27 m: the old mast loses it inside 0.55 m, the blind strip, as designed). The two BLOCKED
runs are "no way onto the home marker: the last leg to it could not be driven": in seed 1's log the final leg is stopped by VISION_LOST (twice) and the tries
(`home_final_tries`) run out, the rover ends 0.4 to 0.5 m from the marker at a heading 155 to 167 degrees off. The two DONE runs park 0.25 and 0.28 m away at
the right heading. A twin run with 10 minutes of exploring (seeds 1, 2: 142 s and 143 s of Go home) gave BLOCKED 0.363 m and DONE 0.203 m.

**"No frontier left", then "already home".** I did not reproduce it: 5 + 2 exploring runs of 4 and 10 minutes of the wall world and 4 of `lab_norange` / `lab_tof` in it
(2 and 2 of each mount, 240 s) all ended on their time limit, "no leg could be driven", or by the home phases. What I could find is where the two messages come from, and
it is not the world or the tool. "explored: no frontier left" is an end the sensor arm reaches at the start: with `slam_range_sensor = tof` the room is seen from where the
rover stands (84 % coverage in 130 to 270 s), and in the narrow doorway box "no frontier left" ended 3 of 4 new-head and 2 of 4 old-mast runs within 70 to 120 s (c). "home: already home" is
`home_already_m` = 0.15 m: a Go home that begins with the pose within 0.15 m of the origin is home by definition (`already_home_test`). A run that ended "no frontier left" before the
rover had left the triangle, or a Go home that comes after an exploring run that never drove, ends there correctly. Nothing is wrong with the world: the triangle is under the start, as
`home_runs.py` expects. If the earlier run was the sensor's (or a short box), that is the explanation; I have no run that shows it was the camera's, and I did not change the
code. To settle it the exact command is needed.

## (e) Map accuracy, `map_accuracy.py run --world lab_home --seeds 1 2 3 --mount old|new` (`make map-accuracy`)

The benchmark's own defaults (the rehearsal's constants, the twin's sonar leading the explorer, the plain carpet). Means over 3 seeds, medians in brackets.

| | old mast | new head |
|---|---|---|
| true path m | 11.4 (11.8) | 12.7 (11.8) |
| end position error mm | 408 (391) | 652 (472) |
| end heading error deg | 2.3 (2.8) | 3.5 (4.3) |
| max position error per m driven mm | 50 (40) | 64 (73) |
| drive scale (estimate / truth) | 0.92 (0.95) | 0.87 (0.89) |
| station pose error, mean mm | 329 (254) | 446 (341) |
| error over stated sd, position, whole run | 1.12 (0.90) | 1.74 (2.05) |
| map, raw median / 95 % mm | 142 / 474 | 142 / 487 |
| map, aligned median / 95 % mm | 40 / 236 | 69 / 316 |
| true surface in reach mapped % | 22 | 30 |
| free cells in solids % | 4.8 | 5.0 |
| loop: late pairs median mm | 399 | 402 |
| home fixes applied | 0 (1 run) | 1 (1 run) |

The new head's pose error is about 1.5 times the old mast's (the doc's floor error 1.45 times), its filter is over-confident (1.7 to 2 against 1.1 to 0.9), and the map is as
blurred but less aligned. It maps more of the surface in reach (30 against 22 %), probably because it sees floor from nearer.

## What got better and worse with the lower camera

Better: the floor is seen from 0.30 m (the rover gets 0.15 to 0.20 m nearer the doorway seam; probes begin by the camera in 3 of 8 runs against 1 of 8); the triangle is seen down to
0.27 m; more of the nearby surface is mapped; with the sensor the coverage is the same (the sensor's reach is not the camera's).

Worse (camera alone): coverage 37 against 47 % on the lab, the legs done 15 of 97 against 46 of 80, four tripod-leg grazes against none; pose error 1.5 times; Go home parks
within 0.15 m in 0 of 5 against 4 of 5, with 2 of 5 not arriving; with the sensor, runs end "no leg could be driven" in the lab. Most of that is the pose under-reading the
travel (and the floor fit's refusals), not the camera's stops: the lower camera sees the floor at a flatter angle, the same carpet gives fewer usable corners per row,
and the floor error at a distance is 1.45 times as big.

## Retuning

The tuned items the record lists (docs/2026-12-14-new-head-geometry.md): `trust_m`, `err_m`, `blind_travel_m`, the bottom-row rule, the certified band's upper end, the probe's
length, the look-round's rows, the staging distance. What the runs show:

| item | before / after | what the runs say |
|---|---|---|
| probe length | the test used 0.82 m (0.87 from the sensor), "not certified" / the mount's 0.59 m (0.67 from the sensor), certified, kept the old mast's 0.82 | **changed (the test); the explorer already followed the mount** |
| `trust_m`, `err_m`, `blind_travel_m` | 1.0, 0.10, 0.30 | stops by kind: floor end 4 and bottom row 8 stops in 97 legs on the new head (1 and 4 in 80 on the old mast); the legs the camera's rules end are a small part of those not done (26 of 82). Contacts: 8 on the new head in all the exploring runs (4 grazes of thin tripod legs in (a), 1 in (b), 3 in (c)), 0 on the old mast. That could be the foot error (1.45 times), but 4 grazes at 0.05 to 0.1 m/s with 0 to 3 mm of clearance do not say which of the three; not changed |
| the bottom-row rule, the certified band's upper end | | bottom-row stops 8 against 4 in all, which is two a run on both; the map's false free cells 0 to 23 % on the new head, 7 to 16 % on the old mast: no pattern; not changed |
| look-round rows, staging distance | | not examined by a run that fails there: the new head's Go homes that fail do so on the last leg (VISION_LOST), after staging. Not changed |
| the twin's rehearsal floor scale for the new head | 1000 / 1430 | tried: the explorer's path over the true path went from 0.73 and 0.72 (seeds 1, 2) to 0.80 and 0.96 and the coverage over 4 seeds did not change (37.4 and 37.6 %, 15 and 15 of 97 legs done). **Not kept** |

So nothing in the list was retuned: no run shows one of the listed items to be the broken one, and a retune without that would be a guess that changes the real rover's
behaviour. What the runs do show is not on the list: **the front end's corner threshold on the twin's floor** (a replay of one new-head run with `slam-replay --param
corner_min_eig=3.0` gives 4321 floor-fit frames against 2024, 815 forward measurements used against 269 and VISION_LOST 0 against 14; at 2.0 and 1.0 the same; at 8.0 none; the old mast's
replay moves the same way, 1396 to 4388 frames). The shipped value (0.3 on the pan-mounted camera of the real rover, 5.0 on the level model the twin uses) is not a setting. The
twin's `slam_cam_mount = pan` with the new head's zero mount values was tried in 2 runs and was not better (40 breakaways, the run ended at 185 s). Whether the real floor needs
a different threshold at 114 mm is a floor session's question; making it a setting is a code change for the next part.

## The two twin tests

`sim/tests/test_go_home_twin.py` and `sim/tests/test_home_trail_twin.py` stay on the old mast (`slam_drive.OLD_MOUNT_*`, as the first part left them). Reasons: they run
the `home_mid` world with the sonar on (the real rover has none now) and thresholds of 0.40 m / 20 degrees and "must end DONE, parked, marker seen"; batch (d) at the new head
is 2 DONE of 5 in the wall world, at 0.25 to 0.28 m, 2 BLOCKED and 1 refused, so a test with thresholds from (d) would fail on 3 of 5 seeds and would have to be loosened to
nothing. They move when the Go home's last leg survives VISION_LOST on the new head's floor.

## What was not done, and what only the real rover can settle

Not done: the retune of `trust_m`/`err_m`/`blind_travel_m`, the bottom row and the certified band (no evidence for a direction); the front end's corner threshold as a setting;
a calibrated floor scale for the rehearsal at either mount (the path ratio from the explorer's own `path_m` includes the noise of the pose at rest: not a clean measure; the
measure that worked in the first part was the pose's smooth steps over the truth); the sensor's own probe in the twin (it was never offered, see (c)); the reproduction of "no frontier
left" then "already home"; the reference run (51.7 %).

Only the real rover: the lens's height (ruler) and the mount calibration; whether the real carpet gives the front end usable corners at 114 mm (the twin's plain carpet is
marginal for both mounts); the real floor scale and the pose's drive scale; the sensor's low edges (docs/2026-12-14-probe-tof.md, bench item 2) and its rows at the real
mount; the triangle's range at taped distances; whether the tripod-leg grazes happen on a real floor with real thin legs.

# 2026-12-14, evening: the twin's real-rover profile runs the real rover's mounted camera model; the rerun of the benchmarks (rover-bot#226, third part)

The brief's reading was that the twin's new-head numbers are an artefact of the twin running `slam_cam_mount = level`, whose floor corners are held to `corner_min_eig` 5.0, where the
real rover (`slam_cam_mount = pan`) holds them to `floor_corner_min_eig_mounted` 0.3. Half of that holds. The two thresholds are as read (pi/slam/front_end.hpp lines 59, 68, 541-542),
the twin did run `level`, and the front end does behave very differently under `pan`; but the corners the lower threshold lets in are no use on the twin's carpet, so the fix is a
setting and the twin's profile keeps its own floor threshold. The numbers follow; everything is the simulator.

## 1. The reading, by replay

One new-head recording (`lab_norange --mount new --seed 1`, 200 s, 2986 frames, made under `level`), replayed through the same front end (`make slam-replay`) with
`--set slam_cam_mount=level|pan` (the mount's angles zero: the new head by design) and the floor threshold of the `--param`:

| camera model | floor threshold | floor corners a frame | floor-fit frames | VISION_LOST | pose's path over the truth (replay) |
|---|---|---|---|---|---|
| level (what the twin ran) | 5.0 | 9.1 | 1091 | 11 | 0.66 |
| pan, zero angles | 0.3 (the real rover's) | 96.0 | 2937 | 2 | 0.34 |
| pan | 1.0 | | 2937 | 2 | 0.34 |
| pan | 3.0 | | 2764 | 5 | 0.40 |
| pan | 5.0 | | 1091 | 11 | 0.67 |
| pan | 8.0 | | 0 | 11 | 1.06 (no floor fit at all) |

So `pan` at 0.3 gives 10 times the corners and 2.7 times the floor-fit frames, and VISION_LOST 11 to 2: the reading holds for the front end. It does not hold for what the filter
makes of them: the floor fit's forward reading per frame, over the 762 frames the truth moved 3 mm or more in (fit / truth, scale 1.15 of the replay), has a median of 0.28 (0.3 to 2.0
thresholds) to 0.30 (4) and 0.29 (5) with a lower quartile below zero and an upper of 0.65 to 0.70, with 722 to 762 of the 762 frames fitted; at 8, 50 frames and a median of 0.13. The
old mast at 5.0 has the fit on 100 of 254 moving frames and a median of 1.14. The corners between 0.3 and 5 add fits, not accuracy: the pose then reads a third of the true path (0.34
against 0.66), and live, `pan` at 0.3 on the new head (200 s, seed 1, `--conf-set slam_cam_mount=pan`): 23.1 % coverage, 9 legs and none done, the explorer's path 1.1 m over the true 4.9 (0.22).
That is also why the two runs of #230's "tried, was not better" were not an answer: they were at 0.3.
Raising the scale to compensate does not recover it (floor scale 1650 and 1300: 0.34 and 0.4 of the path). The old mast, replayed the same way: 0.3 gives 48 floor points a frame against 6 at 5.0, floor-fit frames
4443 against 991, VISION_LOST 4 against 11, the pose at 0.86 against 1.42 of the truth: there the weak corners do help (the old mast's twin pose over-reads at 5.0), and the twin's old-mast
profile keeps 5.0 only to be as it was (a setting now; the old-mast rows below are at 5.0).

What the new head's fit is: its median forward reading is proportional to the height the model is told (replay with `slam_mount_height_mm` 114, 200, 400: 0.29, 0.51, 1.01), as if the lens
were 0.40 m up, but the twin's camera is at 0.114 m (checked: the camera's world position in the MuJoCo model, 0.107 ahead of the axle, 0.114 up), and the bottom rows of the pictures
are not static (mean absolute change between pictures 4 frames apart while driving straight, 4 to 6 grey levels, against 2.0 for the old mast's bottom rows, which are blank). I did not find the cause
(a grazing floor texture at 0.3 to 0.8 m from a 114 mm lens that the renderer samples badly is my guess, not a finding). What can be said: it is the twin's picture and not the threshold, and
whether the real carpet does it is a floor session's question (the real rover's floor fit at the old mast read 0.98 of the tape with no factor).

## 2. The twin's profile after this change

`sim/slam_drive.py` NEW_MOUNT_SLAM and OLD_MOUNT_SLAM now say `slam_cam_mount = pan` (the twin profile honours it: `pi/slam/slam_config.hpp`; the twin's odometry constants stay its own),
the mount's own numbers (`slam_mount_height_mm`, `slam_mount_lens_ahead_mm`, `slam_mount_pitch_decideg`, the axis angles) and the front end's floor threshold as the new setting
`slam_floor_corner_min_eig_milli` (and `slam_corner_min_eig_milli` for the far band; 0 = the front end's own). What differs from what the real rover gets from `pi/rover.conf`'s defaults, and why:

| setting | twin, new head | real rover's default | why the twin differs |
|---|---|---|---|
| `slam_cam_mount` | pan | pan | same |
| `slam_mount_height_mm`, `_lens_ahead_mm`, pitch, roll, axis angles | 114, 27, 0, 0, 0, 0 | the same | same (the new head by design) |
| `slam_cam_height_mm`, `slam_cam_tilt_decideg`, `slam_cam_ahead_mm`, `slam_tof_*` | 114, 0, 107, 23 / 21 / 114 | the same | same (listed because the twin's base profile says its own camera's 267 and the old mast's) |
| `slam_floor_corner_min_eig_milli` | 5000 | 0 (0.3 on the pan mount) | the twin's carpet: the corners from 0.3 to 5 read no travel (section 1) |
| `slam_mount_gain_permille` | 1000 | 1016 | the twin's pan angle is true; 1016 is the old head's servo |
| `slam_range_sensor` | none (camera arm) or tof | auto | the twin has no sonar; the sensor arm is `lab_tof` |
| floor scale | `slam_twin_floor_scale_permille` 1650 (twin profile), the rehearsal's own switch (1000) | `slam_floor_scale_permille` 1150 | the twin's picture (section 1); not a calibration of the real floor |
| `slam_cam_calibrated`, head lag and tau | 1, 10 ms, 190 ms (FAST_HEAD: 0) | 0, measured | the twin's camera is true by construction; its servo is not the real head's |
| odometry profile | rehearsal: the real constants (`--rehearse-real-profile`); Go home and map accuracy: the twin's (`OdomConfig::twin()`: no IMU rest witness, the twin's pan constants, no derotation, mounted head constants 0.985 / 0.07 and the STUCK speed x1.6 not applied) | the real | the twin's motors and gyro are not the real ones |
| gyro | simulated from the truth, no vibration | the IMU | the twin has none |

The old mast's profile carries the pan mount's pitch (up 4.7 degrees as `slam_mount_pitch_decideg = -47`, pan axis vertical, height 165, lens 50 ahead): the twin's head has no tilted pan axis, so the
real mast's axis pitch -2.0 and roll -0.2 degrees and the mount roll 2.3 (`pi/mounts/mast-2026-12-06.conf`) are not modelled; at pan 0 the attitude is the same, off pan zero the real one rolls with the pan.

## 3. The reruns, old mast against new head, on the corrected profile (main 225b603 and this branch)

(a) camera alone, lab, 300 simulated seconds, 4 seeds (`make explore-run EXPLORE_RUN_ARGS="lab_norange DIR --mount old|new --seed N --sim-limit 300"`; stop kinds as above):

| mount | seed | coverage % | true path m | legs / done | floor | no-floor | bottom row | VL | other | contacts |
|---|---|---|---|---|---|---|---|---|---|---|
| old | 1 | 49.8 | 3.3 | 23 / 11 | 0 | 2 | 0 | 11 | 0 | 0 |
| old | 2 | 58.4 | 3.5 | 19 / 12 | 0 | 3 | 1 | 2 | 1 | 0 |
| old | 3 | 57.6 | 4.4 | 19 / 13 | 0 | 0 | 3 | 2 | 1 | 0 |
| old | 4 | 48.4 | 3.2 | 22 / 10 | 0 | 1 | 2 | 7 | 2 | 0 |
| new | 1 | 33.0 | 5.8 | 24 / 2 | 1 | 8 | 0 | 9 | 4 | 1 |
| new | 2 | 45.2 | 5.6 | 23 / 5 | 0 | 3 | 1 | 11 | 3 | 1 |
| new | 3 | 35.5 | 5.9 | 25 / 2 | 3 | 7 | 0 | 12 | 1 | 3 |
| new | 4 | 41.3 | 7.5 | 22 / 3 | 2 | 6 | 2 | 9 | 0 | 0 |

Means: old 53.6 % (47.2 before), 83 legs of which 46 done (80 / 46), 0 contacts; new 38.8 % (37.4), 94 legs of which 12 done (97 / 15), 5 contacts (4). The new head's 82 legs not done:
VISION_LOST 41, no-floor 24, floor end 6, bottom row 3, other 8; the old mast's 37: VL 22, no-floor 6, bottom row 6, other 3. As predicted by section 1 the profile changes little (the front end's floor
corners are the same 5.0), and the gap stays.

(b) with `slam_range_sensor = tof` (`lab_tof`), on main with f8fe6d8 (probe from the remembered foot), 300 s, 4 seeds:

| mount | seed | sim s | coverage % | true path m | legs / done | no-floor | bottom row | sensor stops | VL | other | contacts | end |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| old | 1 | 301 | 87.6 | 6.4 | 26 / 9 | 4 | 2 | 1 | 4 | 6 | 0 | time |
| old | 2 | 301 | 90.5 | 7.0 | 24 / 11 | 6 | 3 | 1 | 3 | 0 | 0 | time |
| old | 3 | 300 | 94.7 | 5.3 | 21 / 14 | 0 | 2 | 1 | 1 | 3 | 0 | time |
| old | 4 | 300 | 91.0 | 5.7 | 24 / 12 | 7 | 2 | 1 | 1 | 1 | 0 | time |
| new | 1 | 300 | 84.3 | 5.2 | 32 / 7 | 3 | 3 | 2 | 6 | 11 | 1 | time |
| new | 2 | 208 | 73.8 | 7.8 | 18 / 3 | 1 | 3 | 1 | 2 | 8 | 1 | no leg could be driven |
| new | 3 | 301 | 79.4 | 10.8 | 30 / 7 | 3 | 0 | 3 | 6 | 11 | 0 | time |
| new | 4 | 301 | 86.6 | 6.3 | 29 / 4 | 2 | 2 | 1 | 14 | 8 | 0 | time |

Means: old 91.0 % (79.6 before: its seed 2 and 3 no longer end early), new 81.0 % (84.8), legs done 46 of 95 against 21 of 109, contacts 0 against 2. "No leg could be driven" ended 1 of 4 new-head runs (4 of 4 before).
The probe from the remembered foot did not begin in any of the 8 runs ("probes" column of the row tool: 0).

(c) the doorway world `lab_hall_home`, wide box, `slam_floor_seam = cross`, floor model v2, 4 seeds, camera and sensor:

| arm | mount | hallway reached | lowest axle y m (seeds 1 to 4) | probes begun / crossed / ended by contact | refused by the sensor | contacts | ends |
|---|---|---|---|---|---|---|---|
| camera | old | 0 of 4 | -1.10, -1.28, -1.30, -1.31 | 0 | 0 | 0 | time x4 |
| camera | new | 0 of 4 | -1.29 (84 s), -0.77, -1.46, -1.60 | 1 / 1 / 0 | 0 | 2 | time x3, "the planner cannot plan" (seed 1) |
| sensor | old | 1 of 4 (seed 4: -2.02) | -1.46, -0.61 (113 s), -1.33, -2.02 | 1 / 1 / 0 | 0 | 0 | time x2, "open floor the camera could not certify" x2 |
| sensor | new | 1 of 4 (seed 3: -1.95) | -1.54, -1.45 (263 s), -1.95, -1.67 | 2 / 2 / 0 | 2 | 0 | time x3, "no leg could be driven" (seed 2) |

Floor scale: the rehearsal's own 1000 at both mounts (the first part ran the new head at 1430). Against the first part: the probe now begins with the sensor (it never did in 16 runs
before f8fe6d8): 3 probes in 8 sensor runs, all crossed; two of them were then refused by the sensor ("probe not begun, the time-of-flight sensor", one in each of the new head's seeds 1 and 3, at the next no-floor stop) and
the hallway was reached in 2 of 8 sensor runs (one for each mount) against 1 of 16 before. The camera arm reached it in 0 of 8 (0 of 8 before). The new head's camera reaches y -1.6 at best, 0.15 m nearer the seam than the old mast (-1.31), as before.

(d) Go home, wall world (`home_runs.py --world lab_2026_12_07_home_wall --mount M --seeds 1,2,3,4,5 --explore-min 4 --record`), the twin profile:

| mount | seed | Go home ended | true error m | heading error deg | within 0.15 m | triangle first seen m (exploring / Go home) | nearest detection m |
|---|---|---|---|---|---|---|---|
| old | 1 | DONE, parked on the marker | 0.088 | 0.0 | yes | 0.85 / 0.98 | 0.59 |
| old | 2 | DONE, parked on the marker | 0.026 | 0.2 | yes | 0.86 / 1.17 | 0.62 |
| old | 3 | DONE, parked on the marker | 0.301 | 1.8 | no | 0.82 / 1.19 | 0.61 |
| old | 4 | DONE, parked on the marker | 0.045 | 0.6 | yes | 0.86 / 1.01 | 0.58 |
| old | 5 | DONE, not seen: parked at the origin by the pose | 0.067 | 0.4 | yes | 0.95 / 1.34 | 0.59 |
| new | 1 | DONE, not seen: parked at the origin by the pose | 0.224 | 2.7 | no | 0.92 / 1.10 | 0.27 |
| new | 2 | DONE, not seen: parked at the origin by the pose | 0.510 | 0.7 | no | none / 1.10 | 0.42 |
| new | 3 | DONE, not seen: parked at the origin by the pose | 0.246 | 2.6 | no | 0.94 / 0.92 | 0.30 |
| new | 4 | BLOCKED: the last leg could not be driven | 0.422 | 155.2 | no | 0.83 / 0.95 | 0.32 |
| new | 5 | BLOCKED: the last leg could not be driven | 0.793 | 178.4 | no | none / 0.85 | 0.70 |

Parked within 0.15 m: old 4 of 5 (4 of 5 before), new 0 of 5 (0 of 5). The floor fit exists in 178 of 3590 frames of the new head's Go home of seed 1 (750 of 3590 for the old mast); its final leg was stopped by VISION_LOST at
once, then the 7 steps of the search lost it again at every pivot. See "The final leg" below if the fix is in this stack.

(e) map accuracy, `make map-accuracy MA_WORLD=lab_home MA_SEEDS="1 2 3" MA_ARGS="--mount M"`, means over 3 seeds (medians: see the logs):

| | old mast | new head |
|---|---|---|
| true path m | 12.1 | 10.5 |
| end position error mm | 562 | 657 |
| end heading error deg | 1.7 | 7.1 |
| max position error per m driven mm | 47 | 66 |
| drive scale (estimate / truth) | 0.885 | 0.899 |
| station pose error, mean mm | 196 | 314 |
| error over stated sd, position, whole run | 1.07 | 1.36 |
| map, raw median / p95 mm | 59 / 260 | 52 / 357 |
| map, aligned median / p95 mm | 55 / 226 | 45 / 270 |
| true surface in reach mapped % | 42 | 39 |
| free cells in solids % | 3.9 | 4.2 |
| loop: late pairs median mm | 338 | 393 |

Against the first part's table (old 408 mm, 0.92; new 652 mm, 0.87): the end error is now 562 against 657 mm (the old mast is no better than the new head's on 3 seeds; the spread is the seeds'), the drive scale 0.885 against 0.899,
the per-metre error 47 against 66 mm: the new head's pose is about 1.4 times the old mast's in error per metre driven, as in the first part (1.45 expected from the floor geometry).

## 4. What each of the three failures is, after the rerun

* **Grazes of the tripod's legs** (5 contacts in 4 camera runs, 2 in the sensor runs, 0 on the old mast): `sim/contact_trace.py` on each shows the same thing: the leg is a measured foot down to 0.34 m from the lens, then its foot sits on the picture's bottom
  row (30 cm, the blind strip's edge 0.297 m) and from there the rule has the rover's own travel to go on; the stop is 14 cm from the body's front, so about 0.17 m of travel is still to come, which the pose, reading 0.57 to 0.68 of the true path in
  these runs (`sim/odom_vs_truth.py` over the recordings), counts as 0.10 m: the body touches the leg at a clearance of -1 to +0 mm and 0.06 to 0.13 m/s. The bottom-row rule is not wrong at the new geometry; the pose's scale is. The fix and its
  rows are in the next pull request (the rehearsal's floor scale for the new head).
* **"No leg could be driven" in every sensor run**: 1 of 4 now (seed 2 at 208 s, after 18 legs of which 3 done, 8 "other" and 2 VISION_LOST). With the probe-from-the-foot commit and the corrected profile the 4 of 4 of the first part are not reproduced; not examined further.
* **Go home's final leg**: VISION_LOST stops it at once and the 7 steps of the search that follows (above); the change and its rows are in the pull request "Go home: the final leg goes on at the creep when the camera loses the floor".

The corner threshold was also tried live as the brief's reading suggests, as a setting on the new head (`--conf-set slam_floor_corner_min_eig_milli=3000`, camera alone, 4 seeds, 300 s): coverage 12.0, 25.9, 16.0, 24.6 %
against 33.0, 45.2, 35.5, 41.3, the runs ending at 49, 128, 139 and 159 s ("open floor not certified", "pinned", "no leg could be driven", "open floor not certified"), 0 legs done in 3 of 4 and 3 of 32 in all: worse, as section 1 predicts.

## 5. What is not done

* The cause of the new head's floor fit reading a quarter of the travel (section 1): the twin's picture at 114 mm, unexplained. The retune list (`trust_m`, `err_m`, `blind_travel_m`, the bottom row, the certified band, the look-round rows, the staging distance): nothing broken
  by a run in these tables that is not the pose's scale or the front end's, so nothing retuned.
* The two twin tests (`sim/tests/test_go_home_twin.py`, `test_home_trail_twin.py`) stay on the old mast: batch (d) at the new head parks 0 of 5 within 0.15 m. See the final-leg pull request.
* "No frontier left" then "already home" (not reproduced, as in the first part).

# 2026-12-14, night: Go home's final leg goes on at the creep when the camera loses the floor (rover-bot#226, fifth part)

**The cause.** In table (d) above the new head's Go home ends with the triangle seen but not reached: the final leg is stopped by VISION_LOST (8 frames with no camera measurement) and the explorer sweeps in place, which leaves the pose
where the leg stopped and the search that follows starts from there. The triangle is seen from 0.27 to 1.08 m at this head, so the last 0.3 m of the final leg is on the blind strip, where the floor fit does not exist by construction.

**The change.** `pi/slam/explorer.hpp`: on the final leg, a VISION_LOST does not stop and sweep; the leg goes on at the creep (the blind mode's speed) for the travel left to the marker, by the pose. Unit test
`home_final_vision_lost_test` in `pi/slam/test_explorer_home.cpp` (it fails without the change: the leg ends in a sweep; it passes with it).

**Rows (d), Go home, wall world, new head, twin profile, 4 minutes of exploring first, parked = true error under 0.15 m:**

| seeds | before | after |
|---|---|---|
| 1 to 5 | 0 of 5 (table (d) above) | 4 of 5: 0.358 (marker not seen), 0.067, 0.024, 0.041, 0.056 m |
| 6 to 8 | 1 of 3: 0.354 (not seen), 0.412 (not seen), 0.044 | 2 of 3: 0.009, 0.603 (not seen, reported 0.557), 0.045 |
| all 8 | 1 of 8 | 6 of 8 |

The two misses after (seeds 1 and 7) are runs where the marker was not seen: they park on the pose alone (true error 0.36 and 0.60 m).

**The two twin tests** (`test_go_home_twin.py`, `test_home_trail_twin.py`) stay on the old mast. They require the marker SEEN and a park within 0.40 m; the new head fails that in 2 of 8 runs, which a gate cannot carry
(the tests retry once; the second run would fail in about 1 in 16). They move when the pose's drift on the carpet at this head (section 1, the floor fit's quarter reading) is understood.

# 2026-12-14, night: the rehearsal's floor scale at the new head (rover-bot#226, fourth part)

**The cause.** The rehearsal (`explore_run.py`, `lab_norange` and `lab_tof`: the real rover's odometry constants on the twin's sensors) reads the floor with `slam_floor_scale_permille`, the rehearsal's own switch, 1000. At the new
head that reads the travel at 0.57, 0.67, 0.63 and 0.58 of the truth (`sim/odom_vs_truth.py`, the pose's path over the twin's truth, seeds 1 to 4 of table (a) above; the replays of the same recordings at 2600 read 0.88, 0.97, 1.03 and 0.94).
The tripod-leg grazes come from that: the leg is a measured foot to 0.34 m from the lens, then on the picture's bottom row at 0.30 m (the blind strip's edge is 0.297 m); the stop is 14 cm from the body's front, so about 0.17 m of
travel is still to come on the pose, and a pose that counts 0.17 m as 0.10 m lets the body touch the leg (`sim/contact_trace.py`: clearance -1 to +0 mm at 0.06 to 0.13 m/s). The bottom-row rule and the stop's lead are not wrong
at the new geometry (they are as the blind strip is: 0.297 m); the pose's scale is. The old mast, which reads 1.4 to 1.8 of the truth at any scale from 600 to 1000 in replay (the over-read is not the floor fit's), has no grazes for the opposite reason.

**The change.** `slam_drive.NEW_MOUNT_SLAM` carries `slam_floor_scale_permille = 2600` (the rehearsal's switch; the twin's own profile ignores the key). A setting for the twin only, 0 lines of the rover's code. 2600 from a replay sweep on the four recordings
(1000, 1500, 2000, 2600: 0.57 to 0.68, 0.66 to 0.76, 0.74 to 0.88, 0.88 to 1.03); 3000 would be at the settings' limit.

(a) camera alone, new head, 300 s, the same four seeds, before (1000, table (a) above) and after (2600):

| | seed | coverage % | true path m | pose path / truth | legs / done | no-floor | bottom row | VL | other | contacts |
|---|---|---|---|---|---|---|---|---|---|---|
| before | 1 | 33.0 | 5.8 | 0.57 | 24 / 2 | 8 | 0 | 9 | 4 | 1 |
| before | 2 | 45.2 | 5.6 | 0.67 | 23 / 5 | 3 | 1 | 11 | 3 | 1 |
| before | 3 | 35.5 | 5.9 | 0.63 | 25 / 2 | 7 | 0 | 12 | 1 | 3 |
| before | 4 | 41.3 | 7.5 | 0.58 | 22 / 3 | 6 | 2 | 9 | 0 | 0 |
| after | 1 | 34.5 | 4.4 | 1.07 | 21 / 6 | 0 | 0 | 4 | 10 | 0 |
| after | 2 | 28.8 (111 s, "pinned") | 2.8 | 0.79 | 8 / 3 | 3 | 0 | 1 | 1 | 0 |
| after | 3 | 42.0 | 4.1 | 1.37 | 25 / 8 | 6 | 2 | 3 | 5 | 0 |
| after | 4 | 37.5 | 5.3 | 0.74 | 24 / 3 | 2 | 1 | 12 | 6 | 0 |

Before: mean coverage 38.8 %, 12 of 94 legs done, 5 contacts, pose path / truth 0.61. After: 35.7 %, 20 of 78 legs done, 0 contacts, pose path / truth 0.99 (0.74 to 1.37; the seed-2 run ended pinned at 111 s, in a corner, on a back-off that did not free it,
so its coverage is short). Coverage did not improve (the spread between the seeds is larger than the 3 points; seed 2's early end is most of it); the grazes went from 5 to 0, the legs done from 13 % to 26 %, the legs ended by "other" causes (push stops after a breakaway, STUCK, the map refusing a leg) went from 8 to 22 of fewer legs (not examined; the rows above are all there is), and
the pose reads the travel.

(b) with the sensor, new head, seed 1 only (the other seeds were not run: the hour): coverage 81.8 % (84.3 before), 31 legs of which 7 done (32 / 7), contacts 0 (1), pose path / truth 0.84 (about 0.6 before), "other" 7 (11): the same, in one seed.

Not examined: a floor scale for the old mast (its over-read does not move with the scale: replay at 600, 800 and 1000 gives 1.36 to 1.52, 1.38 to 1.61, 1.40 to 1.85) and the twin profile's 1650 at the new head (Go home and map accuracy), which was measured by the first part.
