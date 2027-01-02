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

* The cause of the new head's floor fit reading a quarter of the travel (section 1): found, in the next part (the twin's fixed pattern, not the code). The retune list (`trust_m`, `err_m`, `blind_travel_m`, the bottom row, the certified band, the look-round rows, the staging distance): nothing broken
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

# 2026-12-14, late night: why the new head's floor fit read 0.2 to 0.4 of the travel on the twin (rover-bot#226, "Next" item 1)

**This part corrects the fourth part above.** Its 2600 is a number for the picture with the twin's fixed pattern in it (the preset `plain-carpet-2026-12-07`); it was right for that picture and it measured the pattern, not the camera, as the third part's
"proportional to the height" did. With the pattern-free preset (`plain-carpet-2026-12-14`) the new head's profile runs the rehearsal at 1000, and 2600 would over-read 2.6 times (section 4). The fourth part's tables stay as measured, on the old preset.

**The cause: the twin's fixed pattern (`--image-fixed 2.3` of the preset `plain-carpet-2026-12-07`), not the front end.** The code reads the new head's floor right (0.94 to
0.97 of the travel on a synthetic floor, below); the real rover's code was not at fault and nothing in `pi/` changed. At a lens 114 mm up the floor band (0.32 to 0.82 m from the lens) is seen at a grazing angle where the
twin's plain carpet (grain 7, repeat 6: texels of 0.7 mm) is nearly flat, and a pattern added identically to every frame (dust, vignetting, codec blocks in the twin's story) is most of what the band
holds. The front end takes its corners for floor points that do not move. The old mast's picture had the same pattern and the same pull (0.45 in the replay below); its constant was thought a camera calibration.

## 1. The synthetic test (no simulator): `pi/slam/test_front_end.cpp`, `test_distance_at_the_lens_height` and `test_fixed_pattern_pulls_the_fit_down` (`make slam-cv-test`)

A textured floor (three scales from 8 to 32 cm plus a 2.5 cm one) rendered by a ray cast written in the test (not the camera model's functions, so a fault in them cannot cancel), the lens `h` up, f = 632 px at 648 x 486
(316 px at the 324 x 243 the front end gets), driven 1 cm a frame for 30 frames, the fit's forward readings summed over the frames and divided by the travel (floor scale 1):

| camera | mode | gyro | fit / truth |
|---|---|---|---|
| new head, 114 mm, level, lens 27 mm ahead of the axis | pan, zero angles | none | 0.967 |
| new head | level | none | 0.958 |
| new head | pan | gyro, no nod | 0.967 |
| new head, the head nodding 3 px (0.54 deg) at 20 frames a period, up to 0.94 px between frames | pan | the nod's rotation | 0.951 |
| the same | level | the nod's rotation | 0.938 |
| old mast, 165 mm, 4.7 deg up, lens 50 mm ahead (the control) | pan | none | 0.970 |
| old mast | level, 4.7 up | none | 0.963 |

(Without the nod's gyro rotation taken out, a drifting pitch is not a nod: the first version of the test pitched the camera 3 degrees over the 30 frames and read 0.79; the model assumes the pitch it is told.) The code reads 3 to 6 % short, the same at the two heights, in the two modes.
The cause's mechanism, on the same floor made faint (the texture's contrast 0.10 and 0.05 of its own), noise of 3 grey levels a frame, and the twin's pattern (smoothed noise, the Encoder's recipe) added:

| floor contrast | pattern (grey levels) | fit / truth |
|---|---|---|
| 0.10 | none | 0.912 |
| 0.10 | 0.5 | 0.767 |
| 0.10 | 2.3 (the preset's) | 0.050 |
| 0.05 | none | 0.875 |
| 0.05 | 0.5 | 0.557 |
| 0.05 | 2.3 | 0.017 |

## 2. The twin's own recording (replay, no simulator)

`lab_norange --mount new --seed 2` (4481 frames; 633 of them with the truth moving 3 mm or more straight; 5.11 m), `make slam-replay` (the recording's mount: pan, 114 mm, 27 mm; floor scale 1.15 of the replay; floor threshold 0.3),
`sim/floor_fit_vs_truth.py` for the fit against the truth's travel between the same two frames. `sim/twin_rec_pattern.py` writes a recording again with the pattern (the Encoder's generator, default_rng(1234), smoothed, 2.3 levels) taken out of every picture:

| pictures | sum of the fit / truth (replay scale 1.15) | before the factor |
|---|---|---|
| as recorded | 0.184 (median per frame 0.180) | 0.16 |
| decoded and encoded again, nothing changed (control) | 0.184 | 0.16 |
| the pattern left at 1.5 levels | 0.431 | 0.37 |
| 1.0 | 0.731 | 0.64 |
| 0.5 | 0.988 | 0.86 |
| the pattern taken out | 1.126 (median 1.31) | 0.98 |

The same for the old mast (`lab_norange --mount old --seed 2`, only 111 straight frames): 0.449 as recorded, 1.134 with the pattern out (0.39 and 0.99 before the factor). The twin's reading falls the faster the truth moves in a frame
(as recorded, by speed: 0.50, 0.34, 0.16, 0.11 at under 0.05, 0.05 to 0.10, 0.10 to 0.15, 0.15 to 0.20 m/s; by travel a frame 0.41, 0.12, 0.22, 0.03 at 3 to 6, 6 to 9, 9 to 12, 12 to 15 mm): the pattern is a fixed shift of 0 against the floor texture's real one,
and the faster the floor moves the less the front end's windows hold of it. The splits by the rows used, the pairs (80 to 100 a frame in nearly all of them), the pan (all under 5 deg) and the gyro's pitch show no other carrier:
the ratio does not depend on the pitch's size (0.18 to 0.24 below 0.1 deg a frame, 0.11 to 0.18 above), and the pairs' residual is 0.28 px with 99 % inliers: the points are consistent, they are the wrong points.

What was not the cause, with the numbers: the **twin's camera** (the lab world's mast camera has fovy 42.06 degrees at 648 x 486, which is 632.0 px, as the model: `sim/twin_cam_numbers.py`; the recorded pictures are 648 x 486 and 15 a second, 66.7 ms apart),
the **lens's height** (0.114 m in the twin; "the fit is proportional to the height given to the model" is true of any pixel shift, since the metres of a pair are proportional to the height: it says nothing of the picture),
the **corner threshold** and **the pan against the level model**: replayed on the pictures as recorded, pan at 0.3 reads 0.183 and pan at 5.0 0.231, the level model at 5.0 0.231 (the same as pan at 5.0 to the digit: the two code paths agree, the mount adds nothing). So the first part's 1.7 times between its two code paths (0.34 against 0.66 of the pose's path)
is the **threshold** (1.26 times on the fit's own reading here; the filter's path widens it): at 0.3 the front end takes the pattern's weak corners (96 floor corners a frame against 9), at 5.0 fewer of them and more of what moves. With the pattern out of the pictures, 5.0 leaves no straight-driving frame with a floor fit to score
on the carpet (the replay's script finds none) and 0.3 reads 0.98: the carpet's own corners are under 5, only the pattern's were over it.
That is why the twin's profile held the floor threshold at 5.0 (`TWIN_FLOOR_CORNER`, "the twin's weak carpet corners are fixed to the picture") and why the "corners between 0.3 and 5 add fits, not accuracy" of the first part: they were the pattern's.

The remaining reading above 1: with the pattern out the replay's sum reads 0.98 before the factor but the median 1.14, and the live runs below read the pose's path 1.2 to 1.3 times the truth's at scale 1000. Turning the gyro's derotation off in the replay moves the sum from 1.126 to 0.998 (0.87 before the factor):
the twin's gyro has the vibration (`--gyro-vibration`) but the pictures do not shake (the resolvable-carpet runs have `--camera-shake`), and the real front end takes the gyro's pitch out of the pairs. That the rest of the over-read (1.10 and 1.3 of the resolvable carpet) is this is **not proven**.

## 3. What was fixed

* `sim/rover_twin.py`: the preset `plain-carpet-2026-12-14`: the plain carpet's grain, blur and noise as before, no fixed pattern. The old preset stays (the rehearsal's old-mast runs, the go-home runs that name it).
* `sim/explore_run.py`: `--mount new` swaps the new preset in for the rehearsal's, and sets the floor band's corner threshold to the real rover's (0.3: `slam_floor_corner_min_eig_milli=0`; the twin's 5.0 only kept the pattern's corners).
  Live, lab_norange, `--mount new`, 200 s, scale 1000 (the rehearsal's default), threshold 0.3, the preset without the pattern (seeds 1 and 2): the pose's path 3.3 and 3.7 m over the truth's 2.81 and 2.96 (1.17 and 1.25), coverage 40.1 and 32.8 %, no contacts, 18 and 14 legs;
  with the threshold left at 5.0 (seeds 1, 2, 3): 2.0, 2.4, 3.7 over 1.58, 1.87, 2.34 (1.27, 1.28, 1.58), coverage 30.8, 33.0, 42.1 %. The path is the explorer's sum of the pose's steps, which noise lengthens at the slow creep (0.05 to 0.10 m/s), so it reads high against the sum of the fit's readings over the straight frames (0.98 before the factor, replay).
* `pi/slam/test_front_end.cpp`: the two tests above, wired into `make slam-cv-test`. `tools/`: `twin_rec_pattern.py`, `floor_fit_vs_truth.py`, `twin_cam_numbers.py`.
* The front end, the camera model and `pi/rover.conf` are as they were.

## 4. What each constant becomes

| constant | was | becomes | basis |
|---|---|---|---|
| the rehearsal's floor scale for the new head (`--conf-set slam_floor_scale_permille=`, #232) | 2600 | 1000, in `slam_drive.NEW_MOUNT_SLAM`, **to be settled by a straight twin leg** (800 to 1000), with the new preset; `slam_drive.mount_floor` is the one place that pairs preset and scale | the sum of the fit over the straight frames: 0.98 before the factor; the live path ratio 1.17 to 1.25 suggests 800 to 850 and is lengthened by noise: set by a straight leg on the twin (`make twin-leg`), not decided here |
| `slam_twin_floor_scale_permille` of the twin profile, old mast (`OLD_MOUNT_SLAM`) and new (`NEW_FLOOR_SCALE_PERMILLE`) | 1650 / 1650 | old mast **unchanged**; the new head's is 1650 on a floor with the fixed pattern or no plain preset, and `mount_floor` sets 1000 (to be settled) when it swaps in the pattern-free preset (go-home and map-accuracy runs whose floor is plain carpet at the new head) | the old mast's replay at 5.0 and the pattern out reads 0.99 before the factor, so the pattern explains the old mast's 1650 *for the plain-carpet rehearsal*; the go-home runs' floor is not examined |
| the resolvable carpet's 760 (old) and 910 (new) | 760 / 910 | unchanged, **not explained** | that preset has no fixed pattern; the reading above 1 (1.3 and 1.10) is a second effect: the gyro's derotation against pictures that do not shake is the lead (above), not proven |
| the twin profile's floor threshold (`TWIN_FLOOR_CORNER` 5000) | 5000 | 5000 on the old preset; 0 (the real rover's 0.3) with `plain-carpet-2026-12-14`, as `explore_run.py --mount new` sets it | section 2 |

## 5. What the real rover should expect on its first taped drive with the new head

* The front end is the code the real rover runs, and it reads a floor it can track at 114 mm as it does at 165 mm: 0.94 to 0.97 of the travel on the synthetic floor before any factor, with the head nodding. The real rover's default factor 1.15 (`slam_floor_scale_permille`) brings that to about 1.1; on the old mast the tape gave 1.01 with the pan model. Expect the new head's reading within a few percent of the old mast's before touching the factor, not a third of it.
* Whether the real carpet gives the front end corners at 114 mm is still a floor question: the synthetic floor is textured; the real carpet at the old mast tracked poorly (docs/2026-12-07-floor-tracking-carpet.md). A bad carpet shows as a short count of fits (the share of driven frames with a fit), not as a short fit.
* The pan model's lens-ahead offset and zero angles (the new head by design) change the synthetic reading by under 1 % against the level model (0.967 against 0.958): a mount-angle error shows as a different number, and the calibration is where it is found.
* If the first taped leg reads a third of the tape, the cause is **in the picture** (a pattern or a lens mark fixed to the image: look for floor-band points with a median shift under 0.05 px while the rover drives, `no_motion` and `median_shift_px` in `slam-replay --csv`), not in the height or the model: `test_fixed_pattern_pulls_the_fit_down` shows what it looks like.

## 6. Preset and scale are decided together (`sim/slam_drive.py` `mount_floor`)

`mount_floor(mount, twin_args, slam)` is called by `explore_run.py` (`--mount`), `home_runs.py` (`--camera real`) and `map_accuracy.py` (the twin-profile runs at a mount). At the new head, when the arguments hold the preset with the pattern
(`plain-carpet-2026-12-07`) it swaps in `plain-carpet-2026-12-14` and sets the floor corner threshold 0 (0.3), the twin profile's scale and the rehearsal's scale to 1000. The old mast, and any other floor (the resolvable carpet, no preset), come back unchanged.
Still on the old preset at the new head: nothing that goes through those three tools. Not covered: `rover_twin.py --mount new --floor-preset plain-carpet-2026-12-07` started by hand or by a test that builds its own arguments (none known), which has the pattern and no scale to match; and the map accuracy's
`rehearse` profile, which runs the twin's own camera (267 mm), not a mount.

Tomorrow's twin runs settle (one twin at a time; before each `ps -eo args | grep -c "[r]over_twin.py"`):
* the scale: `make twin-leg LEG_LABEL=nh LEG_MOUNT=new LEG_ARGS="--floor-preset plain-carpet-2026-12-14"` (the leg takes its preset from LEG_ARGS, not through `mount_floor`; the leg's fit against the truth; the answer is the scale that reads 1.0), then `make explore-run EXPLORE_RUN_ARGS="lab_norange DIR --mount new --seed N --sim-limit 300"` for seeds 1 to 4 with the pose path over the truth's (`sim/odom_vs_truth.py`);
* the table (a) and (b) rerun on the pattern-free preset (the fourth part's rows: coverage, legs done, grazes) and batch (d) `make home-runs HOME_RUNS_ARGS="--mount new --floor-preset plain-carpet-2026-12-07 ..."` (swapped to the new preset by `mount_floor`) against the 1650 of the wall world, and `make map-accuracy` at `--mount new` likewise;
* the derotation lead (section 2): a rehearsal with `--camera-shake` against without, at 1000.

## 6b. The scale, settled (2026-12-15, section A)

Three straight twin legs (`make twin-leg LEG_LABEL=nh1..3 LEG_MOUNT=new LEG_ARGS="--floor-preset plain-carpet-2026-12-14"`, 2.0 m, scale 1000) read 1.15, 1.15 and 1.15 of the truth (fit 1.15 on 100 % of frames each; they agree to the second digit). The scale at which the pose reads 1.0 is 1000 / 1.15 = 870;
a confirming leg at 870 (`LEG_SETS="--set slam_floor_scale_permille=870"`) read 1.00. `slam_drive.NEW_HEAD_PLAIN_FLOOR_SCALE_PERMILLE` is 870, and `mount_floor` sets it for both the twin profile and the rehearsal on the pattern-free preset. `sim/twin_mounted.conf` (the leg's replay settings, other presets) stays at 1000.

## 7. What is not proven

* That the real rover's picture has no fixed pattern at 114 mm. The real old mast read 1.01 of the tape with no factor, so it had none that mattered at 165 mm; the new head's grazing floor band is where a mark on the lens or the sensor would show.
* The cause of the twin's reading above 1 with the pattern out (1.1 to 1.3: the rehearsal's path, the resolvable carpet's 910 and 760); the derotation lead is one replay on one recording.
* That the go-home and map-accuracy runs (1650) have the same cause: they were not replayed. The new preset has been run live on the rehearsal (lab_norange) only, 5 runs, and no gate (the simulators' push gate was not run: the branch is not pushed).

# 2026-12-15: the reruns on the corrected twin (pattern-free floor), old mast against new head

Main cddf2f0 (PR A, #239: the floor scale 870 for the new head). Every table of the earlier parts for the new head was measured with the fixed image pattern and stays as measured; these are the valid ones. Each run is the real-time twin, simulated seconds as stated.

## 1. What was compared: the old mast on the same floor ("old-plain")

The pattern pulled the old mast's twin reading down too (0.45 became 0.99 with it out, section 1 above), so the old mast's old rows (pattern, scale 1650) are not a fair opponent. `slam_drive.mount_floor` now also takes the mount `old-plain` (`--mount old-plain` in `explore_run.py`, `home_runs.py`, `map_accuracy.py`): the same pattern-free preset, the floor corner threshold 0.3 and an own scale, so one place still decides. The old rows with the pattern stay in the record as they were measured (`--mount old`).

Settling the old mast's scale took three steps, each with its evidence:
1. Three straight twin legs, old mast, pattern-free (`make twin-leg LEG_MOUNT=old`), read 1.31, 1.32, 1.30 of the truth at 1000: 1000 / 1.31 = 760.
2. The first old-plain runs left the corner threshold at the twin profile's 5.0, at which this floor gives no floor fit (section 6 of this record), and set only the twin profile's scale: the rehearsal (`explore-run`) reads `slam_floor_scale_permille`, not `slam_twin_floor_scale_permille`. Pose over truth: 1.33 to 1.58. With threshold 0.3 and 760 in both: 0.96 to 1.11 (table below).
3. The twin PROFILE (go-home runs, map accuracy) is a different filter. At the rehearsal's scales (new 870, old 760) its pose read 0.89 to 0.94 (new head, 5 seeds, two recordings each) and 0.75 to 0.89 (old mast) of the truth; at 950 for both: 0.99 to 1.03 (new) and 0.96 to 1.07 (old). `mount_floor` sets 950 for the twin profile and keeps 870 / 760 for the rehearsal.

Not comparable and not used: `make map-accuracy` at its default profile (`rehearse`) runs the twin's own 267 mm camera whatever `--mount` says (the mount applies only with `--profile twin`); the first `e-new` and `e-new2` runs were that. The camera-alone twin profile needs `--range none` (the sonar the default expects is not on the mount).

## 2. Is the 1.15 the real rover's 1150 applied twice? No

Asked after PR A: the three legs read exactly 1.15 at scale 1000, and the real rover's default `slam_floor_scale_permille` is 1150 (`pi/rover_conf.hpp`).
* The leg's replay is given its scale by `sim/twin_mounted.conf` (`slam_floor_scale_permille = 1000`, written out), so the 1150 default is not read there; the live twin profile reads `slam_twin_floor_scale_permille`, the rehearsal `slam_floor_scale_permille` through the rehearsal's own switch, and the factor is applied once, at `front_end.hpp` (`floor_fwd_m = fit.tx * cam_.floor_scale`; `slam_config.hpp` takes one of the two keys, never both). The reading follows the one setting: 1000 read 1.15, 870 read 1.00 (confirming leg).
* The fit itself over-reads on the twin: replay with the gyro's derotation off (`slam-replay --param derotate=0`, `make twin-leg LEG_SETS="--param derotate=0"`): new head 1.15 to 1.06, old mast 1.31 to 1.04 (one leg each). So the derotation (the twin's gyro has the vibration, its picture does not shake) explains 0.09 of the new head's 0.15 and 0.27 of the old mast's 0.31; 0.04 to 0.06 stays unexplained. The old mast on the twin reads 1.31, not 1.15: the equality with 1150 is a coincidence. The real rover's 1150 was fitted to taped drives on the old mast (docs/2026-12-09-measured-camera-adopted.md) and has to be measured again on the new head, as step 5 of #226 says.
* No factor is applied twice, so there is nothing to fix at the source; 870 stays.

## 3. Tables

(a) Exploring on the camera alone, `lab_norange`, 4 seeds, 300 s (stops by kind as in part (a) above; `other` is the rest; pose = the pose's path over the truth's, `sim/odom_vs_truth.py`):

| mount | seed | coverage % | true path m | pose / truth | legs begun / done | floor | no-floor | bottom row | VL | other | contacts | end |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| old-plain | 1 | 55.3 | 7.4 | 0.96 | 27 / 9 | 0 | 10 | 2 | 6 | 0 | 0 | time |
| old-plain | 2 | 47.3 | 5.2 | 1.03 | 22 / 10 | 0 | 6 | 1 | 4 | 1 | 0 | time |
| old-plain | 3 | 43.9 | 5.3 | 1.11 | 24 / 11 | 0 | 7 | 2 | 2 | 2 | 0 | time |
| old-plain | 4 | 44.9 | 4.5 | 1.09 | 26 / 9 | 0 | 8 | 0 | 10 | 0 | 0 | time |
| new | 1 | 49.3 | 4.8 | 1.08 | 19 / 11 | 0 | 0 | 1 | 8 | 0 | 0 | time |
| new | 2 | 47.8 | 6.2 | 0.83 | 10 / 7 | 0 | 1 | 1 | 0 | 1 | 0 | pinned at 202 s |
| new | 3 | 44.5 | 6.1 | 1.03 | 20 / 6 | 3 | 4 | 1 | 5 | 1 | 1 | time |
| new | 4 | 52.9 | 6.0 | 1.06 | 18 / 8 | 3 | 5 | 1 | 0 | 1 | 0 | time |

Means: coverage old-plain 47.9, new 48.6; true path 5.6 / 5.8 m; legs begun 99 / 67, done 39 / 32; contacts 0 / 1 (a graze of the tripod's leg at 0.08 m/s, clearance -0.6 mm).

(b) With the sensor, `lab_tof`, 4 seeds, 300 s (tof = the sensor's own stops):

| mount | seed | coverage % | true path m | pose / truth | legs begun / done | floor | no-floor | bottom row | tof | VL | other | contacts | end |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| old-plain | 1 | 94.2 | 7.5 | 1.04 | 28 / 5 | 0 | 9 | 3 | 1 | 8 | 2 | 0 | time |
| old-plain | 2 | 97.4 | 2.4 | 1.16 | 9 / 4 | 0 | 3 | 2 | 1 | 0 | 0 | 0 | open floor not certified (117 s) |
| old-plain | 3 | 91.5 | 6.4 | 1.07 | 27 / 8 | 0 | 4 | 1 | 1 | 0 | 13 | 0 | no leg could be driven (286 s) |
| old-plain | 4 | 97.4 | 7.0 | 1.05 | 20 / 8 | 1 | 5 | 1 | 1 | 2 | 2 | 0 | open floor not certified (244 s) |
| new | 1 | 96.2 | 6.2 | 1.03 | 23 / 8 | 0 | 3 | 0 | 2 | 2 | 8 | 0 | no leg could be driven (273 s) |
| new | 2 | 96.3 | 8.1 | 1.01 | 30 / 9 | 0 | 1 | 0 | 2 | 2 | 16 | 1 | time |
| new | 3 | 99.4 | 3.3 | 1.07 | 19 / 4 | 0 | 3 | 0 | 2 | 0 | 10 | 0 | no leg could be driven (175 s) |
| new | 4 | 84.0 | 1.9 | 0.56 | 4 / 3 | 0 | 0 | 0 | 1 | 0 | 0 | 0 | pinned at 61 s |

Means: coverage old-plain 95.1, new 94.0; true path 5.8 / 4.9 m; legs begun 84 / 76, done 25 / 24; contacts 0 / 1 (graze, -0.2 mm at 0.04 m/s). (The coverage column here includes what the sensor's map draws, so it is not the camera's alone; the sensor arm's high coverage is the sensor's.)

(c) The doorway, `lab_hall_home` (start -2.4 -0.55 -90, wide box -0.30,-1.20,2.00,1.20, `slam_floor_model=v2`, `slam_floor_seam=cross`, 300 s), `sim/hall_row.py`:

| arm | mount | hallway reached | lowest axle y m (seeds 1 to 4) | probes begun / crossed / ended by contact | contacts | ends |
|---|---|---|---|---|---|---|
| camera | old-plain | 0 of 4 | -1.27, -1.35, -1.25, -1.42 | 0 / 0 / 0 | 0 | time x3, open floor not certified x1 |
| camera | new | 0 of 4 | -1.56, -1.54, -1.52, -1.58 | 0 / 0 / 0 | 0 | time x4 |
| sensor | old-plain | 2 of 4 (seeds 2, 3: -2.10, -2.07) | -1.47, -2.10, -2.07, -1.33 | 2 / 2 / 0 | 0 | not certified, "no frontier left" x2, time |
| sensor | new | 3 of 4 (seeds 1, 2, 4: -1.95, -2.11, -2.07) | -1.95, -2.11, -1.50, -2.07 | 1 / 1 / 0 | 0 | time x2, no leg could be driven, not certified |

(d) Go home, wall world (`home_runs.py --world lab_2026_12_07_home_wall --mount M --seeds 1,2,3,4,5 --explore-min 4 --record --floor-preset plain-carpet-2026-12-07`, the twin profile at 950; pose / truth 0.99 to 1.03 new, 0.96 to 1.07 old-plain). Marker seen = what the run's report says; true error = the park against the start pose by the truth; first seen = the home detector's first detection range (m) in the exploring / Go home recording ("-" none); stage = the staging kind:

| mount | seed | Go home ended | marker seen | true error m | within 0.15 m | heading error deg | first seen m (exploring / Go home) | nearest detection m | stage, retrace legs |
|---|---|---|---|---|---|---|---|---|---|
| old-plain | 1 | DONE | yes | 0.171 | no | 1.1 | 0.75 / 1.09 | 0.59 | path, 2 |
| old-plain | 2 | DONE | yes | 0.095 | yes | 0.4 | 0.83 / 1.33 | 0.52 | path, 2 |
| old-plain | 3 | DONE | yes | 0.139 | yes | 0.1 | 1.29 / 1.23 | 0.58 | path, 4 |
| old-plain | 4 | DONE | yes | 0.248 | no | 1.3 | 0.67 / 1.13 | 0.56 | path, 0 |
| old-plain | 5 | DONE | yes | 0.209 | no | 0.9 | 0.82 / 1.13 | 0.53 | path, 4 |
| new | 1 | DONE | no | 0.285 | no | 0.7 | 0.74 / 1.02 | 0.32 | path, 1 |
| new | 2 | DONE | yes | 0.070 | yes | 1.8 | - / 0.88 | 0.32 | path, 2 |
| new | 3 | DONE | yes | 0.035 | yes | 0.3 | 0.81 / 0.97 | 0.31 | path, 1 |
| new | 4 | DONE | yes | 0.075 | yes | 0.8 | - / 1.05 | 0.32 | path, 0 |
| new | 5 | DONE (planner took over) | no | 0.346 | no | 3.0 | - / 1.10 | 0.29 | path, 1 |

Parked within 0.15 m by the truth: old-plain 2 of 5 (median 0.171), new 3 of 5 (median 0.075). Marker seen: old-plain 5 of 5, new 3 of 5. The two new-head misses (seeds 1, 5) stage 1.3 to 1.8 m from the marker with a pose sd of 0.19 to 0.22 m, turn in place for 7 search steps and see nothing: the detections of those two runs are at 0.74 to 1.10 m, the staging is beyond them. Same runs one step earlier (twin profile still at 870 / 760, where the pose read short: new 0.9, old 0.8): new parked within 0.15 m in 1 of 5, old-plain in 3 of 5; those are not in the verdicts.

(e) Map accuracy (`make map-accuracy MA_WORLD=lab_home MA_SEEDS="1 2 3" MA_ARGS="--profile twin --range none --mount M"`, means over 3 seeds, the twin profile at 950; the map is not scored: the camera alone draws no occupied cells in the twin, so these are the pose rows):

| | old-plain | new |
|---|---|---|
| path m | 6.7 | 8.4 |
| end position error mm | 80 | 224 |
| end heading error deg | 2.9 | 6.7 |
| max position error per m driven mm | 19 | 31 |
| drive scale (estimate / truth) | 1.027 | 1.029 |
| along-track / cross-track error per m mm | 27 / 15 | 29 / 70 |
| station pose error, mean mm | 45 | 60 |
| error over stated sd, position, whole run | 0.26 | 0.67 |
| loop: late pairs median / max mm | 67 / 148 | 78 / 155 |

## 4. Verdicts: the new head against the old mast, on the corrected twin

1. **(a) Camera alone, lab: equal on coverage** (48.6 against 47.9 %), a little worse in dependability: 2 of 8 runs of the new head (a, b) end pinned early, 1 of 4 in (a) at 202 s, with 1 graze (the tripod's leg) in 8 runs against none; the old-plain rover begins more legs (99 against 67) and finishes about as many (39 against 32).
2. **(b) With the sensor: equal on coverage** (94.0 against 95.1), slightly worse in endings: "no leg could be driven" ends 2 of 4 runs (1 of 4 on old-plain), one run is pinned at 61 s (none on old-plain); old-plain ends 2 of 4 on "open floor not certified" instead.
3. **(c) Doorway: new head better.** Camera arm: equal (0 of 4 both, the new head 0.2 m nearer the seam: -1.52 to -1.58 against -1.25 to -1.42); sensor arm 3 of 4 against 2 of 4 reach the hallway, no contacts either. The probe is begun in 1 of 8 new runs and 2 of 8 old-plain.
4. **(d) Go home: new head equal to slightly better at parking, worse at seeing the marker.** Within 0.15 m: 3 of 5 against 2 of 5 (median error 0.075 against 0.171 m); the marker is seen in 3 of 5 against 5 of 5. Range at the first detection is about the same (0.7 to 1.1 m new, 0.7 to 1.3 old), the staging distance is not.
5. **(e) Map accuracy: new head worse, about 1.6 times the error per metre** (31 against 19 mm per m, end position 224 against 80 mm, station error 60 against 45 mm), almost all of it across the track (70 against 15 mm per m; heading added by the drives 3.4 against 1.7 deg): the geometry's 1.45 expected from the lens's height. The map cells are not scored (see above).

## 5. The two tests, and "no leg could be driven"

* `sim/tests/test_go_home_twin.py` and `sim/tests/test_home_trail_twin.py` stay on the old mast: the marker is seen and the rover parks within 0.15 m in 3 of 5 at the new head, not 4 of 5, and the two misses are search failures from staging 1.3 to 1.8 m out with a pose sd of 0.2 m, not a threshold a gate could carry. No threshold is derived from this batch.
* **"No leg could be driven"** ended 2 of 4 sensor runs on the lab world (seeds 1, 3, at (-1.01, -0.45) and (-0.96, 0.58) in the world frame, 273 s and 175 s) and 1 of 4 in the doorway (seed 2, 263 s), on old-plain 1 of 4 (seed 3, 286 s) and none of the doorway's. The line before each is the same camera stop: "no floor in the picture: the floor model did not describe 3 frames in a row (none of them a foot), blocked ahead, marked 16 cm from the lens" (30 cm on the old mast), 0.00 to 0.02 m into the leg, at the start of a leg, repeated for six legs in a row, then "forgetting the stops ... second look", then the end. It looks like the same rule as part (c)'s "a no-floor stop is never offered the probe" (rover-bot#123 Next 1c): the sensor's free floor does not vouch against it (a reading of the logs, not proven). Not changed: letting the sensor vouch over the camera is a change of the rule's meaning (rover-bot#123), not a constant.

## 6. The largest loss, and why it is not fixed here

The new head's largest loss is the early end: pinned at 202 s and 61 s in 2 of 8 runs (none of 8 on old-plain). The explorer's push stop ("commanded at level 0.64 and no 2 cm of new ground for 0.8 s: against something the camera did not see") fires and the back-off "moved the rover 0.5 to 0.7 cm", so it ends with "a person is needed". By the truth the rover moved: in seed 4 of (b), the window of the back-off (55 to 61 s) is 0.88 m of true travel against 0.06 m of the pose (`sim/odom_windows.py`, windows of 6 s; in the earlier windows with travel the pose read 0.99 to 1.10 of the truth); in seed 2 of (a) the last 20 s are 1.40 m true and 0.71 m pose. `odom.csv` over that back-off: the flag STUCK is set, `stuck_s` rises from 0.3 to 2.2 s, and the filter's v stays near 0 while the wheel model says -0.24 m/s and the floor fit -0.25 m/s: the pose holds still while the rover backs away, so the pin is false. The release of STUCK needs two frames of a good fit reading motion with the head quiet (`odometry.hpp` update_flags: `moving = !fit_still_ && !head_moving_ && floor_valid`) and `head_moving_` also turns true when a fit's residual is over `stuck_rms_unsure_px` (0.35 px); my lead is that the fits behind the new head's low lens, back-off included, sit over that residual, which keeps STUCK latched. That is not proven (no replay of those two runs through the filter, no counter of the frames over 0.35 px), and the cure is a choice of the odometry's meaning (the same rule as the real rover's, tuned on the old mast, docs/2026-12-09-false-stuck.md), so I did not change a constant. Next step in #226: replay the two recordings (`build/bench` is local; rerun `lab_tof --mount new --seed 4` and `lab_norange --mount new --seed 2`) with the residual per frame printed.
The other differences are not losses of the same size: floor-end stops 3 + 3 in (a) seeds 3 and 4 (0 on old-plain), fewer legs begun (67 against 99), the new head's light grazes of the tripod's leg 2 (0.04 to 0.08 m/s, clearance -0.2 and -0.6 mm).

# 2026-12-15 (later): the false pin, replayed, and the rule STUCK lacked (branch `fix/226-false-pin-new-head`)

Part of #226. Tools: `sim/stuck_latch_trace.py` (per frame: STUCK, the fit's validity, inliers, quality, residual, the "head moving" judgment, the fit's and the wheel model's speed, the gyro; modes `latch`, `at`, `episodes`, `stats`) on `slam-replay --csv` and `--odom` of a recording.

## 7. The two recordings were gone; the fault came back in a third run

`bench2`'s `build/` no longer exists. Reruns of (b) seed 4 and (a) seed 2 (lab, new head, main dfbc525) did not pin (the twin in real time is not repeatable run to run), nor did (a) seeds 3 and 4 and (b) seed 1; (b) seed 2 pinned at 217 s: "the back-off moved the rover 0.3 cm ... 0.6 cm ... a person is needed". Its recording is the one replayed below (replay is deterministic): the true path in 210 to 216 s is 1.10 m against the pose's 0.05 m (ratio 0.04).

## 8. Which condition held the latch (replay of that recording, old code)

STUCK episode from 210.67 s, 95 frames (6.3 s), true path 1.15 m. Before it (209.7 to 210.5 s) the rover started from rest: model 0.07 to 0.12 m/s, fits 0.01 to 0.09 m/s with 67 to 80 inliers and a residual of 0.18 to 0.30 px: the creep-start evidence of rest raised STUCK at 210.67 s (stuck_s 0.34). From that frame:

| t (s) | inliers | quality | residual px | head moving | fit m/s | wheel model m/s | filter v |
|---|---|---|---|---|---|---|---|
| 210.67 | 56 | 0.84 | 0.64 | yes | -0.05 | +0.11 | 0.05 |
| 211.20 | 10 | 0.07 | 0.73 | yes | -0.41 | +0.21 | 0.00 |
| 211.47 | 15 | 0.21 | 0.63 | yes | +0.60 | +0.24 | 0.00 |
| 211.74 | 42 | 0.72 | 0.34 | no | -0.05 | -0.06 | -0.01 |
| 212.35 | 17 | 0.22 | 0.57 | yes | -0.40 | -0.18 | 0.00 |
| 212.55 | 10 | 0.07 | 0.68 | yes | +0.19 | -0.22 | 0.00 |
| 213.56 | 4 | 0.01 | 0.62 | yes | -0.75 | -0.28 | -0.01 |
| 214.76 | 28 | 0.46 | 0.65 | yes | -0.36 | -0.14 | 0.00 |
| 215.37 | 13 | 0.10 | 0.67 | yes | -0.63 | -0.28 | 0.00 |
| 216.17 | 23 | 0.38 | 0.58 | yes | -0.01 | -0.23 | 0.00 |

Over the whole latched stretch with motion (66 frames): the fit valid on 66, residual over `stuck_rms_unsure_px` (0.35 px) on **66 of 66**, "head moving" (the pan's turn is 0.000 throughout; only the residual says it) on 66 of 66, inliers 25 or more on 26, quality 0.7 or more on 12. Release needs (`update_flags`) two frames of `moving = !fit_still_ && !head_moving_ && valid` (never: head_moving_ every frame) or `loose_motion_` (six fits of 8 inliers or more, all forward, median over 0.08 m/s: never, the fits swing from -0.75 to +0.60 m/s around the wheel model's 0.1 to 0.3, and in the back-off they are mostly backward). `stuck_v_sigma` then holds v at 0.02 m/s, so the pose stays still while the model and the fit's mean agree on motion (model -0.25 m/s; the fits' median over 8 frames about -0.2).

**It is the residual line (head_moving_), together with the forward-only, all-six loose rule.** The residual grows with the picture's motion per frame; fits by speed (replay, `stuck_latch_trace.py stats`):

| run | fits over 0.1 m/s | 0.1-0.2 m/s: over 0.35 px | 0.2-0.3 m/s | over 0.3 m/s |
|---|---|---|---|---|
| (b) seed 2, new head (pinned) | 712 | 37 % (median 0.29) | 100 % (0.58) | 100 % (0.64) |
| (b) seed 4, new head | 711 | 34 % (0.28) | 86 % (0.56) | 100 % (0.65) |
| (a) seed 2, new head | 884 | 65 % (0.44) | 97 % (0.57) | 98 % (0.64) |
| (a) seed 2, old-plain, 150 s | 531 | 75 % (0.45) | 91 % (0.49) | 100 % (0.59) |

Every acceleration and back-off of 0.2 m/s and over is above the line on both mounts. The geometry says a near floor point moves 1.45 times faster in the picture at 114 mm than at 165 mm for the same rows (`MountGeometry::error_scale`, `pi/slam/mount_geometry.hpp`), but the measured residual does not follow it: the old-plain fits are as poor or poorer at the same speed (24 inliers median against 46 to 79 on the new head, whose floor is the better textured). So **a mount-derived threshold is not supported by these numbers**, and none was made. The old mast's latch is the same latch; what the new head has more of is the occasion (STUCK raised by a creep start, then a leg or a back-off at 0.2 to 0.3 m/s). Why old-plain never pinned in 8 runs is not shown here (a taller camera meets fewer push stops: not measured).

## 9. The fix: a rule STUCK lacked (`stuck_agree_frames`, `stuck_agree_speed`, `pi/slam/odometry.hpp`)

A camera-raised STUCK ends when the wheel model and the floor fit **agree on sustained motion, in either direction**: the last 8 frames each driven, each with a fit of `stuck_loose_inliers` (8) or more, no gyro turn, the model's speed over `stuck_min_speed` (0.04 m/s) and the same way on all 8, and the MEDIAN of the 8 fits' speeds the same way and over `stuck_agree_speed` (0.08 m/s). The median is the stall's protection (floor-03: bursts of 10 to 20 mm among 0 to 3 mm; a median is not moved by two frames of nine). The IMU-raised STUCK is not touched. `stuck_agree_frames = 0` switches it off (`slam-replay --odom-param stuck_agree_frames=0`). On by default: every real-recording test is unchanged (below). Fixed-size ring, no allocation. The old mast's own numbers are not changed by anything but this rule.

## 10. Evidence

* **A unit test that fails before and passes after:** `test_model_and_fit_agreeing_on_motion_end_a_camera_stuck` (`pi/slam/test_odometry.cpp`, `make run-test T=test_odometry`): a stall raises STUCK, then the rover backs at 0.2 m/s with fits of sd 0.3 m/s and a residual of 0.6 px. With the rule off the check "a back-off ... ends STUCK" fails (STUCK stays set to the end of the 6 s); with it on it ends in about a second. (A start ahead with the same fits also ends with the rule on; it ends with it off too, by another rule, so that case is not what the test proves.)
* **Replay of the pinned recording, new code against old:** the episode from 210.67 s is 28 frames (1.8 s) instead of 95 (6.3 s); the pose over the truth in 210 to 216 s is 0.78 m of 1.10 m (0.71) instead of 0.05 (0.04). The rest of the episode that remains is the acceleration itself (8 frames to agree). Not a closed loop: the explorer's choices differ in a live run.
* **Every real-recording test unchanged:** `make slam-cv-test` (test_odometry_real, test_odometry_twin and the rest of its list: 15 of 15 ok) and `make run-test T=test_rehearsal_real` (the real soft-panel touches: STUCK calls and hit back-offs as before) and `T=test_odometry` pass with the rule on by default.
* **Reruns on the twin, new code:** (b) seeds 2 and 4 and (a) seed 2 on the new head, (a) seed 2 on old-plain, 300 s limit: no pin, pose over truth 1.06, 1.04, 1.08, 1.05 (0 explorer stucks in all). The runs are not repeatable run to run, so "no pin" in 4 runs is weak evidence (the pin was 3 of 12 runs before); the replay above is the proof that the latch releases.
* **A true stall is still caught:** the episodes of the recordings with the rover truly held or creeping (true path 0.00 to 0.03 m: (b) seed 4 at 107, 123, 188 and 199 s; (b) seed 2 at 19.6 and 30.9 s; old-plain at 105.9 s) are raised as before and (b) seed 4's four and (b) seed 2's two (replayed under the new code) are frame for frame the same; the kerb clip test (`test_odometry_twin`: "STUCK raised once against the kerb") and the stall-noise tests pass. Two creep starts end sooner (a) seed 2 at 43.3 s 15 to 6 frames, old-plain 105.9 s 8 to 5), where the fit and the model agree the rover is moving. **Not shown: a live run where the rover is truly pinned and the push stop fires, at either mount.** The `kerb` world run (`explore_run.py kerb`, new and old-plain, 120 s) is routed round the kerb by the explorer and never pins (0 stucks).

## 11. What is not proven

* Why old-plain does not pin (8 of 8 runs): not shown; the residual data say it should latch as well when STUCK is raised.
* That a live twin pin is gone: the pin is rare and not repeatable; only the replay is deterministic.
* The push stop's firing on a true pin at both mounts (no such run was made).
* The real rover: its stalls are in the real-recording tests, which pass unchanged; no taped drive or stall on the new head.

# 2026-12-15: Go home on the new head (rover-bot#226, #149)

Nothing here is a real drive. Everything is the twin (real time, camera alone, `make home-runs HOME_RUNS_ARGS="--world lab_2026_12_07_home_wall --mount M --seeds 1,2,3,4,5 --explore-min 4 --record --floor-preset plain-carpet-2026-12-07"`, `mount_floor` swaps in the pattern-free preset), main 31cd738 for "before". The exploring minutes before Go home are not repeatable (the twin's threads run in real time): the same seeds give different runs.

## 1. Why the new head saw the marker in 3 of 5 and parked in 3 of 5

Numbers (half-size picture, f = 316 px, the triangle 0.30 m a side, 0.26 m deep, its centroid at the distance given from the pivot, the lens 0.05 / 0.027 m ahead of it):

| centroid from the pivot | old mast: rows tall / base px | new head: rows tall / base px |
|---|---|---|
| 0.60 m | 42.7 / 205 | 25.8 / 195 |
| 0.85 m (the old staging distance) | 20.3 / 133 | 12.8 / 129 |
| 1.00 m | 14.5 / 110 | 9.2 / 107 |
| 1.08 m (the new detector's far end) | 12.3 / 100 | 7.9 / 98 |
| 1.30 m (the old detector's far end) | 8.4 / 82 | 5.5 / 80 |

(`row = cy + f tan(atan(h / x) - pitch_down)`; a lower lens leaves the width and takes the height: at the same distance the new head's triangle is 0.63 of the old one's in rows. At 0.85 m it is 12.8 rows, what the old mast has at 1.18 m, near its own limit.)

1. **The staging pose was at the far end of the window.** The window (pi/slam/mount_geometry.hpp) is 0.50 to 1.30 m on the old mast and 0.26 to 1.08 m on the new head. The staging distance 0.85 m puts the triangle's point (0.17 m beyond the centroid) at 1.02 m, 0.06 m inside the far end; the pose after four minutes is 0.2 to 0.4 m out (sd 0.19 to 0.22 m recorded), so the rover stood with the marker at 0.9 to 1.2 m in most runs.
2. **The finds come too seldom there.** A stare wants four agreeing finds in 1.5 s, 2.7 a second at three frames a second. Recording of seed 1 of the "distances only" batch (rows of home.csv): 35 detections in 31 s at 0.88 to 0.92 m, about 1 a second (38 % of the 3 frames a second), one fix after 23 s; at 0.3 to 0.6 m detections come in nearly every frame (the before batch's seed 4: 127 rows, 49 of them fix rows). The old mast at 0.7 to 0.9 m gets its fix in the first stare.
3. **The glimpse was stared at from where it was.** The three baseline misses (new seeds 1, 2; and the same in the first rerun, seeds 1 and 4) each log "a glimpse of the triangle 0.94 to 1.21 m away ... stopping to look at it", then seven pivots of nothing: the marker at the edge of the window gives a glimpse and no sighting, and the stare was at the glimpse's own place, which the rover knew to the centimetre.
4. **Other numbers that were old-mast literals**: the driven path's staging point was allowed up to 1.30 m from the marker (0.62 to 1.30, in retrace.hpp), 0.2 m beyond the new detector's end; the near look "within 2.0 m" stands at 1.5 to 1.9 m where nothing can be seen (1.08 m) and spends a full all-round look (8 stares) to learn it (the staging pose follows it anyway; not changed, it costs seconds, not the marker).
5. **The final leg** was not the problem: in the runs where the marker was seen, the final leg parked within 0.15 m in 3 of 3 (new, before) and the park error was 0.03 to 0.08 m; the 0.15 m misses before were runs where the marker was not seen (parked by the estimate, 0.23 to 0.28 m).

## 2. What changed

Mount-derived (`MountGeometry`, one place; the old mast's values come out as the literals, a test says so with a tolerance of 1e-12, and `ExploreConfig`'s own literals are the old mast's, so the host tests and every old recording are untouched):

| | old mast | new head |
|---|---|---|
| staging distance `home_stage_m` (`slam_home_stage_mm` 0 = this; 300 to 1000 overrides) | 0.85 | 0.620 |
| its bounds | 0.75 to 0.90 | 0.52 to 0.67 |
| first-stop distance `home_final_max_m` (a sighting beyond goes to the staging pose first) | 1.05 | 0.873 |
| tape in the picture within `home_nofloor_near_m` of the origin | 1.30 | 1.081 |
| final leg no-floor exemption `home_nofloor_exempt_m` | 1.10 | 0.914 |
| leg near the tape taken as clear `home_near_cert_m` | 0.80 | 0.665 |
| driven path's staging point `home_retrace_min_m` to `home_retrace_max_m` (were 0.62 and 1.30 in retrace.hpp) | 0.62 to 1.30 | 0.38 to 1.08 |
| blind stretch `home_blind_m` (already derived; now also set when a ToF sensor is configured) | 0.60 | 0.312 |
| glimpse approach `home_glimpse_near_m` (new rule, below) | 0 (off) | 0.87 |

The rule is the old values moved with the window: the staging distance by the mean of the two ends' moves, the others by the far end's ratio (1.081 / 1.3). A margin is not retuned.

Search change (the smallest one that the numbers asked for): a glimpse of the triangle farther than `home_glimpse_near_m` (the staging distance plus 0.25 m) is no longer stared at from where the rover stands. It drives one straight leg toward it, to the staging distance from it by the pose, and stares from there (`stats.home_glimpse_approaches`, the log line "the glimpse is beyond 0.87 m: first 0.45 m nearer to it, then the stare"). On the old mast it is off (0): its stares at a glimpse have always sufficed. Host test: `home_glimpse_approach_test` in test_explorer_home.cpp.

## 3. Before and after, the same seeds (true error m against the start pose by the truth; seen = the run's report)

| mount | batch | seed 1 | seed 2 | seed 3 | seed 4 | seed 5 | seen | within 0.15 m |
|---|---|---|---|---|---|---|---|---|
| new | before (main) | 0.228 no | 0.278 no | 0.057 | 0.075 | 0.034 | 3 of 5 | 3 of 5 |
| new | distances from the mount only | 0.324 no | 0.061 | 0.037 | 0.326 no | 0.017 | 3 of 5 | 3 of 5 |
| new | + glimpse approach (run 1) | 0.074 | 0.037 | 0.102 | 0.121 | 0.187 | 5 of 5 | 4 of 5 |
| new | + glimpse approach (run 2) | 0.060 | 0.055 | 0.034 | 0.031 | 0.045 | 5 of 5 | 5 of 5 |
| old-plain | before (main) | 0.154 | 0.452 no | 0.326 | 0.151 | 0.065 | 4 of 5 | 1 of 5 |
| old-plain | distances from the mount | 0.019 | 0.053 | 0.080 | 0.051 | 0.097 | 5 of 5 | 5 of 5 |
| old-plain | final code (run 1) | 0.213 no | 0.128 | 0.238 no | 0.047 | 0.049 | 3 of 5 | 3 of 5 |
| old-plain | final code (run 2) | 0.136 | 0.179 no | 0.102 | 0.085 | 0.122 | 4 of 5 | 4 of 5 |

Heading error 0.1 to 3.0 degrees in every run that was seen. New head, final code: the glimpse approach was taken in 9 of the 10 runs (0.41 to 0.59 m of leg), the fixes then come at 0.53 to 0.59 m from the marker (before: 0.6 to 0.9 m or none), and the marker's first detection is at 0.95 to 1.13 m in the Go home recording (the window's end), as before.

**The old mast.** Its code path is the same numbers (the test, and the staging lines of the logs: 0.82 to 0.87 m from the marker), so its four batches differ by the exploring minutes alone: 1, 5, 3 and 4 of 5 within 0.15 m, 4, 5, 3 and 4 of 5 seen, from the same seeds (the batch of 2026-12-15's first part: 5 of 5 seen, 2 of 5 parked: one more draw of that spread). The three batches with the changed binary pool to 12 of 15 seen and 12 of 15 within 0.15 m against the one before's 4 and 1 of 5; that is not evidence of an improvement (same code path, same numbers), only of how wide the draw is. The old mast is not changed by this work.

**The new head.** Moving the distances alone did not change the count (3 and 3 of 5 again, both misses a glimpse stared at from the window's edge); the glimpse approach did: 10 of 10 seen, 9 of 10 within 0.15 m (median error 0.06 m). Ten runs are a small sample; the two batches differ by a seed's luck (4 and 5 of 5 parked).

## 4. The tests

`sim/tests/test_go_home_twin_new_head.py` and `sim/tests/test_home_trail_twin_new_head.py`: the new head (`slam_drive.mount_floor("new", ...)`, `slam_range_sensor` none: the camera alone; the time-of-flight sensor is not in these worlds' stops), the world and the checks of the old-mast tests, which stay as they are (they bound the old-recording path and the old mast's sonar run). Bounds: Go home ends DONE and parked with the marker seen, the truth within 0.40 m and 20 degrees (the measured runs above are 0.03 to 0.19 m and 0.1 to 3.0 degrees, where the marker was seen); the staging pose in the status 0.38 to 1.08 m from the marker (the detector's window; the staging distance is 0.62). The trail test shares the old test's checks (it now runs through `_run` with the mount given; its one assertion that the fix age is 0 exactly when there are no fixes was wrong, the age is floored whole seconds and a fix under a second old reads 0: one run of the new-head test showed it, the check is now "no fix implies age 0"). Passes of five runs each (make sim-test, one at a time, a batch of home-runs beside): `test_go_home_twin_new_head.py` 5 of 5 (4 tests each, 2 to 3 minutes); `test_home_trail_twin_new_head.py` 4 of 5 before the age check was corrected and 5 of 5 after (the one failure was that check, not the rover). The old-mast tests, one run each after the change: both pass.

## 5. What is not proven

* Nothing here is a real drive. The real marker's range on the new head is not measured: the window 0.26 to 1.08 m is the old range moved by the lens's height (the tape line as many rows thick as at 1.3 m), and the finds-a-second at 0.9 to 1.1 m is the twin's. The real tape is to be taped at distances from 0.3 to 1.3 m at the next floor session and the first detection and the find rate read from home.csv.
* The twin's tape colour and floor are the twin's. A real floor's glimpse rate at the edge may be better or worse.
* The glimpse approach drives a straight leg of 0.4 to 0.6 m on the pose and the glimpse, not the planner; the tape fills the picture there (the no-floor exemption, the near-certified length), the camera foot stops, the push and tilt stops and the stuck handling still apply. No run met an obstacle on it.
* The staging distance's margin (the point at 0.17 m beyond the centroid is 0.29 m inside the far end) and the quarter metre of the glimpse rule are one choice each, tried once.
* Ten new-head runs and three old-mast batches; the old mast's spread (1 to 5 of 5) is as wide as the difference the new head's change made.

# 2026-12-17: where the new head's position error comes from

Part of #226 ("Next 1"), branch `analysis/226-new-head-error` from main 7a1bc7e. Twin only, real time, the camera at main's 114 mm. The benchmark is (e) of 2026-12-15 above (`make map-accuracy MA_WORLD=lab_home MA_SEEDS=... MA_ARGS="--profile twin --range none --mount M"`, M = `new` or `old-plain`). New tool: `sim/pose_error_split.py` (per run: the estimate's path rebuilt with the true heading and with the true distance, and the heading error split by what carried the heading on each odometry row and by what the wheels did). The recordings are on mira in `~/rover-data/analysis/2026-12-17-new-head-error/` (`runs/` the map-accuracy batches, `legs/` and `replay/` the replays; `bin/` the scripts that ran them).

## 1. The answer

1. **The 1.6 times was the twin's gyro, not the head.** In the twin profile the heading is the gyro's (`OdomConfig::twin()`: gyro first, the bias learned only at rest; `tracker_factory.cpp` turns the derotation off), and the camera carries it only through a gyro gap or while the body is held still. The twin's gyro vibration (`--gyro-vibration`, `sim/imu_vibration.py`) was band noise whose level changes at every drive's start (the strain), with the speed and with a slow wander. Its integral is not bounded: offline it walks 0.7 degrees of heading in one drive, 3.1 degrees rms after 30 drives and 2.8 degrees after 180 s of steady cruise. A real body shakes about its mean attitude and comes back. The gyro-first heading took the walk for turns: in the rerun of (e) the gyro rows of the drives added +5.6, +5.0 and -0.9 degrees (new head) and +2.6, -1.5 and -2.4 degrees (old mast).
2. **Fixed in the twin** (`sim/imu_vibration.py`, "THE SHAKE IS AN ANGLE"): the rates are now the change of a leaky integral of the same noise (time constant 0.5 s, a corner at 0.3 Hz, below the 1.7 to 5.2 Hz band the witness reads). After 30 drives the integral is 0.001 degrees rms (it was 3.1), and the heading's largest wobble while driving is 2.7 degrees (it was 22). With the fix, (e) reads **new head 20 mm per m, old mast 39** (5 seeds). The new head is not worse, and the cross-track error is gone: -2 against 10 mm per m (table 3).
3. **What is left of the heading, on both mounts:** the gyro gaps of `--gyro-gaps new-bus` that the motor model carries (`gap_src` 3, the filter's turning rate). After the fix they add 0.5 to 4.4 degrees in a run, with either sign: new head 4.3, 0.5, 2.2, 1.1 and 1.0 degrees, old mast 2.2, 0.7, 4.4, 3.0 and 0.4 degrees (size, seeds 1 to 5). In the worst cases the gap starts at a pivot's end, and the filter's rate still holds the pivot. The far field carries its gaps within 0.4 degrees. This is the odometry's, not the mount's, and it is not changed here (section 5).
4. **What is left of the position is the distance, on both mounts.** With the fix, the distance-only path's end error is 84 to 213 mm (new) and 125 to 272 mm (old). The heading-only path's is 10 to 76 mm and 9 to 39 mm. At the twin profile's scale 950 both mounts read 1.03 of the truth in the drives (table 3).
5. **Why the low level camera does not make it worse.** In this profile the camera does not carry the heading while the gyro delivers. It does carry it in the far-field gaps, the held-still rows and the floor fit's distance. None of those is worse on the new head: the far-field gaps added -0.4 to +0.4 degrees on both mounts, the held-still rows -0.4 to +1.5 degrees on both, and the new head's drive scale is as close to 1 as the old mast's. Verdict 5 of 2026-12-15 ("the geometry's 1.45 expected from the lens's height") was an expectation, not a measurement, and this record withdraws it.
6. **Not explained:** the walk was larger in the new head's runs than in the old mast's on the same seeds, with the old model. The rms of the heading error added per drive was 0.64, 0.60 and 0.39 degrees against 0.39, 0.31 and 0.32, and in the first 1.5 s of the drives (the strain) 0.50, 0.42 and 0.32 against 0.27, 0.20 and 0.34. The drives do not differ: PWM 58 to 63 against 61 to 65, true speed 0.06 to 0.07 m/s for both, 24 to 29 drive starts against 21 to 28, held-still rows in drives 0.1 to 0.3 % for both. The vibration model reads only the PWM, the true speed, the yaw rate and the pan rate, so if this is a mount effect it must come through the twin body's true motion. I did not find it. With the fix both mounts read 0.15 to 0.27 degrees per drive.

## 2. The split before the fix (main's vibration model, 3 seeds)

The rerun of (e) on main did not reproduce the 1.6 times. The mean end error was 195 mm (new) against 296 (old). The per-seed spread (71 to 378 mm) is wider than the difference between the mounts. Heading only = the true steps laid along the estimate's heading; distance only = the estimate's steps laid along the true heading; their ends add up to the estimate's to first order.

| mount | seed | path m | end mm | end heading deg | heading only mm | distance only mm | heading added by the gyro in drives deg | by model-carried gaps deg |
|---|---|---|---|---|---|---|---|---|
| new | 1 | 6.5 | 135 | +8.1 | 109 | 64 | +5.6 | 0.0 |
| new | 2 | 6.7 | 71 | +6.3 | 93 | 30 | +5.0 | +0.9 |
| new | 3 | 8.4 | 378 | +3.4 | 285 | 88 | -0.9 | +5.5 |
| old-plain | 1 | 8.2 | 318 | +3.6 | 37 | 288 | +2.6 | - |
| old-plain | 2 | 5.1 | 423 | -4.4 | 59 | 368 | -1.5 | +0.6 |
| old-plain | 3 | 5.9 | 147 | +0.2 | 31 | 156 | -2.4 | +0.5 |

The new head's error was heading (cross-track 77 mm per m in all three seeds: 76, 76, 79); the old mast's was distance (along-track 42 mm per m, drive scale 1.042). The heading came from the gyro rows of the drives (seeds 1, 2) and from one model-carried gap (seed 3, +5.4 degrees at one pivot's end).

## 3. Before and after the vibration fix, the same seeds

`make map-accuracy` as (e), means over the seeds (`sim/map_accuracy.py summary`). "Before" is main's vibration model, seeds 1 to 3. "After" is the fixed model, seeds 1 to 3 and then 1 to 5. Seed 2 of the "after" batch was rerun alone (`runs/fix-*-s2`): a rebuild of roverslam had stopped the first seed-2 runs.

| | (e) 2026-12-15 old-plain | (e) new | before old-plain | before new | after 1-3 old-plain | after 1-3 new | after 1-5 old-plain | after 1-5 new |
|---|---|---|---|---|---|---|---|---|
| path m | 6.7 | 8.4 | 6.4 | 7.2 | 5.8 | 8.5 | 6.0 | 8.4 |
| end position error mm | 80 | 224 | 296 | 195 | 168 | 117 | 179 | 138 |
| end heading error deg (size) | 2.9 | 6.7 | 2.8 | 5.9 | 0.9 | 3.4 | 0.9 | 2.3 |
| max position error per m driven mm | 19 | 31 | 50 | 31 | 36 | 19 | 39 | 20 |
| drive scale (estimate / truth) | 1.027 | 1.029 | 1.042 | 1.022 | 1.034 | 1.024 | 1.032 | 1.032 |
| along-track / cross-track error per m mm | 27 / 15 | 29 / 70 | 42 / 7 | 22 / 77 | 34 / 14 | 24 / 6 | 32 / 10 | 32 / -2 |
| heading added by drives deg | 1.7 | 3.4 | -0.6 | 3.7 | 1.5 | 0.6 | 1.3 | 0.3 |
| station pose error, mean mm | 45 | 60 | 70 | 87 | 73 | 64 | 76 | 63 |
| loop: late pairs median / max mm | 67 / 148 | 78 / 155 | 93 / 241 | 77 / 206 | 101 / 242 | 76 / 176 | 108 / 247 | 86 / 200 |

After the fix, per run (`pose_error_split.py --brief`):

| mount | seed | end mm | end heading deg | heading only mm | distance only mm | gyro in drives deg | model-carried gaps deg | rms per drive deg |
|---|---|---|---|---|---|---|---|---|
| new | 1 | 58 | +5.8 | 76 | 135 | -0.3 | +4.3 | 0.22 |
| new | 2 | 145 | -2.7 | 62 | 84 | -0.3 | -0.5 | 0.26 |
| new | 3 | 147 | -1.8 | 58 | 123 | +0.2 | -2.2 | 0.22 |
| new | 4 | 223 | +0.1 | 10 | 213 | -0.8 | +1.1 | 0.21 |
| new | 5 | 115 | -1.0 | 46 | 95 | -0.5 | -1.0 | 0.27 |
| old-plain | 1 | 104 | +1.4 | 32 | 131 | +0.4 | +2.2 | 0.21 |
| old-plain | 2 | 239 | +0.5 | 13 | 243 | +0.3 | +0.7 | 0.15 |
| old-plain | 3 | 160 | +0.8 | 39 | 166 | +2.3 | -4.4 | 0.23 |
| old-plain | 4 | 261 | +1.9 | 18 | 272 | +0.1 | +3.0 | 0.21 |
| old-plain | 5 | 133 | +0.0 | 9 | 125 | +2.4 | +0.4 | 0.25 |

(Before the fix the rms per drive was 0.64, 0.60, 0.39 (new) and 0.39, 0.31, 0.32 (old).) The old mast's drives still add a little heading of one sign: +0.1 to +2.4 degrees in all 5 seeds, against -0.8 to +0.2 on the new head. My lead is the bias learned at rest; not followed up. (2026-12-26: not the bias and not the mount: the shake angle left at the drives' ends, whose sign is chance; [2026-12-26-old-mast-heading-bias.md](2026-12-26-old-mast-heading-bias.md).)

## 4. The derotation's over-read on the pattern-free floor (the 1.15 and 1.31 at scale 1000)

**The twin leg has no gyro.** `tools/twin_leg_stats.sh` drives `slam_drive.py lab_line` without `--sensors`, so the replay's derotation falls back to the far field: it takes the median vertical shift of the far points as the pitch. Every far point lies above the horizon (the far band ends 12 rows above it), so driving ahead moves each one up, away from the travel's vanishing point. In no-gyro replays of the map-accuracy recordings the "pitch" read -0.0072 to -0.0095 degrees per mm driven on straight frames and 0 at rest: the travel's parallax read as a nod. Taking that nod out of the floor fit lengthens the travel. **This is the code, not the twin**, and the real rover hits it now that it runs with no IMU (#240): with the gyro gone, every frame's derotation is the far field's.

**The fix** (`pi/slam/front_end.hpp`, `FrontEndParams::far_pitch_parallax`, on by default; `slam-replay --param far_pitch_parallax=0` for the old behaviour): where the far field gives the pitch, the far points' shifts are fitted to a rotation (pitch and turn) plus a motion away from the vanishing point of the body's forward direction, which needs no depths (least squares across the line to the vanishing point, Huber weights, 4 rounds). The gyro check and its window search keep the median: the real rover's taped legs and its floor scale were fitted with it. A first version that also changed those moved test_odometry_real's taped leg 6 from 809 to 721 mm against the tape's 800, so it was narrowed.

The twin legs, two per mount (`make twin-leg LEG_MOUNT=M LEG_ARGS="--floor-preset plain-carpet-2026-12-14"`, 2.0 m, scale 1000), each recording replayed three ways (fit / truth, the sum over the driven straight frames, `sim/floor_truth.py`):

| mount | leg | the far field's median (before) | the fix | derotation off |
|---|---|---|---|---|
| new | 1 | 1.15 | 1.05 | 1.06 |
| new | 2 | 1.15 | 1.05 | 1.06 |
| old | 1 | 1.30 | 1.04 | 1.04 |
| old | 2 | 1.32 | 1.03 | 1.04 |

The "before" column reproduces 2026-12-15's 1.15 and 1.31. With the fix the legs read what they read with no derotation at all. So the whole of the derotation's part (0.09 new, 0.27 old) was the travel's parallax, not the twin's still picture.

The map-accuracy recordings (with the twin's gyro), replayed with the real profile (`sim/twin_mounted*.conf`, `--set slam_floor_corner_min_eig_milli=0`), fit / truth:

| recordings | variant | new, seeds | old-plain, seeds |
|---|---|---|---|
| main's vibration, seeds 1 2 3 | gyro, main's front end | 1.17, 1.09, 1.07 | 1.27, 1.25, 1.17 |
| | gyro, the fix | 1.13, 1.06, 1.05 | 1.18, 1.12, 1.10 |
| | no gyro (`--no-imu`), main's front end | 1.26, 1.20, 1.19 | 1.46, 1.46, 1.38 |
| | no gyro, the fix | 1.03, 1.04, 1.02 | 1.00, 1.00, 1.01 |
| | derotation off | 1.05, 1.05, 1.03 | 1.02, 1.04, 1.03 |
| the fixed vibration, seeds 1 3 | gyro, the fix | 1.07, 1.08 | 1.14, 1.17 |
| | no gyro, main's front end | 1.14, 1.19 | 1.44, 1.51 |
| | no gyro, the fix | 1.03, 1.04 | 1.01, 1.01 |
| | derotation off | 1.04, 1.05 | 1.01, 1.03 |

* **With the gyro**, the over-read that is left (1.05 to 1.17) is the twin's: its gyro reports the shake, but its picture does not shake (`--camera-shake` is off in the map-accuracy runs and the rehearsal), so the derotation takes out a nod the picture never made. The fix still helps there (1.17 to 1.13, 1.27 to 1.18), because the frames whose gyro is not believed fall back to the far field.
* **The 0.03 to 0.06 left with derotation off:** about half is the twin body's own sit. `sim/twin_pitch.py` on the legs reads 0.17 degrees nose down at rest and 0.16 while moving, against a level camera in the replay settings. Setting the replay's mount 0.2 degrees down (`--set slam_mount_pitch_decideg=2`, old mast -45) reads 1.03 (new) and 1.01 (old) on leg 1; setting it 0.2 degrees up reads 1.08 and 1.06. Neither the camera's height (MuJoCo settles it 0.5 mm low: 0.1135 and 0.1644 m) nor the focal length (632 px in the lab worlds) is the rest.
* **Test** (`pi/slam/test_front_end.cpp`, `test_far_pitch_without_the_travel`, in `make slam-cv-test`): a rendered drive with no gyro towards a wall 1.6 m ahead (so the far band has corners at known depth), fit / truth. New head: no derotation 0.967, the far field's median 1.207, the fix 0.968. Old mast: 0.970, 1.602, 0.975. With the head nodding 3 px a frame: new 0.968 / 1.185 / 0.955 (with derotation off the nod is left in); old 0.985 / 1.588 / 0.959. The test checks that the fit is made on 80 % of frames, that the median over-reads by more than 0.08, that the fix is within 0.03 of the plain drive, and that with the nod the fix reads 0.90 to 1.05 and the median over-reads it.
* test_odometry_real (the real taped legs, with the gyro) is unchanged within a few mm (leg 6 809 to 810 mm, leg 7 386, leg 3 329). Its no-gyro fast pivots read 49.7 degrees with the fix, against 46.8 before and 56.2 with the gyro.

## 5. What was changed, and what was not

Changed:
* `sim/imu_vibration.py`: the shake is an angle. Test: `sim/tests/test_imu_vibration.py::test_the_shake_is_an_angle_that_comes_back` (10 seeds, 30 drives each). At rest every axis must come back within 0.05 degrees rms, and the heading's largest wobble must stay under 4 degrees. The old model fails with 4.9 degrees rms.
* `pi/slam/front_end.hpp`: the far field's pitch without the travel (`far_pitch_parallax`); `pi/slam/slam_replay.cpp` takes it as `--param`; the test above.
* `sim/pose_error_split.py`: the split of this record.

Not changed, each with its reason:
* **The model-carried gyro gaps** (section 1 item 3) are the largest heading error left on both mounts. One cure is to carry a gap that follows a pivot with the far field or the floor's turn instead of the filter's rate. That changes the odometry's meaning (docs/2026-12-09-false-stuck.md is the same filter), so it is a choice for #226 or the odometry's own issue, not a constant changed here.
* **The rehearsal's floor scales** (870 new, 760 old, `slam_drive.mount_floor`) were set from twin legs that carried the parallax (1.15, 1.31). With the fix the legs read 1.05 and 1.04, which would mean about 950 and 960. The rehearsal, however, runs the twin's vibrating gyro with a still picture, and that over-reads 1.05 to 1.17 with the gyro. Changing the scale now would trade one twin artifact for another, so the scales stay until the rehearsal adds `--camera-shake`. (2027-01-02: it has the switch; the runs that settle the scales with it: [2027-01-02-rehearsal-camera-shake.md](2027-01-02-rehearsal-camera-shake.md).)
* **The real rover's 1150** was fitted on the old mast with its gyro, so it does not include the parallax. The new head without its IMU (#240) now gets the fix. Its scale is to be measured on the new head, as step 5 of #226 already says.
* **The old mast's one-signed drive heading** after the fix (section 3) and the rest of the 0.03 to 0.06 (section 4) are not explained. (The first: [2026-12-26-old-mast-heading-bias.md](2026-12-26-old-mast-heading-bias.md), chance on a zero-mean twin term.)
* **Five seeds, real time.** The twin in real time does not repeat run to run, and three seeds did not rank the mounts the same way twice (section 2). Five seeds after the fix put the new head ahead on per-metre error (20 against 39 mm per m). That is a direction, not a margin.

