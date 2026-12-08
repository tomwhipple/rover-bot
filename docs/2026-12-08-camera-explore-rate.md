# The camera-only rover's explore rate (rover-bot#123, fourth part)

With the sonar gone the rover explores on the camera alone (`slam_range_sensor = none`, docs/2026-12-07-camera-range.md). On today's main
the eight lab seeds, 420 s of simulated time each, end at a mean of 41 % coverage and 4.7 to 5 m of path: about a centimetre a second
averaged over a run, "explored" at 36 to 40 %, and once "no leg could be driven". No contacts. This document accounts for where the time
and the coverage go, says what each end really was, and records what was changed, with the numbers for the eight seeds.

How to reproduce: `tools/explore_account.py DIR...` (time by phase, legs and what ended them), `tools/explore_rate_table.py DIR...` (the
eight-seed table), runs with `build/run_batch.sh OUT "1 2 3 4 5 6 7 8" [roverslam options]` (the `lab_norange` run: the lab world, the real
filter profile with the gyro, the twin's sonar off, `--range-sensor none`; two runs at a time, 7 minutes each). Real time, MuJoCo: **the same
seed does not give the same run twice** (the baseline's seed 5 was "explored 407 s, 36 %" in the pose-corrections record and "limit 421 s,
44 %" here; the baseline's own seeds 1, 3, 5, 7 differ from that record by 6, 1, 8 and 17 points of coverage). So a difference of less than
about 5 points of coverage or 1 m of path between two eight-seed means is not a result.

## 1. Where a run's time goes (the baseline, main d94f1cf)

Seconds by explorer phase, from the trace (10 rows a second), four seeds (the two others of the brief's "limit" seeds, the "explored" kind did
not recur, and seed 3):

| seed | ended | coverage | path | settle | sweep | post | **standing** | pivot | **driving** | backoff | legs planned / driven (mean m) | looks at a frontier / given up | camera stops |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| 1 | limit 421 s | 41.7 % | 4.2 m | 22 s | 276 s | 18 s | **316 s = 75 %** | 44 s (10 %) | **57 s = 13 %** | 2 s | 19 / 13 (0.32) | 17 / 7 | 2 |
| 3 | no leg could be driven, 191 s | 28.0 % | 2.8 m | 9 s | 113 s | 8 s | **130 s = 68 %** | 26 s (13 %) | **27 s = 14 %** | 8 s | 11 / 10 (0.21) | 4 / 2 | 5 |
| 5 | limit 421 s | 44.2 % | 5.4 m | 22 s | 270 s | 18 s | **310 s = 74 %** | 49 s (12 %) | **51 s = 12 %** | 10 s | 26 / 16 (0.26) | 10 / 5 | 8 |
| 7 | limit 420 s | 44.4 % | 5.8 m | 21 s | 259 s | 17 s | **297 s = 71 %** | 46 s (11 %) | **67 s = 16 %** | 10 s | 25 / 19 (0.27) | 9 / 4 | 8 |

(driving is the drive phase; the rover moves at 0.2 m/s, so 57 s is 4 to 12 m of travel, 4.2 to 5.8 m of it net.)

- **70 to 75 % of a run is the rover standing at stations, 60 % is the head sweeping.** A station is settle 0.6 s, a sweep of 45 degrees each
  side at 25 degrees a second (7.2 s plus a hold; the rate is what the camera layer's blur limit allows, 30 degrees a second), post 0.5 s. Every
  leg ends in one, and a "look at a frontier" is a turn to face it and a full sweep.
- **10 to 14 % is pivoting** (about 45 s for 26 legs); driving is 12 to 16 %; backing off 1 to 6 %. Nothing waits (the plan takes 0.5 ms).
- **Legs are short**: 13 to 19 driven legs of a mean of 0.2 to 0.3 m (median 0.25 m; a third are under 0.2 m). The camera confirms floor as
  free only 0.55 to 0.75 m from the lens (a band 0.2 m deep, `far_confirm_m`; nearer is the blind strip, farther is held at -6 until seen
  nearer), and the planner only drives through confirmed floor, so a leg is as long as what the last view confirmed.
- **Frontiers: 9 to 17 "looking at the frontier from here" stations a run (each a turn, a sweep and a plan), 4 to 7 given up** (three looks at
  the same place, or two camera stops on the way to it). A look at a frontier is at a mean of 0.4 to 0.65 m from where the rover stands (the
  new note says how far): at the edge of what the lens can see, and the second and third look at the same place see what the first saw. Each
  give-up costs three sweeps, about 35 s: with 4 to 7 give-ups that is 140 to 245 s, a third to a half of the run.
- **How each leg ended** (counted from the log, seeds 1, 3, 5, 7): driven to its end 11, 4 (of 10), 9, 10 (of 16 to 19 driven); the camera's stop
  2, 5, 8, 8 times (each is "camera range 69 cm: stopped": a wall, the stop distance at 0.2 m/s being 0.72 m, backing off and marking it; the
  second stop on the way to the same frontier gives it up); "cannot vouch" (0.30 m without a vouching frame) 0, 0, 0, 1; STUCK or blocked 1, 2, 1,
  1; the hit rule 0. No false stop was seen: every camera stop was at a wall.

The map side (the roverslam line `map cells`, printed at the end of a run with `--map-dump`):

| run (shipped build, four seeds) | free (certified) | held back, never confirmed | walls | held / seen |
|---|---|---|---|---|
| seed 1 | 2411 cells, 6.0 m2 | 1237 | 171 | 34 % |
| seed 3 | 2225 cells, 5.6 m2 | 1277 | 121 | 36 % |
| seed 5 | 2366 cells, 5.9 m2 | 1386 | 192 | 37 % |
| seed 7 | 2426 cells, 6.1 m2 | 1164 | 274 | 32 % |

(these are the n3 build, a third more path than the baseline; the baseline's maps, on the cells that were read: 4.6 to 5.3 m2 free and 1000 to
1100 held back, the same third.) About a third of the floor the camera has seen at all is **held back and never confirmed**: it was seen from
farther than 0.75 m and never again from within the 0.55 to 0.75 m band (the sides of the picture, and what the legs stopped short of). The
planner cannot route through held cells (|value| under 8 is unknown to it), so each is the edge of a frontier. The camera certifies about
**0.9 m2 per metre driven** (a 54 degree view at 0.65 m is 0.6 m wide, and the sweeps add the sides) and **0.14 m2 per station**. The lab is
about 13 to 19 m2 of floor: at 0.9 m2 a metre it takes 15 to 20 m of path; the runs drive 5 to 6 m.

## 2. Why "explored" at 36 to 40 %, and what "no leg could be driven" is

**"Explored" meant "the planner found no frontier it may go to"** and counted frontiers given up as gone. With the camera that is wrong in
two ways:

1. the station sweep marks every frontier cell within `look_r_m` (0.4 m) of the station in a 45 degree sector as looked at, settled or not, and
   the third look at a frontier, or the second camera stop on the way to it, gives it up; and
2. frontiers with no way to them (the capsule a camera stop marks no-go across the wall it saw, 0.3 m wide, and the clearance) are
   "unreachable". In the n1 run of seed 8, "explored: no reachable frontier left (7 frontiers, 7 unreachable)" at 396 s and 39 %: nine
   frontiers given up, seven stops, 1 retry, and seven frontiers standing.

Now (camera range only; the sonar's "explored" is as it was): when the planner finds nothing, the given-up frontiers are forgotten once
(`retry_passes`, 1: the map has changed since they were looked at) and tried again; then if the planner, with no give-ups, still finds a
frontier, or finds frontiers with no way to them, the run ends **"open floor the camera could not certify: N frontiers looked at and given up"**
or **"... N frontiers, none with a way to them (stops, clearance)"**, counted (`uncertified_ends`, `frontiers_left`, in the `camera rate`
line), and `explored()` is false. "Explored" is now only a plan with no frontier at all. Tested on the plant (`test_explorer_camera`, `unsettled
frontier` and `wall behind the map`).

**"No leg could be driven"** is `max_aborted_legs` (6) back-offs in a row with no leg done. In the baseline's seed 3 five of the six were camera
stops (a wall at 69 cm) and one STUCK: it ended at 191 s with 28 % and 4 legs done. It is not a fault of the rover: the camera stops it 0.72 m
from every wall, it backs off, marks the capsule no-go, and the frontiers near walls are the ones left. A person standing next to the rover
would see it sitting in a corner of the lab facing a wall, the head centred. What they should do: nothing is broken; move the rover to open
floor (or run `--explore-box` away from the wall), and start again. It stays a reason to stop: not counting camera
stops toward it (`--explore-stop-aborts 0`, counted as `camera_stops_not_aborted`) kept seed 3 running but drove the rover on into the corner after each
stop, to 2 to 3 cm of a wall (section 3). With it counted, seed 3 of the final build still ran the full 420 s (59 %): the other changes
(a leg per certified view, fewer repeated looks) were enough there.

## 3. What was changed, and what each did

Each is a camera-mode setting of `ExploreConfig` (off, or as before, with the sonar; `explorer.hpp`), with `roverslam` options to switch it
(`--explore-retry`, `--explore-stop-aborts`, `--explore-look-giveup`, `--explore-look-sweep`, `--explore-fwd-look`, `--explore-roll`). The safety
envelope is untouched: the trust limit (1.0 m), the blind strip (0.55 m), the stop distance by real speed (0.62 m plus 0.5 s of travel at 0.20
m/s or more), the 0.30 m of unvouched travel, the creep and the backstops. The tests of the camera rules (`test_camera_range`,
`test_explorer_camera`'s wall, speed and silent cases) pass unchanged.

| change | evidence (accounting) | effect |
|---|---|---|
| an honest end reason (two kinds); one retry of the given-up frontiers | "explored" with 7 frontiers standing | the ends say what they are (seed 5 ends at 228 s as "open floor not certified"); `--explore-stop-aborts 0` (stops not counted) is **out**, see below |
| a frontier is given up at the **second** look from the same place (was the third), and the look's sweep is 30 degrees each side (was 45) | the second look sees what the first saw; each give-up cost three sweeps of 12 s | standing 71 to 75 % to 61 to 69 %, legs 0.21 to 0.27 m to 0.31 to 0.37 m; the eight seeds 41 to 46 % and 4.7 to 6.4 m (table below) |
| **forward looks** (a station with no sweep after a leg driven to its end with the camera vouching, up to three in a row): off by default | the sweep is 60 % of the time and a leg is 0.3 m | on the plant 4.2 m to 6.3 m in the same time. On the twin lab: 9 to 11 of 41 stations were forward looks (the rest end in a stop, an unsettled frontier or a turn), path up by a third, coverage not up, false free share up from 3.6 % to 17 %, and with the other changes off (`aB`) three of four runs ended "no leg could be driven" at 199 to 359 s with 25 to 37 %. **Out**, kept as an option |
| **rolling legs** (plan again from where the rover is when a leg has under 0.15 m left, and carry the leg on if the way goes on straight, no station): off by default | a leg is as long as the last view confirmed | on the plant the lab is done in 118 s against 154 s not done; on the twin lab it carried a leg on 0 to 1 times a run (the floor ahead is not yet confirmed at the end of a leg: the band is 0.2 m deep). **Out**, kept as an option |

Not changed, with the reason: the 0.75 m `far_confirm_m` (it is the guard against the dark skirting painting free floor through a wall; the held
third of the floor is the cost, and raising it is a map-quality decision, not a rate one), the stop and trust numbers, the pivots (10 to 14 %,
each leg's turn; fewer legs would turn less), and "false blocked" (no false stop was seen in the 24 runs read: every camera stop was at a wall,
so there was no false-blocked share to vote down).

### The eight seeds

All runs 420 s of simulated time, `lab_norange`, no contacts in any (not one in the 56 runs of this record). Mean over the seeds; "nearest" is
the smallest wall clearance of any seed (`min_clearance_m`, the body's edge to the wall).

| seed | baseline (coordinator, main d94f1cf) cov % / path m | **final** ended | cov % | path m | false free % | nearest cm |
|---|---|---|---|---|---|---|
| 1 | 35 / 2.9 | limit 421 s | 49.0 | 6.54 | 3.4 | 15.6 |
| 2 | 45 / 6.4 | limit 420 s | 42.0 | 6.08 | 0.3 | 28.7 |
| 3 | 29 / 3.0 ("no leg could be driven", 229 s) | limit 421 s | 59.3 | 9.12 | 0.0 | 13.5 |
| 4 | 42 / 4.7 | limit 420 s | 50.0 | 7.08 | 15.5 | 21.4 |
| 5 | 36 / 3.0 ("explored", 407 s) | **open floor not certified, 228 s** | 21.9 | 1.13 | 24.4 | 30.9 |
| 6 | 40 / 3.3 ("explored", 379 s) | limit 420 s | 45.0 | 6.93 | 7.8 | 38.4 |
| 7 | 61 / 7.4 | limit 420 s | 55.5 | 8.36 | 7.5 | 24.7 |
| 8 | 38 / 6.5 | limit 420 s | 47.7 | 5.64 | 11.5 | 45.7 |
| mean | 41 / 4.7 | | **46.3** | **6.36** | 8.8 | 13.5 (min) |

No contacts in any run; the smallest approach is 13.5 cm (the baseline's smallest on these seeds was 16.5 cm). Time of the final runs (seeds 1, 3, 7;
seed 5 ended early): standing at stations 61 to 69 % (was 71 to 75 %), driving 18 to 25 % (was 12 to 16 %), legs of a mean 0.31 to 0.37 m (was 0.21 to
0.27), median 0.32 to 0.39 m. Coverage is up by 5 points and path by 1.7 m on the mean: a little more than the run-to-run noise (about 5 points), so read
it as "somewhat better", driven by the path.

**Seed 5 now ends at 228 s, with 22 %, and says why**: "open floor the camera could not certify: 5 frontiers looked at and given up" (7 given up, 1 retry,
3.4 m2 free, 664 cells held back). That is the new end reason doing its job, and it is a loss against the baseline's "explored" at 36 %; the cost of an
honest end is that a run with a bad start stops earlier. What the person at the rover does with it: nothing is broken; it is the rover saying that the
frontiers left are ones the camera could not settle; move it to open floor and start again, or raise `--explore-look-giveup`.

### What was tried and dropped (the evidence)

Four-seed ablations (seeds 2, 4, 6, 8; the baseline's own are in b1), all with no contacts:

| run | what | cov % | path m | false free % | nearest cm |
|---|---|---|---|---|---|
| b1 | main | 43 (seed mean over 4) | 4.7 | 5.3 | 19.2 (min over 8) |
| n3 | everything on (forward look, retry, camera stops not counted, give-up 2, look sweep 30) | 44.1 (8 seeds) | 6.5 | 17.1 | **7.0** |
| aB | forward looks only | 33.0 | 4.2 | 10.4 | 17.4; three of four ended "no leg could be driven" at 199 to 359 s |
| aA | look changes only (give-up 2, sweep 30) | 46.9 | 5.9 | 10.6 | 6.7 |
| h1 | + retry, camera stops not counted, give-up 3 | 41.9 | 5.5 | 6.0 | **2.2** (seed 2) |
| c1, c2 | seed 2 again with main's behaviour for all the options | 35.8, 48.3 | 3.2, 4.5 | 19.6, 12.8 | 28.5, 31.2 |
| **f2** | **final** (retry, give-up 2, look sweep 30; camera stops counted) | 46.3 | 6.36 | 8.8 | 13.5 |

- **Camera stops not counted as aborted legs is out.** It was the cause of nearest approaches of 2 to 3 cm on seed 2 (h1: 2.2 cm; g1: 3.0 cm; n3: 12.8
  cm), where main's behaviour gives 28 to 31 cm in two repeats: after a stop the rover went on, again and again, into the corner. Under 5 cm is out by the
  brief's rule, and it is: the setting stays (`--explore-stop-aborts 0`) and is off.
- **Forward looks are out** (off by default): no coverage, more false free, and alone they ended 3 of 4 runs early.
- **Rolling legs are off** (see the table above).
- In: the retry pass and the honest end reasons, the second-look give-up and the 30 degree look sweep, and the new accounting tools.

## 4. What a person should expect, and what the time-of-flight sensor changes

Read for the real rover from the twin's rate (the twin's floor is the lab's carpet model and its camera is the measured one; the real
carpet's model-mismatch skip and the pose drift will make it worse, not better):

- **In ten minutes the first camera-only Explore of the lab's open carpet** will drive **6 to 9 m of path in 25 to 30 legs of 0.3 to 0.4 m**
  and map about **45 % of the lab's floor** (46 % mean, 42 to 59 % at 420 s on the twin, the map growing more slowly as it goes; one seed in
  eight ended early at 22 % with "open floor the camera could not certify"). It ends on the time limit,
  not "explored". It will stand at a station about 65 % of the time (a head sweep 8 s long, 40 times), stop 0.72 m from each wall, and back
  off from it. Its average speed over the run is 1.5 to 2 cm/s, though it drives at 0.2 m/s: do not take that for a stall.
- **The map will have false free floor** (3 to 10 % of the free cells on the twin, up to 20 % in some runs, in the filter's frame, so drift is in
  it): the dark skirting and the pose, both. Walls are thin, 120 to 270 cells of them.
- **Can the camera alone map a room in a reasonable time?** On this evidence no: the floor the camera can certify is a band 0.2 m deep and 0.6
  m wide in front of the rover, so a 15 m2 room takes 15 to 20 m of path and, with the rover standing two thirds of the time, 20 to 30 minutes
  if everything went right, and the runs show it does not (a third of the floor seen is held back and the frontier rules spend the time).
  It is good for **a first look at a room, short supervised runs, and the floor the rover will drive over next**, not for mapping a room.
- **This is the evidence for the time-of-flight sensor** (a VL53L8CX, 8 x 8 zones, 4 m, on the pan head), in these terms of the accounting: (a)
  the stop distance: the 0.72 m is the blind strip (0.55 m) plus the run-on, and a ranging sensor has no blind strip, so a stop at 0.3 m plus the
  run-on and the legs can end 0.4 m from a wall instead of 0.72; (b) the legs: 0.25 m because a leg is as long as the last view confirmed; with
  rays to 4 m a leg is `leg_max_m` (1 m) and the 40 stations become 10; (c) the sweeps: a sweep sees the walls in a 7 s sector at 3 to 4 m
  where the camera sees a 0.2 m band, and a third of the floor is no longer held back, because the free space along a ray to the wall is
  certified by the ray; (d) the sonar's figures on the same lab are the bound: 90 to 98 % coverage and 11 m of path, in less than the 420 s.
  What it would not change: the floor the camera sees (cables, a thin chair leg between two zones, a board that is flat and dark), so the
  camera stays for the floor and the hit rule stays for the rest. A time-of-flight sensor 8 x 8 sees a chair leg only if it is in a zone.

## 5. What is not established

- The twin's runs are not repeatable (the same seed gives a different run): means over eight seeds are good to about 5 points of coverage and
  1 m of path. The gains of the look changes are inside that: what the record supports is the **time accounting** (standing 75 % to 65 %),
  the **ends** (no early "no leg could be driven", an honest reason), and the **absence** of a gain from the forward looks and the rolling
  legs; not a number of points of coverage.
- The false free share moves from run to run by more than the changes do (0 to 27 %). It is in the filter's frame; I did not separate drift
  from the camera's own mistakes.
- Nothing here ran on the real rover or the real carpet; the camera's model mismatch (23 % of the frames in seed 5) is the twin's.
- The lens's blind strip and the 0.75 m band are the camera's geometry (measured, docs/2026-12-07-camera-range.md); the planner's use of
  held cells is what makes the third of the floor unreachable: a planner that drove into held floor along a corridor the camera vouches for would
  be a rate gain and a safety decision, and is not made here.
