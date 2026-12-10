# Is main's exploring worse than the close approach's own batch? (rover-bot#123)

Read with `docs/2026-12-09-close-approach.md` and `docs/2026-12-09-explore-director-rover.md`.

## Verdict

**No loss that the twin can show.** The close approach's own batch said 47.8 % (8 seeds); the director record's on-board arm said 36.7 % (5 seeds, two ended
early). Measured with one method at the close approach's merge on main (`3cef229`, which already has the false-STUCK fix under it) and at main (`c479bfa`),
16 seeds each (seeds 1 to 16, 420 s, camera only):

| | coverage, mean of 16 | path m | legs | legs completed | camera stops | runs ended early | contacts |
|---|---|---|---|---|---|---|---|
| `3cef229` | **44.0** | 5.17 | 31.9 | 9.6 | 9.1 | 3 | 0 |
| `c479bfa` (main) | **42.5** | 4.58 | 32.9 | 10.4 | 8.2 | 3 | 0 |

Paired by seed, main minus `3cef229`: coverage **-1.5 points** (sd of the 16 differences 12.3, se 3.1, t -0.47; main lower in 10 of 16 seeds); path
**-0.6 m** (se 0.64; lower in 8 of 16). Not distinguishable from zero. The first eight seeds alone looked like a loss (46.6 against 40.2, three early ends
against one); seeds 9 to 16 reversed it (41.4 against 44.9, two early ends against none): that flip is the noise. The same seed does not give the same run twice,
and the sd of a paired seed difference is 12 points, so with 16 seeds a true loss under about 6 points (2 se) cannot be excluded either: **what is shown is
"no loss of the size the 36.7 suggested (about 10 points)", not "exactly equal".** Because nothing was worse, I did not bisect the merges, and I changed no
behaviour.

An extra point at `47dcc41` (the director's rover side, the commit the 36.7 came from), seeds 1 to 8: coverage **43.2** (path 5.28 m, 0 early ends, 0 contacts),
against 46.6 for `3cef229` on the same eight seeds (paired difference -3.4, se 4.2). So the director's own arm was a low draw: on seeds 1 to 5 it said 36.7; the
same seeds gave 48.0 at `3cef229`, 45.5 at main and 44.3 at `47dcc41` here.

## How each batch was run (the difference of method: none that matters)

- Close approach: `build/run_batch.sh OUT "1 2 3 4 5 6 7 8"` (`docs/2026-12-08-camera-explore-rate.md`; the script was an untracked file and is gone):
  `sim/explore_run.py lab_norange`, the lab world, the real odometry profile with the gyro, no range sensor, `slam_body_half_mm = 100`, 420 s, seeds 1 to 8,
  two at a time. Coverage is `result.json` `series[-1].coverage` (the share of the cells the body's centre can be in that the map holds as free), printed
  by `tools/explore_rate_table.py`. It ran on the close approach's branch **before** the false-STUCK fix was under it.
- Director record: the same run name and settings (its kept `slam.conf`: `slam_range_sensor = none`, `slam_body_half_mm = 100`, nothing else), seeds 1 to 5
  only, sessions in `/tmp/dirrun/batch/nearest` (still there), the same coverage column (its `/tmp/dirrun/aggregate.py`), "ended early" = sim time under 415 s.
- This check: `sim/explore_run.py lab_norange OUT/sN --seed N --conf-set slam_range_sensor=none --conf-set slam_body_half_mm=100`, each commit built in its
  own worktree (`roverslam`, `roverd`, `rover-core-lib`), two runs at a time (one per commit), seeds 1 to 8 then 9 to 16. The home marker is off on the
  twin ("this map's origin is NOT the home marker": its world has no triangle), and `slam_explore_director` is `onboard`. The twin was shared with another
  job's one twin at a time.

So the world, the settings, the coverage column and the 420 s are the same in all three. What differs is the seeds (8 against 5), the commit, and chance.

## Per seed (coverage %, path m, legs, legs completed, camera stops [of which no-floor-frames], end)

"Foot" stops are the camera stops that are not no-floor-frame stops. The "no certified floor" kind ("no frame has certified the floor ahead: leg abandoned") fired
in **no** run at any commit. STUCKs: at most one in a run (the explorer's own count: `3cef229` seed 7, main seed 5), none in an early-ended run. Contacts: 0 in all 40 runs. Standing time
(phases other than drive and turn) was about 220 s (an early end) to 335 s a run at every commit (means 282, 285, 290 s). Camera stops and no-floor stops are counted from the roverslam log (`camera stop:` lines and
"frames in a row with no floor in the picture").

`3cef229` (kind of end: L = "no leg could be driven", C = "open floor the camera could not certify", else the 420 s limit):

| seed | cov | path | legs | done | stops [no-floor] | end |
|---|---|---|---|---|---|---|
| 1 | 42.5 | 6.57 | 31 | 13 | 6 [3] | |
| 2 | 52.9 | 7.49 | 32 | 13 | 9 [3] | |
| 3 | 35.1 | 4.00 | 32 | 7 | 9 [3] | L, 358 s |
| 4 | 59.2 | 6.89 | 30 | 13 | 10 [6] | |
| 5 | 50.4 | 6.47 | 41 | 9 | 14 [9] | |
| 6 | 42.8 | 4.33 | 35 | 5 | 14 [9] | |
| 7 | 41.6 | 3.52 | 33 | 11 | 4 [1] | |
| 8 | 48.4 | 7.42 | 31 | 10 | 11 [4] | |
| 9 | 37.9 | 4.16 | 36 | 8 | 12 [5] | |
| 10 | 45.0 | 5.62 | 32 | 11 | 10 [5] | |
| 11 | 36.5 | 1.96 | 24 | 8 | 6 [2] | L, 320 s |
| 12 | 45.0 | 6.25 | 31 | 9 | 10 [6] | |
| 13 | 40.3 | 5.07 | 25 | 9 | 7 [5] | C, 354 s |
| 14 | 49.3 | 5.13 | 28 | 11 | 6 [2] | |
| 15 | 30.0 | 3.87 | 36 | 4 | 11 [7] | |
| 16 | 47.0 | 4.05 | 33 | 12 | 6 [3] | |

`c479bfa` (main):

| seed | cov | path | legs | done | stops [no-floor] | end |
|---|---|---|---|---|---|---|
| 1 | 38.1 | 4.10 | 35 | 9 | 9 [6] | |
| 2 | 46.9 | 5.71 | 36 | 9 | 12 [5] | |
| 3 | 55.8 | 6.09 | 31 | 20 | 8 [2] | |
| 4 | 39.4 | 4.98 | 31 | 14 | 8 [4] | |
| 5 | 47.2 | 2.97 | 29 | 10 | 7 [1] | |
| 6 | 30.1 | 1.46 | 33 | 3 | 9 [3] | L, 366 s |
| 7 | 36.0 | 2.81 | 32 | 5 | 7 [4] | L, 345 s |
| 8 | 28.2 | 0.75 | 36 | 5 | 4 [1] | L, 352 s |
| 9 | 49.8 | 6.47 | 29 | 10 | 7 [0] | |
| 10 | 47.3 | 5.82 | 26 | 17 | 5 [3] | |
| 11 | 48.1 | 5.12 | 35 | 14 | 7 [3] | |
| 12 | 39.7 | 5.22 | 39 | 9 | 16 [8] | |
| 13 | 52.3 | 6.67 | 31 | 17 | 5 [4] | |
| 14 | 41.0 | 6.24 | 33 | 9 | 10 [5] | |
| 15 | 43.9 | 4.29 | 32 | 7 | 8 [2] | |
| 16 | 36.7 | 4.51 | 38 | 8 | 10 [5] | |

`47dcc41`, seeds 1 to 8: coverage 56.1, 48.2, 42.6, 38.2, 36.3, 34.6, 48.3, 41.7 (mean 43.2); path 5.28 m; legs 34.1; legs completed 9.8; no early ends.

## The early ends (all that ended before 415 s: 3cef 3 of 16, main 3 of 16, `47dcc41` 0 of 8, the director record's nearest arm 2 of 5)

Of the six here, five are "no leg could be driven" and one (`3cef229` seed 13) is "open floor the camera could not certify"; the director record's two were the
latter. The mechanism, from the run's own log (main seed 8, the worst: 28.2 %, 0.75 m in 352 s): the head's
sweeps lose the vision often (13 to 18 `VISION_LOST` stops a run), camera stops mark floor as blocked close to the body, and then leg after leg is begun and
abandoned with "the map changed under the leg" (`map_abandons`: 9 to 11 in main's three early runs), six legs in a row that could not be driven set off the
"forget the stops and look again" pass once, and the second such run of legs ends the run. It is not a rule of one of the six changes: it is in `3cef229` (seed 3: 5
map abandons, seed 11) and in the director record's runs (seed 4: 10 map abandons, no early end), the false-STUCK rules did not fire in any of them (0 STUCKs,
odom_stuck_events 0), the "given up at the second stop at the same object" rule fires in most runs (2 to 7 times) without ending them, and the home marker is
off on the twin. Main's three early ends are seeds 6, 7 and 8, run one after another (07:45 to 08:01), with another job's twin on the machine; I cannot say
whether load had a part (a load-dependent camera rate would feed the lost-vision stops above). Seeds 9 to 16 of the same build had none.

## What I did not establish

- Whether the early-end loop is more frequent on main than at `3cef229`: 3 of 16 each, and 3 of 8 on one half of main's seeds against 0 of 8 on the other.
  It is a defect in all of them worth its own issue (a run that abandons nine legs in a row is not exploring); I did not look for its cause beyond the log above.
- A loss smaller than about 6 points of coverage (the resolution of 16 paired seeds), and any effect of the machine's load on the batch.
- The real floor.

## Other

- Not run: the bisect over `471c02e` and `d0fd1e4` (nothing to locate). Their builds and an `47dcc41` build were made; only `47dcc41` was run.
- No behaviour was changed in this PR.
