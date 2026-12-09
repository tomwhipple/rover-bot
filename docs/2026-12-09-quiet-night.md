# The gate's twin tests on a quiet night (rover-bot#77)

2026-12-09, 02:06 to 03:24 MST, mira, no interactive session. Main 5850b13 in a fresh worktree. 24 CPU-bound
processes (`nice -n 19 sh -c 'while :; do :; done'`) ran throughout; the tests ran at normal priority; CPU only
(`CUDA_VISIBLE_DEVICES=`, `JAX_PLATFORMS=cpu`); the other agents' gates were held off with `/tmp/nightly-rover-gate.lock`.
Scripts and every round's log: `~/rover-data/analysis/2026-12-09-quiet-night/` (not committed).

## What ran

Two streams side by side, each round of a stream a fresh pytest process, 20 rounds in a row:

| test | rounds | passed | failed |
|---|---|---|---|
| `test_worlds::test_cable_is_crossed_and_the_range_never_sees_it` | 20 | 20 | 0 |
| `test_twin::test_slows_and_creeps_into_the_wall_allows_reverse[1.0]` | 20 | 20 | 0 |
| `test_map_bus::test_map_on_the_bus[tour_a]` | 20 | 20 | 0 |
| `test_map_bus::test_map_on_the_bus[tour_b]` | 20 | 20 | 0 |
| `test_stations_bus::test_stations_and_keyframes[tour_a]` | 20 | 20 | 0 |
| `test_stations_bus::test_stations_and_keyframes[tour_b]` | 20 | 20 | 0 |

The gate's twin share, `sim/tests` as `make sim-test` runs it (8 workers, `--dist loadgroup`), 3 times after the streams
(the same 24 busy processes): 137 passed, 0 failed in each (656, 629 and 654 s).

The stations: `tour_a` made **5 stations in all 20 rounds**, `tour_b` **4 in all 20**. (On 2026-12-08, 8 runs of `tour_a`
alone gave 5, 5, 5, 4, 5, 4, 5, 5.) So `tour_a` still varies a little in the wild, and 3 was never seen.

## The station test's bounds

`tour_a` 3, 4 or 5 becomes 4 or 5; `tour_b` 3 or 4 becomes 4. The module's text now says what is measured (5 the usual).

Still fails when what it guards is broken (a deliberate local break in `pi/slam/station.hpp`, a copy not committed: `emit`
returns without making the station for given calls; `roverslam` rebuilt, the test run, the tree restored and rebuilt after):

| break | tour_a | tour_b | result |
|---|---|---|---|
| the third station of a run not made | 4 (allowed) | 3 | FAILED: "tour_b found 3 stations, expected one of (4,)" |
| the third and fourth not made | 3 | 2 | FAILED both: "tour_a found 3 stations, expected one of (4, 5)" |

With the old bounds the first break passes for both tours and the second for `tour_a`: the new bounds bite where the old did not.
(Tightening the station rule's heading limit from 0.14 to 0.02 rad changed nothing: the filter holds its heading during a sweep
since rover-bot#88.)

The other five tests were not changed, so their breaks are those of PR #86 (the cable made impassable; the creep removed; the first map
message dropped), recorded in its description.

## Not covered

Only the six tests named in #77's record and the gate's twin share. Each stream's rounds were run two at a time (the two
streams side by side), which loads the machine more than the gate does.
