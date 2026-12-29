# What the pre-push gate costs (rover-bot#183)

`make prepush` (tools/prepush.sh, the pre-push hook) on mira, 32 cores, 124 GB. The gates run side by side, so the wall time is the
longest one. `python3 -I tools/gate_cost.py [--all] [--since 2026-12-09]` prints this kind of table (runs, failures, min, median,
max, latest seconds) from `build/prepush-logs`; `--all` adds the logs of the sibling worktrees.

## Before and after (seconds)

| gate | before (gates of 2026-12-09 to 12-11) | after | what changed |
|---|---|---|---|
| sim-test, alone | 986 to 1518 (median 1023) | 205 to 230 when it passed (223, 227, 378 beside someone's gate) | the live twin stacks run side by side (PR #188) |
| sim-test, in a push beside another builder's gate | about 1100 to 1250 | 246 | same |
| cppcheck, cold (new worktree, no shared copy) | 1422 to 2500, one process | 462 with `-j8`; 363 after a header change with no seed | `tools/cppcheck.sh` (PR #184) |
| cppcheck, new worktree seeded from the shared copy | same as cold | 3 | `~/.cache/rover-bot/cppcheck` |
| cppcheck, nothing changed | 2 (a cache hit) | 2 | |
| cppcheck, main changed headers since the last run | | 350 (its seed was stale) | one cold run, then warm again |
| tidy, alone | 205 (one file after another) | 36 (`GATE_JOBS=8`) | one clang-tidy per file, in parallel (#184) |
| tidy, in the gate | 110 to 254 | 40 to 66 | |
| pi-test | 70 to 395 (median 277) | 73 to 168 | the 60 sanitizer binaries compile in parallel (#184) |
| pi-test, nothing to compile (alone, by hand) | 71, 75 (the tests one after another) | 11, 11, 14, 19, 19, 17 (six runs in a row; the last three beside another builder's gate, load 18 to 38) | the 79 tests run `GATE_JOBS` (8) at a time, each in a scratch directory of its own (tools/run_tests.sh) |
| slam-cv-test, cross-gate, roverd-test and the rest | 25 to 120, under 30 | the same | not changed |
| the whole gate | 1000 to 1500 (sim-test) | 250 to 380 | |

Beside a second gate the numbers above are the worst of the runs I could measure: the compiles of both gates start together at the
push, so cross-gate and slam-cv-test took 94 and 115 s instead of 45 and 28 in the push that had another gate beside it. The target
was under 10 minutes alone and under 15 beside another gate: both are met with a wide margin; what is left is not worth another cut.

## The done-when count (2026-12-14, 04:17 to 05:05, quiet machine, `rover-gate` on a fresh worktree of main 858a452)

Load average (1 minute) just before each run was 3 to 7. "Beside" is a robo-control gate started the same second through `robo-gate`.

| run | wall (s) | result | slowest gates |
|---|---|---|---|
| alone 1 (first run: cold compiles) | 349 | passed | sim-test 283, pi-test 129, slam-cv-test 114, cross-gate 112 |
| alone 2 | 240 | passed | sim-test 239, tidy 59 |
| alone 3 | 249 | failed: `test_labeller_bus` (23 of 24 keyframes distinct) | sim-test 248 |
| alone, re-run of 3 | 220 | passed | |
| beside 1 | 252 | passed | sim-test 252, tidy 62 |
| beside 2 | 271 | passed | |
| beside 3 | 223 | passed | |
| beside 4 | 241 | passed | |

Three passing runs alone (349, 240, 220 s) and four beside another gate (223 to 271 s), every check of the gate in each, against the
targets of 600 s alone and 900 s beside. The one failure is the known `test_labeller_bus` flake above; it passed on the re-run.
Beside another gate the whole gate was within 30 s of the warm gate alone.

## What sets the floor now

One run of the simulated twin in real time. `sim/rover_twin.py` paces on `time.monotonic()`; roverd and roverslam read the boot and
wall clocks (`CLOCK_BOOTTIME`), so the live tests cannot run faster than real time and no test of them is shortened by a faster
simulator. The longest group (test_go_home_twin's run, then the home-trail module's chain, then test_stations_bus's restart test)
is 3 to 4 minutes; the in-process twin tests (not real time) add about 200 s of work spread over the workers and are not on the
critical path. A live stack costs about 0.12 of a core (the twin and roverslam wait most of the time); a whole sim-test averages
0.8 cores and peaks at 2.7. `PYTEST_WORKERS` defaults to a quarter of the CPUs the process may use (`nproc`), 4 to 8, never `-n auto`.
Per-test durations: `PYTEST_ADDOPTS=--durations=30 make sim-test`.

A whole gate, alone: 888 CPU-seconds over about 4 minutes (under 1 core on average), about 15 cores for the minute of the compiles,
6.5 GB at the peak.

## The gate under load (2026-12-23)

Five gates in one night failed in sim-test, each with other tests, on commits that passed when the machine was quiet. Two causes, neither in the
rover's software:

- **The real-time tests ran at the lowest priority on the machine.** `tools/prepush.sh` runs sim-test at nice 0 and the compiles at nice 10, but the lab
  server is a Pop!_OS desktop, whose `system76-scheduler` puts every process named `make`, `cmake`, `g++`, ... at nice 19 and SCHED_IDLE (a new one within
  a second, one started by `nice` at its next round, up to a minute later). What such a make starts from then on inherits it, and nobody without a
  privilege can go back up. sim-test's make first built its test binaries, so the pytest it started after them, and with it every twin, roverd and
  roverslam, was at nice 19, below the gate's own compiles and every other job. Now the recipes of sim-test and roverd-test are one shell that make
  starts at once, the builds are a make of their own under it, and the log says `sim-test: runs at nice 0, SCHED_OTHER` or warns
  (`tools/say_priority.sh`).
- **Some tests read the host's timing as the rover's.** `test_twin.py` read the pan's sweep off a file that a twin catching up rewrites once per burst; it
  now reads a log the twin writes as it steps (`--pose-log`), and picks the answers to a command by the sequence number the firmware echoes. The two
  go-home tests asked for a run before the mapper had heard its first ControlState; they now ask again on that one refusal, as the others did.

What is left is a run that really is short of the CPU: the chain runs on the wall clock, so nothing slows it down without changing what is measured. The
kernel counts how long each thread waited for a CPU, and `sim/starved.py` samples that over a live run (`starved.txt` in the run's directory). A run over
its limits is made once more, whatever it came to, with a warning in pytest's summary that has the numbers; the second is judged as it is. A run that was
not starved is judged as before, so nothing else is ever tried again. On a gate at nice 19 but with cores free no thread waited more than 0.11 s in a
window of 0.5 s; the limits are 0.4 s once, or over 0.1 s in a twentieth of the windows.

Measured with the eight affected test files, 8 workers, confined to 6 CPUs that 5 busy loops at nice 0 shared:

| run | twins' priority | result | wall (s) |
|---|---|---|---|
| before 1 | (not sampled) | 5 failed, 12 errors, 24 passed | 415 |
| before 2 | nice 19 | 2 failed, 8 errors, 31 passed | 490 |
| after 1 | nice 0 | 41 passed; all 9 live runs starved and made twice | 437 |
| after 2 | nice 0 | 41 passed; all 9 live runs starved and made twice | 519 |

That is a harder place than the gate's own (32 CPUs). The second runs there were as short of the CPU as the first and passed: at nice 0 the chain
bears far more than the limits, which are set low on purpose (a run made again costs minutes, a wrong answer costs the night's trust).

## Slots (decided by the owner of the wrappers, 2026-12-11)

Three full gates at once by day and two from 21:45 to 07:00, not pinned to CPUs. Numbers it rests on: the average gate is under 1 core,
its burst 15 cores for a minute, so three side by side fit in 32 cores; pinning was measured and costs: sim-test pinned to 8 CPUs
took 490 s with 4 workers (960 s with the 2 workers a plain quarter of 8 would give, with 4 errors in the home-trail tests), 549 s
pinned to 12 CPUs with 3 workers, against 205 to 230 s unpinned; robo-control's gate went from 125 to 198 s pinned to 8. The
proposal I made (four by day) is superseded and not kept.

## The rule that skips gates (tools/gate_plan.py)

A push whose diff against `origin/main` changes only documents (a Markdown, PNG, JPEG or SVG file under `docs/`, a Markdown file in
the repository root, `tools/tracked_images.tsv`) skips these gates, and the push prints `rule:` and `skipped:` lines:

| skipped | why a document cannot reach it |
|---|---|
| sim-test, roverd-test, roverslam-test | they run the twin, roverd, roverslam and pytest on sim/ and pi/; nothing under docs/ is read (the mentions of docs/ in code are comments that name a record) |
| slam-cv-test, pi-test | compiled and run from pi/ sources and the shell tests of tools/ and pi/ |
| cross-gate | cross-builds the Pi's programs from pi/ |
| sketch-compile | compiles firmware/rover |

Always run: common-rules, image-guard, generated, the firmware host build, host, opencv-test, cppcheck, tidy, mypy. Anything else runs
every gate: any path outside the allowlist (a Markdown file in pi/, sim/, tools/ or firmware/ is not a document; neither is a new
directory or file type, a path with `..`, or an absolute path), a diff that cannot be read, an empty diff, a missing python3, or
`PREPUSH_ALL=1`. Renames count as a delete and an add, so code moved into docs/ is still a change to code. The table test is
`tools/test_gate_plan.py` (in pi-test).

A docs-only push, run through the hook's script with the base set to the commit before it (2026-12-11, a new worktree): the five
gates left ran in 381 s, 324 of them a cold cppcheck (a worktree's first run, after main had changed headers); with a warm cppcheck it
is under a minute after the 56 s of `generated` and the firmware host build. The output said `rule: docs-only: 1 changed file(s)...`
and `skipped: sketch-compile cross-gate sim-test roverd-test roverslam-test slam-cv-test pi-test`.

## Known remaining flake

`sim/tests/test_go_home_twin.py::test_the_truth_says_it_came_home` fails about 1 run in 3: the rover parks 0.4 to 0.7 m from the marker.
It is a real parking fault, worked on under rover-bot#149; the test is untouched here. Under a heavy pin (4 workers on 8 CPUs) the
same module also fails its other two tests ("no known way home"). `test_labeller_bus` was also flaky under load (23 of 24 keyframes
labelled) and is started last for that reason (the test is untouched).

When a live module whose run is a module fixture fails (go home and home trail on either head, console explore, off limits, the record on the
bus, service runs, the IMU's hung bus), its run directories are copied out of pytest's temporary directory to
`~/rover-data/failed-gate-runs/<UTC time>-<commit>-<module>/` (`ROVER_FAILED_RUNS` names another place), and the test output names it.
The modules whose runs are made in the test itself (map, pose, stations, layers and labeller on the bus, explore, continue map, hand drive)
keep the failed test's directory, as `<UTC time>-<commit>-<module>-<test>/` (the fixture `kept_run` of `sim/keep_failed.py`).
Pytest itself keeps the directories of the last three sessions of the user, so three more runs of any test delete them.
Each entry holds `facts.txt` (what the run came to, the load, the lines of `starved.txt`) and, for every run of the module (both tries, and a
starved run that was made again) or of the test, the twin's `truth.csv`, the explorer's `trace.csv`, the logs of the twin, roverd and roverslam, the conf and
`starved.txt`. The go-home and home-trail tests run with `--no-record`, so there is no recording, `odom.csv` or `home.csv`. The newest 30 are
kept; only directories with the marker file `.rover-failed-run` are deleted; files over 200 MB are left out (`sim/keep_failed.py`).

The home-trail test's length check is against the twin's truth, and a rover that pushes against a chair leg fails it with the machine idle: the
wheels turn, the twin's floor gives no forward fit, and the pose runs on at half to two thirds of the wheels' speed (rover-bot#324). Its message
and `facts.txt` say how long the body was held and how far the pose ran in that time, beside the waits for a CPU and the longest gap between poses.

## Not done

- `pi/slam/main.cpp` is 369 CPU seconds in one cppcheck process (7 configurations, about 53 s each): it sets a cold cppcheck run at
  about 6 minutes. Splitting its configurations into processes risks the whole-program findings, so it is left; cold runs are rare
  with the shared copy.

## pi-test's tests side by side (tools/run_tests.sh)

pi-test runs its tests `GATE_JOBS` at a time (a quarter of the cores, 2 to 8; 8 on mira), the longest first (the order of `PI_TESTS` in
mk/test.mk, from measured times). Each test gets `TMPDIR` set to an empty directory of its own, outside the checkout, removed when it
ends; its output goes to `build/pi-test-logs/<run>/<name>.log`. A line per test says ok or FAIL as it ends; then each failing test's
name and whole log are printed, and the status is non-zero. The longest test, test_map_store_accept (11 to 19 s), sets the time now.

What the tests share, checked one by one (pi/, the shell tests of pi/ and tools/, tools/test_gate_plan.py):

| what | tests | how they stay apart |
|---|---|---|
| scratch directories | the shell tests, test_recording, test_map_store(_accept), test_map_dir, test_map_join, test_power_cut, test_keyframe_http, test_view_keyframe, test_recorder, test_run_recording, test_gate_plan | `mktemp -d`, `mkdtemp` or `tempfile`, under `$TMPDIR` or `build/test/` |
| scratch files that ignored `$TMPDIR` | test_mapper, test_live_shadow, test_single_owner (`/tmp/...XXXXXX`, unique but left behind when a test died: 471 of them in mira's /tmp) | now under `$TMPDIR` |
| one fixed file | test_explore_service wrote `build/test/explore-trace.csv` (and left `explore-decisions.csv`) | now a directory of its own under `$TMPDIR`, removed |
| a build root that must not be in a git repository | test_build_opencv | the scratch directories are under the caller's `${TMPDIR:-/tmp}`, not under build/ |
| ports | test_frame_source, test_recorder, test_keyframe_http (port 0: the system picks); test_rovercam (a port from its PID, another when taken); test_frame_source's refused connection is port 1; `rover snap` in test_rover_args tries the stream port 8080, which no test listens on | nothing to change |
| unix sockets, shared memory, fixed processes | none | |
| reads only | the repository's fixtures, `~/rover-data/recordings` (test_view_keyframe) | |

The rover's argument and settings checks that were inline in the recipe are pi/test_rover_args.sh now (the same checks). Built but
not run by pi-test, before and after this change: test_explorer_lopsided, test_explorer_sonar, test_match_real, test_rehearsal_real
(in `SLAM_TESTS`, though some documents say they are in pi-test).
