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
| pi-test | 70 to 395 (median 277) | 73 to 168 | the 60 sanitizer binaries compile in parallel (#184); running them (about 60 s) now sets it |
| slam-cv-test, cross-gate, roverd-test and the rest | 25 to 120, under 30 | the same | not changed |
| the whole gate | 1000 to 1500 (sim-test) | 250 to 380 | |

Beside a second gate the numbers above are the worst of the runs I could measure: the compiles of both gates start together at the
push, so cross-gate and slam-cv-test took 94 and 115 s instead of 45 and 28 in the push that had another gate beside it. The target
was under 10 minutes alone and under 15 beside another gate: both are met with a wide margin; what is left is not worth another cut.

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

## Not done

- `pi/slam/main.cpp` is 369 CPU seconds in one cppcheck process (7 configurations, about 53 s each): it sets a cold cppcheck run at
  about 6 minutes. Splitting its configurations into processes risks the whole-program findings, so it is left; cold runs are rare
  with the shared copy.
- pi-test's remaining minute is the 60 test binaries run one after another; running them in parallel changes what shares /tmp and
  ports, and was not tried.
