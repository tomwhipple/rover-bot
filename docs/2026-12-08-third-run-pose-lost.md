# Why the third exploring run of a process ended POSE LOST, and what was changed (2026-12-08, part of #77)

`sim/tests/test_console_explore.py` (its shared fixture) and `sim/tests/test_service_runs.py` start several exploring runs in one
`roverslam` process, from a console's side. The gate failed four times in one day on the third run: the fixture timed out waiting for
"the third run: driving" with the status `END_POSE_LOST`; the service test's author had added one retry for exactly that case.
Both were put down to a busy machine. **It is not load.** It is a set-up fault: the twin chain ran `roverslam` without the gyro that
the real rover always has, so the heading's uncertainty only grew, run after run, until the pose was LOST.

## Reproduction (`sim/console_run.py` Chain, world doorway, start east; one process; four runs ended by a stop request, a person's TAKE, the console's Stop, a stop request)

On origin/main (1b41c96 and the next main, a run of the fixture's own sequence, no gyro), ambient load of other agents only (1.5 to 10 on 32
cores, not controlled):

| set | iterations | a run ended POSE LOST | the third run | the fourth run |
|---|---|---|---|---|
| without the gyro (as the gate ran) | 16 | 8 | 5 | 3 |

(The fourth run is refused with `END_REFUSED` / "the pose is lost" when the third ended lost.) The failures came at ambient load
1.5 and 2.5 as well as at 7: 4 of the first 12 iterations at a load average of 1.5 to 7.4. No run needed load.

Did #117 (the sonar rules, e6cfd35) raise the rate? Same no-gyro sequence, the two builds alternating, four `nice -n 10` busy loops beside
them (load 5.7 to 11.7), 8 sequences each: before #117 (4bdcb19) **1 of 8** lost the pose (the fourth run); after (e6cfd35) **4 of 8**
(the third run twice, the fourth once, the second once). Together with the unloaded runs above (before: 6 of 12 on 1b41c96, which is the
same slam code as 4bdcb19; after: 2 of 4) that is 7 of 20 before and 6 of 12 after: the rate was already high and the samples are too
small to say #117 changed it. It is not shown to be the cause of the failures reported since it merged; the gyro-less rig loses the pose at
this rate with or without it.

## The cause, from the odometry log

With the service's per-run recordings on (`odom.csv`, one directory per run) the filter's heading sd at the start of each run, and the
true heading error against the twin's truth log:

| run | heading sd at start | at end | note |
|---|---|---|---|
| 1 | 0.01 deg | 3.4 deg | |
| 2 | 3.4 | 9.2 | |
| 3 | 9.2 | 26.7 | true heading error 15 deg after two blind pivots (sd 10.6 to 18.7 to 26.6 deg) |
| 4 | 26.7 | LOST at 28.6 deg (0.5 rad) | first pivot, facing a wall at 38 cm: error 37 deg |

Another iteration: 2.6, 6.3, 29.8 (LOST in the third run). A third: 3.7, 6.6, 12.4, 21.1.

Why: without the gyro the filter's heading comes from the wheels and the camera alone. The explorer pivots next to the twin's blank
walls (a wall 38 to 47 cm ahead after a stop); the camera loses track in the pivot (VISION_LOST, then LOST in the first pivot of the
third run: `explore: lost with a wall 38 cm ahead: backing off`, two back-offs and two re-sweeps, `the pose is lost`). Nothing in the filter
ever lowers the pose's variance (no measurement observes x, y or the heading itself: the camera, the sonar and the gyro all measure rates
and distances), so what a blind pivot adds stays for the life of the process: the first runs' pivots leave the sd just under the LOST limit
(0.5 rad) and the third or fourth run's first pivot goes over it. The start of a run is not the fault (the run starts with sd 26.7 and
flags 0); it is the pivot that follows, with a heading error of 15 deg already in the state. Which pivot is blind is a matter of a few
frames (the stop time of the previous run, which frames the camera got), so a rerun passes about half the time.

The run's own frames, machine load and the explorer's start are not involved: the third run starts at the same pose (x 0.00 y 0.25, heading
2.31, a wall 45 cm ahead) in every iteration.

## Is the real rover exposed?

Less, and differently. The real rover has the BNO085 gyro, and the twin test rig did not (`--sim-sensors` is what gives the twin's
roverslam the twin's gyro; the explorer's own harness, `sim/explore_run.py --sensors gyro`, uses it; docs/2026-12-07-labeller-test-drift.md
found the same omission in another test). With the gyro, eight runs in one process, 3 iterations: heading sd 0.01 to 3.3 deg, position sd 102 mm
at the end of the eighth, no run lost. With the gyro and the measured hub dropouts (`--gyro-gaps real`, the gyro away about half of the driven
time), 2 iterations of eight runs: sd 6.2 to 8.5 deg heading, 116 to 154 mm position, none lost.

What remains true of the product: the filter's pose sd only grows, and LOST (sd over 1 m or 0.5 rad) is a latch for the life of the process
(the mapper also stops taking the sonar when LOST, `mapper.hpp`; the explorer refuses a start with REFUSAL_POSE_LOST). A rover that drives
long enough without the gyro, or for very many runs with it (position sd grows about 12 mm a run here: about 80 runs), will refuse every
Explore until `roverslam` restarts (a new map does that). That is a design limit, not a bug of the third run: the relief is an absolute
reference (the stations and the corrector, which this chain leaves off with `--no-keyframes`) and is not part of this change.

## The fix

`sim/console_run.py` `Chain(gyro=True)` (the default): the twin writes its simulated gyro (`--sim-sensors`, no dropouts: deterministic) and
roverslam reads it, as the real rover's does. `gyro=False` is the old, worst case, kept for a test that wants it. The retry in
`sim/tests/test_service_runs.py` (run-report, #119) is taken out: a run that ends POSE LOST now fails that test.

## After, with the fix, under load

12 iterations of the same four-run sequence, with four `nice -n 10` busy loops of my own running beside it (load average 4 to 11,
other agents' work included): **all 48 runs drove, 0 of 12 iterations lost the pose** (before: 8 of 16 iterations, 5 of 16 on the third run).
Eight-run sequences with the gyro: 3 of 3 clean, and 2 of 2 with the gyro's measured gaps.

Not done: a deterministic unit test of the sticky LOST (it would pin down a limit, not a fault of the chain); the production fix for a
long-lived LOST (relocalising against the stations) belongs with the corrector's work.
