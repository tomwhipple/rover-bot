# 2026-12-24: why held final legs end past the marker (rover-bot#149)

The twin batch of 2026-12-23 (`2026-12-23-stall-share-and-leg-gain.md`) left one question open: with a forced 4.4 s hold on the final leg, about one held
leg in five ended more than 0.15 m past the triangle's centroid (5 of 20 with `gain_stall_share` 0.2, 4 of 19 with 0.3), against 1 of 7 on 2026-12-21
after PR #282. This record answers it from the recordings of both batches alone (no new simulator run): the 46 counted held legs (7 + 19 + 20), the 44
free legs beside them, and the twin's natural hold of 2026-12-20 (issue Next 5). Scripts and outputs: mira `~/rover-data/analysis/2026-12-24-held-past/`.

## The counts are noise

| | past | Fisher exact, two-sided |
|---|---|---|
| 2026-12-21 (PR #282, seed 0) | 1 of 7 | |
| 2026-12-23, 0.3 | 4 of 19 | against 12-21: p = 1.00 |
| 2026-12-23, 0.2 | 5 of 20 | against 12-21: p = 1.00; against 0.3: p = 1.00 |
| all three (Freeman-Halton, 3 x 2) | 10 of 46 | p = 1.00 |

Pooled, 10 of 46 (22 %, 95 % interval 11 to 36 %); 1 of 7 alone is 0.4 to 58 %. There is no difference between the batches or the arms to explain.
One thing did differ in how the legs began: on 2026-12-21, 4 of the 7 held legs had under 0.05 m of free travel before the hold (they began at 0.74
to 0.78 m, inside the hold's 0.80 m), so it came before any scale was measured, and none of the 4 ended past; on 2026-12-23 that was 5 of 39
(p = 0.02). The S legs below need some free travel before the hold.

## What the past is made of

For each leg, from its finds, pose and truth: the blind part (after the last find, about 0.65 m from the marker) is driven for `r_last / scale` by the
pose, and the body covers `k` times the pose's travel there. So past = **scale part** (`r_last / scale - r_last`, a scale under 1 lengthens the blind
part) + **pose part** (`(k - 1)` times the blind part's pose travel) + the find's own range error (-0.04 to +0.03 m). The scale each leg used is read
from the recording (`r_last` over the blind part's pose travel; within 0.05 of run.txt's `home_run_leg_scale` on 45 of 46 legs, 0.08 on the other),
the scale the stall held at from the log's stall notes, and when it was set from `trace.csv`'s `leg_m`.

| leg (arm run#attempt) | past | scale held at the stall | scale of the blind part | scale part | pose part (k) | class |
|---|---|---|---|---|---|---|
| 0.3 05#2 | 0.35 | x0.63 | x0.63 | +0.39 | +0.00 (1.00) | S1 |
| 0.3 05#3 | 0.24 | x0.72 | x0.73 | +0.24 | +0.03 (1.04) | S1 |
| 0.3 08#0 | 0.27 | x0.87 | x0.61 | +0.43 | -0.17 (0.84) | S2 |
| 0.3 12#1 | 0.48 | x0.79 | x0.77 | +0.19 | +0.28 (1.33) | S1 + G |
| 0.2 02#1 | 0.26 | x1.43 | x0.71 | +0.26 | +0.01 (1.01) | S2 |
| 0.2 05#0 | 0.21 | x0.89 | x0.88 | +0.08 | +0.15 (1.21) | G |
| 0.2 07#0 | 0.20 | x1.00 | x0.95 | +0.03 | +0.17 (1.24) | G |
| 0.2 11#1 | 0.44 | x0.77 | x0.77 | +0.20 | +0.27 (1.32) | S1 + G |
| 0.2 12#0 | 0.42 | x0.65 | x0.64 | +0.35 | +0.11 (1.11) | S1 |
| 12-21 04#1 | 0.17 | x1.16 | x0.81 | +0.14 | +0.05 (1.06) | S2 |

**S1, 5 legs: the scale a stall goes back to was itself measured over held travel.** `final_servo` takes the scale as the range closed over the
pose's travel since the leg began, at every find; the stall check looks once per 0.15 m of the pose's travel. When the hold begins between two checks,
the pose runs on and the range stands, so the ratio falls with each find (0.3 05#3, replayed at the frames' pose: x0.98, x0.93, x0.80, x0.70, x0.63; the explorer held x0.72) while staying over the floor
of x0.6 that `home_scale_lo` lets be learnt. The check at the end of that stretch passes, because the stretch was only partly held (0.08 m closed over
0.18 m, a ratio of 0.44 against the 0.3 it needs), and that makes the diluted scale the one the next check, which sees the stall, goes back to. The
hold is at 0.80 m and the finds end at about 0.65 m, so nothing clean comes after it: the blind part is driven at x0.63 to x0.79. On 0.3 05#2 the first
check's stretch itself took in the hold's start (0.12 m closed over 0.19 m: x0.63).

**S2, 3 legs: the scale measured again after the stall** (PR #282's rule: from where the range closes again) over the least 0.15 m, right after the
hold, with finds at 0.75 to 0.63 m: x0.61, x0.71, x0.81. Two errors are large over so short a baseline. Near the blind edge the find's range reads
long against the truth (its error moves from -0.035 m to between +0.01 and +0.025 m: 0.2 02#1 read 0.705 m at 0.680), and the body starts again from
rest while the pose goes on at the commanded speed. Over both batches the re-measure changed a leg's scale by more than 0.05 on 4 legs: 3 ended past,
the 4th (0.3 06#0, x1.07 to x0.89) 0.13 m short.

**G, 4 legs (2 alone): the pose read the blind part short** (k 1.21 to 1.33). On three legs the wheel gains fell in the hold (0.2 05#0 by 28 %, 07#0
by 19 %, 11#1 by 35 %: all in the 0.2 arm, which let the gains move in 8 of 22 holds against 3 with 0.3). On 0.3 12#1 they held through the hold and
fell 2.5 s after it, in the blind part, from 0.084 to 0.0605 on frames that used the sonar; why the sonar taught that is not established. The free
legs show how large the pose part is with no hold at all: -0.25 to +0.21 m (k medians 0.85 to 0.99 by batch).

The same faults sit on legs that did not end past: 0.3 11#0 held x0.73 (S1) and ended level with the centroid because the pose over-read the blind part (k 0.71);
0.2 02#0 held x0.75 and ended 0.12 m past. Over all 46 legs, a blind-part scale of x0.80 or less ended past on 7 of 9 legs, any other on 3 of 37
(p = 0.0001).

**The CPU does not explain it.** On 2026-12-23, legs of attempts `sim/starved.py` called starved: 6 of 24 past; not starved: 3 of 15 (p = 1.00). The
odometry's frame intervals on every held leg were 68 to 88 ms at most (124 ms once, 0.2 11#1). The finds reach the explorer late (0.3 05#2: 0.43 s
after the frame; it takes the pose's travel back by the pose's speed times that lag), and a replay of `final_servo` at the frames' own pose differs
from the explorer's final scale by over 0.05 on 22 of 46 legs, mostly through the re-measure after the stall; it shows S1 on the same legs.

## A rule that removes S1 and S2, judged on the recorded legs

Replayed on each held leg's recorded finds (frame-time pose), the blind part driven again at the rule's scale with the leg's recorded `k`
(`rules.py`; an estimate: the twin runs in closed loop and real time):

| rule | past | short by over 0.15 m | either | median \|along\| |
|---|---|---|---|---|
| today | 10 of 46 | 8 | 18 | 0.130 m |
| a stall goes back to the scale one stretch earlier | 5 | 11 | 16 | 0.110 m |
| the measure ends at the last find where the range closed, on every leg | 6 | 10 | 16 | 0.118 m |
| **at a stall, the scale to the last find where the range closed, over 0.30 m or more (else the leg's first), kept for the leg** | **3** | **8** | **11** | **0.058 m** |
| the same over 0.15 m / 0.25 m / 0.35 m | 3 / 3 / 3 | 13 / 9 / 8 | 16 / 12 / 11 | 0.096 / 0.062 / 0.061 m |
| at a stall, the run's scale, kept | 3 | 7 | 10 | 0.075 m |

The three left past are the G legs (0.16 to 0.23 m). The rule changes nothing on a leg without a stall: none of the 44 free legs had one. Its cost:
`home_late_stall_test` (the pose reading 1.5 times short, no fixes' scale, a false stall late on the leg) learnt its x1.5 over less than 0.30 m of
pose travel, so the rule goes back to the leg's first scale there and ends 0.31 m past, as PR #276 did (with 0.15 m it keeps x1.62, but the twin's
held legs end short more often: the first 0.15 m of a leg read up to x1.67, the pose under-reading the drive's start).

The rule is on branch `fix/149-stall-fallback-scale` (commit 51dd220, in mira's `~/code/rover-bot` clone, not pushed: its gate runs the twin, and no
simulator runs at night) as `home_stall_fallback_m`, **0 (off) by default**: no behaviour change until a twin batch judges it. Host test
`home_stall_fallback_test` (5 holds of 4.4 s on the stand-in, from 0.86 to 0.70 m: all counted, none claimed, every park within 0.12 m at 0.30; the
stand-in does not reproduce the twin's diluted scales: today's rule's worst there is x0.87, 0.07 m past).

**The batch that decides it** (by day, under `sim-slot`, as 2026-12-23's `onerun.sh`/`lanes.sh`): arm A = the branch as it is (the switch off: main's
behaviour), arm B = the same with the default set to 0.30 in a second worktree. `test_go_home_twin`, old mast, the forced hold
`TWIN_HOLD=0.80,4.4,103,xy` (2026-12-21's `plug-hold`), twin seed = run index through `plug/attempts.py`: 16 held runs an arm (seeds 1 to 16) and 6
free runs an arm (seeds 1 to 6), the two arms side by side. Bars, to be written down before any result is read: take 0.30 only if (1) B's counted held
legs past by over 0.15 m are at most half of A's count and at most 1 in 8 of B's held legs; (2) B's held legs off by over 0.15 m either way are no more
than A's; (3) no held leg says "parked on the marker"; (4) B's free runs all pass, count no stall, and their true park error median is within 0.02 m of
A's. Every attempt counts, starved or not; the not-starved ones are shown as a check. (About 20 held legs an arm cannot show 3 in 46 against 10 in 46
as significant on its own; the bars ask for the direction and size the replay predicts, and no new harm.)

## Why the twin's wheels held on 2026-12-20 (Next 5)

The one natural hold (`2026-12-20-go-home-receive-time/gh/05-fix`, attempt 0, mira) was a contact, not the wheels. The final leg ran north from about
0.8 m south of the marker with the body's centre at x = -1.025 (world); 0.4 s into it the chassis (a cylinder of radius 0.10 m, `sim/rover.xml`) met
`chair_leg2` of `lab_2026_12_07.xml` (a 4 cm box at (-1.15, -0.72), its east face at x = -1.13). For 4.4 s the body's x stayed at -1.03008, 0.0999 m
from that face, while it slid 3.7 cm north and turned 20 degrees about the leg (left PWM 110, right 70); then the heading error went over 30 degrees,
the explorer turned again, and the leg went on. The twin's sim time kept pace with the wall clock throughout (no starved twin). The leg is beside the
body, not ahead of it, so neither the camera's stop nor the sonar could see it; whether the chair leg was in the map when the final leg was checked
is not established. The chassis's least clearance to the chair's four legs on every final leg (`legclear.py`): 2026-12-20, 42 attempts, 0.000 m on
this one and 0.065 m at the next nearest; 2026-12-21 (main and both fix batches, free), 65 attempts, 0.34 m at the nearest; 2026-12-23 free, 37
attempts, 0.59 m. A natural hold needs a final leg that passes within the body's radius of a chair leg, which the staging pose rarely sets up.
