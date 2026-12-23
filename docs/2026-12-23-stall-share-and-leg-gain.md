# 2026-12-23: the stall window's share and the matcher's leg gain, on one twin batch (rover-bot#149, #45, #42)

Two settings, each judged by a bar written before the batch was read. Both are kept.

| setting | tried | kept | why |
|---|---|---|---|
| `gain_stall_share` (`pi/slam/odometry.hpp`, the gains' stall window) | 0.2 | **0.3** | held final legs drove past the marker more often with 0.2 (5 of 20 against 4 of 19) |
| `odo_head_leg_gain` (`pi/slam/station_match.hpp`, the matcher's heading test) | 1.5 | **2.5** | 1.5 refuses 5 right pairs and 1 wrong one over 390 tables |

## Result

**(a) `gain_stall_share` 0.2 against 0.3.** `test_go_home_twin` (old mast), the two arms run side by side, the twin's seed equal to the run index in
both arms. A forced hold (12 runs an arm) and free runs (10 an arm). Every attempt counted, as on 2026-12-21.

| | 0.3 (main) | 0.2 |
|---|---|---|
| held runs, attempts | 12, 23 | 12, 22 |
| held final legs with the marker's finds | 19 | 20 |
| counted in `home_run_leg_stalls` | 19 (1 to 4 stalls) | 20 (1 to 4) |
| said "parked on the marker" | 0 | 0 |
| **past the centroid by more than 0.15 m** | **4 of 19** (0.24, 0.27, 0.35, 0.48 m) | **5 of 20** (0.20, 0.21, 0.26, 0.43, 0.44 m) |
| runs (seeds) with a held leg past | 3 of 12 (5, 8, 12) | 5 of 12 (2, 5, 7, 11, 12) |
| truth from the centroid, median / largest | 0.145 / 0.483 m | 0.119 / 0.438 m |
| along the leg, median | +0.005 m | +0.028 m |
| gains through the hold (change within 0.003) | 17 of 22 holds; fell in 3, by 0.014 at most | 11 of 22; fell in 8, by 0.042 at most |
| free runs passed | 10 of 10 | 10 of 10 |
| free attempts parked on the marker | 12 of 17 | 17 of 20 |
| **true park error, median** / largest | **0.119** / 0.294 m | **0.103** / 0.259 m |
| `home_run_park_off_m`, median / largest | 0.040 / 0.051 m | 0.047 / 0.071 m |
| free legs past by more than 0.15 m | 0 | 1 (0.17 m) |

The bar (set before): take 0.2 only if its held legs drive past no more often than with 0.3 (this batch's same-seed arm, and 1 of 7 on 2026-12-21),
and its free runs' park error is no worse (median, against this batch's 0.3 arm and 2026-12-21's 0.117 m). The park error passes (0.103 m). The held
legs fail: 5 of 20 past against 4 of 19, and both far above 2026-12-21's 1 of 7. **0.3 is kept.**

Neither difference is large next to the noise: 4 of 19 against 5 of 20 says nothing either way, and main's own arm (the build 2026-12-21's 1 of 7
came from, with later changes) now drives past 4 times in 19. What does differ is the gains: with 0.2 the window let them move during 8 of the 22 holds
against 3 with 0.3. That is the expected cost of a lower share (it fires on less). The reason to lower it was the real floor's false firings (0.2
keeps the six real stalls and drops 11 of the other 13), and those moved the end pose 33 mm at most (`2026-12-22-stall-window-real.md`).

Only the attempts that `sim/starved.py` did not call starved (a check, not the bar): 0.3 2 past of 9 held legs, park error median 0.119 m over 5;
0.2 1 of 6, 0.099 m over 5. 1 of 6 is still above 1 of 7, and the samples are too small to say more.

**(b) `odo_head_leg_gain` 1.5 against 2.5.** Station-match tables (`slam-match --all --truth`, main acfed62) of every recording with the twin's truth
made after 2026-12-17 that is still on mira; each table's accepted pairs re-judged with the matcher's odometry gate at each gain
(`sim/match_truth_summary.py`'s arithmetic, `--odo-gate 4.5,0.4,3,2,GAIN`; a lower gain can only refuse pairs). Wrong = heading over 5 degrees or
direction over 20; good = heading within 3 degrees (and direction within 20).

| tables | tables, pairs | 2.5: accepted / wrong / good | 1.5: accepted / wrong / good | 1.5 refuses |
|---|---|---|---|---|
| this batch (each exploring and go-home run) | 164, 2371 | 251 / 4 / 243 | 249 / 4 / 241 | 2 good |
| 2026-12-21's go-home batch (`final-leg-stall`) | 206, 2947 | 301 / 5 / 287 | 298 / 5 / 284 | 3 good |
| 2026-12-21's look batch (`station-overlap`, matched again) | 20, 5743 | 131 / 7 / 116 | 129 / 6 / 116 | 1 wrong, 1 neither |
| **all** | 390, 11061 | **683 / 16 / 646** | **676 / 15 / 641** | 1 wrong, 5 good, 1 neither |

The bar (set before): take 1.5 only if it removes wrong accepts and loses no right (good) pair, over all the tables. It removes one wrong pair and
loses five good ones (heading errors -2.7 to +1.3 degrees, 0.14 to 0.81 m apart). **2.5 is kept.** 1.0 loses 9 good pairs for the same one wrong.

The look batch's 20 tables as `2026-12-23-filter-sd.md` section 4 had them (made on 2026-12-21) give that record's numbers again (140 / 8 / 124 and
137 / 6 / 124); matched with today's main (the place floor is 0.2 m since, `2026-12-23-place-floor.md`) they give the row above. Of the 9 wrong
accepts on the go-home recordings, 4 are directions alone (stations 0.04 to 0.18 m apart), which the heading's gain does not touch, and the 5 headings
off by 5.1 to 7.2 degrees pass the heading test at 1.5 as well.

## What was run

- Worktrees at main acfed62: rover-bot `day-149b` (0.3) and `day-149b-share02` (the same with only the default changed to 0.2; that change is not
  kept), robo-control `day-149b`. CPU only, software EGL. Every run under `~/code/claude-runs/bin/sim-slot`, two at a time (one an arm), each in its
  own network namespace, sessions in a temp directory. 08:43 to 10:45.
- `test_go_home_twin`, as on 2026-12-21: 100 s of exploring, then Go home; each exploring run recorded (`slam_record_dir`, the deployed setting) for
  its `run.txt` and for (b).
- **Seeds.** The test gives the twin no seed, so every run of 2026-12-21 had seed 0. A pytest plugin added `--seed N` (the twin's noise: the
  simulated gyro's noise and bias, the sonar's echo noise), N the run index, the same in both arms: holds seeds 1 to 12, free runs 1 to 10. A seed does
  not make a run repeatable (the twin's threads run in real time), so a seed's two runs are not the same drive; the arms are compared as totals.
- **The forced hold**, 2026-12-21's (`TWIN_HOLD=0.80,4.4,103,xy`): once, after 103 s of simulated time, the first time the body is within 0.80 m of
  the triangle driving at it, its place is pinned for 4.4 s (it may still turn and shake). No change to the twin. 39 of the 45 held attempts held on a
  final leg with the marker's finds; the others held on a leg that never saw it (ended "the marker was not seen"), ended "no way onto the home
  marker", or were not held.
- **Starved runs.** Main now makes a run once more when `sim/starved.py` finds it starved of the CPU (one thread waiting 0.4 s in a 0.5 s window, or
  5 % of windows late), and judges the second. 54 of the 82 attempts were starved: 40 by the test's own client alone (mostly one late window),
  14 with the twin or roverslam late too. They are
  counted, as 2026-12-21 counted every attempt (it had no such check); both arms ran side by side under the same load.
- Held legs past, the truth's holds and the park error are measured as on 2026-12-21 (`ext.py`): past is the leg's end beyond the triangle's centroid
  along the line from where the final leg's drive began, over 0.15 m.

Mira `~/rover-data/analysis/2026-12-23-stall-share/`: `DECLARED.txt` (both bars, written before the results), `RECORD.md`, the scripts (`onerun.sh`,
`lanes.sh`, `plug/`, `plug-hold/`, `ext.py`, `arms.py`, `gains.py`, `match.sh`, `legcmp.py`), the per-attempt extracts (`ext-*.json`, `.txt`),
`arms.txt`, `gains-hold-*.txt`, `legcmp.txt` and the station tables (`tables/`).

## Not covered

- Why the twin's held legs still end past the marker about one time in five with either share: the gains hold in most of them, so it is the scale
  measured before the hold or after it (2026-12-21's open question on the final leg's floor fits).
- A batch big enough to see a few points' difference in how often a held leg ends past: at one in five, telling 4 of 19 from 5 of 20 would take
  hundreds of runs.
