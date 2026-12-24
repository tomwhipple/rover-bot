# 2026-12-24: the stall fallback and the twin's gain switches, on two twin batches (rover-bot#149)

Two changes, each judged by bars written before its batch was read (`DECLARED.txt` in each analysis directory on mira).

| change | tried | verdict | why |
|---|---|---|---|
| `home_stall_fallback_m` (`pi/slam/explorer.hpp`, draft PR #301) | 0.30 | **not taken** (stays off; PR closed) | bar 3: two held legs in arm B said "parked on the marker" (one 0.36 m past). Bars 1, 2 and 4 passed |
| twin gain cap and switches (`OdomConfig::twin()`) | `gain_sigma_max` 0.02, `gain_fwd_judged`, `slip_stale_s` 1.0 | **not taken** (main unchanged) | bar 3: free runs' park error median 0.128 m against 0.104 (0.024 above; the bar allows 0.02). Bars 1 and 2 passed; nothing in either direction is beyond noise |

## (a) `home_stall_fallback_m` 0.30 against off

**Setup.** `test_go_home_twin` (old mast). Arm A: PR #301's branch rebased on main fa357de with the switch off (main's behaviour). Arm B: the same tree
with the default set to 0.30. Forced hold `TWIN_HOLD=0.80,4.4,103,xy` (2026-12-21's `plug-hold`), the twin's seed equal to the run index: 16 held runs
(seeds 1 to 16) and 6 free runs (seeds 1 to 6) an arm, the arms side by side under `sim-slot`, 08:17 to 10:39. Every attempt counted: 56 of the 91
attempts were starved by `sim/starved.py`'s rule. Scripts and outputs: mira `~/rover-data/analysis/2026-12-24-fallback-batch/` (`arms.txt`,
`ext-*.txt`, `RECORD.md`).

| | A: off (main) | B: 0.30 |
|---|---|---|
| held runs, attempts | 16, 35 | 16, 32 |
| held final legs with the marker's finds | 27 | 24 |
| counted in `home_run_leg_stalls` | 27 | **22** |
| said "parked on the marker" | 0 | **2** (12#1, 14#2) |
| **past the centroid by more than 0.15 m** | **4 of 27** (0.16, 0.17, 0.23, 0.25 m) | **2 of 24** (0.28, 0.36 m) |
| short of it by more than 0.15 m | 3 | 3 |
| off by more than 0.15 m either way | 7 | 5 |
| truth from the centroid, median / largest | 0.068 / 0.252 m | 0.082 / 0.362 m |
| free runs passed | 5 of 6 | 6 of 6 |
| free attempts counting a stall | 0 | 0 |
| free attempts parked on the marker | 7 of 9 | 10 of 15 |
| **true park error, median** / largest | **0.113** / 0.185 m | **0.078** / 0.235 m |
| `home_run_park_off_m`, median / largest | 0.043 / 0.081 m | 0.040 / 0.057 m |
| free legs past by more than 0.15 m | 0 | 1 (0.23 m) |

**The bars.**
1. B's held legs past at most half of A's and at most 1 in 8 of B's: 2 against 4, and 2 of 24. **Passes.**
2. B's held legs off either way no more than A's: 5 against 7. **Passes.**
3. No held leg says "parked on the marker": B's 12#1 (0.36 m past by the truth, `home_run_park_off_m` 0.072) and 14#2 (0.10 m from the centroid,
   0.058). **Fails.**
4. B's free runs all pass, count no stall, and park within 0.02 m of A's median: 6 of 6, no stall, 0.078 against 0.113 m (better; the bar guards
   against harm). **Passes.**

**0.30 is not taken.** The switch stays off and PR #301 is closed (its branch `fix/149-stall-fallback-scale` is kept).

**The two claims are not the switch's doing, but they are a fault.** On both legs no stall was counted at all (0 in `run.txt`, no "a stall, not a
scale" in the log). Until a stall is counted the switch changes nothing (`final_servo` only notes the last closing find; the scale, the leg's length
and the stall check are main's), so these legs ran as main would have. Their scales were learnt over the held travel (x0.62 and x0.78), and the park's
check, on that scale, passed. In 12#1 the marker was found through the hold, the range standing at 0.68 m while the pose went on about 0.19 m, and the
check still did not fire.

Why (`uncounted/FINDINGS.md`, a find-by-find rebuild of what `final_servo` saw, which reproduces the run's stall count on 45 of the 53 held legs of
both arms exactly and on the other 8 to within one late stall): the check looks at fixed blocks of at least `home_servo_min_m` (0.15 m) of the pose's
travel, and its anchor (`stall_a_`, `stall_r_`) moves only when a block is checked. On these legs the pose crept only 0.16 to 0.18 m while the body was
held, and that travel fell across two blocks, each filled out by real closing travel (before the hold in one, after the release in the other), so
neither block failed. In 12#1 the hold spanned the pose's travel 0.10 to 0.29 m: the check at 0.177 m saw the range close 0.099 m (0.053 needed) and the
one at 0.376 m 0.096 m (0.060 needed). The scale was then measured from the leg's start over the hold, x0.623, just above the 0.6 floor. Over the 53 held
legs of both arms every one whose pose crept 0.27 m or more during the hold was counted (45 of 45); of the 8 with 0.24 m or less, 3 were missed (B 12#1,
B 14#2, and A 04#1, which ended blind and is not among the 27 above) and one (A 03#2) was caught by 2 mm. Arm A has the same weakness; it did not
happen to claim.

A remedy, tried offline only on the same recorded find sequences: check at every find against the latest earlier find at least 0.15 m of travel back
(a short history from the leg's start or the last stall, cleared on a stall). It catches all 53 held legs (50 now) and fires no false stall on the 17 free
final legs, but it tests about five times as often, and the closest free leg's margin was 0.02 m.

What the batch does say for the switch: it halved the held legs past (2 against 4, the replay predicted 3 against 10 over 46), with no more legs off
either way and no harm on free runs. Bar 1 and 2's sizes are within the noise of 25 legs an arm (Fisher's p for 2 of 24 against 4 of 27 is 0.67).

## (b) the twin's gain cap and the two gain switches

**Setup.** As (a), after it (10:41 to 12:26), both arms on main because (a) did not land. Arm A: main fa357de. Arm B: main with three lines in
`OdomConfig::twin()` (`pi/slam/odometry.hpp`): `gain_sigma_max = 0.02` (the twin had no cap; the rover's is 0.04), `gain_fwd_judged = true` and
`slip_stale_s = 1.0` (`2026-12-24-gains-and-corridor.md`). 16 held and 6 free runs an arm, same seeds, same forced hold. 45 of the 72 attempts were
starved. Gain fall = the filter's mean wheel gain (`odom.csv`) from just before the hold to the end of the final leg (`gains.py`, `gainfall.py`).
Mira `~/rover-data/analysis/2026-12-24-gains-batch/`.

| | A: main | B: cap 0.02 + both switches |
|---|---|---|
| held runs, attempts | 16, 25 | 16, 27 |
| held final legs with the marker's finds | 20 | 20 |
| counted / said "parked on the marker" | 20 / 0 | 20 / 0 |
| **gains fell by more than 15 % (hold to leg end)** | **1 of 20** (−21 %) | **0 of 20** |
| gain change, median / range | +9.9 % / −21 to +61 % | +2.5 % / −4 to +35 % |
| past the centroid by more than 0.15 m | 3 of 20 (0.17, 0.20, 0.73 m) | 1 of 20 (0.17 m) |
| short of it by more than 0.15 m | 3 | 2 |
| **off by more than 0.15 m either way** | **6** | **3** |
| truth from the centroid, median / largest | 0.098 / 0.730 m | 0.068 / 0.294 m |
| free runs passed | 6 of 6 | 6 of 6 |
| free attempts parked on the marker | 10 of 11 | 8 of 9 |
| **true park error, median** / largest | **0.104** / 0.272 m | **0.128** / 0.214 m |
| `home_run_park_off_m`, median / largest | 0.042 / 0.086 m | 0.036 / 0.042 m |

**The bars.**
1. B's gains fall by over 15 % on at most 1 in 8 held legs, and on fewer than A's: 0 of 20 against 1 of 20. **Passes** (by one leg).
2. B's held legs off either way no more than A's: 3 against 6. **Passes.**
3. B's free runs all pass and their park error median is within 0.02 m of A's: 6 of 6, but 0.128 against 0.104 m, 0.024 above. **Fails.**
4. The gate on B: not run, as 3 already fails.

**Not taken; main is unchanged** (the arm's branch was not pushed; its three lines are above). Read with the sizes: every difference here is noise at
20 legs and 8 to 10 parks an arm (Fisher p 0.60 for past, 0.45 for off, 1.0 for the gain falls; Mann-Whitney p 0.59 for the free parks). Both arms'
free parks mostly end short along the leg (A 9 of 10, B 7 of 8). What B clearly does is keep the gains in a band (over the free runs' go-home
recordings 0.079 to 0.107 against A's 0.064 to 0.127). The problem the switches were made for was rare on main today: one held leg in 20 lost over 15 % of its gain, against 5 and
6 of 44 in the replays of 2026-12-23's batch (`2026-12-24-gains-and-corridor.md`). The one held leg that drove far past in A (09#0, 0.73 m) learnt
the final leg's scale x0.65 after its stall, the S1/S2 cause of `2026-12-24-held-legs-past.md`, not the gains (they rose 8 %).

## (c) the same two arms with `slam_range_sensor = none`, as the real rover runs

No bar: a description (the gains doc asked for one such batch). Both arms as (b); every chain's roverslam set to `slam_range_sensor = none` (the test
sets `sonar`), 8 held runs (seeds 1 to 8) and 4 free runs (seeds 1 to 4) an arm, 12:26 to 13:45. 33 of 45 attempts starved. Mira
`~/rover-data/analysis/2026-12-24-range-none/`.

| | A: main | B: cap 0.02 + both switches |
|---|---|---|
| held attempts | 16 | 13 |
| **ended "the marker was not seen"** | **6** (and 1 other end) | **9** |
| held final legs with the marker's finds | 9 | 3 |
| counted / said "parked on the marker" | 8 / **4** | 3 / **1** |
| ... of which 0.15 m or more from the centroid by the truth | 2 (03#2 0.25 m past with 2 stalls counted; 04#1 0.38 m short, none counted) | 1 (06#0 0.33 m short, 1 stall counted) |
| held legs off by more than 0.15 m either way | 5 of 9 | 1 of 3 |
| gains fell by more than 15 % | 1 of 9 (−29 %) | 0 of 3 |
| free runs passed | 3 of 4 (04: parked 122 degrees off home's heading) | 4 of 4 |
| free parks on the marker, true error median / largest | 6, 0.073 / 0.181 m | 9, 0.063 / 0.195 m |

With the sonar, 8 of section (b)'s 52 held attempts ended "the marker was not seen"; with `none` 15 of 29 did, and a held leg can say "parked on the
marker" 0.25 to 0.38 m off, its park's check (`home_park_off_m`) reading only 0.04 to 0.13 m. Why is open: the pose runs on through the hold as far
as with the sonar (median 0.48 m against 0.45 and 0.54 m over the hold, `hcreep.py`), so it is not a pose that stood still. The free runs are as
good as with the sonar or better (median 0.073 and 0.063 m against 0.104 and 0.128). The forced hold pins the body and lifts it 5 mm so the wheels turn free, which is the twin's
stand-in for a stall, not a measured real one; but `none` is what the real rover runs, so this is the case that matters for Next 1.

## What follows (issue #149)

- **The stall check's blocks** (section a): draft PR #303 adds `home_stall_sliding` (default off): the check slides over the finds. Host test
  `home_stall_sliding_test`: on the stand-in 2 of 18 short holds go uncounted with it off and none with it on; some short holds park up to 0.11 m past
  with it on, against 0.03 m off. Judge it with a twin batch (held runs whose pose creeps under 0.25 m are the case: about 1 in 6 held legs).
- **A held final leg with `slam_range_sensor = none`** (section c): why it ends blind so often, and why the park's check does not stop the wrong
  claims there. This is the real rover's setting.
- `home_stall_fallback_m` (PR #301, closed) and the twin's gain cap and switches are not taken. Both could be judged again on bigger batches, but
  neither batch shows harm or help beyond noise, and the gains fell on only 1 of 20 held legs on main.
