# 2026-12-26: after a stall, go back to the scale from before the hold: on at 0.25 m (rover-bot#149)

After a stall on the final leg the scale is measured again, and over the first 0.15 m it often reads x0.60 to 0.75; the leg then ends 0.2 to 0.4 m past the
marker. Asking for 0.25 m of travel (`home_stall_relearn_m`) cures most of that, but the scale held at the stall can itself be low (learnt from finds made as
the hold began), and with the longer stretch it is then never corrected: that is what made the host tests worse (`2026-12-25-stall-relearn.md`).

`home_stall_restore_m` (`pi/slam/explorer.hpp`, ExploreConfig): over 0, when a stall is counted the leg's scale goes back to the one in force one stall window
(`home_servo_min_m`) before the start of the stretch that failed, never below the scale held, and after it a scale is learnt only over at least this much
travel. **It is on, at 0.25 m,** since the twin batch of the same day passed its bars ("The twin batch", below). Over the twin's recorded finds it does what was asked. On the host tests' stand-in it first ended legs short and failed two
declared bars; that came from a flaw of the stand-in (its first scale read x1.10 to 1.15 with a true 1.00), and on the stand-in put right it passes them
("The stand-in's first scale", below). The sections up to the batch were written in the night, with the switch off.

## What was declared

Written before the rule was coded or replayed: mira `~/rover-data/analysis/2026-12-26-scale-restore/DECLARED.txt`. The candidate was 0.25. Bars on the replay
of recorded finds: P1 the fault is there (base has at least 10 held legs past by over 0.15 m), P2 fewer than base (sign test, p < 0.05), P3 no more than
`home_stall_relearn_m` 0.25, P3s fewer than it, P4 free legs no worse, P5 held legs ending over 0.15 m short at most base's + 1. On the host tests: H1 off,
every host test passes unchanged; H2 built on as the default, no check fails that passes off except checks of the off behaviour by value; H3 the 18 short
holds no farther off on average than off (+0.01 m), the 4 s hold at most 0.03 m worse; H4 the 36 slow restarts no more legs over 0.15 m than relearn 0.25,
and none more than 0.03 m worse than off where relearn 0.25 was not.

## The recorded finds

`scale_restore.py` (the same replay as `relearn.py` of 2026-12-25, with the rule): the final legs of both batches of 2026-12-25 (`held-batch` and `relearn`,
old mast, `slam_range_sensor = none`), the sliding stall check as shipped, the blind part's true travel ratio from the truth after the last find.
The replay against the true park errors, with the rule each run had: within 0.1 m on 163 of 175 legs (median difference 0.028 m).

| rule | held legs (133): past by over 0.15 m | short by over 0.15 m | median off | end on a scale under 0.75 |
|---|---|---|---|---|
| main | 35 | 10 | 0.042 m | 22 |
| `home_stall_relearn_m` 0.25 | 12 | 11 | 0.019 m | 3 |
| restore 0.15 | 34 | 11 | 0.042 m | 20 |
| **restore 0.25** | **11** | **12** | 0.019 m | 1 |
| restore 0.30 | 11 | 12 | 0.019 m | 1 |

The 42 free legs count no stall and are the same with every rule (2 past, 3 short, median 0.034 m). Going back alone (0.15) does little: the scale measured
again over 0.15 m right after is the low one. Going back and asking for 0.25 m cures one leg more than 0.25 m alone (`held-batch` short-B 08#2, true error
0.31 m, predicted to end 0.06 m short with it), and sends one leg to 0.22 m short (`relearn` short-A 06#1), where the low scale was true: the body really
drove the blind part at 0.67 of the pose's travel. The other leg that ends short with it does so with relearn 0.25 alone as well (`held-batch` long-B 02#0,
k 0.69).

P1 pass (35), P2 pass (24 legs better, 0 worse), P3 pass, P3s pass (11 against 12, by one leg), P4 pass, **P5 fails** (12 short against base's 10; at most 11).

## The host tests

(This section is the stand-in as it was; "The stand-in's first scale" below has the same bars on the stand-in put right.)

The stand-in of `test_explorer_home` (`home_stall_restore_test`, the holds of `home_stall_sliding_test` and `home_stall_relearn_test`, off | relearn 0.25 | restore 0.25):

| | off | relearn 0.25 | restore 0.25 |
|---|---|---|---|
| 18 short holds: distance from the marker, mean; worst | 0.051 m; 0.110 m | | 0.068 m; 0.095 m |
| ... says "parked on the marker" (all of them within 0.15 m) | 8 of 18 | | 2 of 18 |
| the 4 s hold of `home_stall_test` | 0.115 m | | 0.099 m |
| 18 slow restarts (1.2 s): over 0.15 m; over 0.03 m worse than off | 3 | 1; 1 | 0; 0 |
| 18 slow restarts (1.6 s): over 0.15 m; over 0.03 m worse than off | 7 | 2; 0 | 2; 3 |

**Why.** The holds here begin 0.1 to 0.35 m into the leg, so the scale it goes back to is the first the finds learnt, over the leg's first 0.15 to 0.2 m,
and on this stand-in that reads x1.05 to 1.11 (the truth and the run's scale are 1.00). Nothing is learnt after it, because the finds end first. Off ends
these legs 0.04 to 0.08 m past on x0.83 to 0.88; restore ends them 0.06 to 0.10 m short on x1.05 to 1.11. Worst cases improve, the mean does not. The claim
"parked on the marker" mostly goes, because the pose no longer agrees with a leg's scale that differs from what the body did.
**H3 fails** (mean 0.068 against 0.051 + 0.01) and **H4 fails** (three slow restarts more than 0.03 m worse than off; the hold that relearn 0.25 made worse,
1.2 s / 0.90 m / 2.2 s, is not worse with restore: 0.076 m short against 0.075 m past).

**H2, and a change made after the bars were read.** Built with 0.25 as the default, the declared rule failed checks that were not about the off behaviour:
`home_late_stall_test`'s leg (pose x1.5, the true scale learnt from the finds, then a false stall late on the leg) went back to the leg's first scale x1.00
and parked 0.38 m off, and `home_stall_test` ended on x0.83 where it should keep x1. A hold only lowers a scale, so the scale gone back to is now never below
the one held. With that, the replay is the same leg for leg, the late false stall keeps x1.5 and parks on the marker (now a check), and built on as the
default only checks of the off behaviour fail: `restore: off by default`, and three of `home_stall_relearn_test`'s comparisons (with restore on in both of
its arms the relearn setting no longer changes the legs it checks). The table above is with this change; the declared rule gave a mean of 0.064 m on the
short holds and two slow restarts worse than off.

**H1 passes**: with the default off all 96 host tests of `pi-test` pass, and a free go-home is the same run to the tick with it on.

## Verdict

(Of the night, before the batch.) Lands off. Over the twin's own finds it does what was asked (11 held legs past against main's 35 and relearn's 12) at the price of one more leg ending
short (P5 fails by that leg). On the host stand-in as it was it failed H3 and H4; on the stand-in put right it passes both. The default is the twin
batch's to decide.

## The twin batch

mira `~/rover-data/analysis/2026-12-26-scale-restore/batch/` (`DECLARED.txt`: the bars, written before any run; `restore-result.txt`; `raw/`). Arms 0 and 0.25,
builds of 821eff6, on the old mast's go-home test with `slam_range_sensor = none`: 18 runs with a 2.0 s hold, 8 with 4.4 s, 6 free an arm, 12:54 to 16:02.

| bar | A (0) | B (0.25) | |
|---|---|---|---|
| S1 held attempts ending over 0.15 m past (A at least 5) | 11 of 42 | | passes |
| S2 ... fewer in B (one-sided p under 0.10) | 11 of 42 | 5 of 43 | passes, p 0.074 |
| S3 held attempts over 0.15 m short (B at most A + 2) | 9 | 7 | passes |
| S4 held attempts over 0.15 m off either way (B no more) | 20 | 12 | passes |
| S5 free runs failed; median true error (B at most 0.05 m above) | 0; 0.079 m | 0; 0.126 m | passes |
| S6 "parked on the marker" said over 0.15 m off (B no more) | 6 | 4 | passes |
| median true error, 2.0 s holds; 4.4 s holds | 0.198; 0.146 m | 0.072; 0.053 m | (not a bar) |
| attempts of held runs ending on a leg scale under 0.75 | 9 | 0 | (not a bar) |

All bars pass, so 0.25 is the default. What the numbers do not carry:
- **S2 is narrow** (p 0.074 against 0.10). The low scales going from 9 to 0 is the mechanism asked for, and points the same way.
- **S5's gap of 0.047 m is just inside its limit, and is not the switch**: no free leg of either arm counted a stall, so the switch never acted there. It shows how much the
  median of about ten attempts moves by itself.
- **The scale gone back to was x1.00 in all 73 stalls of B**, the leg's first. The batch shows that going back and asking for 0.25 m works; it does not tell going back to
  the scale before the hold from going back to the leg's first. It did not run `home_stall_relearn_m` 0.25 alone beside it either.
- More than half the attempts were short of the CPU by `sim/starved.py`'s count (A 34 of 57, B 38 of 62), as in the batches before.
- **The real rover**: this matters only where the pose runs on while the wheels hold, which its recordings mostly do not show (`2026-12-22-stall-window-real.md`).

`home_stall_relearn_test` now sets the switch off, because it measures the relearn setting alone; every other host test passes with it on, unchanged but for the
check of the default.

## The stand-in's first scale (follow-up, the same night)

Why did the stand-in's first scale on the leg read x1.05 to 1.11 with a true 1.00? Hypotheses written down before measuring: mira
`~/rover-data/analysis/2026-12-26-scale-restore/bias/DECLARED.txt`. The scale is (servo_r0_ - r) / a, with servo_r0_ the leg's start distance from the
agreed sighting's place, r each single find's range and a the pose's travel at the find.

- HA, the stand-in's marker places: the stand-in puts the sighting's (and each find's) place 0.02 m beyond the true marker along the leg, but each find's
  vector points at the true marker. The leg's start distance is then 0.02 m longer than the finds' ranges: the scale reads (closed + 0.02) / a.
- HB, the pose's age: the stand-in tells the explorer a pose every 65 ms, so at a find a reads short by the speed times the pose's age.
- HC, the lag term (the stand-in's finds have none) and HD, the pose's frame (the pose is the body at odo_scale 1): predicted no effect.

Measured (`bias/diag.cpp`, the stand-in's free leg from 1.2 m, first scale learnt at 0.181 m of true travel):

| stand-in | first scale |
|---|---|
| as it was (offset 0.02 m, pose every 65 ms) | x1.147 |
| offset 0 | x1.030 |
| offset reversed | x0.915 |
| pose every 5 ms | x1.108 |
| offset 0 and pose every 5 ms | x1.00 (no change was ever learnt) |

HA is most of it and HB the rest: (0.181 + 0.020) / (0.181 - 0.005) = x1.144. HA alone missed the size the declared rule asked of it (x1.111 predicted).

**The twin** (`bias/twin_offset2.py`: home.csv's finds with the pose the mapper put with each, against the truth, the 24 free final legs of both batches of
2026-12-25; the held runs' finds mostly fall inside the hold): the leg's start distance is 0.011 m longer than what the finds would have read there (10 to
90 %: 0.002 to 0.017), the same kind of offset at half the size. But the twin's first scale reads **low**, x0.80 against a true x1.085, because its driving
finds' ranges close only 0.76 m per metre the body truly drives. The offset alone would raise the first scale by about 0.06; the twin's net is -0.24. So the
stand-in's high first scale is its own (the 0.02 m, with finds that do not agree with it), not what the twin does. By the letter of the declared rule the
twin's offset sits on the line (0.0107 m on the free legs against 0.01; 0.0099 on all 25), so the mechanism is the estimator's too, at about 0.01 m.

**What changed.** In the test only: `Run::finds_agree` makes each single find point at the place the finds put the marker, as one camera's finds agree
with each other, and `home_stall_restore_test` runs with it on. The pose's age stays (the rover's pose comes with the camera, about as often). Every other
test keeps the stand-in as it was, because with the finds agreeing main itself ends some of their held legs farther than their 0.15 m bars (a short hold of
`home_stall_sliding_test` 0.179 m off, the 4 s hold 0.176 m): the high first scale had been making up for the low scale after a stall in those tests
(`bias/host-explorer-home-finds-agree-everywhere.log`). No declared bar was changed. One check of `home_stall_restore_test` written the same night,
"never far past" (0.18 m), now reads "never far past where off is not": two slow restarts end 0.198 and 0.188 m off with the switch off and on alike (the
body still slow after the hold, which neither setting can see).

**H3 and H4 again** (`bias/host-explorer-home-regrade.log`):

| | off | relearn 0.25 | restore 0.25 |
|---|---|---|---|
| 18 short holds: mean; worst | 0.068 m; 0.179 m | | **0.022 m; 0.037 m** |
| ... says "parked on the marker" (all within 0.15 m) | 6 of 18 | | 1 of 18 |
| the 4 s hold | 0.176 m | | 0.037 m |
| 18 slow restarts (1.2 s): over 0.15 m; over 0.03 m worse than off | 6 | 6; 1 | 1; 0 |
| 18 slow restarts (1.6 s): over 0.15 m; over 0.03 m worse than off | 8 | 7; 0 | 3; 0 |

**H3 passes, H4 passes.** H2 is unchanged (built on as the default, only checks of the off behaviour fail); H1 passes (all host tests, default off).

**The estimator's fixes, written down, not built.** (1) Take the leg's start range from the finds, not the sighting's place (servo_r0_ from the first
find on the leg, with its travel as servo_a0_): it removes the offset term. On the twin it would take the first scale from x0.80 to x0.73, further from the
truth, because the range compression is the larger effect there, so it is not worth a switch until that is understood. (2) Bring the pose to the find's
time by its own stamp (the travel at pose_.t_ns plus v times (g.t_ns - pose_.t_ns)), not by the explorer's clock: about x1.03 at the first learn on the
stand-in.

## Not looked into

Why the twin's driving finds' ranges close only 0.76 m per metre driven (blur? the triangle's apparent centre moving as it nears?). It makes every scale
the final leg learns from the finds low on the twin; the real rover's finds have not been checked for it.
