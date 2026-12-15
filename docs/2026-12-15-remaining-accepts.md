# The matcher's wrong accepts that remain after the odometry gate (2026-12-15, rover-bot#45 Next 0)

Result in one paragraph: the heading errors of 5 to 8 degrees that the odometry gate (PR #213) let through are not inside the estimate's own error. They
sit on legs where the filter's heading sd grew by only 0.2 to 0.6 degrees. On legs under 0.5 degrees the estimate's heading was right to 4.4 degrees
in all 664 station pairs of the twin. The gate could not see them because of its 8 degree floor and its 3 sd, and because it took the filter's leg sd as given,
which is 2.5 times too small. The heading test is now `max(4.5 deg, 2 x hypot(match sd, 2.5 x leg sd))` (`odo_head_floor_deg` 4.5, `odo_head_k` 2,
`odo_head_leg_gain` 2.5; the place test is unchanged). Replayed over the 16 twin recordings with truth that are left, wrong accepts fall from 9 of 54 to
4 of 49 and all 45 right pairs stay. Heading errors go from 6 to 2 and directions from 3 to 2. The short-baseline directions are a smaller problem than
they looked: under 0.1 m the corrector already ignores the direction, and between 0.1 and 0.2 m one wrong direction stands against 9 right ones.
That is not changed. The evidence is small: 9 wrong accepts in 16 recordings, and the 6 of PR #224 could not be looked at, because their recordings
are gone. Corrections stay off on the real rover.

## 1. The data

Only replays and tables were used. No twin was run for this record.

* **B, the resolvable-carpet runs** (docs/2026-12-12-drive-scale.md): 5 seeds each of lab_home and doorway_home. The recordings are still in the
  `drive-scale-cam` worktree (`build/ma-res/on760-{lab,doorway}/seedN/run`). They were replayed with the confs of the earlier record
  (`~/rover-data/analysis/2026-12-14-wrong-accepts/resolvable-confs/`; main has no `slam_drive_scale`). This gives 3724 station pairs.
* **C, the new-head benchmark's exploring runs** (docs/2026-12-14-new-head-benchmarks.md): 3 seeds each of the new head and the old mast in
  lab_2026_12_07_home, left in `/tmp/be-{new,old}/seedN/run`. This is a third world and a different mount, and gives 1556 station pairs. `/tmp` is not
  kept, so the tables are copied below.
* **A, the 2026-12-12 truth table** (lab_home and doorway_home, plain carpet): tables only. Their recordings went with their worktree. The tables have
  no leg sd, so A is re-judged by the gate's arithmetic with no leg sd at all. That is the strictest form, a worst case for the right pairs.
* **PR #224's re-measure** (its 6 of 60): neither its recordings nor its tables are left on mira. Its pairs could not be examined.
* **The five real home-map runs** (`make slam-landmarks-truth`). Their truth heading comes from odometry, so they show only what the gate costs.

`slam-match --truth` on main (abdbb44), with the gate on and off. With the knobs `odo_head_floor_deg=8 odo_head_k=3 odo_head_leg_gain=1`, the new code
gives main's 16 tables byte for byte. Tables, scripts and the per-pair features: `~/rover-data/analysis/2026-12-15-remaining-accepts/`.

## 2. What tells the remaining wrong accepts from right ones

Under main's gate, B and C accept 54 pairs, 9 of them wrong. 6 are wrong in heading, by 6.0 to 9.3 degrees, and 3 only in direction. For each
accepted pair, compare the match's heading with the estimate's (the disagreement) and the estimate's own heading error against truth:

| | disagreement, deg | the leg's heading sd (the filter's), deg | the estimate's heading error, deg |
|---|---|---|---|
| the 6 wrong in heading | 5.4 to 9.8 | 0.19 to 0.55 (one 2.3, a 2.2 m leg) | 0.1 to 2.7 |
| right pairs disagreeing by over 4.5 (B, C) | 6.1, 9.4 | 1.7, 2.8 | 6.2, 7.8 |

The wrong pairs' estimate was right and the match was wrong. The right pairs that disagree as much are spins and long legs, where the estimate was the
one that erred, and there the filter's leg sd says so. The pair's own evidence still does not separate them (inliers, their share, cells and the claimed
sd overlap, as in docs/2026-12-14-wrong-accepts.md section 2).

**The filter's leg sd, checked against all the pairs, not only the accepted ones.** Over every station pair of B and C, compare the estimate's true
heading error with the leg's sd:

| | B (3724 pairs) | C (1556 pairs) |
|---|---|---|
| error over 2 x the leg's sd as claimed | 36.7 % | 45.4 % |
| error over 2 x 2.5 x the leg's sd | 1.6 % | 8.7 % |
| error over 3 x 2.5 x the leg's sd | 0.1 % | 1.1 % |
| legs of sd under 0.5 deg: worst error | 4.0 deg (423 pairs) | 4.4 deg (241 pairs) |

The claimed sd is about 2.5 times too small, as the earlier record said of the real filter (2 to 2.6). With it scaled, the 8 degree floor is no longer
needed to protect the right pairs. Their protection now comes from the leg sd where the leg is uncertain, and from a 4.5 degree floor
(a right match's own heading error reached 4.4 degrees in these tables).

## 3. The rule and its numbers

`odometry_disagrees` refuses a pair when the heading disagrees by more than max(`odo_head_floor_deg` 4.5, `odo_head_k` 2 x hypot(the match's sd,
`odo_head_leg_gain` 2.5 x the leg's sd)). The place test keeps `odo_place_floor_m` 0.4 and `odo_k` 3. Main's gate, called "the first form" here, is
floor 8, k 3 and gain 1 (`slam-match --knob`). `sim/match_truth_summary.py --odo-gate 4.5,0.4,3,2,2.5` re-judges a table the same way.

Accepted / wrong (in heading h, direction only d) / right, and the share of accepted headings within 2 claimed sd:

| set | recordings | gate off | first form (main) | new heading test |
|---|---|---|---|---|
| B lab_home | 5 | 17 / 8 (7h 1d) / 9, 59 % | 12 / 3 (2h 1d) / 9, 83 % | 10 / 1 (0h 1d) / 9, 100 % |
| B doorway_home | 5 | 7 / 5 (4h 1d) / 2, 43 % | 4 / 2 (1h 1d) / 2, 75 % | 3 / 1 (0h 1d) / 2, 100 % |
| C lab_2026_12_07_home, new head | 3 | 17 / 3 (2h 1d) / 14, 88 % | 16 / 2 (1h 1d) / 14, 94 % | 14 / 0 / 14, 100 % |
| C lab_2026_12_07_home, old mast | 3 | 22 / 2 (2h 0d) / 20, 91 % | 22 / 2 (2h 0d) / 20, 91 % | 22 / 2 (2h 0d) / 20, 91 % |
| **B + C, the code** | 16 | 63 / 18 / 45, 76 % | **54 / 9 / 45**, 89 % | **49 / 4 / 45**, 96 % |
| A lab_home, re-judged, no leg sd | 6 tables | 57 / 7 / 50 | 50 / 2 / 48 | 46 / 1 / 45 |
| A doorway_home, re-judged, no leg sd | 4 tables | 48 / 20 / 28 | 29 / 1 / 28 | 26 / 1 / 25 |

* **B and C:** 5 of the 9 wrong accepts go, 4 of them heading errors, and no right pair is lost.
* **A:** 2 of the 3 wrong accepts stay, and 6 of 76 right pairs are lost. That is a worst case: without the leg sd every leg counts as certain. In 4 of
  the 6 lost pairs the estimate itself was 6 to 8 degrees out (spins and long legs). By section 2 the filter's leg sd would carry those, but A's
  recordings are gone, so this cannot be shown.
* **How often a right pair is lost, beyond these few pairs.** Combine each of the 121 right matches (A, B, C: their error and claimed sd) with each of
  the 3083 legs of B and C up to 2.5 m (their estimate's error and leg sd). The new test refuses 1.50 % of the combinations, the first form 1.66 %. On
  legs up to 1 m the figures are 0.68 % and 0.58 %. So the new test costs about what main's gate costs, and it is not tuned to the 45 right pairs.
* **Sensitivity.** The 2 is the choice that matters. At 1.8 the B and C wrong accepts left are 3 and still no right pair is lost; at 2.2 they are 6. The
  bootstrap's cost rises below 2 (at 2 with a gain of 2: 2.98 %). Floors from 4 to 5.5 change one pair at most.
* **The four left in B and C:**
  * A heading 9.3 degrees off on a 2.2 m leg whose sd is 2.3 degrees. The estimate cannot tell this one.
  * A heading 6.6 degrees off, 5.4 against a tolerance of 5.5.
  * A direction 20.7 degrees off at 0.95 m, at the edge of the 20 degree mark.
  * A direction 63 degrees off at 0.06 m (below).
* **The real home-map runs:** accepted 46 to 47, wrong 4 to 4. At 0.3 to 1.5 m: 19 to 20, wrong 2 to 2, within 2 sd 16 to 16. The pair added is 8.0
  degrees off the sightings' heading, which the table counts right within the truth's own sd. On the real filter's longer and spinning legs the new
  test can be looser than the first form.

## 4. Directions at short baselines

Full accepts (heading and direction) by the estimate's baseline, over A (first form), B and C (new):

| baseline | full accepts | wrong in direction only | wrong in heading | right |
|---|---|---|---|---|
| under 0.1 m | 21 | 1 (63 deg) | 1 | 19 |
| 0.1 to 0.2 m | 11 | 1 (25.9 deg) | 1 | 9 |
| 0.2 to 0.3 m | 11 | 0 | 0 | 11 |
| over 0.3 m | 48 | 1 (20.7 deg) | 2 | 45 |

The corrector uses no direction under `min_baseline_m` 0.1 m (`corrector.hpp`, measured on the graph). The wrong direction there is already harmless,
even though `slam-match` counts it. One more short-baseline wrong direction, C's at 0.09 m, is now refused by the heading test. Raising the minimum to
0.2 m would take one wrong direction (its heading stays) and cost 9 right ones. The directions' own sd and their disagreement with the estimate's
direction do not separate them at these lengths: right pairs under 0.2 m disagree by up to 50 degrees, because the estimate's direction over a few cm
means little. Not changed.

## 5. Neighbouring stations

A check of a pair against the other accepted pairs between the same stations (a triangle i-j, j-k, i-k) has too little to work with. Only 9 of the 54
accepted pairs in B and C belong to a triangle, and one of the 9 is wrong. With about 1 % of pairs accepted there are too few triangles to judge
with. The corrector's existing check (matches to the same new station that disagree refuse each other) is what there is. Not pursued.

## 6. What is left

* **Confirm on the plain-carpet worlds**, where PR #224 found its 6 of 60, by a daytime twin batch from a fresh worktree on main. These are the same
  worlds and seeds as #224, one twin at a time:
  ```
  for w in lab_home doorway_home; do
    ~/code/claude-runs/bin/sim-slot make map-accuracy MA_WORLD=$w MA_SEEDS="1 2 3 4 5" MA_OUT=build/map-accuracy/45-accepts/$w
  done
  for w in lab_home doorway_home; do for s in 1 2 3 4 5; do d=build/map-accuracy/45-accepts/$w/seed$s/run
    make slam-match ARGS="--conf $d/slam.conf --all --truth $d/truth.csv --tsv build/map-accuracy/45-accepts/new-$w-$s.tsv --label $w-$s $d/rec" >/dev/null
    make slam-match ARGS="--conf $d/slam.conf --all --truth $d/truth.csv --tsv build/map-accuracy/45-accepts/first-$w-$s.tsv --label $w-$s \
      --knob odo_head_floor_deg=8 --knob odo_head_k=3 --knob odo_head_leg_gain=1 $d/rec" >/dev/null
  done; done
  python3 sim/match_truth_summary.py build/map-accuracy/45-accepts/first-*.tsv
  python3 sim/match_truth_summary.py build/map-accuracy/45-accepts/new-*.tsv
  ```
  The 10 runs take 7 to 12 minutes each. Keep the recordings this time; the earlier ones are gone.
* **Heading errors on uncertain legs** (one of the four left, 9.3 degrees on a 2.3 degree leg). The estimate cannot judge these, and a second
  opinion, a match to a third station, is rarely there (section 5). More overlap between station views (#45 Next 2) is what would give one.
* **The bar** (#45 Next 3) is still not met on the real runs: at 0.3 to 1.5 m 20 accepted, 2 wrong.
