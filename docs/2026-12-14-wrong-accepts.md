# The matcher's wrong accepts on the twin, and the odometry gate (2026-12-14, rover-bot#45 step 0)

Result in one paragraph: the station matcher's wrong accepts on the twin are not noisy right pairs. Most of their inliers are matches to repeated texture,
which a wrong motion explains better than the true one (the true motion explains a median 32 % of their inliers, against 106 % for the right pairs), so the
pair's own evidence (inlier count and share, the second motion's share, the keyframe pairs, the claimed sd, the points' heights) looks like a right pair's.
What gives them away is where they put the second station: 14 of the 27 are 9 to 32 degrees of heading off the estimate's, and 10 of the other 13 put it
0.4 to 2.6 m off the claimed direction, where no right pair is more than 8 degrees or 0.73 m off. The matcher now refuses a pair that
disagrees with the estimate's own placement by more than the leg allows (`station_match.hpp` `odometry_disagrees`: heading over max(8 deg, 3 sd), the
place over max(0.4 m, 3 sd) off the direction's ray; the sd is the growth of the filter's covariance between the stations). On the 2026-12-12 truth table
the wrong accepts fall from 27 of 105 to 3 of 79, with 76 of the 78 right ones kept; on a second twin corpus from 17 of 46 to 8 of 37, every right one kept.
The rest are heading errors of 5 to 8 degrees (inside the estimate's own error, so no odometry gate can see them) and directions at baselines under 0.2 m.
Corrections stay off on the real rover: the bar of #45 step 3 is still not met.

## 1. The data

* **A. The 2026-12-12 truth table** (docs/2026-12-12-map-accuracy.md section 4): `slam-match --truth` over the 10 map-accuracy recordings (lab_home and
  doorway_home, plain carpet), 3247 station pairs, 105 accepted, 27 wrong. The recordings went with their worktree; the tables are kept on mira in
  `~/rover-data/analysis/2026-12-14-wrong-accepts/benchmark-2026-12-12/`. Numbers "after" on A are the tables re-judged by the gate's own arithmetic
  (`sim/match_truth_summary.py --odo-gate 8,0.4,3`); these tables have no leg sd, so the re-judging uses the floors only, the strictest form of the gate.
* **B. The resolvable-carpet runs** (docs/2026-12-12-drive-scale.md: 5 seeds each of lab_home and doorway_home, the real mount, the carpet the camera can
  resolve): the real code run over the recordings with the gate off (`--knob odo_gate=0`, which gives main's table exactly, row for row) and on.
  3767 pairs. Tables in `.../resolvable-before/` and `.../resolvable-after/`.
* **C. The five real home-map runs** (docs/2026-12-10-landmark-matching-real.md): `make slam-landmarks-truth`, with `--no-odo-gate` for the before.
  Their truth heading is itself the odometry's, so C is no independent test of a gate that compares with the odometry; it shows what the gate costs.

No twin was run for this record.

## 2. What separates the wrong accepts

Of the 27 wrong accepts in A, all claim a direction (none of the 23 heading-only pairs is wrong); 17 are wrong in heading (5 to 32 degrees), 10 in direction
only (heading within 5 degrees, direction 20 to 167 degrees off). Per accepted pair, wrong against right (A; B says the same):

| evidence | wrong | right | separates? |
|---|---|---|---|
| inliers | 13 to 181 | 12 to 202 | no |
| inliers / unique matches | 0.35 to 0.83, median 0.50 | 0.28 to 0.95, median 0.68 | weakly (a cut at 0.45 takes 3 wrong and 7 right) |
| second motion's inliers / inliers | 0 to 1.0 | 0 to 1.0 | no |
| claimed sd (heading / direction), deg | 2.0 to 3.2 / 5.0 to 15 | 2.0 to 2.9 / 5.0 to 10.5 | no |
| rotation share | 0.00 to 0.25 | 0.00 to 1.31 | no |
| B: keyframe pairs with 5 or more inliers, the largest one's share | 1 to 8, 0.19 to 0.68 | 0 to 9, 0.20 to 0.84 | no |
| B: inliers triangulated at the estimate's length below the floor / beyond 8 m | 0 to 0.59 / 0 to 0.74 | 0 to 0.47 / 0 to 0.79 | no |
| the TRUE motion's inliers / the claimed motion's | 0.03 to 0.91, median 0.32 | 0.48 to 2.0, median 1.06 | yes, but it needs the truth |
| heading against the estimate's | 0 to 32 deg; 14 of 27 over 8 | 0 to 7.5 deg | yes |
| the estimate's place off the claimed direction's ray | 0.05 to 2.6 m; 9 of the 10 wrong in direction only over 0.4 | 0 to 0.73 m (two over 0.25: 0.67 and 0.73, 1.2 m apart late in a run) | yes |

The second-to-last row is the cause: in the twin's repeated textures a wrong motion collects as many consistent matches as the true one, and nothing in the
two pictures alone tells them apart. The estimate does: a gyro heading over a few metres is not 10 to 30 degrees out, and its place is not a metre off.

## 3. The gate

`StationMatchParams::odo_gate` (on), in `match_pair` after the geometry and the cells, before the sonar, only when there is an estimate (`has_odo`; never
across maps):
* heading: refused when |delta - estimate's| > max(`odo_head_floor_deg` 8, `odo_k` 3 x hypot(the pair's sd, the leg's heading sd));
* direction (a full pair): the estimate's camera move, its distance from the ray from A along the claimed direction (behind A: its length), refused over
  max(`odo_place_floor_m` 0.4, 3 x the leg's position sd).
The leg's sd is the growth of the filter's covariance between the stations as each was saved (`leg_variance`; none where it shrank). The floors: on A the
right pairs disagree by up to 7.5 degrees (a 1.8 m leg) and 0.73 m; the floor carries the cases the filter's covariance does not (the real filter's sd is
2 to 2.6 times too small). `slam-match --knob odo_gate=0|odo_head_floor_deg|odo_place_floor_m|odo_k`, `slam-landmarks --no-odo-gate`; the `slam-match`
table gains `odo_sd_h_leg`, `odo_sd_p_leg`.

## 4. Before and after

| | A before | A after (re-judged, floors only) | B before | B after |
|---|---|---|---|---|
| accepted (full + heading only) | 105 (82 + 23) | 79 (56 + 23) | 46 (42 + 4) | 37 (33 + 4) |
| wrong | 27 | 3 | 17 | 8 |
| right | 78 | 76 | 29 | 29 |
| heading within 2 claimed sd | 84 % | 97 % | 76 % | 84 % |
| direction within 2 claimed sd | 67 % | 93 % | 67 % | 79 % |
| worst heading / direction error, deg | 32 / 174 | 7.7 / 67 | 20 / 160 | 6.4 / 82 |

A's two right pairs lost (lab_home seed 1, stations 14 to 26 and 27) lie 0.67 and 0.73 m off the claimed ray, late in a run; with the leg's sd (which A's
tables do not hold) the code may keep them. C: accepted 50 to 46, at 0.3 to 1.5 m 21 to 19; the table's wrong 4 to 4 (2 to 2 at 0.3 to 1.5 m); the 4
refused were all over 3 degrees off its truth heading (7.6 to 11.8); within 2 sd at 0.3 to 1.5 m 16 of 21 to 16 of 19.

## 4b. Re-measured with the code (2026-12-14, commit 542481b)

Table A's recordings were gone, so the benchmark was run again on main (`map-accuracy`, 5 seeds each of lab_home and doorway_home, plain carpet, one sim at a
time per world), then `slam-match --truth` over the 10 recordings with the gate off (`--knob odo_gate=0`) and on. These are new runs, not A's: same worlds
and seeds, but not the same recordings. 2814 station pairs. Right is accepted minus wrong, as in the table above.

| | lab_home gate off | lab_home gate on | doorway_home gate off | doorway_home gate on | both, gate off | both, gate on |
|---|---|---|---|---|---|---|
| accepted | 35 | 35 | 53 | 25 | 88 | 60 |
| wrong | 2 | 2 | 30 | 4 | 32 | 6 |
| right | 33 | 33 | 23 | 21 | 56 | 54 |

The gate removes 26 of the 30 wrong accepts in doorway_home and loses 2 right pairs. In lab_home it changes nothing: the two wrong pairs there are
a heading 5.6 degrees off (seed 3, stations 12 to 19) and a direction 49 degrees off (seed 3, stations 11 to 12), and neither disagrees with the estimate by
more than the floors. Overall the wrong accepts fall from 32 of 88 to 6 of 60. That agrees with the re-judged 27 of 105 to 3 of 79 in kind (the gate takes
away most of the wrong accepts and nearly all the right ones stay) but not in size: the wrong accepts that remain are 6, not 3, and doorway_home had far
more of them before the gate (30 of 53) than lab_home (2 of 35). Heading within 2 claimed sd goes from 74 % to 88 %, direction from 60 % to 91 %.

The 4 that remain in doorway_home are headings 6.1 to 7.1 degrees off (one also 22.8 degrees off in direction): the heading errors of 5 to 8 degrees of
section 5, inside the estimate's own error.

## 5. What is left

* Heading errors of 5 to 8 degrees with a claimed sd of 2.0 to 3.5 (A: 2, B: 7): the estimate's own heading is that far off on long legs, so the gate cannot see
  them; the head's pan is not the cause (with the true pans, B: 7 wrong of 39). The matches behind them are again mostly to repeated texture.
* Directions at baselines under 0.2 m, 26 to 82 degrees off (A: 1, B: 3, two of them also 5 degrees off in heading): their place is within centimetres of the estimate's. The corrector uses no direction under
  0.1 m (`min_baseline_m`); declaring no direction under 0.25 m would remove 1 of B's 8 and cost 13 of its 33 directions: not done.
* The re-measure with the code is section 4b: 6 wrong of 60 accepted with the gate on. Of the 6, 5 are heading errors of 5.6 to 7.1 degrees; one is a direction 49 degrees off.
* Followed up in docs/2026-12-15-remaining-accepts.md: the heading errors of 5 to 8 degrees were on legs the estimate knew to 4 degrees; the heading
  test now scales the leg's sd by 2.5 with a floor of 4.5 degrees and 2 sd (B and C: 9 wrong of 54 to 4 of 49, every right pair kept).
