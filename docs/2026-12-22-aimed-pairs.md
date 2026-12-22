# The aimed pairs the geometry checks refused (2026-12-22, rover-bot#45 Next 2)

Result in one paragraph: of the 5 pairs in doorway_home that had 50 to 101 inliers and were refused, one was right as it stood. In the other four the
matcher's motion had the direction of travel wrong or could not claim one, so those refusals were right for a full match. The heading was within 5 degrees in
four of the five. Over 48 twin recordings, switching any one geometry check off lets through right pairs and also wrong ones. One rule passed every count on
the twin: take a pair refused for a rival motion (near-planar, repeated structure) for its **heading only**, when a second source confirms the turn. It gave 39
more accepted pairs on recordings not used to choose it (17 of them at 0.3 to 1.5 m) and no more wrong ones. It failed the two tests after that. On the real
home-map runs it added a wrong accept (4 to 5) and left the triangle further off in three of five runs, and on the twin the corrected graph was no nearer the
truth. **The matcher is not changed.**

**Correction, the same day** ([2026-12-22-graph-gain.md](2026-12-22-graph-gain.md)): the twin recordings were replayed here with the wrong floor scale (1150, not the runs' 730 and 1000), so
the estimate's place errors in section 5 are too large (0.285 m, not 0.484 m, over the 48) and the pair counts move by a few. The studies below were not run again.

Everything here is offline: no twin was run and no picture was opened.

## 1. Data and tools

* **Tuning set:** the 20 recordings of the match look's batch ([2026-12-21-station-overlap.md](2026-12-21-station-overlap.md) section 7): lab_home and
  doorway_home, seeds 1 to 5, the look off and on. The 5 pairs are from it. Every threshold was chosen on it.
* **Held out:** 28 recordings: the 10 plain-carpet runs and the 12 re-anchor runs of 2026-12-15 (the same two worlds, driven again), and 6 runs in
  lab_2026_12_07_home (the new head and the old mast). The rules were fixed before these were looked at. They are mostly not other rooms.
* **Real:** the five home-map runs (`make slam-landmarks-truth`, `make slam-landmarks-triangle`).
* Main `84df54c`. Its odometry replay differs a little from the batch's `146235d`: 142 accepted in the 20 tables, not 140, and 8 wrong in both.
* **Right** means within 5 degrees of the true heading and, when a direction is claimed, within 20 degrees of the true one.
* New options of `slam-match`, which leave its tables as they were: `--rays` writes each pair's pooled matches as rays, so another geometry can be tried without
  the pictures. `--graph` puts a recording's stations through the corrector and gives their error against the truth. `--knob planar_share=99` or
  `second_share=99` switches one check off.

Tables, scripts and output: `~/rover-data/analysis/2026-12-22-aimed-pairs/` (README there).

## 2. The five pairs

The thresholds: the inliers span at least 60 degrees of azimuth. A rival motion of the **same** matches with 85 % of the inliers refuses the pair when the two
turns differ by over 6 degrees and the estimate cannot choose (near-planar). A rival motion of **other** matches with 50 % of the inliers and over 8
degrees away refuses it (repeated structure). Errors are against the twin's truth, heading / direction, in degrees.

| pair | baseline, true turn | unique matches, inliers | refused for | the motion found, error | the rival, error | the true motion's inliers | the refusal |
|---|---|---|---|---|---|---|---|
| seed 2, 1-14 | 0.84 m, +9.2 | 185, 58 | span 44.5 | +4.0 / +55 | +2.4 / +61 (52 inliers) | 12 | right: wrong direction |
| seed 2, 3-14 | 0.74 m, +18.8 | 188, 71 | rival 64 (90 %), turns 6.7 apart | -7.0 / -107 | -0.3 / -92 | 2 | right: both wrong |
| seed 2, 10-14 | 0.27 m, +2.6 | 216, 73 | rival 84 (115 %) | **-0.1 / +0.6** | +0.2 / +118 | 78 | **wrong: a right pair** |
| seed 3, 13-17 | 0.60 m, +0.2 | 249, 101 | rival 89 (88 %) | -1.1 / -142 | +2.5 / -18 | 21 | right: the better motion was the wrong one |
| seed 5, 1-7 | 0.39 m, -1.3 | 132, 50 | span 44.0 | -1.5 / none claimed (weak parallax) | none | 41 | the heading was usable |

* **One wall seen twice is not the trouble by itself; its repeating texture is.** In 1-14, 3-14 and 13-17 the true motion explains 2 to 21 matches and the
  wrong one 58 to 101. The matches go to copies of the pattern further along the wall. That moves the direction, not the turn.
* **A homography does not mend it.** Both cameras are level and at one height, so a vertical wall gives a 2 x 2 map with two equations a match and two
  solutions for the turn. Its solution nearer to the estimate's heading is 0.3 to 2.2 degrees off in all five pairs, but its direction is 75 to 161 degrees off
  in all five. The shifted copy of the wall is an exact plane too.

| pair | wall's matches | wall's turn, error of the solution nearer the estimate (the other) | wall's direction, error |
|---|---|---|---|
| 1-14 | 35 | -0.7 (double root) | +75 |
| 3-14 | 55 | +0.4 (+7.3) | -90 |
| 10-14 | 33 | -2.2 (-12.3) | +106 |
| 13-17 | 44 | +1.7 (+21.9) | -139 |
| 1-7 | 23 | +0.3 (double root) | -161 |

* **The estimate cannot stand in for the direction.** In 3-14 its heading (4.5 degrees off) lies between the two solutions.

## 3. Each check over all the pairs

2663 pairs have the 12 matches the geometry needs: 1151 in the tuning set and 1512 held out. Each check was switched off alone, and every other check but the
sonar's still ran. Right / wrong pairs that then come through:

| check off | refused by it, tuning (held out) | tuning, 0.3 to 1.5 m | tuning, all | held out, 0.3 to 1.5 m | held out, all |
|---|---|---|---|---|---|
| *accepted now (before the sonar)* | | *57 / 5* | *145 / 9* | *62 / 5* | *200 / 18* |
| narrow band | 282 (393) | 17 / 2 | 43 / 4 | 29 / 2 | 56 / 6 |
| near-planar | 131 (146) | 14 / 2 | 20 / 5 | 18 / 1 | 31 / 1 |
| repeated structure | 38 (44) | 6 / 0 | 16 / 3 | 5 / 1 | 18 / 2 |
| heading too uncertain | 37 (31) | 7 / 4 | 12 / 5 | 8 / 4 | 16 / 4 |
| fewer than 12 inliers (8 allowed) | 353 (475) | 2 / 0 | 7 / 1 | 6 / 0 | 11 / 0 |
| fewer than 8 places | 24 (32) | 11 / 3 | 18 / 3 | 12 / 0 | 21 / 0 |
| the odometry gate | 48 (66) | 1 / 26 | 2 / 46 | 0 / 42 | 2 / 64 |
| all but the inlier count and the gate | | 94 / 18 | 161 / 42 | 108 / 21 | 192 / 38 |
| all but the inlier count | | 96 / 235 | 165 / 389 | 112 / 301 | 201 / 509 |

* **The odometry gate does most of the work now.** It stops 110 wrong pairs for 4 right ones. Behind it each geometry check stops few wrong pairs and costs more
  right ones, but every one of them stops some. None can simply go.
* **"Right" is a weak word behind that gate.** A heading drawn at random inside the gate would count as right for 69 to 88 % of the pairs in most rows. The
  matches do better there (78 to 100 %) and their errors are not correlated with the estimate's, so they hold information. But the twin's estimate is already as
  good: over the pairs accepted now its heading error is 1.4 degrees rms and the match's 1.6 to 1.9.

## 4. The rule that was tried

Repeated texture moves the direction and not the turn, so a pair with a rival motion could still give its heading. The rule, chosen on the tuning set: a pair
refused as near-planar or as repeated structure is accepted for its heading only, with every other check and the odometry gate still on, when

* the rival motion is of other matches and turns alike (within the 6 degrees the near-planar check already uses), or
* the one-wall homography, on 12 matches or more, turns within 1.5 degrees of the motion found.

In the matcher's own code, with the sonar:

| | accepted | wrong | accepted at 0.3 to 1.5 m | wrong there | heading within 2 sd there |
|---|---|---|---|---|---|
| tuning (20 recordings) | 142 -> 175 | 8 -> 8 | 54 -> 71 | 4 -> 4 | 96 -> 97 % |
| held out (28) | 196 -> 235 | 18 -> 18 | 52 -> 69 | 5 -> 5 | 88 -> 88 % |

None of its 72 pairs was wrong (at most 4.9 degrees off). Of the five aimed pairs it takes 10-14 and 13-17. The same confirmation for the **narrow band** was
wrong in 1 of 39 tuning pairs and 3 of 38 held-out ones (5.1 to 6.5 degrees), so that check stays in any case.

## 5. Why it is not in the matcher

* **The real runs.** Accepted pairs go from 47 to 51 and wrong ones from 4 to 5; at 0.3 to 1.5 m 20 to 21, 2 wrong both ways. The new wrong pair (stations 23
  and 38, runs 2 and 3, 0.18 m apart) is 13.4 degrees off. Both its motions turned alike, 12 degrees off the estimate, on a leg uncertain enough for the gate to
  allow it. Its truth heading is itself the odometry's between sightings, so it is less sure than a twin's, but it counts by the table's rule.
* **The triangle**, corrections on and the home fix unseen, mean distance in m:

| run | 1 | 2 | 3 | 4 | 5 |
|---|---|---|---|---|---|
| no corrections | 0.13 | 0.55 | 0.98 | 1.55 | 1.76 |
| corrections, main | 0.13 | 0.45 | 0.51 | 0.52 | 0.24 |
| corrections, with the rule | 0.13 | 0.45 | 0.57 | 0.71 | 0.71 |

  The graph rejected 68 edges instead of 54, so the added headings contradict the pairs it had. This is one sequence of runs. It may be chance, but it is the
  only real end-to-end judgement there is.
* **The twin's graph** (`slam-match --graph`) over the recordings whose edges the rule changes, 13 in each set. The mean error of the stations:

| | estimate alone | graph, main | graph, with the rule |
|---|---|---|---|
| tuning: place m / heading rms deg | 0.535 / 2.42 | 0.563 / 2.28 | 0.568 / 2.54 |
| held out: place m / heading rms deg | 0.607 / 2.61 | 0.622 / 2.87 | 0.611 / 3.04 |

  With the rule 14 of the 26 recordings are nearer in place and 13 in heading: a coin toss. Main's corrections do not help there either: over all 48
  recordings the place is 0.484 m off by the estimate and 0.486 m by main's graph, the heading 2.30 and 2.49 degrees. This is the corrector over stations
  replayed offline, with its default settings, not the live service.

A tighter gate for these pairs (a cap on how far they may disagree with the estimate) would refuse the real wrong one. That was not done: it would be fitted to
the one pair that showed the fault, and the graph gains nothing from the pairs that are left.

## 6. What the counts can and cannot show

* Five pairs prove nothing about a check. They show the mechanism, and section 3 has the counts.
* No wrong pair in 39 held-out ones still allows a true rate up to about 8 %, which is the rate of the pairs accepted now. The twin alone could not have shown
  that the rule meets the bar of "none wrong".
* The recordings share two worlds and their seeds, and pairs of one run share stations. The real count, 4 new pairs, is too small for a rate.
* The twin's gyro heading is good. A heading from a match is worth more to a rover without a gyro. That was not measured.

## 7. Next

* Do not loosen these checks for more pairs. What the matcher lacks between 0.3 and 1.5 m is the **direction**, and on a wall with repeating texture the
  matches do not hold it.
* Judge the next change to the matcher with `slam-match --graph` and `make slam-landmarks-triangle` as well as the pair table. This rule passed the table and
  failed both.
* Why main's corrections do not bring these twin stations nearer the truth is a question of its own, and comes before more pairs.
* The rule is kept as a patch, `heading-of-refused.patch`, with the tables.
