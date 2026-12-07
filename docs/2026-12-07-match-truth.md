# Station matching against the twin's truth (2026-12-07)

Part of #45. The matcher's answers were not trustworthy, so there was no evidence corrections help. This record adds a truth
harness (the twin's pose log is the judge), gives the baseline, and fixes the causes it showed, one at a time.

## The harness

`make match-truth` (opt-in, not in the gate; `MATCH_OUT`, `MATCH_RUNS`, `MATCH_JOBS`, `MATCH_SCENARIOS`, `MATCH_ARGS`) runs
`sim/match_truth.py`: it drives the twin (`--sensors`, simulated gyro) on `tour_a`, `tour_b` and their lived worlds
(`*_lived`), with several seeds, runs `slam-match --truth truth.csv --tsv` on each recording and writes one TSV row per
station pair (true relative pose from the truth log at the stations' times, verdict and the gate that refused, estimate,
claimed sd, error in sd units, inliers, parallax share, sonar score, truth-explained matches, occupied cells) and a summary
(`sim/match_truth_summary.py`: acceptance rate, share of accepted pairs within 2 and 3 sd, worst accepted error, keyframe pan
error). `slam-match --pair I:J` also writes match pictures and a per-keyframe-pair explanation; `--scan I:J` prints the sonar
comparison at every length; `--knob NAME=VALUE` changes one threshold. Corpus used here: 12 recordings (4 worlds x 3 seeds),
96 pairs. Tables are in `~/rover-data/maps/2026-12-07/matching/corpus/` (not committed).

## Baseline (before any change; 96 pairs)

- accepted 12 (12.5 %), all full, 0 heading-only; **all 12 accepted pairs were wrong** (0 of 12 within 2 or 3 claimed sd);
  worst heading error 40 deg, worst direction error 176 deg; mean claimed sd 0.78 deg, median error 10.1 deg, rms 18.4 deg.
- refused: 34 near-planar, 22 repeated-structure, 21 too few inliers, 5 heading too uncertain, 2 sonar veto.
- keyframes' stamped pan against the true pan: rms 7.1 deg, worst 9.4 deg.

## Causes found, each on the table

**a. Keyframe pan.** The twin's head is a first-order servo (tau about 0.19 s) and reports its command, so the stamped pan
was 8 to 11 deg off during a sweep. A pure delay fits poorly (rms 1.8 deg at the best delay); a first-order model with
lag 10 ms and tau 190 ms gives rms 0.25 deg, worst 0.7 deg. `head_pan_at` (`station.hpp`) is that one model; the keyframe
choice and the sonar sweep both use it. New conf key `slam_pan_tau_ms` (default 0: the real head, about 44 to 48 ms of lag,
needs none); `TWIN_CAMERA` now sets `slam_pan_lag_ms=10`, `slam_pan_tau_ms=190` instead of speeding the head. Pan alone did not
fix the pairs (it removed the bias but not the false accepts).

**b. False accepts (0>4, 0>1: +13 deg claimed, sd 2.7, against -91 deg true).** The pictures show matches running along rows of
the checkerboard wall and the tiled speckle wall (the twin's walls repeat every 0.4 m), plus matches on the horizon band, which fit
any motion (constraint with z in every term) and were counted as inliers (155 "inliers" for a wrong motion). Fixes: (1) matches
with |a.z|+|b.z| < 0.06 are set aside (`min_leverage`); (2) a match is dropped when either point has a look-alike more than 10 px away
about as close in Hamming distance as the match itself (`self_twin_factor` 1.5, `self_twin_slack` 10); (3) inliers must occupy at
least 8 distinct 81 px cells (`min_inlier_cells`); (4) the azimuth span of the inliers must be 60 deg (was 14); (5) when the prior
settles a near-planar pair between two solutions closer than 6 of the prior's sd, the sd now includes half their separation (it
was the fit's own tiny sd), so the pair is refused as "heading too uncertain". On the table: wrong accepts 12 of 18 at lag 200
ms down to 3 of 14 with all fixes; true matches kept 11 (the pairs the truth log says are right).

**c. The 9 to 12 deg bias (2>3).** Mostly spurious matches on the tiled wall (truth explained 0 to 15 of 200+ matches) and the pan
error of a; the rest was the prior-resolved choice with a dishonest sd (b5). With true pans the same corpus gives 1 wrong accept
of 14, so the remaining error is the matcher's, not the pan. What remains: forward pairs with weak parallax in the plain
world (tour_b 1>2, 0.32 m: heading -6 to -9 deg, direction +4 to +8 deg, one of the 3 remaining wrong accepts). Its cause is
not found (the lens offset from the pan axis is modelled by `h`; rolling time stamps and the weak baseline are candidates).

**d. Claimed sd.** Final table (14 accepted): heading within 2 sd 10 of 14 (71 %), within 3 sd 11 of 14; direction within 2 sd 4 of
12, within 3 sd 8 of 12. Not 95 %. The per-match sd leaves out the correlated per-keyframe pan error and the tiled-texture bias.
An sd floor of 2 deg (quadrature) takes the heading to 13 of 16 within 2 sd and the direction to 11 of 14 on the earlier
16-pair table; that is a calibration from 16 pairs, not a basis I would ship, so **the floor is not applied** and the sd remains the
fit's. The remaining 3 wrong accepts are not rescued by any sd.

**e. The sonar sweep comparison.** On twin truth (14 conclusive accepted pairs): the preferred length is right (within 25 %) in 10 of
14; the wrong ones had a peak margin of 5 to 19 points (supported - 2 violated, over the best rival 0.3 m away), the right ones
130 to 200. The real floor-02#0 / floor-03#0 pair (0.09 m apart, `slam-match --scan 0:1 --scan-delta -6.4`) scores +24 at 0.05 m and
+28 at 0.15 m, falls to -69 at 0.75 m and rises to +29 at 1.75 m: a wall's sweep fits at several shifts along it, and the
reference (+14 at 1.45 m) is a local peak, not a measurement. The sweep used State's raw pan, up to 10 deg off on the twin.
Changes: the sweep uses `head_pan_at`; `SweepVerdict::length_decided` is true only when the margin is at least
`min_peak_margin` = 60 (between the real false peak, 14 to 30, and the twin's true ones); the corrector's use of a sonar length
requires it. The veto is unchanged.

## After

96 pairs, same corpus: accepted 14 (15 %), 12 full and 2 heading-only; 11 good, 3 wrong (see c, and the two lived/plain cases
above); worst accepted heading error 36 deg. The acceptance rule costs true matches: refusals are dominated by "too few
matches" (58 of 82), mostly the self-twin filter on the tiled walls, which the real rover's untiled floor will not suffer
in the same way, so **the numbers say nothing yet about the real rover**.

## What is not shown

Accepted pairs are still not trustworthy (3 of 14 wrong, sd not honest), so step 3 (the evidence for `--corrections`) was not run.
Corrections stay OFF. Needed from the real rover: the same table needs ground truth beyond the one board pair.

## Tests (gate)

`test_match_geometry` (horizon band estimates nothing), `test_station_match` (the head pan model; a margin of 30 decides no length),
`test_truth_pair` (the true relative pose). Long runs: `make match-truth`.
