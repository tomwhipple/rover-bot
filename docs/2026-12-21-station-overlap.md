# More overlap between stations' views: the match look (2026-12-21, rover-bot#45 Next 2)

Result in one paragraph: of the two ways #45 named, a wider or second sweep at stations and matching the single views taken while driving (PR #167),
**the better next step is a second sweep, aimed**: after a station's own sweep, when an earlier station stands within 0.8 m and the two stations'
keyframes look over 15 degrees apart, the rover turns in place to that station's heading and sweeps again. The new station then looks where the
earlier one looked, which is the one condition every accepted pair so far has met. It is built as **the match look** (`pi/slam/explorer.hpp`
`MatchLookConfig`, `choose_match_look`), **off by default** (`slam_explore_match_look = 0`), so the rover and the twin run as before until the twin
says it pays. Host tests show the rule, the looks in a simulated room run, the new candidate pair being produced and accepted by the real matcher on a
synthetic room, and wrong pairs still refused by the existing checks. Section 6 is the evaluation, and section 7 its twin batch.
The expected gain is modest: even facing the same way, the twin's pairs at 0.3 to 1.5 m are accepted about 3 % of the time (section 1).
**The twin batch (section 7) does not meet the bar**: accepted pairs at 0.3 to 1.5 m 23 -> 30 (1.30 times, the bar is 1.5), and only 2 of the 16
pairs a look aimed at were accepted. It did no harm. The look stays off.

## 1. What stops the matcher, in numbers

Two sources, neither new:

* **The five real home-map runs** (docs/2026-12-10-landmark-matching-real.md section 3): every one of the 50 accepted pairs had keyframes under 15 degrees apart
  (the smallest difference over the keyframe pairs); of the 427 pairs over 15 degrees apart none was accepted. At 0.3 to 1.5 m those were 265 of 473 pairs
  (55 %) with a median of 2 descriptor matches. The overlapping ones had 53 matches and 20 inliers (median) at 0.3 to 0.7 m.
* **The twin's 10 plain-carpet runs of 2026-12-15** (`~/rover-data/analysis/2026-12-15-remaining-accepts/twin-confirm/tables/new-*.tsv`, the new heading
  test; sonar runs, sweeps of +-70 degrees, keyframes at -60 to +60). Read again for this record with the keyframes' true pans (`.kf` files) and the
  true heading change. Scripts and output: `~/rover-data/analysis/2026-12-21-station-overlap/`.

The twin's pairs by true baseline and view gap (the smallest difference of two keyframes' directions):

| baseline | views | pairs | accepted | refused for too few matches | median raw matches |
|---|---|---|---|---|---|
| 0 to 0.3 m | within 15 deg | 272 | 77 | 115 | 25 |
| 0 to 0.3 m | over 15 deg | 13 | 0 | 12 | 2 |
| 0.3 to 0.7 m | within 15 deg | 308 | 9 | 164 | 13 |
| 0.3 to 0.7 m | over 15 deg | 59 | 0 | 57 | 2 |
| 0.7 to 1.5 m | within 15 deg | 621 | 9 | 442 | 6 |
| 0.7 to 1.5 m | over 15 deg | 183 | 0 | 172 | 2 |

The same pairs at 0.3 to 1.5 m by how far the two stations truly faced apart (`sim/match_truth_summary.py --bar 0.3,1.5`, added here):

| stations facing apart | pairs | accepted | median raw matches |
|---|---|---|---|
| 0 to 20 deg | 145 | 4 (2.8 %) | 14 |
| 20 to 60 deg | 315 | 10 (3.2 %) | 13 |
| 60 to 120 deg | 392 | 4 (1.0 %) | 4 |
| 120 to 180 deg | 319 | 0 | 2 |

What this says:

* Views that do not overlap are never accepted, real or twin: 0 of 427 real pairs, and 0 of 893 twin pairs (255 of them under 1.5 m).
* With the twin's wide sweeps most pairs do overlap by the 15 degree measure (79 % at 0.3 to 1.5 m), and most of those are still refused for too few
  matches. On the plain carpet the features thin out with distance and parallax (as the real record said). Overlap is needed, and it is not enough.
* What overlap there is counts: pairs facing within 60 degrees are accepted 3 % of the time, pairs facing 60 degrees or more 0.6 % (4 of 711), and
  61 % of the twin's pairs at 0.3 to 1.5 m face 60 degrees or more apart. A station faces the leg that brought it, and the next leg turns to a frontier, so
  two stations near each other mostly face different ways. On the real rover with the time-of-flight sensor the sweep is +-30 degrees (`main.cpp`, keyframes
  at -20 to +20), so stations overlap far less than the twin's: when two stations' headings differ by more than 55 degrees, no two of their keyframes look within 15 degrees.

## 2. The options

| | what it adds | fits the exploring pattern? | Pi cost |
|---|---|---|---|
| **A wider sweep** at every station | more keyframe directions per station | the twin's sonar sweep is already +-70; the time-of-flight sweep was cut to +-30 for time (4.8 s against 7.2 s at +-45) | every station: more keyframes (10 instead of 5 is 4 times the keyframe pairs: an estimated 1.9 s a station match on the Pi against 0.47 s) and a longer stand |
| **A second sweep, aimed** (the match look) | a station facing exactly where a near earlier one faced | yes: only where a near station looked another way, and the rover is already standing | one more station only when it looks: one more match (0.47 s mean, 0.77 s worst, on the station worker) and 7 to 14 s of pivot and sweep, at most one station in three |
| **The views taken while driving** (PR #167) | single frames along the legs | no: views are taken only with no run on (`ViewKeyframer::set_free`, an explorer's runs make stations), on the move only from frames under 0.10 m/s (the explorer cruises at 0.15), and they look along the leg, the way the station at its end looks | each view would need its decode and ORB (10 to 27 ms on the Pi), a new kind of node or edge in the graph and in the saved map, and a match of each new station against the views in reach (5 keyframe pairs each, a fifth of a station match) |

The views would add places, not directions: a view on a leg looks where the station at the leg's end looks, from up to 0.5 m behind it. What the
numbers in section 1 lack is stations near each other that face the same way. The aimed second sweep makes exactly that pair; neither a wider sweep
at every station nor the views do. The views remain the right tool for hand drives, which make no stations at all (#46); that is a different job.

The aimed sweep also needs no change to the matcher, the corrector, the graph or the saved map: the look's station is an ordinary station (station.hpp
rule 5 makes a turn of 30 degrees or more in place a new one), so the corrector tries the earlier station as a candidate by nearness and the screen, and
`slam-match` tries the pair offline, as with any other pair. Every existing refusal applies to it unchanged.

## 3. The match look

`ExploreConfig::match_look` (`MatchLookConfig`), off by default, `slam_explore_match_look = 1` turns it on (rover.conf, `main.cpp`). After a station's
own full sweep, before the next plan, `choose_match_look` looks through the places swept so far (the explorer's `seen_`, now with each station's heading
and sweep width) for:

* an earlier station within `min_m` 0 to `max_m` 0.8 m by the estimate (the twin's overlapping pairs beyond 0.7 m are rarely accepted);
* not one of the `skip_recent` 2 stations just before this one (the short legs between them already tie them);
* whose keyframes look more than `overlap_deg` 15 degrees from this station's: |heading difference| less both stations' keyframe half-widths (the sweep less
  `kf_margin_deg` 10 at each end, keyframe.hpp; 0 for a sweep under 40 degrees, which gets one keyframe);
* with a turn of at least `min_turn_deg` 35 (rule 5's 30 with a margin).

The nearest such station wins. The rover turns in place to its heading and makes a station there with the full sweep. Never after a look (no chains),
`gap` 2 ordinary stations between two looks (at most one look in three stations), and not while lost, blind, going to a pose or home, or searching for the marker. The log says
`explore: match look: turning N deg to the heading of station place K (D m away)`, and `ExploreStats::match_looks` counts them.

With the twin's sonar sweep (keyframes +-60) a look happens only for stations facing over 135 degrees apart. With the time-of-flight sweep (+-20) it
happens beyond 55 degrees.

## 4. Tests (host only)

* `test_explorer` `match_look_test`:
  * The rule on places made up by hand: the station 0.5 m away facing the other way is chosen. At 130 degrees apart, +-70 sweeps overlap (no look) and
    +-30 sweeps do not (a look). 50 degrees apart with +-30 sweeps overlap. Past 0.8 m there is no look, and none when off. Of two candidates the nearer
    wins, with the two stations before skipped. A turn under 35 degrees is not made.
  * A room run with sweeps of +-30: 2 looks in 14 stations, each turned to the heading of an earlier station within 0.85 m (to 8 degrees). No look follows
    a look, at most one in three stations, the room is explored (4096 cells, the same as off) and no wall is touched. The run took 128 s against 119 s off.
  * The same run off: no look and no line about one.
* `test_explorer` `match_look_turn_fails_test` (fix after PR #277's review): a look whose pivot cannot reach its heading (the body knocked 25 degrees back
  at each cut) is dropped. `explore: the match look's turn did not reach its heading: no look, a station here`; the pivot stall is counted, but no aborted
  leg (it had gone through `abandon_leg`, which counted one toward "no leg could be driven" with no leg driven, and entered the station after it as a look).
  The station made there is an ordinary one and does not start another look at once. The room is still explored. With the look off nothing changes.
* `test_corrector` `match_look_tests`: a synthetic room (900 points on the walls with random descriptors, five keyframes a station at -60 to +60, pixels
  rounded, a third of the points missing from each view, bits flipped), the real `match_pair` and `Corrector`:
  * A faces east, B stands 0.5 m on facing west: the screen finds 3 matches (under its 8), the corrector has no candidate, and the full match refuses
    the pair (too few matches).
  * B2, the look, at B's place turned to A's heading: the screen finds 276, the pair is accepted with a direction (236 inliers), heading change 1.92
    against the true 2.00 degrees, direction -16.1 against -16.4. In the corrector A is B2's candidate and the graph gets the edge.
  * Wrong pairs are still refused. With the estimate's heading 12 degrees from the pictures', the pair is refused as "heading disagrees with the
    estimate's". Repeated texture: B3's pictures are taken as if 0.4 m north of where the estimate (right) has it, and the pair is refused as "direction
    misses the estimate's place". The same pictures are accepted where the estimate agrees with them. Two candidates of one look that disagree by 40
    degrees refuse each other (repeated structure).
  * Seen on the way: with keyframes at -20 to +20 (one wall in view) the same look pair was accepted 2 degrees off in heading and 7 in direction.
    The test uses -60 to +60. Narrow sweeps give the geometry less to work with, and the time-of-flight sweep is that narrow.
* `sim/tests/test_match_truth_summary.py`: `--bar` counts only its band and bins the pairs by the true turn.

## 5. What it does not do, and the risks

* **It does not make far pairs match.** On the plain carpet even same-heading pairs at 0.3 to 1.5 m are accepted about 3 % of the time. A look gives one
  pair at most 0.8 m long, plus the look station's pairs with any other near station facing that way. How many accepted pairs that adds is what the twin
  must say.
* **Time.** A look is a pivot (up to 180 degrees at 0.5 rad/s, 6.3 s), a settle and a sweep (5 to 7.5 s), and the frontier coverage of a timed run may fall.
  The evaluation compares coverage.
* **Pivots cost heading.** Each pivot adds the filter's pivot error (docs/2026-12-12-map-accuracy.md: -0.8 to +1.4 degrees a run from pivots). The
  matched pair then measures it, if it is accepted. **The real rover has no gyro now** (the IMU breakout failed on 2026-12-15, rover-bot#240), and a
  pivot without one is far worse (10 % in the twin's gyro-less runs, docs/2026-12-06-rest-lock.md). Do not turn the look on for the real rover before
  the gyro is back.
* **On the real rover corrections are in shadow**: a look there would only add pairs to `corrections.csv` (evidence for Next 1 and Next 3), and move nothing.

## 6. The evaluation (for a daytime run)

Twin runs with the look off and on, the same worlds and seeds as 2026-12-15 Next 0 (lab_home, doorway_home, seeds 1 to 5, sonar, plain carpet). Each
run is matched offline with `slam-match --all --truth` and the tables are compared at #45's bar band. Each make call runs under
`~/code/claude-runs/bin/sim-slot`, at most two at once, with sessions in a temp directory. The two twins get their own keyframe ports.

```
T=$(mktemp -d /tmp/45-look.XXXXXX)
for w in lab_home doorway_home; do
  ~/code/claude-runs/bin/sim-slot make map-accuracy MA_WORLD=$w MA_SEEDS="1 2 3 4 5" MA_OUT=$T/off-$w MA_ARGS="--set slam_explore_match_look=0 --set slam_http_port=8091" &
  ~/code/claude-runs/bin/sim-slot make map-accuracy MA_WORLD=$w MA_SEEDS="1 2 3 4 5" MA_OUT=$T/on-$w MA_ARGS="--set slam_explore_match_look=1 --set slam_http_port=8092" &
  wait
done
for d in $T/*-*/seed*/run; do
  l=$(basename $(dirname $(dirname $d)))-$(basename $(dirname $d) | tr -d seed)
  make slam-match ARGS="--conf $d/slam.conf --all --truth $d/truth.csv --tsv $T/$l.tsv --label $l $d/rec" > $T/$l.txt 2>&1
done
python3 sim/match_truth_summary.py --bar 0.3,1.5 $T/off-*.tsv > $T/summary-off.txt
python3 sim/match_truth_summary.py --bar 0.3,1.5 $T/on-*.tsv > $T/summary-on.txt
python3 sim/map_accuracy.py summary $T/off-*; python3 sim/map_accuracy.py summary $T/on-*
grep -c "match look: turning" $T/on-*/seed*/run/roverslam.log
```

**The bar for turning the look on in the twin's runs** (and for the next step on the real rover, once its gyro is back), over the 10 runs each:

* accepted pairs at 0.3 to 1.5 m with the look on at least 1.5 times those with it off;
* wrong accepts (heading over 5 degrees or direction over 20) no more than with it off, at 0.3 to 1.5 m and overall;
* accepted headings within 2 claimed sd at least 90 % (Next 3's), and not lower than off's;
* the true surface in reach mapped (map_accuracy) within 3 points of off's, and no run ending for a reason (stuck, lost, hit) that its off run did not.

If it fails, the record gets the table and the look stays off. The next candidate is then the views, as a lighter node (docs/slam.md "With a run and
without one"), judged against the same table.

## 7. The twin batch (2026-12-21, main `146235d`, rover-bot#45 Next 2)

The commands of section 6, run as written, on main `146235d`: `lab_home` and `doorway_home`, seeds 1 to 5, the look off and on, two twins at a time
under `sim-slot` (keyframe ports 8091 and 8092). Every run was matched offline with `slam-match --all --truth`. Wrong = heading over 5 degrees or
direction over 20 degrees off the twin's truth. All 20 runs finished. Each ended with the room explored or at the time limit.

A seed does not give the same drive off and on. The first look changes the path, so the pairs after it are different pairs. The comparison is of totals.

**The bar, at 0.3 to 1.5 m (true camera baseline):**

| world | look | pairs | accepted | wrong | heading within 2 sd | direction within 2 sd |
|---|---|---|---|---|---|---|
| lab_home | off | 658 | 14 | 0 | 14 of 14 (100 %) | 14 of 14 |
| lab_home | on | 638 | 21 | 1 | 21 of 21 (100 %) | 20 of 20 |
| doorway_home | off | 357 | 9 | 2 | 8 of 9 (89 %) | 6 of 9 |
| doorway_home | on | 430 | 9 | 1 | 8 of 9 (89 %) | 6 of 8 |
| both | off | 1015 | 23 | 2 | 22 of 23 (96 %) | 20 of 23 (87 %) |
| both | on | 1068 | 30 | 2 | 29 of 30 (97 %) | 26 of 28 (93 %) |

**All pairs, any baseline:** accepted 68 off, 72 on. Wrong 4 and 4 (lab_home 1 -> 3, doorway_home 3 -> 1). Heading within 2 claimed sd 67 of 68 and
71 of 72 (99 % both). The worst heading error was 4.8 degrees off and 5.2 on (`on-lab_home-3` 3-13, 1.25 m). The other 7 wrong accepts are directions
24 to 39 degrees off.

**The map and the runs** (`sim/map_accuracy.py summary`, mean of 10 runs):

| | off | on |
|---|---|---|
| true surface in reach mapped % | 29 (lab 23.5, doorway 33.5) | 33 (lab 30.3, doorway 36.2) |
| station pose error mean mm | 281 | 246 |
| map aligned median / p95 mm | 58 / 268 | 53 / 211 |
| path m, pivots | 11.0, 34 | 10.6, 31 |
| heading turned in pivots (sum, deg) | 85 | 99 |
| runs with a contact | 3 (lab_home 1 and 4, doorway_home 5) | 0 |
| runs with a stuck | 1 (doorway_home 2) | 0 |

**The looks.** `grep -c "match look: turning"`:

| seed | 1 | 2 | 3 | 4 | 5 | total |
|---|---|---|---|---|---|---|
| lab_home | 4 | 0 | 6 | 3 | 2 | 15 |
| doorway_home | 1 | 2 | 1 | 0 | 2 | 6 |

21 looks in 10 runs, none in two of them. With the twin's +-70 degree sweeps a look needs two near stations facing over 135 degrees apart (section 3), and
that is not common. In the recordings, 13 stations stand within 0.25 m of the station before them and face over 130 degrees from it (by truth).
Those are taken as the looks that left a station in the recording, 13 of the 21. The test is not exact: the off runs have 2 such stations. A run's
recording holds fewer stations than its explorer counts (245 of 358 off, 247 of 328 on).

**What the looks' own pairs did.** Each of those 13 stations against the earlier stations within 0.9 m facing within 25 degrees of it (truth): 16 pairs.

| | pairs | accepted | too few matches | inliers in a narrow band | near-planar | repeated structure |
|---|---|---|---|---|---|---|
| lab_home | 9 | 1 | 5 | 2 | 1 | 0 |
| doorway_home | 7 | 1 | 1 | 2 | 1 | 2 |

Both accepted pairs are right. lab_home's refused pairs mostly had 2 to 13 raw matches: the plain carpet again. Five of doorway_home's had 153 to 298 raw
matches and 50 to 101 inliers. They were refused by the geometry checks, not for lack of matches: the two stations look at the same wall.

Of the 30 accepted pairs at 0.3 to 1.5 m with the look on, 3 have a look's station in them. The rest of the gain is in other pairs. One run,
`lab_home` seed 1, went from 3 to 13 without a look's pair among them. Without that seed the look gives 20 -> 17.

**Against the bar** (section 6):

* (a) accepted at 0.3 to 1.5 m, on at least 1.5 times off: 30 against 23, **1.30 times. Not met.** lab_home alone is 1.50 (21 against 14),
  doorway_home 1.00 (9 against 9).
* (b) wrong accepts no more than off's: 2 against 2 in the band, 4 against 4 overall. **Met** on the totals. Per world lab_home is worse (band 0 -> 1,
  overall 1 -> 3) and doorway_home better (2 -> 1, 3 -> 1).
* (c) headings within 2 claimed sd at least 90 % and not below off's: 97 % against 96 % in the band, 99 % against 99 % overall. **Met.**
* (d) surface mapped within 3 points of off's: 33 against 29 %. No on run ended stuck, lost or with a contact; three off runs had a contact and one a stuck.
  **Met.**

**Reading.** The look does no harm on the twin: wrong accepts, the claimed sd, the map and the run endings are all as good with it on or better. But it does
not give the matcher what it lacks. It fires about twice a run, and 2 of the 16 pairs it aims at are accepted. On the plain carpet the aimed pair has too
few features. In doorway_home it has plenty, and the pair is refused as one plane, as a narrow band of the image, or as repeated structure: from 0.3 to
0.8 m, facing the same wall, that is what the two views share. The 23 -> 30 is mostly seed spread, not the looks. The bar is not met, and the look
stays off. The twin's benchmark keeps `slam_explore_match_look = 0`.

**Next.**
* The doorway_home pairs refused by the geometry checks (5 pairs with 50 to 101 inliers, in `tables/on-doorway_home-*.tsv`) are worth a look one by one.
  If those checks are too strict for two views of one wall, loosening them is a cheaper lever than more views. It must keep the wrong accepts at the bar.
* The views as a lighter graph node (section 6) remain the next candidate, judged on the same table.
* 5 seeds a world cannot separate a change of 10 to 30 % from the seed spread (one seed moved lab_home by 10 pairs). A finer judgement needs more seeds.

Tables (the tsv of every run with its keyframe pan check, the brief's two `--bar` summaries, the map_accuracy summaries, `analysis.md` with the per run
table), the scripts and the logs: `~/rover-data/analysis/2026-12-21-station-overlap/batch/`. Each run's `roverslam.log`, `result.json`,
`map_accuracy.json`, `slam.conf` and `truth.csv` are in its `runs/` there. The recordings were left in the batch's temporary directory, `/tmp/45-look.OX20BX`.
