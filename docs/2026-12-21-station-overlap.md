# More overlap between stations' views: the match look (2026-12-21, rover-bot#45 Next 2)

Result in one paragraph: of the two ways #45 named, a wider or second sweep at stations and matching the single views taken while driving (PR #167),
**the better next step is a second sweep, aimed**: after a station's own sweep, when an earlier station stands within 0.8 m and the two stations'
keyframes look over 15 degrees apart, the rover turns in place to that station's heading and sweeps again. The new station then looks where the
earlier one looked, which is the one condition every accepted pair so far has met. It is built as **the match look** (`pi/slam/explorer.hpp`
`MatchLookConfig`, `choose_match_look`), **off by default** (`slam_explore_match_look = 0`), so the rover and the twin run as before until the twin
says it pays. Host tests show the rule, the looks in a simulated room run, the new candidate pair being produced and accepted by the real matcher on a
synthetic room, and wrong pairs still refused by the existing checks. **No twin was run** for this record; section 6 has the evaluation for a daytime run.
The expected gain is modest: even facing the same way, the twin's pairs at 0.3 to 1.5 m are accepted about 3 % of the time (section 1).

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
