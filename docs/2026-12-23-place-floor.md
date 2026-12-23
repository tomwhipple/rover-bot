# The last seven wrong accepts, and the views taken while driving (2026-12-23, rover-bot#45 Next 4 and 5)

**Result.**

* **The seven wrong accepts nobody had looked at are all wrong in direction only**; their headings are 0.9 to 4.4 degrees off. Five stand between stations 4 to 9 cm
  apart, where a direction means little and the corrector mostly ignores it. The other two passed the place test because of its 0.4 m floor: with
  the stations 0.2 to 0.4 m apart, that floor lets any direction through, even one that points backwards.
* **The floor is now 0.2 m** (`odo_place_floor_m`; the 3 sd stay). It was chosen on 10 recordings. On the 38 held out it removes 5 of 16 wrong accepts and none of
  the 218 right ones. The five real home-map runs do not change at all.
* **The views taken while driving are not worth a graph node.** The recordings hold every camera frame, so this could be replayed. The count of accepted
  pairs at 0.3 to 1.5 m rises 1.57 times, but only with a looser span check that gives the stations alone 1.47 times. The wrong share is not lower, and with
  the views' pairs in it the graph's heading is worse. No code for it is in the repo.

Everything is offline: no twin was run and no picture was opened. `slam_corrections` stays `shadow` on the real rover.

## 1. Data

* The 48 twin recordings of [2026-12-22-graph-gain.md](2026-12-22-graph-gain.md), each at its own floor scale. **Chosen on:** the 10 plain-carpet runs of 2026-12-15 (`acc-*`), where
  the 13 wrong accepts are. **Held out:** the other 38 (the match look's 20, the re-anchor's 12, and 6 in lab_2026_12_07_home).
* 10 resolvable-carpet runs ([2026-12-14-wrong-accepts.md](2026-12-14-wrong-accepts.md), set B) and the five real home-map runs, as further checks.
* The rules, the way of choosing and the bars were written down before a held-out table was judged (`DECLARED.txt` with the data).
* **Wrong** means over 5 degrees off in heading or over 20 in direction.
* The 13 were counted at the wrong floor scale (1150). At the runs' own scale the same 10 runs give 97 accepted and 15 wrong: two of the 13 are gone (one of the
  seven, 12-18, now 19.4 degrees off, and 21-22 of doorway_home-5, refused), and four pairs are new.

## 2. The seven, one by one

Errors against the truth. "Place off" is how far the estimate's place for the second station lies from the claimed direction's ray. The tolerance was max(0.4 m, 3 sd of the
leg). All at the run's own scale; in brackets the figure at 1150, where it decided.

| run, pair | cameras apart (true) | heading error | direction error | estimate's direction error | place off | tolerance at 0.4 | with 0.2 | inliers | inliers of the true motion |
|---|---|---|---|---|---|---|---|---|---|
| doorway_home-3, 12-18 | 0.04 m | +2.2 (+4.4) | +19 (+30) | -27 (+28) | 0.04 (0.00) | 0.40 | 0.32 | 147 | 119 |
| doorway_home-4, 15-17 | 0.06 m | +4.0 | -25 | +14 | 0.07 (0.13) | 0.40 | 0.24 | 92 | 80 |
| lab_home-1, 11-12 | 0.08 m | +2.1 | +49 | +3 | 0.06 (0.07) | 0.40 | 0.20 | 87 | 53 |
| lab_home-3, 21-22 | 0.09 m | -3.7 | -41 | +6 | 0.06 (0.06) | 0.40 | 0.20 | 51 | 32 |
| lab_home-3, 22-23 | 0.09 m | -2.8 | +29 | +1 | 0.04 (0.04) | 0.40 | 0.22 | 26 | 22 |
| doorway_home-5, 19-20 | 0.30 m | -3.3 | **+124** | -3 | **0.21** (0.33) | 0.40 | **0.20, refused** | 96 | 8 |
| doorway_home-4, 17-18 | 0.85 m | -0.9 | -22 | 0 | **0.31** (0.39) | 0.40 | **0.20, refused** | 69 | 39 |

* **Which test let them through.** The heading test passes all seven, rightly: they disagree with the estimate by 0.8 to 3.8 degrees against 4.5 to 7.2 allowed. The place test is the
  one that had to stop them. 17-18 passed it by 8 mm at 1150, 19-20 by 75 mm.
* **The five short ones** are not repeated texture. The true motion explains 61 to 87 % as many matches as the claimed one: a few centimetres of parallax do not hold a
  direction to 20 degrees. No tolerance in metres can see a wrong direction there. In four of them the estimate has the stations under 0.1 m apart, so the corrector
  takes the heading only (`min_baseline_m`). 15-17 stands at 0.105 m by the estimate.
* **19-20 is repeated texture**: 96 inliers, 8 of them the true motion's. 17-18 lies just past the 20 degree mark.
* **Nothing measured separates the short ones.** Over all 104 accepted directions with the cameras under 0.2 m apart by the estimate (11 wrong), the wrong and the right overlap in the share of
  inliers, the second motion, the claimed sd, the span and the sonar. A cut on the angle between the claimed and the estimate's direction does not do it either: on the held-out runs a cut at 30 degrees
  takes 3 wrong and 5 right, at 40 degrees 0 and 2.

## 3. The place floor

The 0.4 m came from tables made at 1150, where doorway_home's legs were 1.4 times too long and right pairs lay up to 0.73 m off. At the runs' own scale, take every pair of stations in the chosen-on set
less than 2.5 m apart (2658) and give it its true direction with 5 degrees of noise. The share the place test would refuse:

| floor, k | legs under 1 m | all | wrong removed (of 15) | right lost (of 82) |
|---|---|---|---|---|
| 0.4 m, 3 (before) | 0.0 % | 0.9 % | | |
| 0.3 m, 3 | 0.0 % | 1.2 % | 2 | 0 |
| **0.2 m, 3** | **0.0 %** | **1.2 %** | **3** | **0** |
| 0.1 m, 3 | 0.0 % | 1.2 % | 3 | 0 |
| 0.2 m, 2.5 | 0.3 % | 2.5 % | 5 | 0 |
| 0.2 m, 2 | 0.9 % | 5.6 % | 5 | 0 |

The leg's own sd protects the right pairs; the floor above 0.2 m only let wrong ones in. 0.2 m with k 3 was declared the rule, k 2.5 was to be reported only.

**The code, before and after** (accepted / wrong):

| set | all pairs | 0.3 to 1.5 m | right lost |
|---|---|---|---|
| chosen on (10) | 97 / 15 -> 94 / 12 | 18 / 6 -> 16 / 4 | 0 |
| **held out (38)** | **234 / 16 -> 229 / 11** | **86 / 8 -> 83 / 5** | **0** |
| resolvable carpet (10) | 10 / 2 -> 10 / 2 | 5 / 1 -> 5 / 1 | 0 |
| real home-map runs, every pair | same table, line for line | same | 0 |

* **The bar** (at most 1 right pair lost for 3 wrong removed, held out) is met: 5 removed, 0 lost. Directions within 2 claimed sd go from 150 of 172 to 150 of 167.
* k 2.5 would take 6 wrong and 1 right held out. Not used.
* **The real runs:** the triangle table is the same at floors of 0.4, 0.3, 0.25, 0.2 and 0.15 m. So the change costs nothing there, and gains nothing.
* **The graph** (`slam-match --graph`, held out): place 0.2848 -> 0.2855 m, heading 2.290 -> 2.262 degrees. Three of the 38 runs lose an edge or two and only one moves (rea-none-doorway_home-2:
  place 0.211 -> 0.237 m, heading 2.02 -> 0.97 degrees). The bar declared for this was "not worse", and **the place misses it by 0.7 mm**. That is one run, and
  the graph gains nothing in place from any pairs ([2026-12-22-graph-gain.md](2026-12-22-graph-gain.md)), so the change was kept.
* **Joining maps keeps 0.4 m** (`JoinConfig::gate_place_floor_m`): it holds matches against a joined estimate, which is not as good as a run's own.

To try another: `slam-match --knob odo_place_floor_m=0.4`, `slam-landmarks --odo-place-floor 0.4`.

**What this does not show.** All the wrong pairs it removed are in one world, doorway_home. The held-out runs share two of their three worlds with the chosen-on ones. No wrong pair of the
real runs is touched: their legs' sd is larger, and 3 sd of it is over the floor. 11 wrong of 229 remain.

## 4. The views taken while driving

**Do the recordings hold them?** Not as keyframes: the view rule (`view_keyframe.hpp`) is off while a run is on. But `frames.bin` holds every camera frame (about 15 a second), with 1097 to 1830 frames
of forward driving in each of the 10 chosen-on runs. So a replay can take the views the rule would have taken, and no twin batch is needed.

**How.** The shipped rule (0.5 m or 30 degrees since the last keyframe, 2 s apart, a sharp frame), allowed during a run. A view is one frame with its pose and covariance, without a sweep. It is matched against
every station and every other view. Two speed limits were tried: 0.10 m/s as shipped, and 0.25, which takes in the explorer's 0.15 m/s cruise.

**A view cannot pass the matcher as it is.** The inliers must span 60 degrees and one frame is 54 wide. So for pairs with a view that span was lowered. The limit 0.25 m/s and the span 20 degrees were
chosen on the 10 runs, as declared: 16 -> 28 accepted.

Held out, 0.3 to 1.5 m, with the new place floor (908 stations, 1082 views):

| | accepted | wrong | against the stations |
|---|---|---|---|
| stations alone | 83 | 5 (6.0 %) | |
| **stations and views** | **130** | **8 (6.2 %)** | **1.57** |
| stations and views, 0.10 m/s | 124 | 9 (7.3 %) | 1.49 |
| stations and views, span 40 / 30 | 111 / 121 | 7 / 8 (6.3 / 6.6 %) | 1.34 / 1.46 |
| *control:* stations alone, their span at 20 too | 122 | 10 (8.2 %) | 1.47 |
| *control:* both at 20 | 169 | 13 (7.7 %) | 1.39 of the 122 |

* **The bar** is 1.5 times the pairs and a wrong share that is not higher. The count meets it. The wrong share misses it by a hair (8 of 130 against 5 of 83), which proves nothing either way.
* **The gain is mostly the looser check, not the views.** The same span gives the stations alone 1.47 times. With the check alike on both sides the views add 1.39.
* **Few of them are views of a drive.** Of the 47 pairs, 34 have a view kept because the rover had turned 30 degrees; only 13 rest on views kept for the distance driven (1.16 times). 17 join
  neighbours in the graph.
* **They do not help the graph.** Held out, stations only, with the views' pairs matched at span 20:

| | place m | heading deg |
|---|---|---|
| the estimate alone | 0.290 | 2.22 |
| graph, stations | 0.286 | 2.26 |
| graph, views as nodes without pairs | 0.287 | 2.32 |
| graph, views with their pairs | 0.294 | **3.06** |

  The heading is worse by 0.79 degrees (standard error 0.33), the place by 0.008 m (0.011). The views' matched headings are 2.6 degrees rms off, the estimate's between the same places 1.1.

**So the views stay what they are**, pictures for the labeller on a hand drive. Nothing was built. The twin renders no motion blur, so a real rover's views at 0.15 m/s would do worse than this.
The graph here is the shipped one with a view as a full node; a special weight for views was not tried, and like every pair they carry no length, which is what the place lacks.

## 5. What is left

* 11 wrong of 229 held out: 4 heading errors of 5.2 to 9.3 degrees and 7 directions of 25 to 38 degrees, most between stations under 0.25 m apart. No measurement at hand tells them from right ones.
* The bar of #45 for the real rover is unchanged and not met.
* Do not loosen the span rule for stations on the strength of the control above: it brings 5 more wrong pairs with 34 right ones and makes the graph's heading worse (2.26 -> 2.66 degrees).

Tables, scripts, `DECLARED.txt` and the view study as a patch (`views-study.patch`): mira `~/rover-data/analysis/2026-12-23-place-floor/`.
