# Landmark matching on the real rover: real baselines, real drift (rover-bot#45)

The owner asked: "what about landmark matching & integration?" This is the answer from the five real exploring runs of 2026-12-09 that share one
map begun on the home marker (`~/rover-data/recordings/20261210-001129`, `-001645`, `-002726`, `-003452`, `-004214`; the map
`map-20261210-001119`). About 75 m of driving; the pose drifted until the triangle, which is at (0, 0), appeared 0.13 / 0.55 / 0.98 / 1.55 / 1.76 m
from the origin by the rover's own pose (the means of runs 1 to 5, [2026-12-09-home-fix.md](2026-12-09-home-fix.md)).

## Verdict

**Corrections are not turned on (applied) for the real rover.** The issue's bar (at least 30 accepted pairs at 0.3 to 1.5 m baselines, none wrong,
90 % within twice their claimed uncertainty) is not met: 21 pairs accepted at 0.3 to 1.5 m, none at 0.7 to 1.5 m, 2 wrong, 76 % within 2 claimed sd.

What does hold: end to end, the corrector on the five runs pulls the triangle nearer (0.55 / 0.98 / 1.55 / 1.76 m become 0.40 / 0.46 / 0.56 / 0.73 m for
runs 2 to 5, nine of ten judged corrections nearer), so it is worth running. It runs on the real rover in **shadow** from now on, and the home fix and the
corrector are no longer exclusive (anchor, below). The next floor session records what it needs to settle the question.

Shipped combination: `slam_home_marker = fix` (unchanged), `slam_corrections = shadow` (new; code default `auto` = shadow on the real rover, off on the
twin and on simulated sensors). `--corrections` still means "on" (applied) and is never the default.

## 1. The truth table

Tool: `make slam-landmarks-truth` (`pi/slam/slam_landmarks.cpp`, `landmark_eval.hpp`; output tables on stdout, `build/landmarks/pairs.csv` and
`stations.csv`). Reproduced here in about a minute on four cores.

**Truth.** Each agreeing sighting of the triangle (home fix replay: 18 clusters, 9 with the point read, plus the start, where the rover was set on the
marker) gives a rigid transform T of the filter's frame, so the true pose of the rover at the sighting. A station takes the truth of the nearest sighting
within 1.0 m of path, or the path blend of the two sightings that bracket it when they are at most 4 m of path apart. Its sd is
`hypot(sigma_fix >= 0.03, 0.05 m/m * d, 0.03 m/m * gap)`; the heading is known only where a sighting read the triangle's point (sd 2 degrees or the fix's,
plus 0.03 rad per metre); elsewhere the heading truth is the odometry's (marked in the table). 40 of the 81 stations have a truth (11 with a heading). The
stations are the live ones: the replay reproduces ids, positions (to 1 mm) and all 405 keyframes of the saved map, and adds stations 79 and 80, which were
made after the map was pulled.

**Matching.** Every pair of stations with a truth is matched by the real matcher, built through the same camera as `roverslam` (`corrector_setup.hpp`,
shared with `main.cpp`), with the odometry's own relative pose as the prior as the corrector does. 780 pairs.

**Judging.** A match is *wrong* when its heading is over 3 degrees or its direction over 20 degrees off the truth **and** over twice what the truth itself
can say (the `wrRaw` column is the rule alone). *In 2 sd* means the heading within 2 of its claimed sd and the direction within 2 (of its sd and the
truth's, combined).

| baseline | tried | accepted | right | wrong | wrong by the rule alone | within 2 sd |
|---|---|---|---|---|---|---|
| 0 to 0.3 m | 305 | 29 | 27 | 2 | 19 | 24 |
| 0.3 to 0.7 m | 342 | 21 | 19 | 2 | 15 | 16 |
| 0.7 to 1.5 m | 131 | 0 | - | - | - | - |
| over 1.5 m | 2 | 0 | - | - | - | - |
| all | 780 | 50 | 46 | 4 | 34 | 40 |
| **the issue's bar: 0.3 to 1.5 m** | 473 | **21** | 19 | **2** | 15 | **16 (76 %)** |

By the view angle difference (the smallest over the keyframe pairs): every one of the 50 accepted pairs has its views under 15 degrees apart
(353 pairs tried there); of the 427 pairs over 15 degrees apart none was accepted.

Worst accepted errors: heading 14.3 degrees at 0 to 0.3 m (one accepted pair has a 2 cm baseline, where a direction is meaningless: 139 degrees), 8.0 degrees at
0.3 to 0.7 m; direction up to 113 degrees. At 0.3 to 1.5 m the heading error over the claimed sd has median 1.17 and maximum 2.63. The claimed sd is
close to honest for the heading and too small for the direction.

**What the accepted pairs say about the drift.** The mean heading error of an accepted pair is 3.0 degrees for the odometry and 3.9 for the match
(the match pulls the heading the right way in 18 of 50 and the wrong way in 32): *the matches do not know the heading better than the gyro does*. The
direction is a different matter: the odometry's mean direction error is 73 degrees (a 0.3 m baseline with a heading error of a few degrees points
anywhere) and the match's 26 (the match pulls the direction the right way in 37 of 46). So the matches' value is the direction of the move, which pins a
station's place across the loop, not the heading. The odometry's own position error of the accepted pairs at 0.2 to 0.65 m baselines runs
from 0.03 to 1.43 m (the tool lists every pair), so the pairs do sit across real drift of up to a metre and a half, mostly the run-to-run pairs.

## 2. The triangle table (corrections on, the home fix never seen)

Tool: `make slam-landmarks-triangle`. The five runs are replayed in order with the pose the live filter had (odom.csv: the filter ran across the runs
as one process, so its pose carries over), the corrector as `roverslam` builds it, corrections applied to the stations; the home fix is not run, so the
triangle is an independent judge: after each correction the triangle's distance from (0, 0) is measured over the finds between this station and the next.

| run | stations | without corrections: mean / median / max, m | with corrections: mean / median / max, m | stations that changed C |
|---|---|---|---|---|
| 1 | 9 | 0.128 / 0.128 / 0.128 | 0.128 / 0.128 / 0.128 | 2 |
| 2 | 18 | 0.551 / 0.572 / 0.677 | 0.404 / 0.406 / 0.475 | 7 |
| 3 | 18 | 0.981 / 1.067 / 1.233 | 0.459 / 0.497 / 0.575 | 12 |
| 4 | 19 | 1.545 / 1.575 / 2.770 | 0.561 / 0.569 / 2.469 | 2 |
| 5 | 17 | 1.755 / 1.746 / 1.820 | 0.732 / 0.724 / 0.795 | 10 |

(The columns count the finds of the run, 1, 45, 66, 25, 18 of them.) The corrector offered 465 candidate pairs for 81 stations, accepted 75 (5 more
refused as repeated structure), added 70 edges, and the graph rejected 94 edge instances along the way (an edge is re-judged at every solve). 33
stations changed C, with sizes from 0 to 0.41 m. Of the 10 corrections that had finds after them (so the triangle could judge them) 9 moved the triangle
nearer and one (station 70, run 5, 0.06 m) farther, by 0.01 m; the summed change is -0.66 m. (Twelve more moves had no sharp find before the next
station, so no judgement.) No correction was large (the biggest 0.41 m): the matches can only fix what they see, and the drift of runs 4 and 5 is far
larger than the 0.15 to 0.3 m the pairs at hand allow per station. The numbers show the direction (the triangle is nearer in every run) and not
enough: a metre of drift is not removed.

Cost of `Corrector::add_station` on this machine: mean 94 ms, median 97, max 154 ms a station (5 keyframes of up to 500 ORB features each, one core).
The Pi 4 at the assumed 5 times slower per core: mean 0.47 s, max 0.77 s a station.

## 3. What stops the matcher

From the refused pairs' own numbers (verdicts of the 473 pairs at 0.3 to 1.5 m): 317 too few matches, 67 inliers in a narrow band of the image, 30 two motions
explaining the same matches (near-planar), 26 too few inliers, 6 heading change too uncertain, 6 inliers in too few places of the pictures, and 21 accepted.

The first thing that stops it is **the views not overlapping**: the 265 pairs at 0.3 to 1.5 m with views over 15 degrees apart have a median of 2 descriptor matches
(3 at 15 to 30 degrees); none of them is accepted, and no threshold can help, since there is nothing common to match. Stations are made wherever the rover stops, and
at 0.3 m or more they mostly look in different directions. For the 187 pairs with overlapping views the median goes 152 matches / 63 inliers at 0 to 0.3 m, to 53 / 20 at
0.3 to 0.7 m, to 15 / 0 at 0.7 to 1.5 m: the **parallax and distance on a featureless carpet** take the features away (the floor is a few cm of carpet pile and
the walls are blank), and then the narrow-band and near-planar rules refuse what is left (they must stay: they are what keeps the wrong ones out; of the 50 accepted
only 4 are wrong and all are at under 0.7 m).

What would change it, in order of promise (none done here, and no threshold is loosened: the table shows 4 wrong among 50 already):

1. **Stations that look at the same thing.** Make a station on the way back through a place with its head pointed along the old heading, or sweep the head across the
   old station's view (the station already sweeps 90 degrees): the pairs over 15 degrees apart are 55 % of the pairs.
2. **More features on the floor.** The camera sees mostly carpet at 0.3 to 0.7 m; a larger `screen_features` or a lower FAST threshold may add features on the wall base.
   Not measured.
3. **A range for each match.** The graph constrains only heading and direction (no range sensor): with the ToF a match could add the length and one match would
   fix a place, not just a direction.

## 4. Integration

### a. The corrector and the home fix together (the home fix is no longer switched off by `--corrections`)

The code path that switched the home fix off under `--corrections` (`main.cpp`), its help text and its documentation are removed.

The two now feed **one** estimate:

* The pose graph has an absolute **prior** (`graph::Prior`, `pose_graph.hpp`): a statement about one station in the map frame, with a place sd and, when
  the sighting read the triangle's point, a heading sd. It is not robust (a sighting has been through its own gate); the match edges are (Cauchy), so a wrong
  match that disagrees with a good sighting is the one that goes.
* The sighting is a `HomeAnchor` (`corrector.hpp`): the rigid transform T that the home fix would have applied and its sds. `Corrector::add_station(..., &anchor)`
  puts the prior on the **new** station's node at T(where the graph has it), solves, and reports whether it anchored, how far the graph left the node from the
  sighting (in sd), and how many new match edges the solve rejected (counted as outweighed).
* When the corrector applies, `MapWorker` (`map_service.hpp`) does not move the frame itself: the station handler keeps the sighting (`Keeper::on_home_anchor`, at
  most 90 s waiting for a station; stale ones are counted and dropped) and the graph's solve at the next station is the only thing that moves the frame. So the
  graph's result and the home fix are never two competing jumps. The observer (the home service) is still told the frame moved by what it asked, so its
  windows and the filter's covariance fix go on as before.
* When the corrector is in shadow (nothing applied), the worker shifts the frame as the home fix always did, and the shadow graph is given the total shift as
  its anchor, to say what the combination would have done.
* Off the marker, or with no sighting: `add_station` is the call it always was (tested to the last digit). A home false alarm that fails the gate never reaches
  the corrector: refused as today (the gate and its tests are unchanged). Home fix on with the corrector off: `on_home_anchor` is not asked (no keeper
  corrector), `apply_shift` as on main.

Host tests (`test_corrector_anchor`, `test_live_shadow`, `test_landmark_eval`, `test_range_sensor`; `make test`): both on and agreeing (the end station
0.013 m from the truth with the anchor, against 0.041 matches alone and 0.431 odometry alone, nothing rejected); a wrong landmark match against a good
sighting (the match is rejected and counted as outweighed, the station within 2 mm of the sighting); no anchor, the matches' result unchanged; no marker,
unchanged; an anchor with the first station holds nothing; a sighting that disagrees with the matches shows in the graph's residual.

What is **not** tested end to end here: the `MapWorker` routing (anchor taken or not) and the keeper's pending-anchor handoff have no host harness (the worker has
no observer test on main); they are exercised by reading and by the build. The first floor run with `slam_corrections = on` should be on the twin or watched.

### b. Shadow mode

`slam_corrections = off|shadow|on|auto` (`pi/rover.conf`: `shadow`; the code's `auto`: shadow on the real rover, off on the twin or simulated sensors; flags
`--corrections-mode`, `--corrections` for on, `--no-corrections` for off). In shadow the corrector runs on every station on the `rs-map` thread, where the station work
(ORB, the matcher, the save) is already done, bounded by `near_m`, the screening and at most 6 candidates a station. It applies nothing: no pose, row, redraw or
fix is changed (`pose-fix` is also forced off), and the record, per run, in the run's directory:

* `corrections.csv`: a row per station (`S`: its odometry pose, the pose the graph would give it, the correction C now, how far C moved it, whether it was anchored,
  how far the graph stayed from the anchor, how many match edges the solve rejected, the home fix's pose of it) and per candidate pair (`P`: the matcher's verdict
  and numbers as in the corrector trace, with the times of both stations);
* `run.txt`: `corrections_mode`, `corr_stations`, `corr_candidates`, `corr_pairs_accepted`, `corr_pairs_refused`, `corr_pairs_repeated_structure`,
  `corr_edges_added`, `corr_edges_rejected_by_graph`, `corr_c_changes`, `corr_would_move_total_m`, `corr_would_move_max_m`, `corr_anchors_used`,
  `corr_anchors_stale`, `corr_anchor_matches_outweighed`, `corr_c_now`;
* `tools/run_report.py`: the POSE CORRECTIONS section prints these and the stations the correction would have moved by over 5 cm.

That record is enough to build the truth table of section 1 from a run with the home marker in it: the station times and keyframe ids are in the map and the
rows give the matcher's verdict per pair with its heading, direction and sds; the sightings are in `home-fixes.csv`.

Cost. Assumed 5 times the core here: mean 0.47 s a station, 0.77 s at worst, on a Pi 4 (four cores, `rs-map` its own thread). A station is made every few tens of
centimetres at a stop, and a run makes 9 to 19 stations in 8 to 15 minutes: a few seconds of work spread over a run. The frame pipeline is on other threads and never
waits for it. What it does delay is `rs-map`'s other work (tile publishing, the ring of map events behind it) by up to that long at a station; that was
not measured on the Pi. The run's own `station_work_ms_max` counter
(already in `run.txt`) is where the first real run shows the true cost: if it is over 1.5 s, set `slam_corrections = off`.

### b2. The live path, run on the recordings (`make slam-live MODE=off|shadow|on`)

`pi/slam/slam_live.cpp` wires the classes `roverslam` runs on `rs-map` as `Slam`'s constructor and `prepare_keep()` wire them, with the shipped settings
(`slam_home_marker = fix`, camera as the range sensor, `slam_corrections` as given): `MapWorker` (mapper, station detector), `Keeper`, `LiveCorrector`,
`HomeService`, `FloorFeed`, the same rings and `MapEventTap`. The producer side (frames and States from the recording, the live filter's poses from
`odom.csv`) is the only thing not run, and it is one thread, so what it times is what `rs-map` would spend. It is not the `Slam` class itself (its sources
are an HTTP stream and an IMU bus). All five runs (29 310 frames, 81 stations, 405 keyframes):

| | off | shadow | on (not shipped) |
|---|---|---|---|
| station work, mean / worst | 31.7 / 37.3 ms | 134.0 / 192.1 ms | 142.6 / 198.7 ms |
| frame shifts applied by the worker / anchors handed to the graph | 12 / 0 | 12 / 0 | 0 / 11 |
| fixes posted to the filter | 12 | 12 | 11 |
| map events, keyframe and floor rings dropped | 0 | 0 | 0 |
| digest: published frame, stations, fixes to the filter, grid | `08ade906...`, `36c04ad6...`, `14ac5ebf...`, `6a527838...` | the same, all four | different (it moves the frame) |

Shadow's digest is bit-identical to off's (also for runs 1 and 3 alone, and in the sanitizer build): **shadow changes nothing the service publishes**. The
corrector costs about 100 ms a station here (so about 0.5 s mean and 1 s worst on the Pi at 5 times), in shadow it reads the run's `corr_anchors_used` =
11 anchors for the 12 shifts (none stale; the twelfth was replaced by a newer sighting before a station was made, or was still waiting when the last run ended), and writes 546 rows of `corrections.csv`. `tools/run_report.py` prints
them (section POSE CORRECTIONS). `corr_would_move_*` in shadow includes the anchors' moves, which are the home fix's own.

What bounds a slow station: the corrector runs inside `Keeper::on_station` on `rs-map`; the frame thread and `rs-core` never wait for it. Everything they
hand to `rs-map` is a bounded lock-free ring that drops when full and counts: the map events (2048, about 55 s; counter `map_events_dropped`), the keyframe frames
(64; `keyframe_frames_dropped` and the ring's `dropped()`), the floor/home frames (8; and `HomeService` skips a frame when the detector is behind:
`skipped_busy`, `skipped_late`). A 1 s station takes about 40 events and 10 frames of those, so nothing is dropped; the live-path runs above show 0 dropped
and a keyframe ring high water of 1. What a slow station does delay is `rs-map`'s other work, by up to its length (tile publishing, the explorer's step, the floor
layer): the run's `station_work_ms_max` shows it.

`make test` runs `test_map_anchor` (the worker's routing: the handler takes the sighting or the worker shifts; no handler as on main). The sanitizer
build of `slam-live` (`-fsanitize=address,undefined`, leak check on) ran shadow and on over runs 1 and 3 with no report.

### c. What a correction does to the map already drawn (design, not built)

A correction moves the stations the solve touched (`moved`), the rows in the saved map and the stations' poses on the bus, and redraws the grid from the sonar's
sweeps (`LiveCorrector::redraw`, the sonar's arcs only: with no range sensor the redraw would blank the camera's map, so it is off, `live.redraw = !range_none`).
Cells laid down with the drifted pose stay where they were, and so do labelled objects (they are placed at observation time in the frame then in force).

Design: (1) keep, for every drawn thing, the station it was seen from (the station id) and its pose relative to that station; (2) when a solve moves a station by more
than 5 cm or 3 degrees, re-anchor every cell batch and object seen from it by the station's move (the camera's floor and the objects are drawn at stops, from
the station's keyframes: they carry the station id and the pan); (3) redraw the floor layer from the keyframes' own floor findings and the camera-as-range sweeps
in the new poses (`Mapper::adopt_redraw`), and ask the home service for the frame (`on_frame_changed`); (4) record: the stations moved and by how much in
`corrections.csv`.

What the recordings show the benefit would be: the five runs were drawn into one grid with the pose they had, so run 5's walls sit about 1.8 m from run 1's
(the triangle's offsets of section 2). With the corrector applied, the poses of runs 2 to 5 are 0.15 to 1.0 m nearer the truth at the triangle, so a redraw in the
corrected poses would bring the runs' drawings together by that much, not fully (0.4 to 0.7 m remain). That is the benefit; it is bounded by the same matches,
so it is not built: it is only worth building when the corrector is applied. Not built here.

## What a floor session must still provide

* Runs on a map with the marker **with `slam_corrections = shadow`** (now the default): `corrections.csv` and the `corr_*` lines for each run, from which the truth
  table is built again at fresh drift. One session of five runs would double the evidence.
* Truth at **larger baselines**: a taped mark (second marker, or a tape cross at 1 m from the triangle) that the home detector can also see; the home marker gives truth
  only near it (40 of 81 stations).
* Stations **made to be matched**: runs that drive loops that come back through the same place heading the same way (the explorer's `revisit_tries`), and a few with the
  head swept across the earlier station's view, so that pairs at 0.7 to 1.5 m with overlapping views exist at all (there are 51, 15 matches each).
* A run **with `slam_corrections = on` on the home map**, watched, with the home fix on, once shadow shows the pairs meeting the bar: this is the first test of the
  anchored path on the real floor.

## What could not be established

* The anchored path on real data: only host tests. The corrector's own table (section 2) is the corrector without the anchor.
* Pairs at 0.7 to 1.5 m: there are 131 with a truth and none is accepted, so there is nothing to judge there: no bin of evidence for or against correcting a metre.
* The truth is thin: 40 of 81 stations (11 with a heading), and its own sd (0.05 to 0.2 m, 2 to 6 degrees) is of the order of the matcher's errors: the *wrong* counts
  are bounded by it (34 pairs are over the rule alone, 4 beyond the truth's own uncertainty).
* The Pi's cost is an estimate (5 times this machine), not a measurement.
* The map pulled before the last run ended lacks stations 79 and 80; the replay made them, so the tables use them.
