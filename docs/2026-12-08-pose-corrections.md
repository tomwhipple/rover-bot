# Pose corrections: what a recognised place can tell the filter (rover-bot#45, 2026-12-08)

Part of #45. Question: can what the rover recognises correct the pose filter, so that an Explore of a room does not end "the pose is lost"
after ten metres of driving, with the camera alone (no range sensor)? Short answer: the path is built and tested, the gate that makes it
safe is found, but the picture alone gives a fix rarely (2 of 8 camera-only twin runs, 0 of 3 with the sonar), the twin's filter never reaches
UNCERTAIN so the closed loop is NOT shown to help, and so **it stays off in the real service** (default `--pose-fix off`; `shadow` is how to
collect the evidence on the rover first). Two things the work found that matter more than the fix itself: on the real rover **no station was
ever made** (and so no keyframe and nothing to match), and **a correction's redraw blanked the camera's map**; both are fixed here.

## 0. The honest rehearsal

`--rehearse-real-profile` read the twin's floor, which reads true metres, through the real carpet's scale (2100), so every distance of a
rehearsal was about twice the truth. It now sets the floor scale itself: `--rehearse-floor-scale-permille N` (300 to 3000), **default 1000**,
in the switch's help, `sim/explore_run.py` (`--conf-set slam_floor_scale_permille=N` becomes the switch) and `docs/2026-12-07-lab-rehearsal.md`.

Measured on the twin, and the two ways disagree:

| way | result | needs |
|---|---|---|
| scripted 2 m straight leg, floor layer raw | reads 0.71 of the true metres | about 1.4 |
| whole exploring runs, filter path / true path over 2 s drive windows (camera only, seeds 1 and 2) | at 1400: 1.18, 1.58; at 1000: 1.27, 0.91 | about 1.0 |
| the eight seeds, map-frame pose error at the end (mean) | 1400 (4 seeds): 0.61 m; 1000 (8 seeds): 0.22 m | 1000 |

The leg is one slow straight drive from rest; the exploring runs (short legs, pivots, stops) are what a rehearsal exists to rehearse, so the default
is 1000 and 1.4 is the number for a scripted straight leg only. (The first four 1400 runs are in `build/h/r2/base-none` of the working tree, not
in the repo.)

**New baseline** (camera only, `--range-sensor none`, scale 1000, 420 s of sim, eight seeds; pose error is the map-frame pose the explorer uses against
the true one):

| seed | ended | coverage % | path m | pos err end / worst m | heading end / worst deg | sd end m |
|---|---|---|---|---|---|---|
| 1 | limit | 35 | 2.9 | 0.08 / 0.27 | -4.3 / 6.5 | 0.30 |
| 2 | limit | 45 | 6.4 | 0.34 / 0.42 | -5.9 / 10.2 | 0.31 |
| 3 | no leg could be driven (229 s) | 29 | 3.0 | 0.18 / 0.21 | -1.1 / 8.4 | 0.25 |
| 4 | limit | 42 | 4.7 | 0.14 / 0.39 | -4.8 / 9.3 | 0.32 |
| 5 | explored (407 s) | 36 | 3.0 | 0.23 / 0.23 | -1.9 / 8.4 | 0.26 |
| 6 | explored (379 s) | 40 | 3.3 | 0.17 / 0.27 | -2.1 / 6.4 | 0.28 |
| 7 | limit | 61 | 7.4 | 0.21 / 0.32 | -1.8 / 6.6 | 0.36 |
| 8 | limit | 38 | 6.5 | 0.41 / 0.47 | -4.3 / 10.0 | 0.32 |
| mean | | 40.8 | 4.7 | 0.22 / 0.32 | -3.3 / 8.2 | 0.30 |

UNCERTAIN in 0 of 8, LOST in 0 of 8. The camera-only explorer drives 3 to 7 m in 420 s, and the filter's claimed sd stays at 0.25 to 0.36 m: the twin
never gets near the 0.5 m soft limit, so **the twin cannot show an UNCERTAIN pose being cleared**; the real rover's 40 to 69 mm per leg is what gets
there. With the sonar (`lab_rehearsal`, three seeds, scale 1000): coverage 90 %, path 11.3 m, error 0.42 / 0.53 m, sd 0.37 m, no UNCERTAIN either.
The run-to-run spread (the sim is real-time and the host is shared) is as large as any difference below: 0.08 to 0.41 m at the end for one configuration.

## 1. What a correction is worth and what it risks

### Two findings first

1. **No station was ever made without a range sensor.** `StationDetector` armed a sweep only after `min_readings` (30) sonar readings, and the
   camera-as-range sweep is +-45 deg (90 deg of pan) against `sweep_span_deg` 100. On the real rover (and the camera-only twin) `stations = 0`,
   `station_stops_without_sweep = 26` and `keyframes = 0` in every run: the correction machinery had nothing to work on. Fixed
   (`StationConfig::no_range`, span 80 when `slam_range_sensor` is none; `test_station`). This changes what a camera-only run keeps (stations, keyframes
   and their ORB work now happen on the real rover with `--corrections` or not: **check the Pi's load on the first run**).
2. **The correction's redraw blanked the map.** After a correction that moves a station by 5 cm the grid is redrawn from the stations' SONAR arcs; with no
   range sensor there are none, and the camera-built map was replaced by an empty one: coverage 41 % -> 0.2 %, "explored: no frontier left" after one
   correction (8 of 8 runs). `LiveCorrectionConfig::redraw` is now false with no range sensor (only `C` moves).

### The matcher with the picture alone

Real recordings (`docs/2026-12-07-match-real.md`; `slam-match-real` tables of 136 window pairs, board truth, head mount): all accepted pairs have a true
baseline of at most 0.16 m (heading-only at most 0.13 m), so a real revisit at a distance was never offered: the real data say nothing about a match
over a metre, or about look-alike places (they cannot be tested). Heading errors: 25 accepted pairs with the board masked, worst 2.8 deg, none wrong;
49 accepted unmasked (the real configuration), worst 4.1 deg, one heading-only pair wrong at 4.09 deg (251 inliers but only 27 cells); level camera
(no mount) worst 9.8 deg. The stated sd (2 deg floor) is honest on the masked table, not on the unmasked.
Direction (bearing) from the picture is NOT trustworthy: up to 33 deg wrong at 5 to 16 cm, 10 to 20 deg wrong in the twin. So only a heading-only match
("same place, turned by d") is ever used as a fix, and it says only "within 0.15 m".

Twin, eight camera-only seeds twice (the gate in shadow mode with the map-redraw fixed, then with the fixes on), 1844 candidate pairs offered by the
corrector, `tools/corr_eval.py` against `truth.csv`:

| | offered | accepted by the matcher | heading-only | with a direction | WRONG | passed the gate | of them wrong |
|---|---|---|---|---|---|---|---|
| twin, 16 runs (fixon2 + fixon3) | 1844 | 240 (13 %) | 56 | 184 | 51 | 3 | 0 |
| real, plain pan (unmasked, the real configuration) | 136 | 49 | 25 | 24 | 2 heading > 3 deg | 20 pass the picture rules | 0 of 2 wrong pass (the 4.09 deg one has 27 cells) |
| real, masked pan | 136 | 25 | 17 | 8 | 0 | 16 pass the picture rules | 0 |

WRONG: a heading more than 3 deg from the truth, or a heading-only match whose true baseline is over 0.30 m. Wrong accepted heading-only matches in the
twin: true baselines of 0.30 to 0.70 m at 18 to 136 inliers and 9 to 25 cells; the matcher's stated sd is 2 deg for all of them. The gate sweep over the
56 accepted heading-only pairs of the 16 twin runs (10 wrong; `corr_eval.py --gate-sweep`) shows which rule separates (on the real tables the same picture
rules pass 16 of 17 masked and 20 of 25 unmasked heading-only pairs, all right):

| rule | passing / wrong among them |
|---|---|
| inliers >= 120 | 7 / 1 |
| distinct cells with an inlier >= 30 | 10 / 0 |
| keyframe pairs with >= 10 inliers >= 2 | 27 / 5 |
| azimuth span >= 90 | 14 / 1 |
| heading against the gyro's within 3 sd | no discrimination: all 56 pass (the gyro is as good as the picture) |

### The gate (`FixGateConfig`, `corrector.hpp`)

A match is used as a fix only if ALL hold: heading-only or rotation-only (no direction); >= 120 inliers in >= 30 cells; at least two keyframe pairs
with >= 10 inliers (a second pair of views agrees); azimuth span >= 60; the heading within `max(4 deg, 3 sd)` of the gyro's carried through the legs;
and the place within chi-square 11.8 (2 dof) of what the odometry's own covariance allows (the legs between the stations, inflated as the corrector
does). On the data: 3 passes in 16 twin runs (all right: heading error 0.0 to 0.7 deg against a stated 2 deg, baselines 0.05 to 0.23 m), 0 wrong.
The cell rule is what does the work; the rest are belts. A wrong acceptance rate of 0 of 3 passes is a small number: the gate is chosen on this data,
which is all there is; it is not shown on any far or look-alike pair, because none exists in the real data.

## 2. The path to the filter and the frames

* `OdometryFilter::apply_fix(PoseFix)` (`odometry.hpp`): rows on x, y and heading with their variances (in the filter's axes), the stale allowance
  (the covariance's growth since the station was made adds to the variance), a chi-square gate against the filter's own covariance (a refusal changes
  nothing), a consider-style Joseph update with a pose-only gain (speed, gains, bias are not touched), `sd_flags()` re-read. The heading row is used
  only when the filter's heading sd is at least 0.02 rad (a good gyro is better than a picture).
* **Frames.** The filter and the stations stay in ONE continuous odometry frame; `map_pose = C o odom_pose`. A fix lowers the filter's COVARIANCE only; the
  mean of the correction lives in `C` (the graph), through a new *near* edge (`PoseGraph::add_match(..., near_sd)`: "station j is within 0.15 m of
  station i"). Smallest sound way: nothing the filter integrates ever jumps, the explorer drives on the map pose as before, and a bad fix can be
  voted out by the graph's own robust rounds. With the fixes on, only a match that passed the gate reaches the graph (`FixGateConfig::only`): without
  it the existing direction edges (93 per eight twin runs, a quarter of the accepted pairs wrong) raised the map-frame pose error in the 8 runs of the first
  try (0.35 m at the end against 0.22), the reason for the rule.
* The corrector (rs-map) posts the `PoseFix` into a one-slot mailbox (`fix_slot.hpp`); rs-core takes it before the next frame's step (one atomic load a
  frame, nothing else).
* LOST: with the fixes on a LOST pose still makes a station (`StationConfig::lost_ok`) so a match can find it again; before, a LOST pose made none and
  only a restart cleared it. **Not shown on a run**: no twin run reaches LOST. The unit test shows the covariance side (a LOST filter's flag clears when
  a fix inside the wide gate lands).
* Counted refusals: status `pose_fix_offered/passed/posted/applied`, `pose_fix_refused: <reason>` (has parallax; too few inliers; inliers in too few
  places; not confirmed by a second pair; span; heading disagrees with the gyro's; too far from the odometry's idea of the place; repeated structure;
  rejected by the graph), `pose_fix_gated_by_filter`, `pose_fix_heading_used`, `pose_fix_uncertain_cleared`, `pose_fix_lost_cleared`; log lines
  `pose fix: ...` / `pose fix refused: ...`; the trace `--corrections-trace FILE` (one row per station and per candidate pair, 36 columns).

## 3. The explorer's rule (`explorer.hpp` `try_revisit`)

With the pose UNCERTAIN (not LOST), instead of the next frontier, go to the nearest place already swept (0.5 to 2.5 m away, a clear straight way),
sweep there; when the pose is no longer UNCERTAIN, go on to the frontiers. At most `revisit_tries` (2 with `--pose-fix on`, 0 otherwise) trips per
UNCERTAIN episode, then the run goes on exactly as before (an UNCERTAIN pose still does not end a run; LOST still does). Tested on the explorer's C++
plant (`revisit_test`): a trip happens and arrives, a corrected pose ends the episode and the room is still explored without touching a wall, a never-
corrected pose stops after two trips, and off means no trips.

## 4. Before / after (twin; the sim is real-time on a shared host: differences below the spread are noise)

Camera only, eight seeds, scale 1000:

| | UNCERTAIN / LOST runs | pos err end / worst m (mean) | sd end m | coverage % | path m | fixes applied (runs) | wrong fixes |
|---|---|---|---|---|---|---|---|
| before (`base1000`) | 0 / 0 | 0.22 / 0.32 | 0.30 | 40.8 | 4.7 | | |
| fixes, with the existing direction edges too (`fixon2`) | 0 / 0 | 0.35 / 0.51 | 0.32 | 44.1 | 5.2 | 1 (of 8) | 0 |
| fixes only (`fixon3`, the shipped mode) | 0 / 0 | 0.40 / 0.54 | 0.31 | 43.9 | 5.9 | 2 (of 8) | 0 |

Error per metre driven: 0.047 before, 0.067 (fixon2), 0.068 (fixon3). In 6 of the 8 `fixon3` runs no fix passed and `C` stayed the identity (no
edge at all), so those runs differ from the baseline only by timing and the longer paths of a changed run: **no gain and no harm can be claimed**; the
error of a real-time twin run is too noisy for 8 seeds. The two runs with a fix (seeds 5, 6): errors 0.26 and 0.22 m at the end, sd 0.20 and 0.24 m.
Seed 7's 71.7 deg worst heading is a gyro excursion with no edge in the graph (not the corrector's).

With the sonar (three seeds): before 0.42 / 0.53 m, path 11.3 m, coverage 90 %; fixes on (`sfix3`) 0.33 / 0.71 m, path 11.6, coverage 92 %; no fix passed in
any of the three.

What this does NOT show: any run where UNCERTAIN or LOST was reached, so the explorer's rule never fired in a twin run and the "a corrected pose ends
the episode" path is shown only on the plant and the filter's unit tests.

## 5. Decision: on in the real service?

**No.** Compiled default `--pose-fix off`; `pi/rover.conf` and the unit do not change (the unit does not even pass `--corrections`, as before). Reasons:
the twin cannot reach the states the fix is for; the real data have no revisit over 0.16 m; 3 passing fixes in 16 runs is not evidence of a rate;
and a wrong fix is far worse than none. What changes on the real rover regardless of the flag, and is checked first: stations and keyframes now exist
without a range sensor (CPU, `/map` size, the ORB work every station: see section 6).

## 6. Cost on the Pi

Nothing is added per frame beyond one relaxed-acquire atomic load in `run_odometry` (`FixSlot::pending`). A fix is O(9x3) arithmetic, a few
microseconds on a Cortex-A72, a few times a run. A match costs what `docs/2026-12-06-station-matching.md` says (x86-64: 55 to 80 ms a full pair match,
up to 6 candidates, about 0.5 s a station with 100 stations; a Cortex-A72 is 3 to 6 times: about 1.5 to 3 s) and the graph solve 14 ms an iteration at 400
stations (about 0.4 s on x86-64); the station worker's longest was 246 ms in the twin run (about 0.7 to 1.5 s on the Pi). All on `rs-map`, off the
15 fps path. The ORB (2.7 ms mean on this machine, 10 to 27 ms on the Pi per keyframe at 500 features) now runs for a camera-only run's stations
(about 3 keyframes a station, about 35 stations in 420 s): the one real addition to the Pi's load.

## 7. Tests

`test_odometry` (covariance falls by what a row supports; a stale fix lowers it less; a gated-out fix changes nothing, bit for bit; a heading row does not
drag a gyro heading and is used when the gyro is away; a LOST pose's flag clears; no allocation), `test_match_real` (the three real stations through
a `Corrector`: a right pair passes the gate with a 4 cm innovation; the same with the odometry 0.9 m off and a stated 0.1 m sd is refused; against a
lost pose's sd the picture finds it, innovation 0.94 m), `test_station` (no range sensor, `lost_ok`), `test_explorer` (`revisit_test`). Not tested:
a refused WRONG real match (the real data have none that passes the picture rules; the twin's wrong ones are in the traces, not in the repo) and the
corrector with a mocked wrong match.

## 8. What is not established, and what to check first on the real rover

* Whether any real revisit at a distance matches, and how often a look-alike matches wrongly: no data.
* Whether the real filter reaches UNCERTAIN as often as its sd says, and whether a fix then clears it.
* **First on the rover** (powered off today, nothing done): a camera-only Explore of the lab with `--corrections --pose-fix shadow
  --corrections-trace`: that stations now form (`stations > 0`, `keyframes > 0`), the Pi's load and the status's `station_work_ms_max`, and the
  trace (`tools/corr_eval.py` needs a truth; on the rover use the board: `tools/board_truth.py`). `tools/run_report.py --corrections FILE` lists the
  passes and the refusals with their reasons. Only after shadow shows passes with true headings and baselines under 0.2 m: `--pose-fix on`.
* What would make the picture alone enough: a second camera cue (a wide-angle or a second mount), the fiducials the owner declined, or the time-of-flight
  fallback he keeps (a VL53L8CX 8x8 depth grid on the pan head, which would also give the redraw its arcs and the sweep a range).
