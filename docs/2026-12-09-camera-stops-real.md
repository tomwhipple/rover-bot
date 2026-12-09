# The camera stops on the real rover, 2026-12-09 (rover-bot#123, part 5)

Four camera-only Explores on the real rover, through the service (`recordings/20261209-204602`, `-204920`, `-205533`, `-205925`): 50 legs,
13 reached the goal, 31 ended on a camera stop, and the last run ended "blocked (no leg could be driven)".

## What was found

1. **Most of the stops are not on open carpet.** The first run is open carpet; the other three are in the cluttered corner (a box, bags, a tripod,
   a chair, cables, a wall). About 21 of the 31 stops are a real object at 0.55 to 0.9 m, and the camera was right. About 7 are frames with
   no usable floor model ("model does not describe the floor") or a foot on the picture's bottom row (the blind strip). About 3 are a false
   foot on plain carpet.
2. **22 of the 31 stops come within 1.1 s of a leg's start, with 0.00 to 0.12 m travelled.** The planner aims a leg at a frontier whose end
   the camera has already seen inside the stop distance (0.72 m), so the leg starts, stops, backs off, settles, sweeps and posts: about 12 s each,
   roughly a third of the run's time, for no information the rover did not have.
3. **The false foot on carpet is the follower's colour drift limit.** The real carpet's blue share of the colour rises by 25 to 31 (of 256)
   between the cells under the rover and the cells a metre ahead; `drift_c` was 24, so the floor ended at 0.7 to 0.85 m in open carpet.
4. **The gyro's pitch is not the cause.** It is taken out of the front end's floor FIT only; the boundary uses the pan-mounted model with no
   dynamic pitch. In the stops the pitch rate is within +-1 degree (5 cm at 0.7 m) in most, 2 to 3 degrees (10 to 15 cm) in two of the real-object stops.
   Not changed here; applying it to the boundary is open.

## Every stop

`docs/img/camera-stops-real-stops.txt` has the 31 stops: time, leg, seconds into the leg, speed, stop distance, frames in a row, nearest foot
(range, bearing, band, row, whether it is the picture's bottom row), the frame's status, the gyro pitch rate (deg/s) and the head pitch (deg).
`tools/camera_stops.py REC WORK --save-frames DIR` makes them, with the last two frames of every stop as PNG with the boundary and the nearest
foot drawn (copied under each recording's `report/`: `stopNN_j_<rec>.png`). The replay is a proxy for the service: it stops 25 of the service's 31, 18 in common.

| class | stops | what is there | what the change does |
|---|---|---|---|
| real, inside the stop distance | about 21 | box, bags, tripod, chair, cables, wall at 0.55 to 0.9 m | nothing: they must stop. Leg-start ones no longer cost a back-off and a sweep |
| model failure / blind-strip foot | about 7 | no floor model (blur, a pale wall filling the picture) or a foot on the bottom row | not fixed; listed under what remains |
| false foot on plain carpet | about 3 | carpet brightening with distance | `drift_c` 40 removes it (run 1: 2 replayed stops become 1) |
| pitch-rock, blur-made, shadow-texture, rover's own parts, cable or tape | none found as the sole cause | blur frames only reset the count (they never make a stop) | - |

## What changed

* `floor_follower.hpp`: `drift_c` 24 to 40. On the taped approach to the bin the frames within 15 % of the tape for 0.7 to 1.0 m go from 68 of 114 to
  114 of 114; the box and the bin still stop (the clip that ends 0.93 m short of the bin, `tape-leg7`, used to be stopped on its last frames by the
  carpet's false foot at 0.77 m and is no longer: pinned in `test_camera_range`; legs 3 and 6 still stop on the tape measure, as before); the range study's dangerous-miss table is the same (the study tools are unchanged: `make range-study`).
  Trust 1.0 m, the blind strip, the stop distance by speed and the 0.30 m unvouched limit are untouched.
* `explorer.hpp`, camera range only, `fast_start_stops` (default on with `--range-sensor none`, `--explore-fast-start 0` to turn off): a camera stop made
  under 0.12 m into a leg, within 0.3 m and 60 s of the last station, does not back off and does not sweep: a quick station (settle, post, plan).
  The stop is still marked as a no-go and still counts as an aborted leg.
* `second_looks` (default 1, `--explore-second-looks N`): when six legs in a row could not be driven and the cause was the camera, the first verdict is a
  second look: the camera's no-go marks are forgotten (the sonar's and the stuck marks are kept), the frontiers are planned again from a full station, and
  only the second round ends the run "no leg could be driven". Not a persistence check: static false feet persist anyway, so what the second look buys is
  a fresh sweep with the follower's model re-learned, and the backstops (STUCK, the hit rule, the IMU rest witness, run limits) are what stop a rover that drives
  into something.
* Evidence: the trace (`explore-trace.csv`) gains columns at the end: `cam_foot_cm, cam_bearing, cam_vouch, cam_stop_cm, cam_n, stop_n, stop_by,
  stop_range_cm, stop_bearing, stop_need_cm, stop_along_m, stop_frame_ms`. The log line per stop reads "explore: camera stop: nearest floor end 61 cm at
  bearing -4 deg, stop distance 72 cm, 2 frames in a row (frame T s), 0.11 m into the leg at 0.08 m/s". `tools/run_report.py` prints that sentence for a
  camera stop and saves the rover's own frame to `report/frames/camera-stopNN.jpg` (from `frames.idx` and `frames.bin`); older traces report as before.

## Replay of the four recordings (`tools/camera_stops_run.sh`)

| recording | service stops | replayed rule, `drift_c` 24 | with `drift_c` 40 |
|---|---|---|---|
| 204602 | 4 | 2 | 1 |
| 204920 | 9 | 6 | 6 |
| 205533 | 8 | 9 | 9 |
| 205925 | 10 | 8 | 8 |

Most stops stay: they are real objects. The change that matters is in what a stop costs (no back-off and no sweep at a leg's start) and in the verdict.

## Tests

`test_explorer_camera`: `start_stop_test` (a pole 0.68 m ahead: three stops come at 18 s with fast start against 31 s without, two taken as start stops, no contact,
the stop logged with what the camera saw, `stop_by` "camera"), `second_look_test` (a pen: "no leg could be driven" at 16 s without the second look, at 31 s after one second look).
`test_run_report.py`: a camera-stop trace gives the sentence and saves the frame. The sonar paths are unchanged: the existing explorer tests pass as they were.

## Twin

The eight camera-only seeds, 420 s, `lab_norange`, two at a time (`tools/explore_rate_table.py before after`):

| | before (main) | after |
|---|---|---|
| coverage, mean (per seed 40.7 to 49.5 / 32.1 to 57.6) | 45.3 % | 44.2 % |
| path | 7.10 m | 6.10 m |
| legs | 27 | 34 |
| contacts | 0 | 0 |
| nearest approach (the smallest over the seeds) | 4.2 cm | 5.6 cm |
| false free, mean | 13.6 % | 12.6 % |

Coverage is the same within the twin's noise (about 5 points a seed); there are more and shorter legs, no contact, and the nearest approach is not
nearer. The twin's carpet is not the real one (no colour gradient, a clear room), so it shows that nothing got worse, not that the real stops fall: that is
for the first real run.

## What is not established

* The service's own effect of the quick station on the real rover: the replay cannot show it. First real run: expect the leg-start stops to cost seconds, not 12 s.
* The model failures (about 7 stops) and the bottom-row foot: a pale wall filling the picture or blur leaves the follower with no floor model.
* The gyro pitch on the boundary (up to 15 cm at 0.7 m in two stops).
* Whether the second look is enough, or the rover should stand and sweep once more before giving up: one run on the real rover will say.
