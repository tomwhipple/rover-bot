# Live corrections in roverslam, and what the twin says about them (2026-12-06, #45)

Status: wired and tested as code; OFF by default (`--corrections` turns it on). The twin evidence does not support turning it on: on the twin's
rendered stations the real matcher finds almost no true matches, and the false ones are refused by the graph. Corrections change nothing there.

## What is wired (`--corrections`, all of it on rs-map at a station; nothing on the camera's per-frame path)

At each new station (`station_keeper.hpp`, `live_correction.hpp`): candidates near the graph's idea of the place, the screen, the real pair matcher on the
stored ORB descriptors, the sonar sweep veto, the repeated-structure refusal (two passing matches that put the new station in different places refuse
each other), the pose graph (Cauchy, rejection rounds), then one atomic application:

- the stations' map poses, and `C` (map = C o odometry); `C` is published through a seqlock (`shared_frame.hpp`) to the pose publisher, whose
  `map_pose` is `C o odom_pose` and whose flags carry `MAP_CORRECTED` for 3 s after a change (the schema has no field for it; a robot may add codes);
- the occupancy grid redrawn from the stations' stored sweeps through a fresh mapper (`Mapper::adopt_redraw`, tiles zeroed in one revision, none removed
  because the publisher's mirror never removes a tile) and a `full` map set after a redraw;
- match edges (`kind "match"`) on `map/stations`, odometry edges as measured;
- the explorer's frame, and a re-plan of its leg (`Explorer::on_frame_change`);
- the graph in the saved revisions (`odom`, `correction`, `match` manifest lines; an older reader ignores them), restored on `--continue-map`.

What a redraw loses: the camera floor layer keeps no per-station traces, so a redraw clears it (the sonar layer is rebuilt from the stations' sweeps; the
legs' sonar readings between stations are not kept either). The map after a redraw is the sonar of the stations' sweeps only, plus what is drawn after.

## What the twin showed (tour_a, tour_a_lived, with the twin's gyro, 5 stations each, 2 to 6 runs)

The runs are real time and vary, so the numbers are ranges. Errors are against the twin's truth at each station (`sim/slam_corr_score.py`).

- Odometry alone at the stations: mean 0.07 to 0.25 m and 5 to 13 degrees; the last station 0.17 to 1.0 m and 5 to 33 degrees (the heading of the
  last two stations is the weak part; the gyro-less runs are worse, see docs/2026-12-06-rest-lock.md).
- With corrections: the same, to the digit, in every run but one: at most one match edge was ever kept by the graph and none changed `C`.
- Why: the pair matcher on the twin's pictures. Per candidate pair of a run: most are refused ("two motions explain the same matches (a near-planar
  scene)", "too few inliers", "heading change too uncertain", "two different motions fit (repeated structure)"); the few that pass are WRONG against truth:
  0 to 1 (truth: same heading) matched at -38 and -44 degrees, 0 to 2 (truth about 88 degrees) at 63 degrees, 2 to 3 (truth about 90) at 96 to 113 degrees, with
  stated sd of 1 to 2 degrees. The graph rejects them (Cauchy), so a wrong match does no harm here, and no right one arrives.
- NOT the focal length (an earlier version of this record said it was; that was wrong). `sim/rover.xml` says fovy 60 and 640 x 480, but the worlds
  override both: the mast camera of `doorway` and `doorway_lived` has fovy 42.06 and the offscreen buffer is 648 x 486, so the twin's focal length is
  632.05 px at 648 wide, pitch 0, height 0.280 m (configured 267 mm for the odometry). roverslam's matcher takes 632 at 648 and scales to each keyframe's
  own width: the same intrinsics as the renderer's. (A run with `slam_cam_focal_px = 421` broke the odometry scale, as it should.)
- A cause that does matter, found with `slam-match` on the same recording (the offline tool gives the same pair results as the live wiring, so it is not the wiring):
  the twin's head follows its pan command with a lag of about 0.2 s (`--pan-kp` default), while roverslam is told `slam_pan_lag_ms = 0`, so a keyframe's pan
  is the command and not what the picture shows. Driving with `--pan-kp 5` (as `sim/tests/test_labeller_bus.py` does; `sim/slam_drive.py --twin-arg=--pan-kp --twin-arg=5`):
  1 to 2 now 92.6 degrees against about 88 true, 2 to 3 100.6 against about 91, but 0 to 1 still -42 (true 0, refused as repeated structure) and 0 to 4
  ACCEPTED at +13 degrees with sd 2.7 against -91 true (sonar violations 6 of 34). So the lag explains part, and the matcher still accepts a confident wrong
  match on this world; no tuning was done to make a number appear. Still to find: the rest of the heading bias (9 degrees on 2 to 3) and why 0 to 4 passes.
- The sonar veto was exercised: "vetoed by the sonar sweeps" refused one real-looking pair on the first station pair of one run (truth: the match
  was wrong by 40 degrees, so the veto was right). Its thresholds are NOT yet set from twin truth (item 2d), and the real pair
  floor-02#0 / floor-03#0 (the board's truth: 9 cm and -6.4 degrees; the sonar comparison chose 1.45 m) is not yet a recorded regression.

## Changes made because of what the twin showed

- A sonar-derived length goes into the graph only where the graph's own relative pose says the stations are at least `min_baseline_m` apart; a pair whose
  baseline is small stays heading-only (the real floor-02/03 case).
- The corrector's odometry edges carry what a leg really costs on top of the filter's covariance (3 % of path, 0.05 rad a leg, 10 % of the turn): the
  filter's own sd at a station was 0.2 to 4 degrees while the true heading error was 6 to 25.
- `sim/slam_drive.py --slam-arg=...` passes arguments to roverslam; `build/slam-score-map` scores a saved map's tiles against the twin's world.

## Not done (see the report)

Twin figures (a), (b), (d), (e), the two-poster world (c), the opt-in long-run target, and starting on a saved map (item 3). A run on a loop that closes needs
matches that are right on the twin first; the camera model above is where to start.
