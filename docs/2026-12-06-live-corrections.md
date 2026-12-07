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
- A probable cause found on the way, NOT fixed: roverslam is given the real rover's camera (focal 632 px at 648 wide) while the twin renders 640 x 480
  at fovy 60 degrees (`sim/rover.xml`), 416 px at 640 wide: the matcher's geometry is 50 % off for the twin's pictures. With `slam_cam_focal_px = 421` the
  passing matches get plausible (0 to 1: 2.1 degrees against about 0; 2 to 3: 99 to 102 degrees against 90), but the twin's floor-fit odometry scale
  then breaks (legs 0.5 m for 0.83 m): the floor fit and the twin's profile were fitted with 632. So the twin's camera model is inconsistent with the
  renderer in one of the two, and that needs its own look (the same applies to the pivot-error residual in the rest-lock record). I did not tune
  to make a number appear.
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
