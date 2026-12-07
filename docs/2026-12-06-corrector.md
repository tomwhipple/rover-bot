# The station corrector: the graph part (2026-12-06, #45, third slice, first half)

What is built: `pi/slam/corrector.hpp`, the logic that turns stations into corrections, tested with a stand-in matcher. What is NOT built, in order of
the plan: the live wiring (Keeper -> Corrector on the station worker, `map_pose` against a continuous `odom_pose` in the pose message and its correction
flag), the grid redrawn from the stations' stored sweeps, the camera floor layer's treatment on a redraw, `map/stations` match edges and the `full` map after
a redraw, the explorer's re-plan across a correction, the graph in saved revisions, the twin evidence (item 4) and starting on a saved map (item 5).

## What it does

`Corrector::add_station(rec, odom_pose, leg_cov)`: the station's features (`StationRec`), its pose in the continuous odometry frame, the odometry leg's covariance.
- the node's first guess is the previous station's graph pose composed with the odometry leg; an odometry edge joins them (its covariance floored at 2 cm and
  0.3 degrees: a leg covariance made from two filter covariances can come out non-positive);
- candidates: older stations whose graph pose is within `near_m` plus three sd of the new one, by the cheap screen over their strongest features, the best
  `max_candidates`;
- each candidate goes through `match_pair` with the graph's own relative pose as the prior (odometry's idea picks the solution in the near-planar case, the sonar
  scan is bounded around it); an accepted pair becomes a match edge whose heading and direction sd are multiplied by `sigma_inflate` (1.5: what the synthetic rooms of
  `test_match_geometry` measured, the claimed sd is optimistic by that much) and whose direction is dropped when the pair is heading-only, rotation-only (weak parallax)
  or the graph puts the stations under 10 cm apart;
- one robust solve (`pose_graph.hpp`: Cauchy kernel, wrong edges switched off in rounds); if it fails the poses are restored;
- the correction `C`, `map_pose = C o odom_pose`, from the newest station's graph pose and odometry pose; the report lists the stations that moved over 3 cm or 1 degree
  (the ones whose sweeps the grid has to redraw) and whether C changed (the pose message's flag).

## Test (`test_corrector`, a tour of ten stations, the matcher a stand-in with true poses and 1 degree of noise, odometry 3 % long with 2 degrees of turn bias a leg)

| | end error | mean station error |
|---|---|---|
| without corrections | 0.43 m | 0.25 m |
| two loop-closing matches | 0.02 m | 0.06 m (3 stations moved when the loop closed) |
| plus one confident wrong match (80 degrees off) | 0.04 m | 0.07 m (the wrong edge rejected) |

This is the synthetic graph only, with true poses behind the matcher. It says the graph logic and the correction arithmetic are right (`C o odom` is the last station's
map pose to 1e-9); it says nothing yet about the real matcher on the twin or on the real rover, which is item 4's evidence and has not been run.
