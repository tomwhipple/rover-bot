# Station matching and the pose graph (2026-12-06, #45, second slice)

What is built: a tested library that says whether two stations show the same place and what that fixes, a sonar veto, a robust
solver for the station graph, and a replay tool that runs the matcher on recordings. What is NOT built: wiring into `roverslam`
(the corrector, the redraw, the bus messages, starting on a saved map, joining maps) and the twin evidence for corrections.

## What a keyframe match constrains

Setup: the camera is on a pan head, level (tilt is a placeholder, see below), the pan known for each keyframe, motion planar.
A pixel is turned into a ray in the station's body frame (x ahead, y left, z up) and rotated by the keyframe's pan. For two
stations with heading change `delta` and the camera's move `t = lambda (cos alpha, sin alpha, 0)` in the first station's frame,
a matched pair of rays `a`, `b` obeys the epipolar constraint `a . (t x R b) = 0`, which is `sin(alpha) g0 + cos(alpha) g1 = 0`
with `g0`, `g1` functions of the two rays and `delta` only. So:

- two matches fix `(delta, alpha)` (a one-dimensional root find in `delta`); RANSAC picks the pair, a Gauss-Newton fit with a
  Cauchy weight on the Sampson distance refines it, and the 2 x 2 information matrix gives the sd of `delta` and `alpha`;
- the length `lambda` is not observable from one pair; it comes from the odometry edges and, round a loop, from the directions;
- the camera sits 8 cm ahead of the axle, so the stations' own displacement is `t - (R(delta) - I) h`, `h = (0.08, 0)`;
- pairs with no parallax (the same place, a few cm apart) give the heading only (`rotation_only`);
- a near-planar scene (one wall) has two solutions with equal fit. If their headings agree within 6 degrees and their
  directions within 29 degrees it is one flat valley (the middle, spread added to the sd). If only the headings agree the pair is
  used for heading only (`heading_only`). Otherwise it is refused, unless the odometry prior selects exactly one solution.
- measured on synthetic planar rooms (60 points on four walls, 5 pans a station, pixel noise, 30 % wrong matches): heading error
  worst 4.0 degrees, direction within 3 sd in 72 of 75 claims. The sd is optimistic by about 1.5 (mean z^2 0.3 with no wrong
  matches, about 2 with 30 %): the graph must inflate it.

Refusals: fewer than 12 inliers; inliers spanning under 14 degrees of the image; heading sd over 3 degrees; a second motion that
explains at least half as many OTHER matches (repeated structure); the two-solution case without a prior; a sonar veto.

## The sonar veto

Each reading is a cone (use +-24 degrees) with "nothing nearer than r". The wall point is somewhere on the arc, not on the axis (a
flat wall 30 degrees off the axis puts the axis point 15 % of r in front of it), so a reading is judged by five points on its arc,
placed into the other station's frame: SUPPORTED if one lies on the other's arc within 15 cm, VIOLATED if none does and at least
two are free by more than 20 cm in a majority of the other's covering cones. The violation fraction, over both directions,
at the best length scanned along the claimed direction, above 0.25 with at least 8 judged points vetoes; fewer judged points is
inconclusive. On a synthetic asymmetric room: the true placement 0.11, placements 0.6 m off mostly 0.2 to 0.5 (6 of 8 vetoed);
the veto is weak against small shifts and cannot tell a symmetric room's two halves apart (a 180-degree sweep image fits).

## The graph

`pose_graph.hpp`: nodes (x, y, heading), odometry edges (relative pose, information matrix) and match edges (a heading residual
and, when claimed, a direction residual computed with the camera offset), Levenberg-Marquardt with an envelope Cholesky written
in the header (no Eigen, no new dependency), a Cauchy kernel on match edges, and up to three rounds in which edges whose weight
ends under 0.3 are switched off. Tests: a 24-station loop with a heading bias and a 4 % scale error (error 0.19 m to 0.10 m,
the scale error is not fixable from directions); one wrong match among four does not change the error and is rejected; a lone
wrong match is rejected and the map equals the one without it. 400 stations: about 15 ms an iteration on mira (dense storage,
the envelope is not yet exploited in the assembly), 30 iterations 460 ms.

## Cost (mira, x86-64 with POPCNT; the Pi is not measured, expect 3 to 6 times)

- Hamming distance: 1.84 ns each; one keyframe pair 359 x 500 features 0.33 ms (OpenCV BFMatcher 0.72 ms, 4.0 ns). The NEON
  path (`vcntq_u8`) is written and compiled only on the Pi.
- screening (25 keyframe pairs of the strongest 100 features): 0.57 ms a station pair, 57 ms for 100 stations.
- one full pair match (pooled matches, RANSAC, planar and repeated-structure checks, sonar scan): 55 to 80 ms. 100 stations,
  6 candidates: about 0.5 s. All at stations on `rs-map`; nothing runs on the frame path.

## Real data (floor-02, floor-03, floor-06-wander50: 6 stations, one room, no truth)

`build/roverslam/slam-match --conf pi/rover.conf --all --bench --pictures DIR <recordings>`; pictures in
`~/rover-data/maps/2026-12-06/matching/`.

| pair | inliers | heading B-A | direction | sonar | verdict |
|---|---|---|---|---|---|
| floor-02#0 / floor-03#0 | 304 | -4.1 deg | -22 deg | 8 of 69 violated | accepted |
| floor-06#1 / floor-06#2 (same recording) | 110 | -47 deg (odometry -52) | -35 deg | accepted |  |
| floor-03#0 / floor-03#1 (same recording) | 45 | +117 (odometry +141) | | vetoed | refused |
| floor-03#1 / floor-06#0 | 67 | -32 | -151 | vetoed | refused |
| all other cross pairs | 0 to 61 | | | | refused (too few inliers, or two motions fit) |

Looking at the pictures: the accepted pairs do land on the same objects (lamp, cables, the extinguisher, wire rack, the box on
the floor). But the pictures show the weakness. In `best-2` the inlier lines (green) are all low objects (floor box, rack base)
while the extinguisher and rack top, correct matches to the eye, are marked outliers; the same in `doubtful-1` (floor-03#1 and
floor-06#0 show the same drawer unit, bag and box, but only the floor box is an inlier). So one rigid motion does not explain
the near floor and the upper scene together: the camera's tilt (0.0 degrees, "UNCALIBRATED" in the conf) is the suspect; results
flip with tilt between -6 and +6 degrees. The matcher is right about which places look alike and wrong or unsure about how they
are related, until the camera is calibrated. A match between recordings that stood 1.45 m apart (floor-02/floor-03 gives
lambda 1.45) looks implausible for near-identical views: treat its direction as doubtful. No pair across recordings can be called
reliably geometric today.

## What did not work / is not done

- Not wired into `roverslam`: no corrector, no redraw, no `map/stations` match edges, no start on a saved map.
- No twin evidence for 4(a) to (e): the twin runs and the repeated-poster world were not done.
- The sonar veto is weak (see above), and its thresholds were set on a synthetic room, not on twin truth poses.
- The pair matching spends most of its time in RANSAC (55 to 80 ms), untuned.

## What needs the real Pi

The NEON Hamming path (the Pi's test run covers it), the cost on a Cortex-A72, and a tilt calibration of the real camera, which
decides whether any real match is trustworthy.
