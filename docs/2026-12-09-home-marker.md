# Home marker: finding the yellow triangle in the camera picture (rover-bot#149, step 1)

Part of #149 ("find home and return there"). This is the detector only: `pi/slam/home_marker.hpp`. The go-home command (step 2) is not here.
Nothing in the explorer, planner, floor follower, mapper or `main.cpp` was changed. A front-end hook is described at the end, not made.

## What home is

Yellow tape on the lab's beige carpet. Centre line north-south, point to the south. The rover is set on it facing the point; a new map has the
triangle at its origin, map +x along the centre line toward the point, +y east.

- **Size:** the owner's tape measurement of 2026-12-09: sides about 12 inches (0.30 m), so about 0.26 m from the base to the point. The setting is
  `HomeMarkerParams::side_m` (outer edge, default 0.30). From the pictures the best-fit scale is 0.96 to 1.04 of nominal per recording (mean fits
  0.30 m +-0.02), which agrees with the tape measurement. My first by-eye estimate of 0.25 m was rough and wrong.
- **It is an outline, not a filled triangle:** about 2 cm wide yellow tape along the three sides, plus a centre line from the point corner to the
  middle of the opposite side. The detector models exactly that (`tape_w_m` 0.02).

## What it looks like to this camera

Half-size picture 324x243, f = 316 px, lens 0.165 m high, looking up 4.7 degrees. The floor starts 0.62 m ahead of the lens at the bottom row.

- The triangle is a thin, strongly foreshortened yellow sliver in the bottom rows. At 0.9 m a side across the view is about 100 px wide (full-size
  picture) and the whole figure is 20 to 40 px tall; at 1.2 m it is a 3 to 4 px band. One metre on the floor near 1 m is about 0.02 m a pixel
  radially, 0.044 m at 1.5 m.
- Tape colour in this camera's white balance is yellow-green (e.g. RGB 207, 212, 50). Against the same frame's carpet: delta-cu -63 to -170
  (median -95), delta-cv +10 to +28, luma 0.9 to 1.04 of the carpet's. It is as bright as the carpet, so only chroma finds it. The tests are all
  relative to the carpet's median of the bottom 40 rows of the same frame (the floor follower's cu, cv, y), which is what makes them robust to the
  auto white balance and exposure.
- Pictures: `img/home-marker-near-0p93m.jpg` (0.93 m, found: red outline fitted, yellow cross the centre, magenta ring the point corner),
  `img/home-marker-far-1p2m.jpg` (1.2 m), `img/home-marker-false-hazard-tape.jpg` (a false alarm, below). Frames are doubled to 648x486.

Yellow things that are not home: the cushion on the chair (above the floor, cv +30 to +75), tape on a cardboard box (cv about +40, dark), the
hazard tape on a box's lower front, tan wooden strips and the drawer wood (delta-cu only -62 to -85, darker), a yellow sheet near a desk, and
motion-blurred legs and the dog.

## The rule

All numbers are `HomeMarkerParams` defaults.

1. Floor rows only, those where the floor is nearer than 1.3 m (`max_range_m`; beyond it a 2 px sliver gave many false alarms at 1.5 to 2 m).
2. Per frame carpet reference: median cu, cv, y over the bottom 40 rows. Tape pixel: delta-cu <= -60, delta-cv in [+5, +34], luma at least 60 and
   at least 85 % of the carpet's (`y_rel_pct`), i.e. not dark.
3. Link pixels within 2 px, keep the three largest components of 30 to 6000 px. A component must hold at least 12 "core" pixels (and 8 %) at
   delta-cu <= -95, which drops the tan wood.
4. Project the component's pixels through the camera and mount model and the pan onto the floor, thin to 1.5 cm cells (at most 260; more is a
   blob, "not an outline").
5. Fit the outline-plus-medians triangle (centre place, turn, scale 0.70 to 1.25 of 0.30 m): coarse search then pattern search. Accept only if
   outline coverage >= 55 %, at least 0.25 m of outline matched, at least 2 sides seen, 70 % of points within tolerance (1.5 to 5 cm, growing with the
   pixel's floor size), confidence >= 0.30.
6. Point: the interior points along the three centre lines (more than 1.5 tolerances from the outline); the best line needs 5 points and twice the
   second. Otherwise `point_known` is false (the detector says it cannot tell). `point_sigma` 0.2 rad.
7. Place sigma: `hypot(0.01 + 0.02 r, 0.055 r^2, 0.04 r)` metres (fit, half a degree of uncalibrated tilt, 4 % scale), r = range from the pivot.

No allocation per frame. Cost on this x86 machine: about 0.2 to 1 ms a frame averaged over a recording, 9 to 10 ms on a frame with a candidate
(max 24 ms). The Pi 4 will be several times slower; the colour pass over the bottom rows is the part that runs on every frame.

## Synthetic frames (`make slam-cv-test`, `test_home_marker`)

288 scenes: a 0.30 m outline triangle with centre line rendered through the camera model, noisy carpet, ranges 0.8 / 0.95 / 1.1 / 1.25 m,
bearings -15, 0, +15 deg, pans 0, +30, -30, four rotations, two white balances (bright cool and warm dim). Found in all scenes to 1.1 m
and in at least 3 in 4 at 1.25 m (277 of 288 overall). Place error: mean 2 mm; worst 3, 4, 5 mm at 0.8, 0.95, 1.1 m and 51 mm at 1.25 m (tolerances
3 cm to 1 m, 6 cm beyond). Point direction read in 147 scenes (all of 0.8 and 0.95 m, few at 1.1, none at 1.25 m), worst error 3.5 deg (limit 8). The
sigma held the true error in every found scene. These scenes have none of the real camera's calibration error, so they say the geometry is
right, not that the real place is that good.

Negatives, all not found: bare carpet, a filled yellow square, a single line, a cushion colour above the floor, the triangle at 1.9 m, 14 cm and
60 cm triangles, a nearly black frame.

**Known limit:** a filled yellow triangle of the same size is accepted (the fit finds its edge; its inside is not told from the centre line
at this resolution). The lab has none. I tried an interior-fill test and could not make it separate from near outlines, so I left it out.

## Real clips

`pi/slam/testdata/real-home-marker-*` (30 frames each, 430 to 660 KB, with the matching `odom.csv` rows; `slam-cut` now copies them).
Positive: `near` (run 3, 0.9 m, 12 of 30 found, point read in 11), `far` (run 2, 1.0 to 1.3 m, 30 of 30 found), `run4` (0.8 m, 21 of 30). Found in
the same place in the map frame frame after frame (sd 1 to 2 cm in `near` and `run4`) with the point within 15 deg of the pose's south.
Negative, nothing found: `none-box` (box tape and board, yellow in 30 of 30 frames), `none-wood` (tan board, tape-coloured pixels but no yellow),
`none-cushion` (cushion in 27 of 30 frames).
These clips cannot give the true error (the pose's drift hides it); the synthetic frames do that.

## The four recordings

Found counts (whole recording; frames 6000 or so each, run 1 has 2996):

| run | frames | found | with the point read | false alarms seen |
|---|---|---|---|---|
| 001129 | 2996 | 6 | 2 | 2 (blurred legs and the dog) |
| 001645 | 6393 | 346 | 292 | none seen |
| 002726 | 6386 | 470 | 447 | none seen |
| 003452 | 6389 | 180 | 68 | 6 (hazard tape on a box, frames 1282 to 1291, and 5574) |

"Seen" is by the consistency of the place in the map frame (a real find repeats within a few cm for seconds) plus the overlay JPEGs I looked
at, not an exhaustive look at every frame. On the frames where a drift-corrected prediction puts the centre in view (199, 445 and 203 frames in
runs 2, 3, 4) it fired on about 76 %, 70 % and 74 %. Run 1 never had the origin in view except for one cluster early (frames 1019 to 1023).

**The detector was tuned on these same four runs** (range cut, brightness and core rules), so these counts are not independent validation.

### Drift at home

Where the pose put the origin versus where the triangle really is, as the triangle's place in the pose's map frame (the pose says 0, 0):

| run | triangle in the map frame (x, y), metres | pose's origin error |
|---|---|---|
| 001129 | one cluster at (-0.13, -0.01) | 0.13 m |
| 001645 | x -0.35 to -0.69, y 0 to +0.12 | 0.35 to 0.7 m, growing |
| 002726 | x -0.68 to -0.97, y +0.23 to +0.75 | 0.7 to 1.2 m |
| 003452 | x -0.93 to -0.99, y +0.77 to +1.23 | 1.2 to 1.6 m |

So the pose estimate has drifted 0.4 to 1.6 m by the time the rover is back near home, and the drift grows from run to run (the runs continue
one map). The detected-minus-predicted tables are `slam-home-marker --table`; the in-run spread is large mostly because of the rover's own pose
drift during the run, not detector noise (the same place repeats to 1 to 2 cm over seconds in the clips).

### Point direction

It can be read. Compared with the pose's south, in run 3 the heading error was mean +0.4 deg, sd 1.6 (n 203); in run 2 mean -0.6, sd 7.9 (n 292).
Of 808 reads, 807 were within 20 deg (one 117 deg outlier). It is lost beyond about 1.1 m, where the centre line is under 3 px thick.
Reading the point gives a heading fix to a few degrees, from 0.6 to about 1.1 m.

## Verdict

- **Visible:** yes, from about 0.6 m (the floor's start) to 1.3 m. Place to about 3 cm to 1 m in the synthetic frames, with the real error
  bounded by sigma (about 0.03 to 0.12 m over 0.6 to 1.3 m).
- **Not a one-frame fix:** about three frames in four fire when it is in view and there are rare false alarms (the hazard tape was five
  consecutive frames), so use a track: several finds within a few cm over a second or so (a find is stable to 1 to 2 cm, a false alarm moves).
- **Parking on it** means driving toward the pose's origin until the triangle appears, then steering by the detection. The triangle is under the
  rover when it is at home, so it is lost inside 0.6 m: the last 0.6 m must be driven blind from the last find (dead reckoning, a few cm).
  That is workable, but it is the camera's weakest point. What would improve it: a bigger outline or a filled triangle (a bigger target
  is seen sooner, at 1.5 to 2 m), a vertical marker on the wall behind home (the camera sees walls at all ranges and heights), or the camera
  tilted down a few degrees (the floor view would start closer than 0.62 m).

## Front-end hook (not made)

`HomeMarkerDetector::detect(rgb, w, h, cam, pan_rad, &result)` takes the half-size RGB frame the front end already decodes for the floor
follower. A go-home run should call it on every frame (or every second frame) while the rover is within about 2 m of the pose's origin, with the pan
from the State at t minus the pan lag, and feed found finds (place, sigma) into a short track. `home_marker_replay.hpp` has the same chain for
recordings.

## Tools

`make slam-home-marker REC=<name> ARGS="--table out.csv --overlay dir"` (the tool `slam-home-marker`, `--frame N`, `--every N`, `--from S`,
`--to S`, `--side M`). The table has time, the origin's predicted place in the rover frame, the detected place, the difference, point direction and
error, fit, timing. `slam-cut` now also copies the odom.csv rows of a cut.
