# The camera's pitch, measured from the recordings that exist (2026-12-10, part of #39)

**The camera looks up 5.1 degrees at pan 0, give or take 0.6 (one sigma), roll 2.1 +-0.3 (right side down).** The shipped 4.7 stands: it is 0.4
degree under this value, well inside the doubt. The methods agree: seven estimates (below) run from 4.3 to 5.9 degrees up and no two differ by
more than their own errors. All of this is measurements on existing recordings; no code and no setting was changed. `tools/camera_tilt.py` redoes every
number here, one command each (the last section).

Convention in this record: pitch is **UP positive**. The setting `slam_cam_tilt_decideg` is pitch DOWN in tenths of a degree, so 5.1 up is `-51`.
(The brief's `pitch = atan((cy - v_foe) / f)` is pitch down: a camera that looks up sees the horizontal direction of travel *below* the principal
point, `v_foe > cy`, so up is `atan((v_foe - cy) / f)`.)

## Where the 4.7 came from, and whether it stands

`docs/2026-12-06-board-ground-truth.md` (the five carpet recordings `floor-02` to `-06` of 2026-12-06): the vanishing point of the scene's vertical lines,
pooled per pan bin (0.15 degree fit rms; the recordings agree at 4.0 to 5.1 up), the board's and tag's boxes excluded; the floor tag's plane gave the
same vertical to 0.5 to 0.6 degree. `docs/2026-12-07-pan-mount.md` then fitted the head's geometry to 19 of those bins (rms 0.41 degree) and gets
4.70 up at pan 0 (axis 2.0 up, camera against the head 2.7 up). The record put its own uncertainty at 0.4 to 0.5 degree, because the body's rest
pitch changes by 0.5 to 1.1 degrees from recording to recording.

What that derivation rests on: the principal point at the picture's centre (never calibrated, see "Calibration"), and lines of the scene taken as vertical:
the furniture's edges among them, which the owner says are not references. I could not re-derive it with only walls, doors and cabinets (method 3c below:
the wall seams of the tape-drive scene do not constrain the pitch). It is a pitch against gravity, taken with the head at rest in five sessions of one day.
It stands because five other routes, three of them driving and none of them using a vertical line, land within 0.2 to 1.2 degrees of it.

## Calibration, and the error every method shares

`intrinsics-provisional.json` (focal 631.85 px, k1 -0.01125) fixes the principal point at the picture's centre (324, 243) for the whole of 648 x 486:
the sweep's 23 views differ only by the pan, so they cannot place it (`calib.py` with the point free: cy 244.9, cx 322.0, focal 624.6, rms 0.162 against 0.163: no
evidence either way). So there is no calibrated principal point to carry; I assumed the centre and carry 5 px for cy. **Every method below is a row
measured from that point**, so a 5 px error moves all of them together by 0.45 degree (cy 248 reads 0.45 less up, cy 238 reads 0.45 more up; checked on the
wall-line method below: 4.70 and 3.82 against 4.27). It is the one error the agreement of the methods does not shrink. The IMU is the only thing here that does not depend on
it, and it measures the body.

## The estimates

All up positive, at pan 0, height 0.165 m unless said. "n" is what the number stands on.

| # | method | data | estimate | spread | n | main systematic risk |
|---|---|---|---|---|---|---|
| 1a | focus of expansion, straight cruising | 11 exploring runs 2026-12-09 and 12-10 | **4.90** | 0.36 between runs, 0.11 on the mean; 0.4 from analysis choices | 11 runs, 50 to 120 frame pairs each, 12 000 features | the gyro's alignment with the camera; the lens rocking with the body |
| 1b | same | `tape-leg5, 6, 7` (12-07) | **5.95** | 5.89, 5.65, 6.31 | 3 legs, 15 to 47 pairs | 2 s drives: few pairs, one start jolt in leg 5 |
| 2 | the home triangle's outline against 0.30 m sides | frames of `20261210-001645, -002726, -003452` | **5.7** (h 0.165) | 0.7 over frames; 6.4 at h 0.155, 5.4 at 0.175; 5.2 to 5.8 for sides 0.29 to 0.31 | 41 frames, about 6 independent views | the pitch-height trade, the tape's size |
| 3a | wall-floor line at known distances | 11 stops of the tape drives (12-07) | **4.3** at rest (5.2 to 5.5 mapped to cruising) | 0.58 between stops; 0.38 once the body's tilt is removed | 11 stops, 10 to 12 frames each | the wall's distance (1" readings), the baseboard |
| 3b | the floor tag's plane | `floor-02` (12-06), pan within 3 degrees | **5.39** | 0.08 between frames (one standing view) | 240 frames of one view | a small tag's PnP normal; the mat's flatness |
| 3c | vanishing point of the wall's panel seams | 8 stops of the tape drives | not usable | 4.8 | 8 stops, 4 to 6 seams each | seams cover too narrow a part of the picture |
| 4b | forward distance of the taped legs, no scale factor | `tape-leg2, 3, 5, 6, 7` | **4.8** (front end alone reaches 1.00 of the tape) | per leg 3.3 to 7.5; the pooled 0.8 | 5 legs, 2 299 mm of tape | the tape's reading (35 mm a leg), the height |
| (4a) | the IMU's body tilt | 17 recordings | not a camera measurement; see below | | | |

### 1. Focus of expansion (`camera_tilt.py foe`)

When the body drives straight over a flat floor the image motion of every static point radiates from the direction of travel; its row against the principal
point is the camera's pitch against that direction. Features (Shi-Tomasi, pyramidal Lucas-Kanade with a forward-backward check at 0.4 px) are tracked
between frames 6 apart (0.4 s, about 6 cm at cruise), the gyro's rotation between each point's two exposures is taken out first (the rolling shutter the front end fitted:
row exposed at stamp -14 ms + 16 ms x row / 486; the gyro's axes as `front_end.hpp` reads them: x right, y ahead, z up), and one focus per
recording is found by a grid search for the point the flow lines point away from (error in units of 1.5 px / |flow|, truncated at three sigma, flows
pointing towards it count as outliers; features with under 4 px of flow after derotation are dropped). The gyro's time offset against the camera is
searched per recording (-30 to +30 ms): the cost has a clear minimum between -12 and 0 ms for every run (the front end's own model is right to
about 10 ms), and **without the gyro the fit is useless** (the same recordings give -4 to +10 degrees), which is why the head's rocking must be removed.

Selection of pairs: every frame of both in a driven stretch of `odom.csv`, mean odometry speed at least 0.10 m/s, the gyro's yaw rate within 6 deg/s (12 for the
tape legs, whose heading hold wobbles), head pan within 2 degrees (the camera's pitch changes by about 0.2 degree per 10 degrees of pan, by the pan-mount fit).

| run | pairs | pitch up | bootstrap sd | rocking sd / peak to peak (deg) |
|---|---|---|---|---|
| 20261209-204602 | 40 | 4.79 | 0.22 | 0.28 / 1.3 |
| 20261209-204920 | 88 | 5.36 | 0.15 | 0.26 / 1.4 |
| 20261209-205533 | 60 | 5.19 | 0.20 | 0.48 / 2.2 |
| 20261209-205925 | 68 | 5.22 | 0.15 | 0.26 / 1.3 |
| 20261209-233118 | 104 | 4.27 | 0.13 | 0.26 / 1.6 |
| 20261209-234020 | 120 | 4.64 | 0.14 | 0.26 / 1.7 |
| 20261210-001129 | 62 | 5.02 | 0.12 | 0.26 / 1.4 |
| 20261210-001645 | 120 | 4.81 | 0.16 | 0.31 / 2.0 |
| 20261210-002726 | 93 | 5.37 | 0.18 | 0.24 / 1.5 |
| 20261210-003452 | 120 | 4.55 | 0.09 | 0.30 / 1.7 |
| 20261210-004214 | 120 | 4.70 | 0.19 | 0.30 / 2.4 |
| **mean of 11** | | **4.90** | sd 0.36 between runs | |
| tape-leg5 / 6 / 7 | 15 / 47 / 23 | 5.89 / 5.65 / 6.31 | 0.79 / 0.24 / 0.33 | 4.9 (a start jolt) / 0.64 / 0.44 |

The bootstrap (over pairs) is the within-run noise; it understates the error, as pairs of one drive share their rocking. The spread between runs is the honest
number. Analysis choices move a run by 0.3 to 0.5 degree (frame gap 4 or 9 instead of 6; minimum flow 2 or 8 px instead of 4: on `20261210-001129`
4.80, 5.18, 4.61, 4.46 against 5.02; on `20261209-233118` 4.49, 4.29, 4.98, 5.42 against 4.27).

**The rocking** (the gyro's pitch about its own 1 s moving average, over the steady pairs): sd 0.24 to 0.48 degree, peak to peak 1.3 to 2.4 degrees in the
exploring runs; the largest single frame step is 4 to 8 px at the 95th percentile there (the "8 px a frame" seen before), 12 to 17 px on the tape drives (0.64 sd, 3.5 peak to
peak on the 4 s leg). The tilt of 5 degrees is a mean about which the head moves by about +-1 degree. The mean of a rocking quantity is what the floor fit sees,
and the focus of expansion averages it as the flow does, not as a standstill would.

The tape drives (12-07) read 1.0 degree higher than the exploring runs (12-09, 12-10): 5.95 against 4.90. Three short legs, but the difference is bigger than their spread. Either the
camera or the head moved between the sessions or the rover's stance differed (the IMU below says the body cruised 2 degrees lower on 12-07). I cannot tell which.

### 2. The home triangle (`camera_tilt.py triangle`)

The detector (`make slam-home-marker`, `home_marker.hpp`) picks the frames: found, the centre line read too, fitted scale within 10 % of the tape measure, confidence 0.6
or more, pan within 20 degrees, range 0.65 to 1.3 m, and then my own test that the whole figure is in the picture (a triangle cut by its edge does not fix the pitch). Its
yellow pixels are found again here by their own rule (min(R, G) - B above the carpet's by 45) and fitted by an outline model, the tape's centre lines (3 sides one
half tape width inside the 0.30 m outer edge, and the median), projected through the pinhole with k1 for a camera of height `h`, pitch `theta` and roll 2.0
(held), with the triangle's place and turn free per frame (a grid and Nelder-Mead on the squared distance, model to mask and mask to model, capped at 10 px). The cost of the 41
frames (mean over frames, one number per `theta`, `h`) at five heights:

| h (m) | 0.145 | 0.155 | 0.165 | 0.175 | 0.185 |
|---|---|---|---|---|---|
| pitch up at the minimum (deg) | 6.9 | 6.4 | **5.7** | 5.4 | 5.6 |
| cost there | 37.0 | 24.5 | **21.7** | 23.4 | 29.0 |

With the height fixed at 0.165 the pitch is 5.7 (per-frame median 5.69, sd 0.74, the three runs 5.96, 5.58, 6.46). With both free the data prefer
0.165 to 0.175 (cost 21.7 against 23.4, 24.5 at 0.155), so they do not argue with the ruler, but the valley is shallow: **0.05 degree per mm of height**, a centimetre of
height is half a degree of pitch, and the two cannot be separated by these frames. The outline's size also matters: sides 0.29 and 0.31 m give per-frame medians
5.18 and 5.84 against 5.69 at 0.30. Of the 41 frames only about six are different views (the rover waits where it sees the triangle; 31 are in one run, and `20261210-001129` has no usable frame: the
detector found it in 6 and none held the figure whole). This is the weakest of the numbers in sample size and the most exposed to the tape and the pitch-height trade.

### 3. Far structure

**3a. The wall-floor line at known distances (`camera_tilt.py wall`).** The owner read the tape at the lens before and after each leg and the wall stands at 116" (`truth.md`
of 2026-12-07). The baseboard's lower edge meets the carpet at a sharp row (found per column by the largest dark-to-bright step, a line fitted by RANSAC across 150 to 550 px;
sd 0.02 to 0.2 px between the frames of a stop), and a floor point at horizontal distance D straight ahead lands at `y = tan(theta + atan(h / D))`: pitch is the row's angle minus
atan(h / D). The distances are 1.1 to 2.8 m, taken 1.5 cm short for the baseboard's thickness. Per stop (pitch up, h 0.165):

| stop | D (m) | row | pitch up | IMU y tilt (deg) |
|---|---|---|---|---|
| leg1 before | 2.84 | 324.8 | 4.04 | +0.2 |
| leg2 before | 2.73 | 335.1 | 4.82 | +1.1 |
| leg2 after | 2.36 | 341.5 | 4.84 | +1.2 |
| leg3 before | 2.36 | 342.5 | 4.93 | +1.3 |
| leg3 after | 2.01 | 340.6 | 4.04 | +0.6 |
| leg5 before | 2.67 | 333.1 | 4.56 | +0.8 |
| leg5 after | 2.24 | 335.9 | 4.11 | +0.6 |
| leg6 before | 2.24 | 336.3 | 4.15 | +0.6 |
| leg6 after | 1.44 | 352.7 | 3.23 | +0.1 |
| leg7 before | 1.44 | 353.5 | 3.29 | +0.2 |
| leg7 after | 1.09 | 396.1 | 4.92 | +2.4 |

Mean 4.27, mean weighted by D squared 4.37, sd 0.58. With the height free and the distances as read: h = 0.149 m and 4.73 up, residual 0.56 degree: a hint
that the lens is nearer 0.15 (the floor tag says 0.147 over its mat) but the stops' spread is larger than the fit gains. Height +-1 cm moves the mean by +-0.30; cy +-5 px by -+0.44.

The stops' pitch is not one number: it follows the body's. The accelerometer's y axis (ahead) at the same stops, as a tilt (the sign taken by agreement: with the other the slope
would be -0.75, which no body does), explains it: **camera = 3.65 + 0.75 x IMU y tilt, residual 0.38 degree** (against 0.61 without it); at a fixed slope of 1 the camera is 3.44 above the IMU (sd 0.40). The
stops sit 0 to 2.4 degrees nose up. While cruising (below) the IMU reads 1.8 to 2.5 on these legs, so the same relation gives 5.2 to 5.5 at cruise, against the focus of
expansion's 5.65 to 6.3 on the same legs. **At rest the camera looks up less than it does driving**: 4.3 and 5.4.

The line's tilt gives the roll for free: the baseboard rises to the right by -1.3 to -3.7 degrees (median -2.1: a camera rolled right side down sees a horizontal line rise to the right), which is
the roll of +2.1 with the rover's heading against the wall unknown; the accelerometer's x (right) reads a body leaning right by 2.0 to 2.3 degrees at every stop.

**3b. The floor tag (`camera_tilt.py tag`).** Tag 3 lies flat on a mat on the floor, so its plane is the floor. In `floor-02` (the rover standing, 240 frames within 3 degrees of pan 0, IPPE
with the 80 mm tag, the solution whose normal is within 15 degrees of vertical): pitch up **5.39**, roll **+2.18**, per-frame sd 0.08 and 0.10. The frames are one view, so this is a
single measurement of tight noise; its systematic (a small tag's normal from perspective alone, the mat's flatness) I put at 0.7. The lens is 0.147 m over the mat's top.
The 2026-12-06 record put the same vertical 0.5 to 0.6 degree from the lines' (4.7); here it is 0.7.

**3c. Vertical lines (`camera_tilt.py verticals`).** The owner's rule: walls, doors, cabinets, not furniture, not the board (it leans on a tapered waste basket). The tape-drive scene's
only true verticals are the panel seams of a white wall, faint; found by a shear-and-sum of the horizontal gradient (0.1 degree steps), 4 to 6 consistent seams a stop. Their vanishing point
gives the pitch with a spread of **4.8 degrees** over 8 stops (roll sd 1.6): they cover a strip of the picture about 340 px wide, over which one degree of pitch changes the lines' angle by
0.5 degree, and the line angles are good to 0.1. No weight. The 4.7 came from many more lines and all the pans; I could not redo that under the owner's rule. The
board's own lean was not used and is not reported: it is not a reference (the basket's taper is unknown), and it is not in a frame with a true vertical that I used.

### 4. What else the data offers

**4a. The IMU** (`camera_tilt.py imu`; accelerometer, y ahead, positive nose up as the camera follows it, x right, positive right side down). It measures the body, not the camera:

| | at rest before the run | cruising (driven, over 0.1 m/s) | at rest after |
|---|---|---|---|
| tape drives, 12-07 (6 recordings) | +0.2 to +1.4 | +1.8 to +2.5 (accelerometer sd 3 to 5 with the rocking) | 0.0 to +2.5 |
| exploring runs, 12-09 and 12-10 (11) | +0.2 to +5.9, median 3.2 | **+4.0 to +4.5** in ten of eleven | +1.9 to +5.9 |

(Rest values are in steps of 0.22 degree, the accelerometer's.) So: the body's rest pitch swings by 6 degrees from stop to stop (two wheels and a caster: where the caster
ended up), and while cruising the body sits within a quarter of a degree of 4.3 on the exploring runs (2.1 on the tape drives). Cruise minus the rest before is +0.4, sd 1.3, so a
standstill reading says little about the driving attitude. **The camera minus the IMU is not constant between the sessions**: 5.95 - 2.1 = 3.8 on 12-07 and 4.90 - 4.3 = 0.6 on 12-10, and the
accelerometer's lateral reading (-1.0 to -2.2) moved too. Something between them (the IMU, the head, the load) changed; the IMU cannot carry the camera's pitch from one session to
another, so it is not used for the number. The camera's roll agrees with the body's lateral lean (2.2), within a few tenths.

**4b. The forward distance without a scale factor** (`camera_tilt.py scale`: `slam-replay` over the five tape legs with `slam_floor_scale_permille = 1000`, the pan mount's
camera pitch moved, the height 0.165). Ratios are the estimate over the tape (368, 356, 432, 800, 343 mm); "front end" is the mean floor-fit forward motion of the passing driven frames
(12 inliers, quality 0.3, as the filter takes them) times the driven frames; "filter end" is where `odom.csv` ends:

| pitch up | filter end, legs 2 3 5 6 7 | all | front end alone, legs 2 3 5 6 7 | all | passing frames |
|---|---|---|---|---|---|
| 0 | .92 .83 .64 .61 .68 | .71 | .60 .39 .47 .64 .57 | .55 | 27 31 29 59 28 |
| 3.0 | .90 .88 .69 .81 .91 | .83 | .74 .78 .60 .87 .92 | .79 | 24 24 25 51 29 |
| 4.0 | .95 .88 .79 .89 .97 | .89 | .75 .84 .64 1.01 1.17 | .90 | 23 22 25 53 28 |
| **4.7** | .91 .91 .78 .94 1.02 | **.91** | .76 1.02 .72 1.04 1.36 | **.98** | 22 17 25 46 27 |
| 5.5 | .95 .93 .82 .97 1.10 | .95 | .92 1.10 .83 1.20 1.55 | 1.12 | 22 19 24 45 26 |
| 6.5 | .97 .96 .86 .99 1.16 | .98 | .97 .93 .91 1.38 1.61 | 1.19 | 20 12 22 34 21 |
| 7.5 | 1.02 .97 .99 1.00 1.22 | 1.03 | 1.23 1.49 1.15 1.59 1.77 | 1.46 | 21 13 21 29 17 |

**The front end alone reads the tape at 1.00 at 4.8 degrees up, with no factor**: the five legs together cross 1 between 4.7 (0.98) and 5.5 (1.12); the legs one by one cross at
7, 4.6, 7.5, 3.9 and 3.3 (the short ones are noisy: each tape reading is good to 35 mm, 5 to 10 %, and the passing frames are 17 to 25 of 31). At the measured 5.1 the front end reads 1.05
and the filter's end 0.93. The tape's 2 299 mm total is good to about 2.7 %, a height error of 1 cm moves the ratio 6 %, and each of those is 0.4 to 0.5 degree. This is the strongest
check: the level camera's ratio 0.55 to 0.71 (which needed a scale of 2.1) is not a scale error, it is 5 degrees; and it is why the front end at the right pitch needs no factor.
The shipped `slam_floor_scale_permille = 1150` is then a factor on a front end that reads 0.98 to 1.05: 1.13 to 1.21 long, which is the "about 22 % long" the odometry shows on carpet. The 1.15 was fitted to the filter's end (0.87 to 0.91: the filter bridges failed frames with its motor model, which reads low),
not to the geometry. (The level model at 4.7 or more starves the fit entirely: 0 to 4 passing frames, as `docs/2026-12-07-measured-camera.md` found.) I did not change the factor.

## The combined value and whether the methods agree

Seven numbers (up, with a one-sigma of its own that includes its analysis choices, not the shared cy): 1a 4.9 (0.4), 1b 5.95 (0.5), 2 5.7 (0.7), 3a 5.2 mapped to cruising (0.5), 3b 5.4 (0.7), 4b 4.8 (0.8), and the record's
4.7 (0.5). Inverse-variance mean **5.20**, standard error 0.20, chi-square 4.7 for 6 degrees of freedom: they agree. To it I add, in quadrature, the principal point's 0.45
(common to all), and 0.3 for the sessions differing (12-07 and 12-10 differ by 1.0 in the one method present in both), which gives **5.1 +- 0.6 degrees up, at pan 0, as a mean about which the head rocks by +-1** (the exploring runs alone, the sessions the recent records
come from: 4.9). The two groups by day: 12-06/12-07 (tag, tape legs, wall, scale, the record) 4.7 to 5.95; 12-10 (focus 4.9, triangle 5.7). The methods that depend on the height (2, 3a, 4b) move 0.3 to 0.5 per centimetre of lens height, so the
ruler's +-1 cm is inside the 0.6.

Roll (a free by-product): tag +2.18, the baseboard's tilt +2.1 (median of 11), the body's lateral lean +2.2, the earlier record +2.1 to +2.2: **+2.1 +-0.3, right side down**.

## What follows

**`slam_cam_tilt_decideg` should be -51** (pitch down, tenths of a degree, negative is up; the uncertainty +-6). Do not read it as a recommendation to move the setting alone: with the default
`slam_cam_mount = pan` the key is not read by the front end (below).

Who takes the tilt from the setting and who does not (`pi/slam/slam_config.hpp` builds the camera):

* `slam_cam_mount = level` (the twin's profile, or set by hand): `camera_model.hpp` uses `slam_cam_tilt_decideg` and `slam_cam_height_mm`; the floor fit, floor follower, camera range layer, floor layer and
  home marker all take the `CameraModel` they are given, so all follow it. This is the only mode in which the key matters.
* `slam_cam_mount = pan` (the default in `pi/rover_conf.hpp`; the real rover's): **`slam_cam_tilt_decideg` is not read**. `slam_config.hpp` overwrites `camera.tilt_deg` with the mount's attitude at pan 0 (`camera_attitude`, 4.7
  up with the shipped keys) and the camera is `slam_mount_axis_pitch_decideg` (-20) plus `slam_mount_pitch_decideg` (-27), with `slam_mount_height_mm` for the height. To make the pan-mount camera 5.1 up at pan 0 the key to move is
  `slam_mount_pitch_decideg` from -27 to -31 (the split between the axis and the camera is the weakly known part, `docs/2026-12-07-pan-mount.md`). The floor fit, the follower (`FloorGeometry::set` takes the model), the camera range layer, the floor layer, `slam-replay`'s
  camera, the home marker (`HomeMarker` takes the model and the pan) all follow the mount.
* Followers through the legacy field `camera.tilt_deg` (set to the mount's pan-0 attitude when mounted): the station matcher (`main.cpp` 1102, `mp.cam.tilt_rad`, though `station_match.hpp` says the mounted matcher does not use it) and the station publisher
  (`main.cpp` 1273, `cam.mount_pitch_rad`), which puts it on the bus; **the labeller's `robo/labeller/placement.py` reads that field** (`Keyframe.camera.mount_pitch_rad`), so it follows whatever roverslam publishes, with its own `TILT_SIGMA_RAD` = 1 degree.
* Not following: `floor_range_study.hpp` (the "level" comparison model, `tilt_deg = 0` fixed, on purpose); `slam_match_real.cpp` (`tilt_rad = 0`, a test tool) and `slam_match.cpp` (`--tilt-deg`); the ToF geometry (`tof_geometry.hpp`:
  its own `pitch_deg`, default 0.0, "level when the head is", not wired to any setting, with `pitch_sigma_deg` 1.0: at 5 degrees up the lowest row's floor is off by 25 % of its range); `floor_layer`'s `tilt_sigma_deg` = 1.0 and the labeller's 1 degree are uncertainties, not values;
  `home_marker.hpp`'s place sigma has half a degree of tilt hard-coded (0.055 m per square metre); `floor_replay.hpp`'s `tilt_deg` is its own parameter for the level case; `camera_model.hpp`'s default `tilt_deg = 0`. The simulated rover's camera is level by construction and ignores the key.
  The setting is validated to +-60 degrees.

**The floor's nearest visible point** (bottom row, centre column, undistorted; horizontal distance from the lens): 0.429 m level, 0.563 at 4.7 up, **0.574 at 5.0, 0.58 at 5.1**, 0.615 at 6.0 (h 0.165); +-1 cm of height moves it +-0.034 m
(0.537 to 0.610 at 5.1 and 0.155 to 0.175). `docs/2026-12-09-home-marker.md` says 0.62 m at the bottom row for 4.7 degrees: I get 0.563 for that and 0.615 for 6 degrees; I could not reproduce 0.62 from the pinhole and k1, so one of the two is wrong or counts the lens's offset from the axle.

**The one-minute check at the next floor session.** Stand the rover square to a wall, pan 0, lens 1 to 2 m from it; mark the wall at the lens's own height (a strip of tape at the height of the front of the
lens, measured to 3 mm at the lens's distance with a level or a string). That mark is at the horizon, so it lands on full-size row `cy + f tan(pitch)` whatever the distance, a pitch of
0: row 243 (121.5 in the half-size picture), 3: 276, 4.7: 295 (147.5), **5.1: 299.9**, 6: 309. A centimetre of error in the mark's height is 6.3 px at 1 m, 3.2 at 2 m. Read the row of the
tape in a frame at rest, with the IMU on: the camera follows the body's tilt (0.75 degree per degree), so note the accelerometer's y tilt with it, and repeat three times with the rover moved and set down, because
the stance at rest varies by up to 6 degrees; the pitch to compare with this record is the camera's while driving (about 1 to 2 degrees more nose up than at a standstill on 12-07). `camera_tilt.py physical` prints the
table, and the rows of the wall-floor line at 1, 2 and 3 m.

## What I could not establish

* The camera's pitch with the principal point known: it is the centre by assumption (0.45 degree for 5 px, common to every number).
* The 4.7's own derivation under the owner's rule (walls, doors, cabinets only): the wall seams alone do not give a pitch. A door frame or a cabinet in a frame at pan 0 might; I did not look through the other recordings for one, and the tape-drive stops (all of them facing the same wall) have none.
* Why the camera reads 1.0 degree higher on 12-07 than on 12-09 and 12-10 (tape legs against exploring runs), and why the IMU offset moved 3 degrees between the sessions.
* The camera's pitch against the floor on a different part of the lab: every number is at one carpet and its slope is not known.
* The triangle's independence (about six views) and the tape's true size; the pitch-height trade (0.05 degree per mm) is not resolved by any recording here.
* The baseboard-offset (1.5 cm assumed) and the heading of the rover to the wall in the wall method: roll and yaw are not separated there.
* The sign of the accelerometer's y axis is not known from the hardware; it is taken from the camera's own rise and fall with it.

## Reproducing (read only on `~/rover-data`; outputs under `build/tilt/`)

    PY=/home/claw/code/robo-control/.venv/bin/python
    $PY tools/camera_tilt.py foe 20261209-204602 ... 20261210-004214 --gap 6          # 1a   (about 10 minutes for the eleven, one process)
    $PY tools/camera_tilt.py foe tape-leg5 tape-leg6 tape-leg7 --gap 6 --wmax 12 --vmin 0.08       # 1b
    $PY tools/camera_tilt.py triangle 20261210-001645 20261210-002726 20261210-003452 --every 4 --free-height   # 2  (needs slam-home-marker)
    $PY tools/camera_tilt.py wall                  # 3a
    $PY tools/camera_tilt.py tag floor-02 floor-03 --every 3     # 3b
    $PY tools/camera_tilt.py verticals             # 3c
    $PY tools/camera_tilt.py imu tape-leg1 ... 20261210-004214   # 4a
    $PY tools/camera_tilt.py scale                 # 4b  (needs slam-replay)
    $PY tools/camera_tilt.py physical

`tools/camera_tilt.py` imports `tools/board_truth.py` (the recording reader) and needs numpy and OpenCV from robo-control's venv, nothing else.
