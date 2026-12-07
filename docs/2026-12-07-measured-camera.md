# The measured camera in the front end and the floor follower (2026-12-07, rover-bot#39 and #42)

The camera of the real rover looks UP 4.7 degrees at pan 0 and rolls 2.1, and both change with the pan because the pan axis is tilted
(docs/2026-12-06-board-ground-truth.md; the geometry and its fit: docs/2026-12-07-pan-mount.md). This record is what was done with that in
`roverslam`: the camera's attitude is now a function of the pan in the front end's floor fit, the far field's turn and the floor follower
(opt-in: `slam_cam_mount = pan`), why the floor fit rejected frames with the measured tilt, what the numbers say with the correct camera,
and what is still open. Every number is on the five recordings of 2026-12-06 (`~/rover-data/recordings/floor-02` ... `-06`, one carpet,
one session, read-only); the scripts and the pictures are in `~/rover-data/maps/2026-12-07/floor-tilt/` (not committed; `scratch/` holds the
scripts, `table-final.txt` the table below).

**The short version.** The camera model is now right and the floor fit with it is as good as the level model's on the truth we have, not
better. So the real profile's defaults are **unchanged** (`slam_cam_mount = level`); the mounted camera is there to be switched on by
whoever has the rover and a session to settle the points under "What a session with the rover must settle". The floor follower's feet
and distances do improve against the sonar; its 1 m cap stays.

## Why the floor fit rejected frames with the measured tilt

Measured on the driven frames of `floor-05-straight` (242 of its 1052), tilt -4.7 degrees and the camera model otherwise as before
(`gates.py`). The fit has four gates in a row: points in the floor band, the tracker's forward-backward check, the RANSAC's minimum of 8
pairs, and the filter's own (12 inliers, quality 0.3):

| | floor points in the band a frame | pairs given to the fit | frames with fewer than 8 pairs | RANSAC found nothing (8 or more pairs) | fit valid, past the filter's gate |
|---|---|---|---|---|---|
| level model (tilt 0, as shipped) | 38 | 30 | 0 | 3 | 239, 200 |
| measured tilt, same band (44 rows under the horizon) | 8.6 | 6.3 | **156** | 0 | 86, 4 |
| measured tilt, 30 rows under the horizon | 23 | 17 | 4 | 5 | 233, 168 |

**It is the first gate: the band has too few corners in it.** The band is "from 44 rows below the horizon row to 10 above the bottom"
and the horizon row is where the camera's tilt puts it: with the camera looking up, the horizon is at row 147 of 243, not 121, so the band
is 42 rows tall instead of 68, and what it lost is the top 26 rows (the floor from 1.2 m to about 3 m). The carpet is smooth and bright:
the rows that are left hold 6 corners a frame where the old band's held 30. The RANSAC and the filter's gates were fine once they were given
pairs (the same fit, 233 of 242 valid, with a band 14 rows taller). Taking the corner threshold down on the 42-row band gives the pairs back
too (min-eigenvalue 5 to 0.3: 231 of 242 valid). It is not the height, the roll, the pan compensation or the range limit (4 m): none of them
move the count.

**What the rejection was telling the truth about** is the image region taken as floor. `bands-floor-05-frame100.jpg` draws the old band and
the new ones over a floor-05 frame, with the floor's distance marks of the mounted camera (green, 0.6 to 3 m) and of the level model (orange):
the level model's band (rows 330 to 466 of 486) reaches up to the faces of the box and the bin standing 1 m away and to the floor beyond
them, and the level model calls those rows 0.5 to 1.2 m when the floor in them is 0.6 to 3 m (the "1.4 to 1.7 times" of the earlier
note). A point on a vertical face at height z is read, as if it lay on the floor, at h / (h - z) times its true distance and moves
that much more between frames: 1.2 to 1.5 times for the lower half of that box. The level model's 1046 valid frames were a fit to points that
were largely objects, at a distance that happened to be about right in this room. With the correct tilt the band must be kept at the floor
(44 rows under the horizon is the floor from 0.6 to 1.2 m) and the corners that are left taken from the smooth carpet; moving the band up to
get the points back (30 rows: 233 of 242 valid) brings the objects' faces back, and the fit's distances then run 3 times the sonar's.

## What changed in the code

* `camera_model.hpp`: `CameraConfig::mounted` and `mount` (a `PanMount`). `CameraModel::pose_at(pan)` is the camera at a pan in the HEAD'S
  frame about the lens (the body frame turned by gain x pan, the lens subtracted): a world-fixed point moves in it as in the level model's
  camera frame, so the floor fit, the odometry's cam_motion and the rest keep their meaning. Per-pixel `pixel_to_floor(pose, ...)`,
  `floor_to_pixel(pose, ...)`, `turn_from_shift(pose, ...)` (the change of a far point's azimuth in that frame: exact for any pitch and roll),
  `metres_per_pixel(pose, ...)`. The level model's functions are not touched.
* `slam_lib.hpp`: `FrameIn::pan_valid / pan_rad`, filled in `Core::on_frame` from `bus_.pan_at(t - pan_lag)` with the States that had arrived
  (the tracker runs before the State after the frame: the last one is held for 150 ms at most). Only the attitude's weak dependence on the pan is
  taken from it: a pan error of 1 degree moves the attitude by 0.035 degree (the head's own turn comes from the finished result, with the State
  after). The replay's input order differs from the live one for this (a frame arrives about 43 ms after its exposure time), so a live run and its
  replay can differ on the few frames with no State after the pan's time, by that 0.035 degree per degree. Replays are byte-identical to each other.
  The odometry gets the pan times the mount's gain (the camera turns 1.016 degrees per degree of State's pan).
* `front_end.hpp`: the tracker keeps the pose of this frame and the frame before (a swap), floor pairs and the far turn through them. The floor
  band for the mounted camera: `floor_gap_mounted_px` 44 (the same rows under the horizon as the level model, which is the floor from 0.6 to 1.2 m
  where the level model's band was 0.5 to 1.2 m in its own wrong metres) and `floor_corner_min_eig_mounted` 0.3 for the floor band's corners.
* `slam_config.hpp`, `rover_conf.hpp`, `pi/rover.conf`: `slam_cam_mount` (`level`, the default, or `pan`) and `slam_mount_axis_pitch_decideg`,
  `_axis_roll_`, `_pitch_`, `_roll_` (-20, -2, -27, 23), `slam_mount_gain_permille` 1016, `slam_mount_lens_ahead_mm` 50, `slam_mount_height_mm` 165.
  With `pan`, the legacy `slam_cam_tilt/roll` are set from the attitude at pan 0 for whoever still reads them (the bus's `CameraModel`, the
  station matcher). With `level` and with the twin profile nothing changes: the twin tests pass unchanged.
* `odometry.hpp` is unchanged. The head's compensation constants for the mounted camera are set in `core_config_from` (below).
* `floor_follower.hpp`, `floor_layer.hpp`: `FloorGeometry::set_pan` (the cell rows' distances at the pan; the rows themselves stay) and `band_near`
  (a foot's distance in its own column: a rolled camera sees the floor farther on one side), the camera pointed along heading + gain x pan.
  `floor_draw.hpp`: `floor.log` gets the nearest and the median foot distance.
* Tests: `test_geometry` (a level mount is the level model to 1e-9 at every pan; the real mount against an independent construction of the head's
  frame, the round trip of floor points, and the far turn of a body yaw to 1e-9 for any pitch, roll and pan), `test_floor_follower` (the geometry),
  `test_odometry_real` (the settings, and the four real clips again with the mount, same bounds), and every existing test unchanged.

**Cost per frame.** A pose is 0.07 us (five sines and cosines and three small products, once a frame). The floor pairs, 60 pairs (two pixels each):
1.8 us against 0.27 us for the level model; the far turns, 60 points: 0.68 us either way (`bench.cpp`, mira, -O2). So the geometry adds
1.6 us a frame, no allocation, no trigonometry per pixel (the far turn's one `atan2` per point is the level model's `atan`). The front end as a
whole on `floor-03` (2102 frames, `slam-replay --time`, three runs each): level 0.74 to 0.78 ms, mounted 0.82 to 0.86 ms; the 0.07 ms is the
additional floor corners the lower threshold lets in (more points to track), not the geometry (`fits` is 0.01 ms in both). The odometry step is
1.9 us as before. `test_front_end_alloc` holds.

## The head's compensation constants (re-measured, not stacked)

The level model needed three empirical constants for the head's turning (`pan_turn_gain` 0.87, forward -0.15 m and sideways +0.13 m per radian of the
head's turn), because the fit saw the head's rotation through a wrong camera. Measured the same way, on frames with the wheels off and the head
sweeping more than 3 degrees a frame (`sweep_resp.py`), per radian of State's pan change:

| | level model: turn, forward, sideways | mounted: turn, forward, sideways | far field (gain 1.016 expected) level, mounted |
|---|---|---|---|
| floor-02 (n 262, 216) | 0.878, -0.187, +0.148 | 1.001, +0.072, +0.003 | 1.012, 1.024 |
| floor-03 (n 568, 542) | 0.822, -0.129, +0.142 | 0.973, +0.074, +0.026 | 0.985, 1.008 |
| floor-06 (n 555, 535) | 0.821, -0.121, +0.145 | 0.972, +0.074, +0.026 | 0.921, 0.965 |

The turn is now 1.0 within 3 % of the camera's measured gain (1.016) on all three, where the level model's was 0.82 to 0.88; the three
recordings agree with each other (0.972 to 1.001; 0.82 to 0.88 before). The sideways response, which is the lens's offset from the pan axis, is
0 to 0.03 m: the fit says the lens is nearly on the axis, but it moves by +-0.045 m per half degree of mount pitch (the table of `grid_resp.sh`),
so the 50 mm in the settings stays a guess. What the geometry does not take out is +0.07 m forward per radian, the same on all three. It is applied
as the filter's lever (`pan_lever_fwd_m` 0.07), with turn gain 0.985 (1.001 / 1.016) and sideways 0, tuned on floor-02 and checked on 03 and 06 (0.958, 0.074,
0.026). What it is is not known: a lens to the right of the axis by 7 cm would do it; `PanMount` has no sideways offset.

With the lever on, `floor-06`'s end position got worse (see the table); with it off (0, 0.0, 0) the same stretch gets a different answer by up to 0.1 m,
so the stretch is more sensitive to this one constant than to the height or the tilt. The constants are the measured ones; the stretch is one
stretch.

## The table

Configurations: `level` = the shipped defaults (tilt 0, height 165 mm, band 44 rows, corner threshold 5). `mounted` = `slam_cam_mount = pan`, band
44 rows, floor corners 0.3, and the head constants above, with `slam_mount_height_mm` 150, 155 or 165. `old band` = mounted with the band and threshold of
the level model (the rejection). All `slam-replay` runs of this tree on the five recordings (`grid.py`; run to run the replay is byte-identical).

Frames: floor fit frames of the recording / driven frames (the wheels driven, the head not required still) with a valid fit, of the driven
frames; then the filter's floor-forward measurements used.

| | floor-02 | floor-03 | floor-04-pivots | floor-05-straight | floor-06-wander50 |
|---|---|---|---|---|---|
| level | 1309, 125/136, 148 | 2053, 352/357, 557 | 1009, 118/220, 152 | 1046, 239/242, 234 | 2012, 353/382, 409 |
| mounted h 150 | 1232, 115/136, 197 | 1900, 338/359, 830 | 1006, 117/220, 212 | 1033, 231/242, 322 | 1899, 331/383, 824 |
| mounted h 165 | 1232, 115/136, 208 | 1900, 338/359, 840 | 1006, 117/220, 212 | 1033, 231/242, 321 | 1899, 331/383, 823 |
| mounted, old band (44 rows, threshold 5) | 941, 72/136, 42 | 1324, 260/358, 336 | 923, 77/220, 102 | **294**, 86/242, 7 | 1372, 216/383, 164 |

(The "used" column of the third line counts all the floor-forward measurements the filter let in over the recording, which the head's constants and
the band change as much as the geometry: it is not a quality measure.)

Truth, and the sonar (`f06_eval.py`, `tools/board_truth.py odom --loose`, `seg_scale.py`). Errors are the filter's against the board's. `floor-06`: the
board at 3.20 s and the tag at 76.52 s, truth 0.736 m along, 0.331 m to the right, heading -78.9 degrees (docs/2026-12-06-board-ground-truth.md; the
earlier "0.160 m short, +13.8 degrees" was measured at slightly different times: here the same script gives -0.159 m and +15.4 degrees for the
shipped filter). `floor-02` and `floor-03` are the filter against the board over the whole recording (two standstill views, the second
at 69 s and 34 s): along and sideways in mm, heading in degrees. Sonar: the 4 straight segments of `floor-05` driving at the wall (head centred, wheels
driven, no range jump over 4 cm, 1.5 s or more; they carry 5 to 22 degrees of turn, and the sonar's step is 1 cm: 50 to 120 mm of sonar travel is
+-14 mm):

| | f06 along error | f06 position error | f06 heading error | floor-02: along, side, heading | floor-03: along, side, heading | floor-05 fit / sonar (4 segments) |
|---|---|---|---|---|---|---|
| level | -0.159 m | 0.159 m | +15.4 | +44, +17, +5.4 | +23, +13, +0.1 | 1.75, 1.73, 0.71, 1.23 |
| mounted h 150 | -0.234 | 0.345 | +12.6 | +26, +11, +2.5 | +32, +13, +0.1 | 1.64, 1.56, 0.84, 1.37 |
| mounted h 155 | -0.214 | 0.327 | +12.6 | +20, +12, +2.5 | +34, +13, +0.1 | 1.69, 1.62, 0.87, 1.41 |
| mounted h 165 | -0.169 | 0.289 | +12.6 | +18, +12, +2.5 | +44, +12, +0.1 | 1.80, 1.72, 0.92, 1.50 |
| mounted, old band | -0.273 | 0.386 | +12.7 | +12, +8, -0.1 | +141, +32, +2.4 | 2.45, 2.52, 0.10, 0.28 |
| level model with the measured tilt (the earlier experiment) | +0.140 | 0.151 | +14.9 | -22, +14, -0.2 | +132, +38, +3.4 | 2.57, 3.11, 0.23, 0.40 |

Clips of `test_odometry_real` (level run unchanged to the digit, so nothing is re-baselined; the mounted run, same bounds): stall STUCK 1.67 s after the
wheels are driven both ways (it was 2.60 s with the level model's 40 mm/s "not moving" speed: the mounted fit reads 1.6 times larger distances, median 8.7
to 14.0 mm/s on the quiet frames of the stall, so the mounted profile's threshold is 64 mm/s); cruise: no STUCK, 43 mm (level 64); pivots: filter +43.4 and -89.1
degrees against the far field's +50.3 and -93.6 (level +42.2 and -88.7 against +49.4 and -91.6); straight: no STUCK, gains 0.084/0.041 (level 0.117/0.070).

### What the table says

* **Frames.** The mounted camera with the floor band kept at the floor accepts 231 of 242 driven frames of floor-05 (level 239) and 115, 338, 117, 331 of
  136, 359, 220, 383 on the others, against 125, 352, 118, 353: 4 to 11 % fewer, and the old band the rejection described: 86 of 242.
* **Truth.** Mixed, and I do not read it as an improvement. The mounted camera is closer on the board in `floor-02` (along +18 to +26 mm against +44; the
  turn +2.5 against +5.4 degrees) and on the `floor-06` heading (+12.6 against +15.4), and further on `floor-03` (+32 to +44 mm against +23) and clearly
  further on `floor-06`'s position (0.29 to 0.35 m against 0.16: its sideways error, the stretch's turns, not the along error). Each of these is one or two
  differences of a few cm to 0.2 m against a filter that is 10 to 20 % off on a path of under 2 m.
* **The sonar.** `floor-05`: the fit's distance is still 1.6 to 1.8 times the sonar's travel on the two 0.35 segments, as with the level model (1.75, 1.73);
  with the old band it was 2.5 (the objects' faces). So the correct tilt and a band that is the floor does **not** collapse the "1.0 to 1.7 factor":
  those two segments say 1.6 to 1.8 either way, and the sonar's own step (1.4 to 2.4 for the first segment) and the turn the rover makes during them make
  the sonar a weak ruler. Both models read the same on them: the level one is "right" (about 1.7 times the sonar) because the objects in its band cancel the
  wrong tilt, by luck, in this room.
* **The height.** The data do not prefer one of 150, 155 and 165 mm. They move the fit's distances 10 % (linearly), and the numbers move with them in
  opposite directions: `floor-06`'s along error is least at 165 (-0.169 against -0.234 at 150) and its position error too (0.289 against 0.345), `floor-03` is
  least at 150 (+32 against +44), `floor-02` at 165 (+18 against +26), the sonar ratio nearest 1 at 150. The tag's 150 mm is above its mat, so the ruler's 165 is
  within a centimetre of it; the key stays at 165.

The mounted camera does not improve the odometry numbers we have, so **the real profile's defaults are left alone**: `slam_cam_mount = level`,
`slam_cam_tilt_decideg` 0, height 165, the level model's head constants. Nothing was tuned to make a number better; the gap and the corner threshold are
set by the rejection analysis (a band at the floor, with corners), the head constants by the wheels-off sweeps.

## The floor follower

`slam-replay DIR --map OUT --floor --floor-overlay OUT2 --set slam_cam_mount=pan`: the follower with the per-pan geometry on `floor-05`, `-06`, `-02`, `-04`
(`sheet-*.jpg` in the pictures' directory; six frames each, and `frames/<rec>/` all of them, one in six). I looked at them. The feet (red bars) sit
where the frames put the bases of the objects and the skirting: the box, the bin, the cabinet and the desk's legs, as in the level model's run of
2026-12-06 (the foot is a row of the image, it does not depend on the geometry); what the geometry changes is the distance the foot gets and so where the
map marks go.

**Distances against the sonar.** The nearest foot distance of each used frame (`floor.log`: `nearest`) against the sonar's range, head within 4 degrees
of straight (`foot_vs_sonar.py`; floor-05, -02, -06; the sonar sees the nearest thing in a 60 degree beam, the feet are in the image's 55 degrees, so the
nearest foot is at or beyond the sonar's range when the sonar sees an object the foot log does not):

| | floor-05 (sonar 1.04 to 1.79 m, median 1.11) | floor-02 (0.70 to 2.24, median 0.74) | floor-06 (0.64 to 3.73, median 0.69) |
|---|---|---|---|
| level model: nearest foot / sonar, median | 0.58 | 0.59 | 0.72 |
| mounted, 165 mm | 1.09 | 0.76 | 0.94 |
| mounted, 150 mm | 0.99 | 0.69 | 0.86 |

The level model puts the feet at 0.6 to 0.7 of the sonar's range (it underestimates floor distances, by about the 1.6 the fit overestimates them by
in the other direction: the same wrong tilt); the mounted camera puts them at 0.7 to 1.1. Where the sonar's range is 1.1 to 1.4 m the mounted camera's nearest
foot is bimodal, 0.72 and 1.29 of it (frames at different poses), beyond 1.4 m it is 0.65 (a few frames); the sonar and the foot are not looking at the same
thing often enough to say more.

**The 1 m cap stays.** The tilt budget would allow more: with the mount's uncertainty of about 0.45 degree (1 degree of tilt is 11 cm at 1 m and 45 cm at 2 m
for the lens at 165 mm; at 150 mm and 0.45 degree it is 5 cm at 1 m, 12 cm at 1.5 m and 21 cm at 2 m, the 11 cm "two cells" of the old cap at 1.5 m).
Three reasons not to take it: (1) the second reason of the cap, a dark skirting or a low base taken for floor lands at about twice the wall's distance whatever
the tilt (the twin's exploration run erased walls with it), is not touched by the mount, and the twin, whose camera is level by construction, cannot test the
mounted one; (2) beyond 1.1 m the feet do not agree with the sonar within 10 % (bimodal, 0.65 beyond 1.4 m), the roll makes a foot's distance depend on its
column by up to +-0.1 m at 1.5 m (`band_near` takes that out, the test checks it exists, I have no ground truth for it), and the pictures do not
have a distance truth past the 1.1 to 1.4 m of floor-05's wall; (3) the layer is off by default and its weights are the uncertain part: `tilt_sigma_deg` stays 1.0
(a mounted camera at 0.45 would give full weight to 1.0 m instead of 0.7; I did not change it without a drive that measures it). What would raise
the cap: feet against a tape measure on the floor to 1.5 and 2 m with the head at several pans, and one exploration run on the real floor.

## The camera model on the bus (`CameraModel.mount_pitch_rad`, task 4)

`robo_v1.proto`'s field says "below the horizontal, positive down, **with the head at pan 0**", and a `Keyframe` carries its own `pan_rad`. I read it as what it
says: the camera's pitch at pan 0, so with `slam_cam_mount = pan` the message carries -4.7 degrees (-0.082 rad; the pitch is up), from the mount, and `roverslam`
needed no change in `main.cpp` for it: `core_config_from` sets `tilt_deg` to the attitude at pan 0, which `main.cpp` already sends. The effective pitch at the
keyframe's pan would contradict the field's own words and double-count for a consumer that adds the pan's effect itself (there is none yet). robo-control is
unchanged. What the message cannot say, so a consumer that reads it with a level pan axis is wrong by:

* the roll (+2.1 degrees at pan 0, +3.3 at pan -30, +0.8 at pan +45: there is no roll field; the station matcher has its own `roll_deg`);
* how pitch and roll change with the pan (the pitch is -4.7 at pan 0, -4.5 at -30, -4.0 at +45; the head's axis is tilted by 2.0 degrees forward and 0.2 to the
  side): up to 0.7 degree of pitch and 2.5 of roll over the sweep, which `Keyframe.pan_rad` does not give a consumer a way to apply;
* the pan gain (the camera turns 1.016 degrees per degree of State's pan, so `Keyframe.pan_rad` is read about 1.6 % low);
* the lens ahead of the pan axis and its height above the pivot (`mount_x_m` is the camera ahead of the wheels' axle with the head straight; the pan axis is 50 mm behind
  it by the settings, a guess), and the pivot's height above the floor versus the lens's;
* that the floor is taken as level (the body's own pitch and roll, from the IMU, are not in it).

## What the station matcher should call

`station_match.hpp`, `match_geometry.hpp` and the sweep code are the other builder's, so nothing is wired. Their rays should come from the mount:

```cpp
const PanPose p = pan_pose(core.camera.mount, pan_rad);                 // pan_rad: State's pan in radians, left positive, after slam_pan_sign;
                                                                           // the gain 1.016 is applied inside
const Vec3 ray = ray_body(p, Intrinsics{f, cx, cy}, u, v);              // a unit ray in the BODY frame, the pan in it
```

(`pan_mount.hpp`; `f, cx, cy` of the half-size image, as `CameraModel`'s, or of the full-size one with its own pixels.) Two keyframes' rays are then in
the same frame whatever their pans, and the matcher's single `tilt_rad` and `roll_deg` (`CameraIntrinsics`) are not needed; `core_config_from` already fills them with the pan-0 attitude
when the mount is on, as the fallback. The lens's offset from the pan axis (`p.lens`) matters only for a near point: for the far or rotation-only matching of the
stations it can be left out. A matcher that needs a floor point uses `CameraModel::pose_at(pan_rad)` and `pixel_to_floor(pose, ...)` of `camera_model.hpp`.

## What a session with the real rover must settle

* The mount itself: a standstill scan over -60 to +60 degrees with the board in view (`docs/2026-12-07-pan-mount.md`), to pin the split of axis and mount and
  its 0.4 to 0.5 degree. The wheels-off sweeps move left and turn per radian by +-0.045 m and +-0.03 per half degree of mount pitch, so the compensation constants
  above are only as good as that.
* The sideways offset of the lens (7 cm to the right of the axis would explain the +0.07 m forward per radian) and its distance ahead of the axis, with a
  ruler or from the board; the 50 mm is a guess.
* The floor fit's scale: a drive of 1 to 2 m along a tape on the floor and at a flat wall, head centred, at a few speeds, with nothing standing on the
  floor in the lower image (so that the band is floor), with the board in view if it can be. The sonar against the leaning board is long, the wall is the ruler;
  neither of the two stretches of truth here (a standstill pair of views in `floor-02`/`floor-03`, a wander of 1.75 m) is enough to choose a scale or a height.
* The height: the lens above the carpet with a ruler where the camera is (the tag's mat thickness).
* Whether `slam_cam_mount = pan` should be the real default: after those, on the same table.
* Not settled here: STUCK on other stalls with the scaled speed (one stall), the mounted fit on another carpet or lighting, the follower's distances past 1.4 m.
