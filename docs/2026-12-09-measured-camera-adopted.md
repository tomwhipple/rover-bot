# The measured camera adopted: the gyro's pitch and roll at the pan, scale 1.15 (2026-12-09, rover-bot#39 step 1, part of #42)

The camera of the real rover looks up 4.7 degrees and rolls 2.1 at pan 0, and both change with the pan
([measured camera](2026-12-07-measured-camera.md), [pan mount](2026-12-07-pan-mount.md)). `roverslam` has had that model since 2026-12-07
behind `slam_cam_mount = pan`, off by default, because on the truth there was it did not beat the level camera. Two things were in the way, and
this record is what was done about them, the numbers before and after, and what is still open. Every number is a `slam-replay` of the recordings in
`~/rover-data/recordings` (read-only; the five taped legs of 2026-12-07 and the 2026-12-06 floor recordings with the board's truth); the scripts are in
`~/rover-data/analysis/2026-12-09-camera-model/` (`eval.py`: the table below; `fe_scale.py`: the front end alone against the tape). Not committed.

## What was in the way

1. **The mounted camera had no derotation.** The head's pitch and roll were taken out of the floor pairs for the level camera only
   ([floor tracking](2026-12-07-floor-tracking-carpet.md)): with the mounted one the stall clip's STUCK came at 2.6 s instead of 1.67. The cause: the
   gyro is on the body, and its x and y rates were taken as the camera's pitch and roll at every pan. With the head turned 90 degrees a body pitch is the
   camera's roll, not its pitch. So the mounted camera's fit was the noisy one of before #120: the filter took the floor on 11 to 16 of the 186 driven frames
   of the taped legs.
2. **The real rover already ran the mounted camera, at the level camera's scale.** Since the camera became the range sensor (#128, #131), `roverslam`
   with `slam_range_sensor = none` (the real rover's default) switches its whole camera to `slam_cam_mount = pan` (`main.cpp`), the odometry's floor fit
   included, and keeps `slam_floor_scale_permille` 2100, which was fitted for the level camera. The mounted geometry reads about 1.8 times the level one's
   metres, so the live floor fit read about 1.9 times the distance on the frames the filter took it. That the taped legs still come out right in that
   configuration (the "live" row below) is because the filter took the floor on 11 of 186 driven frames and ran on its motor model, whose prior was fitted to
   the same legs. Replays and tests ran the level camera, so nothing showed it.

## What changed

* `front_end.hpp`: the mounted camera's floor pairs are derotated too. Per point, the gyro's rotation between its two exposures (the rows' times as before)
  is the body's pitch and roll only (the turn about the vertical is the fit's, as before), turned into the camera's own frame with the mount's rotation at
  the frame's pan (`R(pan)^T`, `pan_mount.hpp`), and the image motion of that small rotation (pitch, roll and, away from pan 0, a yaw of the camera) is taken
  off the point. The far field's check compares the far band's vertical shift with the camera's pitch from the same turn. A level mount at pan 0 is the
  level camera's arithmetic; the level camera's own path is unchanged to the bit. Cost: nothing measurable (`fits` 0.01 ms a frame either way; the front
  end 0.84 ms against 0.85 without the derotation on `floor-03`, mira).
* `rover_conf.hpp`, `pi/rover.conf`: `slam_cam_mount = pan` is the default, `slam_floor_scale_permille` 1150 (it was 2100, the level camera's).
  `slam_config.hpp`: the twin's profile keeps the level camera whatever the key says (its renderer is level); `sim/slam_drive.py`'s twin settings say
  `level` too, for the rehearsal (the real profile on the twin's images). The start-up line names the record of the scale it uses.
* `slam-replay --odom-param` takes the floor measurement's settings (`floor_fwd_sigma`, `floor_rel_sigma`, `floor_rel_sigma_uncalibrated`,
  `fwd_min_quality`, `fwd_max_rms_px`, `fwd_max_turn_rad`, `fwd_min_inliers`, `fwd_strong_inliers`, `stuck_min_inliers`, `gain0`), for the re-tune below.

## The numbers

Rows: **main level** = the level camera at 2.1 (what replays and tests ran on main); **main live** = what the real rover ran on main (mounted, 2.1, no
derotation); **after** = this change's defaults (mounted, derotated, 1.15). Tape: the filter's x at the end of each whole recording against the tape
(each reading good to about 25 to 35 mm), chi-square at 35 mm a leg; "used" is the driven frames on which the filter took the floor's forward fit.
Board: `tools/board_truth.py odom --loose`, the filter minus the board over the recording (along and side mm, heading deg); floor-06: the stretch from the
board fix to the tag fix (truth 0.736 m along, 0.331 m right, -78.9 deg; along error and position error m, heading error deg). Creep: the end of the x-a
creep clip (the lab video says 120 to 200 mm).

| | tape 368 / 356 / 432 / 800 / 343 | chi-square, rms | used / driven | floor-02 | floor-03 | floor-06 along, position, heading | creep |
|---|---|---|---|---|---|---|---|
| main level | 342 / 359 / 378 / 824 / 350 | 3.4, 29 mm | 89 / 186 | +70, +4, 0.0 | -26, +26, -2.8 | +0.471, **0.482**, +10.5 | 545 |
| main live | 344 / 351 / 392 / 790 / 380 | 3.0, 27 mm | 11 / 186 | +16, -3, -0.1 | +42, +18, -2.8 | +0.110, 0.120, +11.9 | 421 |
| **after** | 345 / 336 / 372 / 805 / 382 | 5.0, 35 mm | 61 / 186 | +51, -6, 0.0 | +53, +13, -2.8 | +0.050, **0.078**, +11.9 | 515 |

Position error summed over the three board truths: main level 0.59 m, main live 0.18 m, after 0.18 m. No LOST and no UNCERTAIN frame in any of these
replays, before or after; STUCK frames on the floor-02 and -03 standstills 30 / 132 (level), 30 / 119 (after).

**The front end alone** (the fit's forward sum over each leg, the frames without a fit bridged by the mean, no filter): with the measured camera and the
derotation it reads the five legs at **0.98 of the tape with no factor** (per leg 0.88, 1.11, 1.27, 1.04, 0.68 needed); the level camera needs 1.76. The
unexplained factor of 2.1 is the level camera's wrong geometry: with the camera as measured the fit's metres are the floor's. The filter ends at about
0.87 of the fit's distance (it takes the floor on a third of the driven frames and its motor model, whose prior was fitted on these legs, carries the
rest), so its factor is 1.15: chi-square of the five legs 9.4, 5.6, **5.0**, 5.2, 7.5, 12.7, 30.0 at 1.0, 1.1, 1.15, 1.2, 1.3, 1.4, 1.6; +-0.1.

**The filter, re-tuned and left alone.** Tried on the same table, none kept: the forward gate's inliers 20 -> 15 or 12, quality 0.5 -> 0.4, rms
0.45 -> 0.6 px, turn 0.012 -> 0.02 rad a frame (the floor used on up to 89 of 186 frames; the tape and the board no better, floor-02 20 to 35 mm worse);
the uncalibrated floor's relative sd 0.10 -> 0.05 (no change); the gain prior 115 -> 130 or 145 with scale 1.0 or 1.1 (the tape 4.7 to 8.4, the board 1 to 10 cm
worse each). The floor band: 44 rows under the horizon (as shipped) against 54, 34 and 24 (24 and 34 reach the faces of the box and the bin: floor-02 -63 to
+108 mm, floor-06 0.17 to 0.24 m), the corner threshold 0.3 against 1 and 0.1, smaller cells: none better on both truths. Nothing was tuned to a single
number; the scale is the tape's least squares.

**What the table says.** Against the level camera the measured one is far closer on the longest truth (floor-06: 0.08 m against 0.48 m over 1.75 m and
225 degrees of turn), closer on floor-02, further on floor-03 (55 against 37 mm), and the tape is within its reading error either way (rms 35 against 29
mm, both about the 35 mm a reading is good to). Against what the rover actually ran it is the same on the board in sum (0.18 m) and 8 mm rms further on the
tape, with the camera now doing the measuring (the floor on 61 of 186 driven frames against 11) at a scale that is the geometry's. That is the reason to
adopt it: the live configuration got its distances from a motor-model prior fitted to these legs, and on a floor or pack where that prior is wrong it had
nothing to correct it with.

**Test clips** (`test_odometry_real`, bounds unchanged): the taped clips 809 / 386 / 329 mm against 800 / 343 / 356 (within 60 / 50 / 50); the stall
STUCK 1.67 s after the drive with the mounted camera derotated (2.60 with the pan-blind derotation); x-a no STUCK, gains never under 0.095; the IMU witness
clips unchanged. The level camera's pins stay as they were and run on the level camera; the mounted camera's are its own: the fit keeps 84 to 90 % of its
pairs as inliers on the taped clips (level 94 to 98; pinned at 80 %) and the filter takes the floor on 46 of 124 driven frames (level 66; pinned at a third
and at three times the count without the derotation, 13). Its floor band is 42 rows where the level one's is 68: fewer pairs, so fewer frames pass the gate.
`test_front_end` has the derotation at pan 0 and 90 degrees (a body pitch is the camera's roll with the head turned left).

## Not established

* The scale on any carpet, speed or light but the 2026-12-07 legs (five legs of 2 to 4 s; the front end's per-leg ratio ranges 0.68 to 1.27).
* The creep clip still reads 2.5 to 4 times the lab video (421 to 545 mm, every configuration): the question of [floor tracking](2026-12-07-floor-tracking-carpet.md)
  is not answered by the geometry.
* The split of the mount between axis and camera (0.4 to 0.5 degree), the lens's offset from the pan axis (the 50 mm is a guess), the lens's height.
* The IMU's axes are taken as the level camera's derotation read them (x: nose up, y: about the axis ahead), which the far field confirms at pan 0 (slope 5.0 to
  6.6 px a degree for 5.5); away from pan 0 nothing has checked them but the stall clip's STUCK and the tape.
* Whether `/etc/rover.conf` on the rover sets `slam_floor_scale_permille` or `slam_cam_mount` itself (`make deploy` never overwrites it): `make deployed`
  says how it differs from the shipped file.
