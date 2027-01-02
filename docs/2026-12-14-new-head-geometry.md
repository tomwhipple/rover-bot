# The new pan head's geometry: what follows the mount (rover-bot#226, part of #143 and #123)

**Owner, 2026-12-14:** "I'm working on installing the ToF sensor. As a result the camera will be lowered by about 2 inches, with the TOF to the left of it."

**Result.** Every number that is a place on the floor in the picture, or the sensor's place, is now computed once at configuration from the mount settings
(`pi/slam/mount_geometry.hpp`); with the old mast's settings each comes out exactly as the literal it replaces (`test_mount_geometry`). The defaults are the
new head's design (`docs/pan-head.md`, `cad/pan_head.py`); the old mast is `pi/mounts/mast-2026-12-06.conf`. Recordings carry the mount they were made with.
The twin has both mounts (`--mount old|new`; the real-rover profile is the new head). The design values are not measured: the height is the owner's "about
2 inches" less than 165 mm, and the calibration after fitting gives the true ones (below, "Only the bench").

## The mounts

| | old mast (2026-12-06) | new head (design) |
|---|---|---|
| lens above the floor | 0.165 m | 0.119 m (design 0.114 m until 2026-12-17; the ruler's 118.5 mm) |
| camera pitch at pan 0 | 4.7 deg up (tilted axis + angled mount) | level (0) |
| lens ahead of the pan axis, sideways | 50 mm, on it | 27 mm, on it |
| sensor | 0.165 m up, 55 mm ahead of the axis, on it | at the lens's height, 23 mm ahead of the axis, 21 mm left |
| the camera's place ahead of the axle (`slam_cam_ahead_mm`) | 130 | 107 (pan axis 80 + 27) |

## Derived distances (computed; the table `test_mount_geometry` prints)

Half-size picture 324 x 243, focal 316 px, half vertical field 21.03 degrees. The blind strip's far edge is h / tan(half field + pitch down).

| derived | old | new | derivation |
|---|---|---|---|
| blind strip far edge | 0.570 m | 0.309 m | h / tan(21.03 + pitch down) |
| floor one row stands for at 1 m | 0.0187 m | 0.0273 m | follows h and pitch |
| tilt-error scale (sigma x^2 eps / h) | 1.00 | 1.387 | h_old / h at equal x |
| far camera stop (`stop_m`) | 0.62 | 0.337 | 0.62 x strip scale (the strip's edge and the old margin, kept in proportion) |
| see-again distance | 0.60 | 0.326 | likewise |
| "no floor" mark | 0.30 | 0.163 | likewise |
| go-home blind stretch | 0.60 | 0.326 | likewise |
| home detector nearest range | 0.50 | 0.272 | likewise |
| home detector farthest range | 1.30 | 1.104 | 1.3 x sqrt(h / h_old): the triangle's rows thin with the height |
| learning patch driven over after (`drive_along_m`) | 0.55 | 0.205 | 0.55 + the patch's middle's move (0.710 to 0.365 m) |
| sensor lowest row, floor from / centre | 0.398 / 0.461 m | 0.287 / 0.333 m | h / tan of the row's edge and centre angles |
| sensor drop stop | 0.45 | 0.321 | 0.45 + the lowest row's move |

The rows of the sensor on the floor, new head: 0.32, 0.45, 0.77 and 2.3 m (rows 7 to 4); old 0.46, 0.66, 1.12 and 3.4 m.

## 2026-12-17: the defaults move to the ruler's 119 mm

The owner measured the lens 118.5 mm above the floor with the head fitted (2026-12-14, rover-bot#226); the rover already ran 119 in `/etc/rover.conf`.
The new head's defaults (`slam_cam_height_mm`, `slam_mount_height_mm`, the sensor at the lens's height, the camera model's, the floor layer's and the
station encoding's literals, the twin's new mount and the twin and replay confs) are now 119 mm, not the design's 114. The old mast's 165 mm and every
derived number with its settings are exactly as they were (`test_mount_geometry`). Derived distances, 114 mm design to 119 mm (the table above is the 119 one;
this is `test_mount_geometry`'s output at each default):

| derived | 114 mm | 119 mm |
|---|---|---|
| blind strip far edge | 0.2965 m | 0.3095 m |
| floor one row stands for at 1 m | 0.0286 m | 0.0273 m |
| tilt-error scale | 1.447 | 1.387 |
| far camera stop (`stop_m`) | 0.3228 | 0.3369 |
| see-again distance, go-home blind stretch | 0.3124 | 0.3261 |
| "no floor" mark | 0.1562 | 0.1630 |
| home detector nearest / farthest range | 0.2603 / 1.0806 | 0.2717 / 1.1040 |
| go-home staging distance (`home_stage_m`) | 0.6204 | 0.6379 |
| go-home first-stop distance | 0.8728 | 0.8917 |
| tape-in-picture distance (`nofloor_near`) | 1.0806 | 1.1040 |
| final leg no-floor exemption | 0.9143 | 0.9342 |
| leg near the tape taken as clear | 0.6650 | 0.6794 |
| learning patch middle / driven over after | 0.3495 / 0.1899 | 0.3648 / 0.2052 |
| sensor lowest row, cone edge / centre ray on the floor | 0.2752 / 0.3186 | 0.2873 / 0.3326 |
| sensor drop stop | 0.3075 | 0.3214 |

The twin's calibrated constants (the floor scales of `sim/slam_drive.py` (870, 950 and the rest), `slam_twin_floor_scale_permille` 1650, the carpet's 910) were fitted at 114 mm. A 4 %
height change is within their spread (3 to 5 %, below), so they are not refitted now. The prose and the home-marker table below, and the dated records,
still quote the 114 mm figures they were computed or measured at; they are history, not the defaults.

## Inventory

GEOMETRIC = now computed from the mount (setting: `follow_mount`, `MountGeometry`). TUNED = was tuned on the old mast, not changed here; "how" is the way to retune it.

| number | where | old | class |
|---|---|---|---|
| lens height, pitch, mount angles, gain, lens ahead | `rover_conf.hpp`, `rover.conf`, `camera_model.hpp`, `pan_mount.hpp` | 165 mm, 4.7 up | GEOMETRIC: settings (defaults the new head) |
| `station_encode.hpp` mount_height_m | station/keyframe encoding | 0.165 | GEOMETRIC: default now 0.119 (the encoding says the height it was made at) |
| `TofMount` height / ahead / left | `tof_geometry.hpp`, `main.cpp` (from `slam_tof_*`) | 0.165 / 0.055 / 0 | GEOMETRIC: settings; the sensor is at the lens's height when `slam_tof_height_mm` is 0 |
| stop (far camera stop) | `CameraStopConfig.stop_m` | 0.62 | GEOMETRIC |
| see-again, no-floor mark ("marked 30 cm from the lens") | `see_near_m`, `nofloor_mark_m` | 0.60, 0.30 | GEOMETRIC |
| floor layer: lens height (sigma = x^2 eps / h) | `FloorConfig.lens_height_m` | 0.165 | GEOMETRIC |
| floor model learning by drive-over | `FloorConfig.drive_along_m` | 0.55 | GEOMETRIC (the patch's place in the picture) |
| home marker detector range limits | `HomeMarkerParams` min / max range | 0.5, 1.3 | GEOMETRIC |
| go-home blind stretch | `explore.config.home_blind_m` | 0.60 | GEOMETRIC |
| ToF band (lowest row's floor) and drop stop | `tof_floor_band`, `TofStopConfig.drop_stop_m` | 0.398 to 0.461, 0.45 | GEOMETRIC |
| ToF sensor's place ahead of the body | `TofStopConfig.sensor_ahead_m` | 0.135 | GEOMETRIC: (cam_ahead - lens_ahead) + tof ahead |
| the console's floor-end overlay | `CameraView` (published by roverslam from the floor layer) | follows the model | GEOMETRIC: no number of its own; it uses the camera model and the floor layer |
| `trust_m` (a foot beyond is a guess), `err_m`, `blind_travel_m` (0.30 m of unvouched travel) | `CameraStopConfig` | 1.0, 0.1, 0.30 | TUNED: the foot's error grows 1.45 times at the same distance; retune by the twin's stops-by-kind and the floor-end error against the tape (the benchmarks of PR 2) |
| bottom-row rule (the lowest rows are not trusted) | `camera_range.hpp` | rows | TUNED: the strip is nearer; check the rule against the new rows on the twin |
| floor certified 0.55 to 1.0 m | `CameraStopConfig` / floor layer ranges | 0.55 to 1.0 | TUNED: the lower end follows the strip (0.30 m now), the upper end is the foot error (1 m old; about 0.8 m at the same error); retune by the floor-end error against known distances |
| creeping probe lengths (`len_m` 0.40, `place_r_m`) and the sensor's certified reach | `seam_probe.hpp`, `tof_probe.hpp` | 0.40, 0.30 | TUNED: with the new sensor the floor beyond the probe's reach is not certified (only three rows meet the floor inside 2.3 m: 0.32, 0.45, 0.77 m); the verdict is "not certified" on a clean floor change (`test_explorer_camera probe_tof_new_head_test` prints it). Retune the length or the reach rule: PR 2 |
| the probe's edge height ("a 1 to 3 cm edge at 0.46 m") | `docs/2026-12-14-probe-tof.md` | 1.5 cm seen standing | recomputed: 1.0 cm at 0.32 m (test, no noise); the doc's old figures are the old mast's |
| the look-round (the pan sweep, frames that see the floor) | `explorer.hpp` | pan angles | TUNED: the pan range is the head's, not the height; no change needed, check the first-seen rows on the twin |
| ToF floor rows and masks in the mapper / explorer | `tof_map.hpp`, `tof_geometry.hpp` | rows 4 to 7 | follow `TofMount` (GEOMETRIC); the explorer's masks against the rover's own body are TUNED by the body, not the mount |
| `slam_floor_scale_permille` | `rover.conf` | 1150 | TUNED: the real rover's drive scale, measured on the floor (docs/2026-12-12-drive-scale.md), not by the twin; unchanged |
| twin: `slam_twin_floor_scale_permille` | `sim/slam_drive.py`, `sim/slam_twin.conf` | 1650 | TUNED: measured again, below: it holds |
| twin: the resolvable carpet's floor scale | `sim/map_accuracy.py` | 760 | TUNED: measured again: 910 |
| home marker staging distance | `explorer.hpp` | 0.85 m | not changed: see the triangle below |

## The home marker at the lower height

The triangle is 0.30 m a side, its tape 2 cm wide, staged 0.85 m from the pan axis. Computed with the pinhole model above (focal 316 px, the centre column):

| | old mast | new head |
|---|---|---|
| near edge of the triangle from the lens | 0.71 m | 0.74 m |
| its rows, near edge from the picture's bottom | 21 px | 73 px |
| base width | 133 px | 129 px |
| depth (near edge to point) | 20 rows | 13 rows |
| a 2 cm tape line across, in rows | 1.7 | 1.05 |
| tape area | about 527 px | about 321 px |
| the 2 cm line is under one row beyond | 1.04 m | 0.85 m |

At the new head the triangle is foreshortened a third more (13 rows deep where it was 20) and the 2 cm tape is about one row thick at the staging distance;
beyond 0.85 m it is under a row, so a detector that needs the line to be 2 rows thick loses it there. The detector's farthest range is brought in from 1.3 to
1.08 m for that reason; its nearest follows the strip (0.26 m). The staging distance (0.85 m) is kept: the triangle is then at the edge of what the detector
sees, which is the same reading the old mast had at 1.04 m. That is a prediction, not a measurement: PR 2 (d) measures the range of the first sighting on the twin
(the twin's tape is rendered, not real). A camera that sees the real tape thinner than the model's (the exposure, the carpet's colour) is for the bench.

## Recordings and the mount

`roverslam` writes `mount_<key>=value` lines into `meta.txt` (the 15 mount keys, camera and sensor). The replay tools (`slam-replay`, `slam-match`,
`slam-match-real`, `slam-home-fix`, `slam-home-marker`, `slam-landmarks`, `slam-live`) call `apply_recording_mount`: the recording's own lines, or the old
mast's file for a recording that has none (made before this change); `ROVER_MOUNT=conf` makes them use the conf given instead (the twin tools use it: their
conf is the mount). The floor scale is chosen beside it (`choose_floor_scale`: the recording's for a simulated run or one with a truth, else the
settings'; `ROVER_FLOOR_SCALE=recording` or `=settings` forces either). Tests: `test_mount_geometry` (the meta lines with and without mount lines, and from a directory; the mast file equals the code's old values).
Tests that replay real recordings or assume the old mast's numbers are pinned to it (`defaults_old_mast()`).

## The twin

`make twin-geom GEOM_ARGS="--mount new"` (or `old`): the settled twin, new head: camera 0.1135 m above the floor (design 0.114), optical axis 0.17 degrees
(the body's own pitch at rest: 0.00 on the body's x axis; the camera reads 0.17 deg nose-down at the settled model, a rendering round-off); lens 27 mm ahead
of the pan axis; the range site 23 mm ahead and 21 mm left at the lens's height. Old mast: 0.1644 m, 4.53 degrees up (the old figures 0.165 and 4.7).
The twin's body pitches by under 0.01 degree at rest. The profile names: `slam_drive.REAL_MOUNT_*` is the new head; `OLD_MOUNT_*` the old mast;
`--mount old|new` on `home_runs.py`, `home_standstill.py`, `map_accuracy.py run`, `rover_twin.py`, `twin_geom_probe.py`, and `LEG_MOUNT=old|new` on `make twin-leg`.

### The twin's floor-scale constants, measured again

Method of docs/2026-12-11-twin-drive-scale.md and docs/2026-12-12-drive-scale.md (the pose's travel against the twin's truth).

* **Resolvable carpet** (`make twin-leg`, scale 1000, camera shake on): old mount 1.31 of truth (147 frames; the doc's 1.32), so 1000/1.31 = 760 (the constant); new head 1.10 in two runs (270 and 271 frames, q1 1.03 and q3 1.16), so **910**. Sure to about 3 %: two runs, per-frame spread 1.02 to 1.16. (2027-01-02: a twin leg has no gyro, so `--camera-shake` did nothing in these legs: the camera stood still, and the readings carry the travel's parallax that #268 took out.)
* **Go home profile, 1650**: three wall-world Go home runs at the new head with the constant at 1650: truth path over pose path 1.02 (seed 1), 0.89 (seed 2), 1.01 (seed 3; mean 0.97) over the pose's smooth steps (jumps from fixes dropped). The old mast read 1.4 to 1.6 (docs/2026-12-10-go-home.md) at the same constant, so the same constant that was tuned for the old mast now holds within 3 % on average, and 11 % in the worst of three. **Kept at 1650**, sure to about 5 % (three runs, one world, run-to-run spread 0.89 to 1.02).

## What needs retuning (PR 2 measures it)

The TUNED rows above: the stop's trust and error figures, the bottom-row rule, the certified floor band's upper end, the probe's length against the sensor's reach, and
what the benchmarks show broken. PR 2 runs the benchmarks old against new and retunes only that.

## Only the bench can give

* The lens's true height, pitch and the sensor's offsets (a calibration after fitting; the settings are the design). Until then every derived distance above carries the height's uncertainty: the blind strip's edge moves 0.07 m for 1 cm of height.
* The real floor-end error at the lower height (the 1.45 times is geometry; the real foot's error on the real carpet is a measurement).
* The real sensor's low-row answers (docs/2026-12-14-probe-tof.md's bench items) and the tape's real thickness in the picture.
* The real drive scale (`slam_floor_scale_permille`, 1150) is the floor's, not the twin's.

## Notes

* robo-control's recipes that start the twin (`rover_twin.py`) now default to the new head unless they name the old mast's flags; give `--mount old` to reproduce an old run.
* Old numbers in earlier records (docs/2026-12-07-camera-range.md and others) are the old mast's and are not rewritten.
