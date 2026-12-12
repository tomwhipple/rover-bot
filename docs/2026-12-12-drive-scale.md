# The length of a drive: what the camera measures, why the floor fit reads short, and a twin whose floor the camera can resolve (2026-12-12, rover-bot#46)

Result in one paragraph. The map benchmark (docs/2026-12-12-map-accuracy.md) found that nearly all of the position and map error is the length of straight
drives (the estimate is 0.82 to 0.95 of the truth, with a spread of +-0.1 from drive to drive), and asked for a length measured for each drive by
something that does not depend on the wheel model. On the five taped drives of 2026-12-07 (the only real drives with a measured length) **the floor fit's own
metres are not short**: summed over every frame that has a fit they are 1.01 of the tape (0.76 to 1.65 on a leg), the wheel model's are 0.94 (0.88 to 1.03),
and what is short is what the filter lets in: its gate passes about a third of the frames, the fit that is left over (a bridge across the rest by the
wheel model) is 0.76 of the tape at a floor scale of 1.00 and 0.88 at 1.15, the fused estimate 0.91 and 0.97. The 1150 factor does not mend a
camera that reads short; it makes up for the frames the gate refuses. The cause is the gate and the bridging, not the lens height, the tilt, the blur or the
timing (section 2: each would have to be off by more than the calibration allows, and the real body's pitch is steady from drive to drive). The twin's carpet could
not show any of this: its grain renders as a standard deviation of about one grey level and the twin's camera had almost nothing to track. A carpet whose
texture the camera can resolve is now a world option (`--carpet resolvable` of `make map-accuracy`, `--floor-preset resolvable-carpet-2026-12-12`
of the twin) and the baseline is re-measured on it (section 4).

Corrected by docs/2026-12-14-floor-fit-gate.md: read frame by frame against the truth, the frames the gate refuses read long, not right, and no setting of
the gate (none at all included) moves the fused estimate at scale 1.00 off 0.91 to 0.94; the 1150 makes up for the best-weighted frames reading short.

Everything here is numbers: no camera picture of the real rover was opened. The real recordings were read only by programs that print numbers.

## 1. The real ground truth: the taped legs

The owner's tape readings of the lens position before and after each of the legs 2, 3, 5, 6 and 7 of 2026-12-07 (docs/2026-12-07-tape-drive.md; leg 1 and 4 were not
straight drives to the tape) against the same recordings replayed through the filter (`make slam-replay`, `sim/drive_scale_real.py`, `tools/drive_scale_sweep.sh`).
The window is two frames before the wheels are first driven to eight frames after the last. Ratios to the tape; the fit's metres are with the floor scale at 1.00.

| leg | tape mm | wheel model | fit, every frame with a fit | fit, frames passing 12 inliers / quality 0.3 | fit, frames the filter used | fit as bridged | fused, scale 1.00 | fused, scale 1.15 (as shipped) |
|---|---|---|---|---|---|---|---|---|
| 2 | 368 | 0.96 | 1.06 | 0.54 | 0.13 | 0.58 | 0.92 | 0.95 |
| 3 | 356 | 1.02 | 0.86 | 0.53 | 0.15 | 0.61 | 0.91 | 0.93 |
| 5 | 432 | 0.88 | 0.76 | 0.62 | 0.35 | 0.58 | 0.78 | 0.84 |
| 6 | 800 | 0.90 | 0.92 | 0.78 | 0.33 | 0.90 | 0.94 | 1.01 |
| 7 | 343 | 1.03 | 1.65 | 1.20 | 0.62 | 1.03 | 1.02 | 1.11 |
| all 2299 | | 0.94 | 1.01 | 0.74 | 0.32 | 0.76 | 0.91 | 0.97 |

"Frames the filter used": the forward measurements the filter applied (its own gate is 20 inliers, quality 0.5, residual 0.45 px). "As bridged": the mean fit speed
of the frames passing 12/0.3 times all the driven frames. Fused mm at 1.15 against the tape: 348/368, 332/356, 362/432, 806/800, 382/343.

Read the table by columns. The wheel model alone is 0.88 to 1.03 (0.94 over all five): not far, and not steady either. The fit read over every frame that has one is about
right in total but wild leg to leg (0.76 to 1.65), because a leg of two seconds has 20 to 40 frames and the per-frame noise of the fit is large against its median. The
filter's own gate keeps frames whose metres add to 0.32 of the tape; the rest of the leg is the wheel model's. The legs are too short to show a per-drive measure at its
best. The long leg (6, 0.8 m) is the best witness, the shortest (7) the worst.

### The home fixes as a second witness

The 41 applied fixes of 12-10 to 12-12 (49 recordings have a `home-fixes.csv`) are loop closures at the home marker: a drive out and the same drive back cancel a scale error
in the position the fix sees, so the fix's size is blind to the scale of a symmetric drive (sim/home_scale_real.py reads the along-track part of each fix against the
distance driven since the last one and finds no stretch that is straight and long enough: 0 usable stretches). The witness that remains is the size of the fix itself and
what a changed filter does to it (section 5, `sim/home_witness.py`).

## 2. Why the floor fit reads short, and how steady it is

The shortfall in the shipped numbers (0.91 at 1.00, 0.97 at 1.15) is the filter's, and the candidates, each tested on the taped legs or in the twin:

* **Bias toward zero from low texture and blur.** The usual one. Not seen in the totals: the fit over every frame is 1.01 of the tape, and over the frames passing a weak gate
  (12 inliers, quality 0.3) 0.74 only because those are fewer frames, not because each reads short. The fit's reading is noisy (0.76 to 1.65 per leg), not biased toward zero.
* **Assumed height and tilt.** Replays with the camera's assumed pitch and height moved (`make drive-scale-sweep`) move the fused estimate by about 4 % per degree of pitch and per
  20 to 25 mm of height. To make a 9 to 13 % shortfall by one of them alone the lens would have to be 2 to 3 degrees off or 45 to 65 mm off in height: much more than the calibration
  allows. The body's pitch from the accelerometer (`make slam-pitch`, sim/drive_pitch.py) is steady at about 2.2 degrees nose down on the taped drives, so a wrong pitch could not make
  the drives differ from one another either. Not supported as the cause.
* **Rolling shutter, timing between the frame and the gyro.** The front end derotates with the gyro at each row's time (shutter_t0 -14 ms, readout 16 ms, search 6 ms). Replays with
  the derotation off and with the timing moved were no better on the real legs than the shipped settings (the shipped timing is near the optimum of the sweep); the derotation helps on the real rover. Not supported.
* **Features on things that are not floor.** What counts as floor is the other builder's area (the floor model) and was not touched or tested here.
* **The gate and the bridge.** Supported. The filter's gate lets through frames whose metres add to 0.32 of the tape, so most of a leg is the wheel model's at its 0.94, and the 1150 factor
  raises the part that is the camera's. It is a fit to these five legs and does not follow the floor (the twin's profile uses 1000, the doorway world needs 730).

How steady is it per drive? Per leg the fit over every frame is 0.76 to 1.65 of the tape; the fused estimate at 1.15 is 0.84 to 1.11, the wheel model alone 0.88 to 1.03. A leg is two seconds
and 20 to 40 frames, and the frames are not independent, so no figure for a long drive follows from five short ones. The camera's measure can only beat the wheel model on drives long enough for its
scatter to average out; these legs cannot show that.

## 3. The twin's carpet

The twin's plain carpet (grain 7, repeat 6, image_fixed 2.3 fixed pattern, blur 1, noise 3) renders at a patch standard deviation of about one grey level before the noise: the camera has
nothing to track, the fit's quality figures are not like the real recordings' (few inliers, large residual), and what it gives is pulled toward zero by the fixed pattern. Another
builder found the same and made a mottled carpet for an image-motion test (tools/plane_test_eval.py in the doorway worktree: read, not copied). The option here is `--floor-look blobs` (a flat colour with a field of
smoothed noise of sigma 1.5 texels and standard deviation 5 grey levels on every floor material, repeat 1) with the noise at 3 grey levels and the blur at 1 pixel as before and no fixed
pattern; the preset is `resolvable-carpet-2026-12-12`, and the benchmark's `--carpet resolvable` also gives the twin the real rover's mount (the camera 165 mm up and 4.7 degrees up,
the floor fit's mounted model, as the real rover runs) and shakes the camera with its gyro (`--camera-shake`, below).

What was matched, from a 100 s exploring run in lab_home replayed with the real front end (sim/floor_stats.py), against the exploring recordings of the real rover:

Moving frames, medians (sim/floor_stats.py; the taped legs 101 frames, three real exploring recordings of 12-10 3865 frames, the twin 347 frames):

| quantity | taped legs 12-07 | real exploring 12-10 | twin, resolvable carpet |
|---|---|---|---|
| frames with a fit | 0.94 | 0.94 | 0.97 |
| inliers | 18 | 36 | 29 |
| residual rms px | 0.4 to 0.56 | 0.2 to 0.3 | 0.46 |
| quality | 0.5 | 0.98 to 1.00 | 0.87 |
| usable share (the filter's gate) | 0.30 | 0.72 to 0.93 | 0.42 |
| frames with a negative forward fit | 0.11 | 0.20 to 0.28 | 0.36 |
| forward scatter per frame, mm | 13 | 6.5 to 9 | 26 |

The twin's floor is between the two real floors in inliers and usable share (worse than the exploring recordings', better than the legs'), which is where the twin's carpet was tuned to
(the taped legs are the floor the 1150 was fitted on). What was matched: share with a fit, inliers and the usable share to within the spread of the real floors. What was not: the twin's
fit is noisier frame to frame than either real floor (26 mm against 13 and 6.5 to 9) and more often negative (0.36 against 0.11 to 0.28), and the real exploring floor is much better than the twin's. The twin's fit read 1.3 to 1.65 times the truth before the camera shook with the gyro. The cause is a twin
gap: the twin's gyro carries the vibration of sim/imu_vibration.py (its rates reach the front end's derotation) but the twin's camera did not move with it, so the derotation removed a rotation
that did not happen and the removed part showed as extra forward motion. `--camera-shake` turns the camera by the angles the vibration's rates make, at the middle of each frame's exposure; with it the
drive scale of the same run fell from 1.32 to 1.10. The twin has a global shutter (the real camera's rolling shutter is not modelled), which is left.

## 4. The baseline on the resolvable carpet

`make map-accuracy MA_WORLD=lab_home|doorway_home MA_SEEDS="1 2 3 4 5" MA_ARGS="--carpet resolvable"`, the rehearse profile (the real filter's constants), main 515a20c, 5 seeds each,
means over the seeds (min to max for the drive scale). Four settings: the plain carpet of docs/2026-12-12-map-accuracy.md (its mean drive scale and end error as that record gives them),
the resolvable carpet at floor scale 1000 without and with the camera shake, and with the floor scale 760 (the default of `--carpet resolvable` now).

| world, setting | end pos mm | max pos mm per m | drive scale mean (min to max) | map raw median / p95 mm | loop: late pairs median mm |
|---|---|---|---|---|---|
| lab_home, plain (record 12-12) | 384 | | 0.903 | | |
| lab_home, resolvable, scale 1000, no shake | 647 | 102 | 1.316 (1.280 to 1.329) | 115 / 493 | 554 |
| lab_home, resolvable, scale 1000, shake | 600 | 95 | 1.315 (1.256 to 1.365) | 165 / 450 | 536 |
| lab_home, resolvable, scale 760 | 396 | 44 | 1.003 (0.939 to 1.055) | 51 / 325 | 229 |
| doorway_home, plain (record 12-12) | 304 | | 0.917 | | |
| doorway_home, resolvable, scale 1000, no shake | 639 | 90 | 1.339 (1.300 to 1.400) | 295 / 676 | 712 |
| doorway_home, resolvable, scale 1000, shake | 555 | 107 | 1.321 (1.243 to 1.360) | 195 / 686 | 682 |
| doorway_home, resolvable, scale 760 | 227 | 35 | 1.059 (0.997 to 1.120) | 75 / 261 | 219 |

How the baseline moved: with a carpet the camera can resolve the floor fit reads about 1.3 times the truth at the twin's floor scale 1000 (the plain carpet's read 0.73 to 0.9: the
fit had nothing to track and the filter fell back on the wheel model); the drive scale went from 0.90 to 1.32, not better. The camera shake changed it little (1.32 for both),
so the over-reading is not (only) the derotation of a shake that did not happen; its cause in the twin is not found (the twin's rolling shutter is absent and its
gyro vibration is not the real one's), and the twin's own floor scale, 760, is a calibration like the doorway's 730 and not a finding. With it the drives are right on average (1.00 and 1.06),
the end pose is 0.23 to 0.40 m (path 11 m) and the run to run spread of the drive scale is 0.94 to 1.12, about the same +-0.06 as before: the spread the camera measure has to remove.

## 5. What the camera measure does, and what is not done

What was built (pi/slam/drive_scale.hpp, odometry.hpp, rover.conf `slam_drive_scale = off|on`, default off): a ring of the last 12 forward speeds of the frames whose fit passes a weak gate
(12 inliers, quality 0.3, residual 0.7 px, sideways motion under 0.7 of the forward), a Hampel test against the others (four rejected in a row start a new level), the median as the
drive's speed and its relative standard error with the ring's fill as the quality figure (`ds_q`, odom.csv's last two columns `ds_v_mps`, `ds_q`, after `gap_src`; both 0 with the switch off). On a frame of a straight drive on which the regular
forward measurement was not applied, and the drive is `good` (at least 6 speeds, error at most 0.30, speed at least 0.03 m/s), the drive's speed times dt is one more forward-displacement measurement
with a standard deviation of at least a quarter of itself (bit 256 of `used`/`gated`). Otherwise nothing is said and the wheel model stands: the fallback. The ring ends when the wheels are still for 0.4 s or
a pivot begins. The gains learn from it through the filter's existing rules (a steady straight drive). The 1150 constant was not removed: step 2 found no camera cause for it, so there is nothing to derive it from;
it stays what it was, a fit to the taped legs that makes up for the frames the gate refuses.

Taped legs, error against the tape (ratio to the tape, fused; `odom:drive_scale=1` of `make drive-scale-sweep`):

| leg | tape mm | off, scale 1.00 | on, scale 1.00 | off, scale 1.15 | on, scale 1.15 |
|---|---|---|---|---|---|
| 2 | 368 | 0.92 | 0.92 | 0.95 | 0.95 |
| 3 | 356 | 0.91 | 0.91 | 0.93 | 0.93 |
| 5 | 432 | 0.78 | 0.73 | 0.84 | 0.82 |
| 6 | 800 | 0.94 | 0.99 | 1.01 | 1.09 |
| 7 | 343 | 1.02 | 1.01 | 1.11 | 1.13 |
| all | 2299 | 0.91 | 0.92 | 0.97 | 1.00 |

Legs 2 and 3 are too short for the ring (no good drive speed before they end), 5 gets worse, 6 and 7 move by the fill: in total the camera measure adds 1 to 3 % at the cost of
the 1.15 factor now being too much on leg 6 (1.09). The legs cannot separate the two.

Benchmark in the twin, resolvable carpet, floor scale 760, 5 seeds per world, off (section 4) and on (`--set slam_drive_scale=on`); means, min to max for the drive scale:

| world | setting | end pos mm | max pos mm per m | drive scale | map raw median / p95 mm | loop: late pairs median mm | home fixes applied (max in a run) |
|---|---|---|---|---|---|---|---|
| lab_home | off | 396 | 44 | 1.003 (0.939 to 1.055) | 51 / 325 | 229 | 1 |
| lab_home | on | 231 | 41 | 1.031 (0.863 to 1.115) | 80 / 311 | 326 | 2 |
| doorway_home | off | 227 | 35 | 1.059 (0.997 to 1.120) | 75 / 261 | 219 | 0 |
| doorway_home | on | 317 | 56 | 1.088 (1.041 to 1.113) | 175 / 445 | 328 | 0 |

No improvement that can be told from the seeds' own scatter: the lab world's end error is lower, its map and loop closure worse, the doorway world is worse on every line, and the spread of the drive scale
did not narrow (lab 0.12 to 0.25 wide against 0.12 wide). The runs are real-time with the explorer in the loop, so the paths differ between off and on: five seeds do not resolve differences of this size.
The twin's own fit reads 1.3 times the truth (section 4), which makes the camera's speed the larger error here and not the smaller: this measure is only as good as the camera, and the twin's camera is not honest yet.

Home-fix witness, real recordings with home fixes of 12-10 to 12-12 (1024 sightings, including the recordings of 12-12 evening), the replay's pose at each sighting with no fix applied, `sim/home_witness.py`:
the median size of the implied fix is 1.540 m off and 1.478 m on (4 % smaller), the share over 0.2 m 95.7 % and 95.8 %. The absolute level (1.5 m) shows that this construction is not the live
fixer's (the live fixes are 0.3 to 0.7 m: the replay drifts without the fixes of the live run); only the change is of any use, and it is small.

Frame cost (host bench, `build/test/test_drive_scale --bench`, g++ -O2): the ring, its median and its spread are 63 ns per frame, 0.0001 of a 15 fps frame's 66.7 ms; no per-pixel loop (so no NEON) and no allocation (std::array of 16).

Recommended defaults for the real rover: leave `slam_drive_scale = off` and `slam_floor_scale_permille = 1150`. The evidence does not show the measure helping, and the taped legs are too short to show
it helping on drives of metres. All of this was measured on the old mast with the filter of 12-12; the new head's floor scale and the later gates (docs/2026-12-14-new-head-benchmarks.md,
docs/2026-12-14-floor-fit-gate.md) are not in it. What would settle it is a taped drive of 2 m or more (a few of them) on the real rover, replayed with `odom:drive_scale=1`.

## What is not done

* Not a real-rover result: the taped legs are the only real drives with a length, and they are two seconds each.
* The home-fix witness is blind to scale for symmetric drives; its size is not a measurement of the drive length.
* The twin's rolling shutter, the real floor's per-drive texture changes and the taped floor's quality are not matched.
* The explorer, the floor model (what counts as floor), floor_layer, floor_follower and camera_stop are another builder's and are untouched.
