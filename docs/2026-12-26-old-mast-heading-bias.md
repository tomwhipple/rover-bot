# 2026-12-26: the old mast's one-signed drive heading is chance on a twin artefact, not the mount (rover-bot#226)

Part of #226, Next 1: "Not explained: after the fix, the old mast's drives add +0.1 to +2.4 degrees, always the same sign"
([2026-12-14-new-head-benchmarks.md](2026-12-14-new-head-benchmarks.md), "2026-12-17", table 3: the "gyro in drives" column of `sim/pose_error_split.py`,
five map-accuracy seeds of the twin with the old mast). Recorded data and host-side replays only. No simulator ran, nothing ran on the rover, and no picture
was opened. The scripts and outputs are on mira in `~/rover-data/analysis/2026-12-26-old-mast-heading-bias/`: `bin/`, the per-drive tables `drives_*.csv`,
`DECLARED.txt` and `replay/`.

## The answer

1. **It is not the mount.** In the twin the two mounts differ only in where the camera sits (`rover_twin.py` `MOUNTS`, `set_mast_camera`): the body, the
   wheels and the simulated gyro are the same. On a drive's gyro rows the filter's heading is the gyro less its bias, to within 0.005 degree a drive on average. Replays
   with the camera's roll, pitch, focal length and pan gain changed leave the one-signed part exactly where it was.
2. **What the five numbers are:** the twin gyro's shake angle at the end of each drive (`sim/imu_vibration.py`, "THE SHAKE IS AN ANGLE", the #268 fix).
   When a drive's rows end the shake has turned the gyro's heading by a random angle, about 0.2 degree rms. In the next 2.5 s at rest the gyro gives about two
   thirds of it back, and `pose_error_split.py` books that return to the rest rows. Summing the drive rows alone keeps the outward turn, whose mean is zero.
3. **The same sign five times is chance.** Out of 25 other runs with the same fixed gyro (the new head's 5 and 20 runs with the twin's 267 mm camera), 4.6 %
   of the ways to pick 5 have all one sign, and 10 % have a mean as far from 0 as the old mast's +1.08 degrees. Per drive, the old mast's +0.049 ± 0.019 degree is
   the only one of four sets away from 0 (2.6 se), and it was picked out after the fact. The 267 mm runs' sums run from -3.65 to +2.60 degrees, 10 positive of 20.
4. **The new head would show the same thing, with a random sign.** It does already: its five sums are -0.78 to +0.20 degrees on the same seeds. On the real
   rover, see "What it means for the real rover" below.

Nothing in the code changes. No fix is called for, because the effect is the twin's and its mean is zero.

## How it was measured

`bin/drive_split.py` takes every drive (truth PWMs nonzero and of one sign, as in `pose_error_split.py`) and sums the heading error over its gyro rows (not held
still, no gyro gap). That is the record's number: it reproduces +0.37, +0.33, +2.25, +0.06 and +2.39, the record's +0.4, +0.3, +2.3, +0.1 and +2.4. It then splits the sum three ways, using the twin's
own gyro file (`sim_sensors.bin`: every sample's reading and the true yaw):

| part | what it is |
|---|---|
| bias | (the twin's true bias - the filter's learned `bias_dps`) x the drive's time |
| gyro | the gyro's own integral less the true bias, less the true turn: the shake, the noise, the rounding |
| filter | what is left: whatever the filter added that is not "the gyro less its bias" (the camera, the model) |

The twin's true bias is not in the file. It is read from the gyro over each rest that began 2.5 s or more after the wheels stopped (five of the shake's time
constants), and taken linearly between those rests. That estimate is good to about 0.009 degree/s a rest, so the line between "bias" and "gyro" carries that
uncertainty. Their sum, and the filter part, are exact.

Four sets of twin recordings, all made after the #268 fix:

| set | camera | odometry profile | wheels | shake | runs | drives |
|---|---|---|---|---|---|---|
| fix-old: 12-17's five seeds (`runs/fix-old*`, map accuracy) | old mast, 165 mm | twin | the weak right wheel (`carpet-2026-12-07-pivot`) | fixed (an angle), gaps `new-bus` | 5 | 110 |
| fix-new: the same seeds (`runs/fix-new*`) | new head, 114 mm | twin | the weak right wheel | fixed, gaps | 5 | 132 |
| cam267: `2026-12-21-station-overlap` (map accuracy, lab and doorway, look on and off) | the twin's level camera, 267 mm | the real rover's (rehearsal) | the weak right wheel | fixed, gaps | 20 | 456 |
| novib: `2026-12-23-stall-share` free go-home chains | old mast, 165 mm | twin | equal | none, no gaps | 37 recordings | 284 |

## The numbers

Per drive, mean (standard error), degrees:

| set | heading error | bias part | gyro part | filter part | sd of the gyro part | sums per run | positive runs |
|---|---|---|---|---|---|---|---|
| fix-old | **+0.049 (0.019)** | +0.010 (0.007) | **+0.043 (0.018)** | -0.004 (0.005) | 0.19 | +0.06 to +2.39 | 5 of 5 |
| fix-new | -0.013 (0.021) | -0.004 (0.007) | -0.003 (0.020) | -0.006 (0.005) | 0.23 | -0.78 to +0.20 | 1 of 5 |
| cam267 lab | +0.008 (0.019) | +0.020 (0.006) | -0.010 (0.018) | -0.002 (0.004) | 0.28 | -3.65 to +2.60 | 7 of 10 |
| cam267 doorway | -0.018 (0.016) | -0.022 (0.006) | +0.002 (0.015) | +0.002 (0.004) | 0.23 | -3.61 to +2.30 | 3 of 10 |
| novib (old mast) | -0.028 (0.005) | -0.030 (0.004) | -0.002 (0.004) | +0.004 (0.002) | 0.07 | -0.73 to +0.32 | 8 of 37 |

* The old mast's excess is all in the gyro part, and it comes in the drive's first 1.5 s (the gyro's own error there: +0.042 ± 0.022 a drive, against +0.001 on the new head).
* The real rover's odometry profile (cam267) behaves as the twin profile does: its filter part is 0 too.
* The gyro part is the shake. Without the shake its spread falls from 0.19 to 0.28 degree a drive to 0.07, and its mean is 0. With the shake, the gyro reads it
  back after the drive: the correlation between a drive's gyro part and the gyro's next 2.5 s (less the bias and the true turn) is -0.66, -0.65, -0.69 and
  -0.81 in the four shaken sets, with a slope of -0.57 to -0.72. Without the shake it is +0.12.
* Summed with the rest rows, the old mast's signs mix. The record's "gyro / drive" plus "gyro / rest" is -2.5, -1.0, +3.2, +2.5 and -0.7 degrees on the five seeds.
* Before the fix (12-17's table 2) the same mount's drives added +2.6, -1.5 and -2.4 degrees.

## The hypotheses: declared and measured

The predictions for H1 to H5 were set out before each hypothesis's numbers were computed, but were not written to a file. The replay's predictions were written
to `DECLARED.txt` before the replays ran.

| | hypothesis | predicted if it were the cause | measured | verdict |
|---|---|---|---|---|
| H1 | a gyro bias not removed (the bias learned at rest; 12-17's lead) | the bias part carries the one-signed excess, about in proportion to the drive's time | bias part +0.010 ± 0.007 a drive; per run +0.48, +0.13, +1.36, -0.35, -0.54 (mixed); the excess is in the gyro part; heading against the drive's time: -0.013 degree/s | ruled out |
| H1b | a gyro scale error | the error grows with the drive's true turn | slope -0.0013 per degree of true turn (old), corr 0.09; on the new head -0.03, corr -0.16 | ruled out |
| H2 | the camera's mount yaw or roll offset feeding the heading | the filter part carries it, or the replays with the mount changed move the gyro part | filter part -0.004 ± 0.005; replays below: gyro part unchanged | ruled out |
| H3 | the wheels' asymmetry (the weak right gearmotor) | the error follows the drive's true turn, and differs between mounts the way the true turn does | the same wheels on every shaken set; true turn per drive -0.60 (old), -0.49 (new), -0.73 and -0.76 (267), all one sign; the error does not follow it (H1b) | ruled out |
| H4 | lens or principal-point offset | as H2 | the twin's camera is an exact pinhole and the code puts the principal point at the image centre: neither has an offset or a setting. The focal length 5 % long (V4): gyro part unchanged | ruled out |
| H5 | the fix itself (the shake as an angle) | a zero-mean term that leaves at the drive's end and comes back at rest; zero mean in every set with the fix | it leaves and comes back (corr -0.66, slope -0.64); zero mean in three of four shaken sets; the old mast's 2.6 se is within what 4 sets and an after-the-fact pick allow | the source of the numbers, but with no sign of its own |

### The replays (H2, H4): what the camera can and cannot reach

`slam-replay` of fix-old seeds 1, 3 and 5 with each run's own settings (`ROVER_MOUNT=conf`, the twin profile). The replay is open loop: the drives are the
recorded ones. V0 reproduces the recordings (+0.37, +2.25 and +2.38 against +0.37, +2.25 and +2.39). Per-run sum over the drives' gyro rows, degrees, with the gyro part in brackets:

| variant | seed 1 | seed 3 | seed 5 |
|---|---|---|---|
| V0 as recorded | +0.37 (+0.17) | +2.25 (+1.05) | +2.38 (+2.90) |
| V1 mount roll +1 degree | +0.27 (+0.17) | +2.55 (+1.05) | +2.27 (+2.90) |
| V2 mount roll -1 degree | +0.22 (+0.17) | +2.63 (+1.05) | +2.28 (+2.90) |
| V3 mount pitch 2 degrees less down | +0.62 (+0.17) | +2.40 (+1.05) | +2.34 (+2.88) |
| V4 focal length 664 px (+5 %) | +0.53 (+0.17) | +2.19 (+1.05) | +2.40 (+2.90) |
| V5 pan gain 1.05 | +0.31 (+0.17) | +2.26 (+1.05) | +2.38 (+2.90) |
| V6 no IMU (the positive control) | +83.7 | +23.1 | +66.1 |

* **Declared:** the camera is not the cause if V1 to V5 move each sum by under 0.1 degree and leave the gyro part as it is. V6 must move it by over 0.5.
* **Measured:** the gyro part did not move (0.02 at most), so the one-signed part is out of the camera's reach. The sums did move, by up to 0.38 degree
  (seed 3, roll -1 degree), all of it in the bias part. So the first half of the prediction was wrong in size. The camera reaches the drive's heading through the bias
  the filter learns at rest: the frames it calls still (the rest lock follows the model's speed, which the floor fit feeds) decide which gyro readings become
  the bias. Those moves have either sign and leave every run positive. V6 shows that the measure would see the camera if the camera carried the heading.

## A side finding: the twin body creeps while it is held still

With no shake (novib), the filter's learned bias sits 0.0067 degree/s above the true bias on average. That is the -0.030 a drive above. While the filter
held the body still and the wheels were off, the twin's body turned +0.0036 degree/s (14.6 degrees over 4059 s). The filter learns the bias in those rows, so
the creep goes into the bias, and that accounts for about half of the offset. The creep's sign follows the run (-0.0026 degree/s on fix-old, -0.0002 on
fix-new), and it is the opposite sign to the old mast's excess and about half its size. Not followed up: it is a few hundredths of a degree a drive, and
probably the twin body's contacts settling.

## What it means for the real rover, and the new head

* The five numbers came from the twin, so the real-rover candidates were tested in the form the twin has them. The weak right wheel is in every shaken set. The
  camera's mount and lens were tested as settings in the replays. None of them is the cause.
* A real gyro's shake also comes back, and in this filter the heading takes the return wherever the body is not held still. The estimate's heading in the
  2.5 s after a drive follows the gyro's return with a slope of 0.84 (old), 0.89 (new), 0.71 and 0.56 (cam267). The cam267 runs use the real rover's
  odometry profile, and their per-drive mean is 0 too. So the same zero-mean term, about 0.2 degree a drive, should be there on the real rover. Which rows a real recording books it to depends on when the filter holds still, so a split like
  `pose_error_split.py`'s gives it a sign per run by chance, on either mount.
* The new head has no IMU at present (#240). Its drive heading is the camera's, so none of this applies to it until the replacement IMU is fitted. When it
  is, expect what the twin shows on every camera: about 0.2 degree a drive, of either sign. That adds up to about a degree in a run of 25 drives.
* What #226 can drop: the old mast's one-signed drive heading. To tell a per-drive mean of 0.05 degree from 0 on the twin (2.5 se) takes about 100 drives,
  that is 5 runs. A pattern in five run sums is not evidence of a mount effect.

## Not proven

* The true bias is estimated, not read. The split between the bias part and the gyro part carries about 0.009 degree/s of uncertainty a rest. The totals do not.
* The old mast's per-drive +0.049 ± 0.019 is 2.6 se from zero. With five more old-mast seeds (a batch for a time when simulators may run) it should fall
  toward 0. If it stays above 0.04 at 10 seeds, this verdict is wrong and the mount does reach the twin's drives somehow.
* Two of the four shaken sets have bias parts 3 se from zero, with opposite signs (cam267 lab +0.020, doorway -0.022). The bias learned at rest has a
  per-world offset of a few thousandths of a degree a second, which this record does not explain.
