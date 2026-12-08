# The IMU as a witness of rest and motion (rover-bot#42)

Question: the camera is marginal (neither tracking nor lost) and the rover pushes against something the sonar does not see. Nothing says it
stopped (docs/2026-12-07-false-stuck.md, the STUCK rule of #114 needs positive evidence of rest). Does the BNO085, which does not depend on
what the camera sees, say so? Answered on the recordings of 2026-12-05 to 12-07 before any filter code was written. Tools: `sim/imu_witness.py`
(loader, feature), `sim/imu_witness_labels.py` (labels), `sim/imu_witness_study.py` (every number and figure here; run it with
`/usr/bin/python3 -I sim/imu_witness_study.py OUTDIR --labels-csv FILE`), tests `sim/tests/test_imu_witness.py`. The labelled intervals are in
`docs/2026-12-07-imu-witness-labels.csv`.

## Conclusion

| Use | Verdict |
| --- | --- |
| (a) evidence of REST while driven (ends a push) | **Usable, with a limit.** Held-out false alarms: 0 of 257 moving windows, 0 of 36 moving runs. Slow: about 3.7 s after the drive starts (1.5 s drive guard, a second of quiet after the strain). Proven on ONE real loaded stall. |
| (b) evidence of MOTION while the camera is marginal | **Usable as a witness, not wired in.** Every moving window (creep, cruise, pivot) is over 0.008 rad/s in the held-out data, but it cannot tell creep from cruise and 54 to 62 % of cruise windows on the old IMU bus are dropouts. |
| (c) contact detector (the pulse) | **No.** A commanded stop makes as big a pulse as the one candidate contact. |

What this rests on, stated plainly: the held-out STALLS are short pulses at PWM 38 to 52 on carpet. Only 6 of their 30 windows are quiet, and
no pulse is long enough for the rule to fire. The loaded-stall evidence is floor-03 (train): the rover at PWM 52 for 10 s, not moving (owner and
lab camera), the gyro band reads 0.002 for 7.3 s. There is no high-PWM push or wall data. A wall push at full level has not been recorded.

## Data and labels

Recordings: tape-leg2,3,5,6,7, x-leg1, x-a, floor-02..06, starts-fwd-rev-01, wheels-up-03. IMU time is rebuilt from the sequence numbers
(packet stamps jitter by the 4 ms poll). Split by recording: TRAIN floor-02, floor-03, floor-05-straight, tape-leg2,3,5; TEST (never used for any
threshold) floor-04-pivots, floor-06-wander50, starts-fwd-rev-01, tape-leg6,7, x-a, x-leg1, wheels-up-03. Wheels-up exists only in TEST.

Labels, by whose they are:

* **Mine, by rule from the State stream:** rest (PWM off at least 1 s after a drive, pan still), head sweeping (pan moving, PWM off), the start and
  end of each drive (PWM non-zero), wheels-up (all of wheels-up-03's drives), pivots (wheels of opposite sign), the pulse level and the pack volts.
* **Mine, from existing sources:** creep versus cruise of the floor runs from the filter's camera speed (a weak label; the taped legs and x-a are
  not split this way).
* **Documented, not mine:** floor-03's stall 98.3 to 105.5 s (the owner's note, the lab video, docs/2026-12-07-moving-rule.md); x-a's creep of 3 to
  5 cm/s (docs/2026-12-07-false-stuck.md); the tape legs' motion (truth.md); starts-fwd-rev-01's pulses that do not move (the moving-rule doc).
  I did not extract new video labels: the lab-video crops of floor-03 were unusable.

The `source` column of the CSV says which is which.

## What the signals look like

![spectra](img/imu-witness-psd.png)

The gyro at rest reads exactly 0 (BNO stillness), so rest is not a noise floor to beat: the band is flat zero. Moving (creep, cruise, pivot)
puts 1 to 6 Hz energy 20 to 1000 times over everything else: the body rocks on the carpet. The motors alone (wheels in the air, head sweeping,
a stalled drive) put a flat 0.002 rad/s in that band, above rest and an order of magnitude under moving. The accelerometer has the same order but is
noisier and has a 50 Hz motor line; the gyro's 1.5 to 6 Hz band is the best single feature (accelerometer band energies, per-axis variances, pitch
rate: all separated worse or equal, see the study script). The sampling limit (100 Hz, Nyquist 50) does not matter: the useful band is under 10 Hz.

**Feature:** gyro, high-pass 1.5 Hz then low-pass 6 Hz (one biquad each, Q 0.7071), per axis, squares summed over three axes, rms over 0.5 s.
THETA = 0.008 rad/s.

![traces](img/imu-witness-traces.png)

Top: floor-03. The strain at the start of the drive (the wheels pulling, the body twitching) holds the band up for about 2.5 s, then it falls to
0.002 and stays there to the end of the 10 s drive. Middle: x-a's creep (3 to 5 cm/s) never goes below 0.02. Bottom: starts-fwd-rev-01's 1 s
pulses: the quiet ones (no motion) have a 0.01 strain bump of under a second.

## Held-out numbers (0.5 s windows, THETA = 0.008 rad/s)

Share of windows quiet (under THETA), Wilson 95 %:

| class | split | windows | dropout | quiet share |
| --- | --- | --- | --- | --- |
| rest | test | 2103 | 4 % | 99.3 % (98.8 to 99.6) |
| head sweeping | test | 956 | 8 % | 99.9 % (99.4 to 100) |
| wheels up | test | 41 | 10 % | 100 % (90.6 to 100) |
| stall (pulses at PWM 38 to 52) | test | 30 | 0 % | 20 % (9.5 to 37) |
| stall (floor-03, 10 s) | train | 105 | 10 % | 76.6 % (67 to 84) |
| creep | test | 57 | 0 % | 0 % (0 to 6.3) |
| cruise | test | 247 | 54 % | 0 % (0 to 3.3) |
| pivot | test | 112 | 23 % | 0 % (0 to 4.3) |

![distribution](img/imu-witness-dist.png)

ROC, moving (creep, cruise, pivot) against stalled windows: held-out AUC gyro 0.989, accelerometer 0.977 (train 0.911 and 0.958: floor-03's
strain and the creeps overlap). At THETA the false alarm (a moving window called quiet) is 0 of 257 and the hit (a stalled window called quiet) 20 %;
at 0.015 the false alarm is 1 % and the hit 63 %. Per contrast, held-out gyro AUC: moving against rest 1.000, against head sweeping 1.000, against
wheels-up 1.000; stall against rest 0.992, against head 0.958, against wheels-up 0.963 (so a stalled drive is
slightly louder than rest, and is not separable from the motors-only classes: the band says "no rolling", not "stalled").

![roc](img/imu-witness-roc.png)

Window length: 0.3 s AUC 0.982 (a false alarm 0 of 314), 0.5 s 0.989, 1.0 s 1.000. Shorter windows are not worse at the threshold; the rule
below counts consecutive 0.5 s windows.

### Drive level and pack voltage

![level](img/imu-witness-level.png)

Spearman of the band rms with the PWM level and the pack volts, within a class: stall level -0.04, pack -0.25 (levels 38 to 52, 12.1 to 13.0 V:
the stalled band does not depend on either); creep level +0.76, pack -0.72 (levels 52 to 100); cruise level +0.13, pack +0.13; pivot level
+0.55. Moving gets louder with the level; the stalled floor does not. The two are separated at every level and voltage in the data. Levels over
52 on a stall are not in the data.

### Latency and dropouts

The rule per labelled run (quiet windows in a row for T s, drive at least 1.5 s):

* floor-03 stall (train): fires at 3.7 s after the drive starts (T 1.0 s); the camera's rule fires at 1.7 s when the camera is good.
* wheels-up-03 (test): fires at 1.5 s, the guard (the first quiet window; a wheels-up rover is at rest, STUCK is right).
* 36 held-out moving runs, 14 train moving runs: 0 fired.
* floor-02's and floor-04's and starts-fwd-rev-01's pulses (1.0 to 1.5 s): never quiet long enough, by design.

Dropouts: the old IMU bus (12-05/06 recordings) loses 0.3 s or more at every motor start (hub resets; docs/2026-12-07-imu-own-bus.md) and
54 to 62 % of the cruise windows there are not whole. A window that is not whole is not evidence of anything: the filters restart after a gap of
over 50 ms and the 0.4 s settle follows; a window needs 80 % of its samples and no hole over 3.5 samples; the quiet count restarts at one.
The 12-07 bus is clean (x-a, x-leg1, tape legs: dropout 0 to a few %). On floor-03 the hub reset at the motor start (100 to 101 s) delays the
count; the camera fires first anyway.

### Contact (c)

Peak of the accelerometer's 1.5 to 20 Hz magnitude in the 0.4 s after the wheels stop, m/s^2: cruise stop 0.90 to 3.78 (median 1.71, n 11),
creep stop 0.70 to 2.33 (0.89, n 8), pivot stop 0.60 to 8.39 (1.25, n 24); the one candidate contact (floor-03's reverse onto the board, ending
at 110.07 s) 2.47. A commanded stop makes pulses as large as the contact, so a matched pulse has no separation. The 8.4 spike is a pivot
stop, not a wall. Not established; it would need recorded wall hits at known times.

## What was added (Part 2): `imu_rest` rule, beside #114's

`pi/slam/imu_witness.hpp` computes the band (about 36 multiply-adds per sample, 3600 a second at 100 Hz, a 256-entry ring, no allocation, no
clock, no FFT). `odometry.hpp`: when the wheels are driven, the pose is not moving by the camera, the gyro and the sonar all say still, and no good fit reads
the body moving, the band under 0.008 rad/s for `imu_rest_quiet_s` (1.0) after `imu_rest_drive_s` (1.5) of drive raises STUCK, flagged
`imu_stuck` in the debug columns (`imu_rms`, `imu_quiet_s`, `imu_stuck` in the odometry CSV). It is one more piece of positive evidence, as
#114's: it never moves the pose. It ends on two good fits that read motion, two frames with the band over 0.016, or the wheels off. It cannot
be the only reason the pose jumps (STUCK only freezes the speed). Config keys `slam_imu_rest_mrads` (8; 0 turns it off) and
`slam_imu_rest_quiet_ms` (1000); the twin profile has it off (the twin's IMU has no vibration).

Not done: (b) is not wired in. The band is over THETA on every moving window held out, but the filter already believes the model's speed when
the camera is marginal, so the rule would change nothing; adding a pose flag bit for it would be a new interface with no consumer. The data
supports it if the explorer wants it.

### Tests

* `pi/slam/test_imu_witness.cpp` and `sim/tests/test_imu_witness.py`: the feature on synthetic signals (3 Hz passes, a turn's 0.3 Hz and 25 Hz tones
  are rejected, three axes add in power, a hole restarts it, the window is not whole across it, the same reference value in C++ and Python).
* `pi/slam/test_odometry.cpp`: quiet band after strain raises STUCK at 2.2 to 2.6 s and by the IMU; not before the 1.5 s drive guard; off when
  the witness is off or the twin; creep and cruise bands, a start that breaks away after 0.9 s, a window that is not whole every 0.8 s: nothing;
  the camera's noise frames do not end it; a good fit outvotes it.
* `pi/slam/test_odometry_real.cpp` on cropped real clips (blind camera = `stuck_min_inliers` 1000, the real frames otherwise):
  `real-stall-imu` (floor-03 97.5 to 105.5 s): camera rule 1.67 s; blind camera, IMU rule 3.73 s, held to the end; blind with the witness off: never.
  `real-x-a-creep` blind: 0 STUCK frames, the longest quiet 0.00 s. `real-starts-low` (starts-fwd-rev-01 3.4 to 8.4 s, the 38 pulses): 0 by the
  IMU (longest quiet 0.27 s); the camera rule flags 34 frames on its own, as before. real-pulses, real-start-035, real-tape-leg6 and 7: 0 by the IMU.
* Replay of all 14 recordings, before and after: pose and STUCK frames identical, 0 `imu_stuck` frames; the taped legs' final x unchanged
  (350.5, 336.5, 363.9, 762.3, 399.3 mm).

### Cost on the Pi

3600 multiply-adds a second in the IMU thread (a few microseconds a second), 256 x 24 B of ring, and a sum of at most 50 entries once a frame.

## What remains

* Record a real push on a wall or a board at PWM 90 or more, with video: the one gap that decides whether the rule's 1.0 s quiet holds at high
  drive. A stalled motor at higher PWM may be louder than 0.008.
* The rule is slower than the camera's (3.7 s against 1.7 s); its value is the marginal camera. The explorer's leg is 7 to 16 s, so it still saves
  most of a push.
* If the wall push turns out loud: **a current sense on the motor supply**. The ATmega's spare ADC pins (A3 on the 5 V row of the A3 to A5 header;
  A0 is the pack, A1 and A2 the sonar; docs/design.md) read a shunt on EXT_PWR's return through an amplifier: a stalled DC motor draws a current
  several times the rolling current, and it says so at once and for any level. Cost: a shunt (0.05 ohm), an op-amp or INA180, three
  firmware lines and a field in the status. Wheel encoders would give the speed itself, but two pairs of pins and a mechanical mount on a rover
  with no room at the gearmotors.
