# 2026-12-22: the gains' stall window on the real floor's recordings (rover-bot#149)

PR #282 holds the odometry's wheel gains while the forward measurements read under 0.3 of the motor model's travel over their last six frames
(`gain_stall_share`), and undoes what those frames taught ([2026-12-21-final-leg-stall.md](2026-12-21-final-leg-stall.md), change 4). It was made for the
twin's held body. On the real rover, which has no sonar, it acts on the camera's floor fits alone. This checks it on every recording of the real floor.

## Result

- **It fires rarely, and mostly not on a stall.** 19 firings in 71.6 min of straight driving (0.27 a minute): 6 real stalls, 11 with the body moving (slow
  creeps and starts), 2 undecided.
- **The false firings do no material harm.** On the 94 recordings with no stall and no sonar the window changes 8; the end pose moves 33 mm at most (in 24 m
  of path), and the path summed over all 94 is 339.05 m with it and 339.08 m without.
- **It caught 6 of the 9 real stalls known in the recordings.** The 3 it missed were at low drive, where the window has too little travel to judge. They
  cost the gains 0 to 2.7 %, the same with the window as without it.
- **On the real floor the window is nearly redundant.** In the real stalls the fits do read rest, so the older rules (a still fit, STUCK) already hold the
  gains. The window kept the gains from a wrong lesson in two stalls of the nine, both in one recording.
- **No behaviour is changed.** The replay tool can now show the window and switch it off.

## Method

All 113 recordings in mira's `~/rover-data/recordings` that hold frames (2026-12-06 to 12-12, old mast; a few short bench ones among them) were replayed with `slam-replay`: main's filter at
84df54c, `pi/rover.conf`, each recording's own mount, floor scale 1.15. 99 of them have the wheels driven: 104.2 min driven, 71.6 min of it straight
(the motor model over 0.02 m/s), 28.4 min in frames that could teach the gains. Each was replayed with the window on and off
(`--odom-param gain_stall_share=0`). The replays are offline; no picture was opened.

New in `slam-replay`: `--stall FILE` writes the window for every frame (held or not, whether the frame could have taught the gains but for it, the travel by
the model and by the measurements), and `--odom-param` takes `gain_stall_share`, `gain_stall_window_s`, `gain_stall_min_m` and `gain_stall_frames`. The
filter reports these numbers in `OdomOut`; what it computes is unchanged.

**What judges a firing.** Not the fit's forward reading, which is what fired. Over the frames of the window, and again over the hold's first half second:

| verdict | rule |
|---|---|
| stall | the gyro turns under 0.05 degrees a frame and the whole picture shifts under 0.6 px (medians), in either span |
| moving | the gyro turns 0.05 or more, the picture shifts 0.6 px or more, the gyro's 1.5 to 6 Hz band is at 0.016 rad/s or more (the level of a rolling body, `2026-12-07-imu-motion-witness.md`), and STUCK is not up |
| undecided | anything else |

The gyro is independent of the camera. The picture's shift is not: it comes from the same frames, though from all the points and not the floor fit. "Moving"
means that the body moved. It does not say how fast it went forward: a body creeping round one wheel is moving too.

**Real stalls, found the other way round.** Every stretch of 0.5 s or more with the wheels driven straight, the picture's shift under 0.3 px and no turn by
the gyro; the stalls labelled in `2026-12-07-imu-witness-labels.csv`; the three push stops in the runs' records; and the two stalls of 163525, seen when its
frames were read (too broken up by twitches for the 0.3 px rule).

## 1. The firings

`fit/model` is the window's ratio when it fired; `could teach` is the held frames that would otherwise have been open to teach the gains.

| recording | at, s | held, s | could teach | fit/model | gyro, deg/frame | shift, px | verdict |
|---|---|---|---|---|---|---|---|
| 20261211-163525 | 293.21 | 1.33 | 3 | 0.04 | 0.15 | 0.9 | stall: starting a leg, 1.1 s (still in the hold's first half second) |
| 20261211-163525 | 295.54 | 0.60 | 2 | 0.01 | 0.03 | 0.2 | stall: the back-off after it |
| 20261211-164031 | 4.27 | 2.07 | 0 | -0.05 | 0.05 | 0.4 | stall: driven back, did not move |
| 20261211-210945 | 97.78 | 0.87 | 0 | 0.03 | 0.00 | 0.1 | stall: the known push stop |
| 20261212-171035 | 191.50 | 0.93 | 0 | -0.01 | 0.00 | 0.1 | stall: the run's push stop |
| 20261212-211813 | 441.37 | 1.73 | 4 | 0.01 | 0.00 | 0.1 | stall: the run's push stop |
| 20261210-003452 | 191.22 | 0.20 | 0 | 0.26 | 0.18 | 0.9 | undecided: turning slowly, STUCK up just before |
| 20261212-211813 | 335.85 | 0.20 | 3 | 0.27 | 0.24 | 1.7 | undecided: the same |
| 20261210-185958 | 133.64 | 0.27 | 2 | 0.23 | 0.07 | 1.1 | moving (a start) |
| 20261210-190556 | 344.52 | 0.20 | 0 | 0.27 | 0.25 | 2.2 | moving (a start) |
| 20261210-210038 | 111.58 | 0.40 | 4 | 0.20 | 0.48 | 3.8 | moving |
| 20261210-211543 | 64.79 | 0.47 | 0 | 0.24 | 0.21 | 2.5 | moving |
| 20261210-223003 | 181.03 | 0.60 | 9 | 0.29 | 0.45 | 2.7 | moving |
| 20261210-224504 | 140.97 | 0.47 | 5 | 0.22 | 0.28 | 1.6 | moving |
| 20261211-164313 | 283.94 | 0.27 | 4 | 0.15 | 0.13 | 0.9 | moving |
| 20261212-170222 | 151.44 | 0.13 | 2 | 0.29 | 0.28 | 2.1 | moving (a start) |
| 20261212-170222 | 260.02 | 0.87 | 11 | 0.30 | 0.23 | 1.9 | moving |
| 20261212-171035 | 94.38 | 0.27 | 0 | 0.20 | 0.54 | 3.4 | moving (a start) |
| x-a | 11.53 | 0.20 | 0 | 0.17 | 0.49 | 4.4 | moving (a reversal: the window still held the forward drive) |

The two groups are far apart. The six stalls read -0.05 to 0.04 of the model; the other thirteen read 0.15 to 0.30. The false ones are creeps near the
breakaway level: the model, its gains near the top of their band, expects about 0.1 m/s, and the fit, which is known to read a creep about half short
(`2026-12-09-false-stuck.md`), says 0.02 to 0.04. The 11 moving firings held the gains for 4.2 s in all, 37 frames of which could have taught them.

## 2. On against off

| recordings | how many | changed | path on / off, m | end pose apart, max | apart anywhere, max | gains apart, max |
|---|---|---|---|---|---|---|
| no real stall, no sonar | 94 | 8 | 339.05 / 339.08 | 33 mm | 34 mm | 12.5 % for a moment, 4.8 % at the end |
| a real stall, no sonar | 6 | 2 | 31.63 / 31.63 | 8.5 mm | 11 mm | 25 % (163525, below) |
| the sonar was used (2026-12-07 and before) | 13 | 6 | 12.60 / 12.44 | 15 mm | 32 mm | 9.7 % |

- The median end-pose change of the 8 changed free recordings is 14 mm. The largest change anywhere is 0.5 % of the path driven (28 mm in 5.6 m, 211543).
  The drift that home fixes have shown on this floor is 2.5 to 9 % of the path (`2026-12-11-pinned-drift.md`).
- Nothing in these recordings says which of the two poses is nearer the truth: the differences are far under what the home fixes or the place matches resolve.
- In 163525 the window did what it is for. Without it the left gain falls from 0.165 to 0.146 in the first stall (11 %) and to 0.133 in the back-off that did
  not move (another 9 %), and ends the recording there. With the window it stays at 0.165.
- The sonar recordings change mainly through #282's other rule (the sonar teaches only when the window can judge); in 5 of the 6 the window never fired. The
  rover has no sonar now.

## 3. The real stalls

| stall | s | motor model, mm | pose moved, mm | STUCK after, s | window | gains, on / off |
|---|---|---|---|---|---|---|
| 163525, 292.7 s | 1.1 | 167 | 19 | 0.1 (let go 0.2 s later) | held | 0 / -11 % |
| 163525, 295.1 s | 0.9 | 123 | 8 | 0.4 | held | 0 / -9 % |
| 164031, 4.0 s | 2.2 | 318 | 7 | 0.6 | held | 0 / 0 |
| 210945, 96.9 s | 1.1 | 108 | 5 | 0.7 | held | 0 / 0 |
| 171035, 191.1 s | 0.6 | 72 | 7 | 0.6 | held | 0 / 0 |
| 211813, 440.6 s | 1.1 | 134 | 2 | 0.3 | held | 0 / 0 |
| 214519, 339.7 s (a back-off at level 0.40) | 0.6 | 46 | 0 | 0.3 | **missed**, 31 mm in the window | 0 / 0 |
| floor-03, 98.5 s (the head sweeping) | 10 | 343 | 109 | 1.8 | **missed**, 16 mm at most | -2.7 / -2.7 % |
| floor-02, 38.4 s (a weak label) | 1.5 | 52 | 23 | 1.2 | **missed**, 15 mm | 0 / 0 |

**Why it misses:** the window must hold 40 mm of the model's travel (`gain_stall_min_m`) in six frames. At 15 frames a second that needs the model at
0.1 m/s or more. At level 0.40 the model expects about 0.06 (the median), 25 mm in six frames. So the window can judge only 28 % of the straight driving, and
40 % of the frames that can teach. The other labelled stalls (9, in floor-04, floor-06 and starts-fwd-rev) are blocked pivots or drives the model expects no
forward motion from: there is nothing for the window to judge and nothing teaches the gains. Two more still stretches in floor-04 (37 and 41 s) have no gyro
and are left out as undecidable.

## 4. Why nothing is changed

The misfires are most of the firings, but they change the pose by a tenth or less of its usual drift, and the hold on a creep is not plainly wrong:
near the breakaway the gains and the deadband describe the wheels poorly, and the gains go on learning once the rover is up to speed. Two things found, left
as they are:

- **0.2 in place of 0.3** keeps all six stalls and leaves 2 other firings of 13 (164313 and x-a), on these same recordings. It would be chosen after
  seeing the data, from six stalls, and the twin's held body, which 0.3 was set on, was not run with it. It needs that batch first.
- **The hold can outlast the stall.** Once held, a window with under 40 mm of travel in it stays held, even when its fits read the body moving. After the push
  stop of 211813 the hold went on for about 0.8 s of a back-off whose fits read more than the model's travel. By the code, a stall followed without a stop
  by a drive at level 0.40 would keep the gains held for that whole drive. Any stop of the wheels ends it, and a push stop or a back-off is followed by one; no
  longer case is in the recordings.

## A stall in the blind last 0.6 m of the final leg (rover-bot#149, Next 5)

From the code and the stalls above; nothing was built.

- **The wheels cannot show it.** The gearmotors have no encoders (`design.md`): what the filter knows of the wheels is the commanded PWM and the pack's voltage.
- **The gyro can, slowly.** Its band under 0.008 rad/s for 1 s, after 1.5 s of driving, raises STUCK with no help from the camera (`imu_rest_rms`,
  `imu_rest_quiet_s`, `imu_rest_drive_s`). The band looks back half a second, so that is about 1.5 s into a stall. The twin has this witness off.
- **On the real floor the camera already shows it.** What is out of sight in the last 0.6 m is the marker, not the floor. In the first seven stalls of the
  table STUCK rose 0.1 to 0.7 s in, and the pose moved 0 to 19 mm where the model had 46 to 318 mm. The pose does not run on, so the stall does
  not cut the leg short. (With the head sweeping, floor-03, it took 1.8 s and the pose ran on 109 mm in 10 s.) The case left is a body that is held but shakes, as the twin's was, or a floor the fits cannot read; there only the gyro is left,
  and a shake keeps its band loud. No such stall is in these recordings.

So the statement in the 2026-12-21 record, that a stall there is not seen, is the twin's case.

## Limits

- All of this is the old mast. The new head's camera is 46 mm lower and no drive with it is recorded here. As a stand-in, the floor scale was set to 1.00 and 0.85 (the fits
  reading shorter still): 12 and 9 firings, 6 and 4 of them stalls, so shorter fits do not bring more false ones. The gains then settle lower and the
  model expects less.
- Each replay starts a fresh filter. The live filter carried its gains from one run to the next within a service instance.
- Six caught stalls are few, from two days of driving (recordings of 2026-12-11 and 12-12).
- The verdict's thresholds were set after looking at the first few firings' frames.
- "Undecided" and "moving" do not measure the forward speed. How far short the fit read in those creeps is not known.

Tables and scripts: mira `~/rover-data/analysis/2026-12-22-stall-window-real/` (`scripts/01_replay.sh` to `07_free.py`; `judge-on.csv`, `stalls.csv`,
`compare-on-off.csv`, `free.csv`; the replays' per-frame CSVs in `on/`, `off/`, `share20/`, `scale1000/`, `scale850/`).
