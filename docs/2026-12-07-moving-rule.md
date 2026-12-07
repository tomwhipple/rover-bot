# The "moving" rule, judged on the real recordings (rover-bot#46), 2026-12-07

Question: the explorer learns a breakaway floor at the first tick the rover is "moving" (the filter's speed over 0.03 m/s, or turn rate over 0.07 rad/s the right way,
on 2 pose frames in a row, no STUCK). On one real stall (`floor-03`, forward 0.35) the filter reads v over 0.03 for a run of frames while the body sits, which teaches a floor too low
([surfaces](2026-12-07-surfaces-and-breakaway.md), [layers](2026-12-07-layers-on-the-bus.md)). A longer streak delays real starts (about 0.017 of learned floor a frame). Is there a rule
(distance moved, gyro agreeing, the front end's own quantities) that is better on real data, judged on real starts? **Everything here is replay; the rover was off.**

**Result: no. Nothing tried is clearly better than the current rule on the real recordings, so the explorer's behaviour is unchanged.** What is added is the evidence, and a gate test
that pins what the current rule does on the real stall and on five real starts, so a better rule has something to beat.

## 1. The labelled set

Source: `floor-02`, `-03`, `-04-pivots`, `-05-straight`, `-06-wander50`, `wheels-up-03`, `bench-check`. A drive is a run of non-zero Intent commands of one kind (a gap of one frame is bridged);
70 drives. Evidence, none of it the odometry filter's:

* **Translation (forward, reverse):** vertical phase-correlation shift of the image's floor strip between consecutive frames, on frames where the head is still (|pan change| under 0.3 deg),
  8.45 mm per pixel (fitted to the front end's floor fit, r = 0.92); the sonar at head 0 before and after; for floor-03's stall the **lab camera** (looked at: the rover stands in the same place from
  98.3 s to 105.5 s, `pictures/floor03-stall-lab.png`).
* **Rotation (pivots):** the raw gyro; where the gyro is absent (it drops out at the higher levels), the far strip's yaw with the head's pan taken off.
* **A trap found on the way:** in floor-02, -03 and -06 the console ran a pan scan (head +-4 deg a frame) during the forward drives. A head sweep shifts the floor strip's image by +-0.9 px a frame
  (about 10 mm: the camera's roll against the pan axis), the same size as a slow rover's own motion. So those drives are tier B: moved or not from the still frames and the sonar, **no start time**.
  The explorer holds the head still during a leg (sweeps are at stations), so the sweep is not the live situation.
* Tier A = head still through the drive; a start time is read (first frame whose cumulative evidence is over 3 mm, or 1 deg). "From rest" = no wheel PWM and no body motion for 0.4 s before.

| label | n | what |
|---|---|---|
| moved, from rest, tier A, start time read | **35** | 28 pivots, 7 straight |
| moved, other (reversals straight after a forward, head sweeping) | 9 | no start time |
| stalled / did not move | **8** | floor-03 forward 0.35 (lab camera confirms), floor-04 left 0.35 (gyro 0.9 deg while the right pivot at 0.35 turned 29 deg), floor-06 left 0.45 pulses x5 (gyro 0.3 to 1.3 deg), floor-02 reverse 0.35 (tier B, weak) |
| wheels-up (body still) | **4** | wheels-up-03 forward, reverse, left, right at 0.30 |
| ambiguous (turned 1.5 to 4 deg, or too short, or the images disagree) | 14 | not used |

By kind and level (all drives): forward 0.30 (wheels-up) 1, 0.35 6 (1 stall), 0.45 1, 0.49/0.50 4, 0.55 1, 0.70 1; reverse 0.30 1, 0.35 6, 0.45 1, 0.50 3, 0.55 1, 0.70 1; left 0.30 1, 0.35 1 (stall), 0.45 32,
0.55 1, 0.70 1, 0.90 1; right 0.30 1, 0.35 to 0.90 one each (0.35, 0.45, 0.55, 0.70, 0.90). **Thin spots:** straight real starts from rest are 7, one a level (0.35 to 0.70, floor-05 only, all on the
floor where 0.35 moves); the only true carpet stall is one; no real start that needed a raised level exists at all, because the console never raised any. `bench-check` has no drive commands (20 s of
bench idling), so it adds nothing. **How sure:** pivots by gyro, the clearest; straight starts at the frame level (+-1 frame, 0.067 s); the stall is by the lab camera and two images.
I looked at the frames at the labelled starts of floor-05 forward 0.35 (`pictures/floor05-start-035-fwd.png`: the scene shifts from the second frame after the command), floor-04 left 0.45
(`floor04-start-045-left.png`: turning from the first frame after the command) and the stall (`floor03-stall-a.png`: the head's sweep, the body not moving); I did not look at the pulse set
(`floor03-pulse-045-left.png` is saved).

What the real starts say, that the study before this did not have: **the rover moves at once at the commanded level in every tier-A start** (first frame after the command, 0.07 s), at 0.35 on floor-05
as at 0.70, and the forward starts are stick-slip (v alternates 0.18, 0.00, -0.07, 0.11 m/s, 87 mm over 1.9 s at 0.35). Only the floor-03 carpet did not move at 0.35.

## 2. The candidates

Replay of the filter's recorded v, w, STUCK, pose (`slam-replay --odom`) and the front end's quantities, per drive, first 3 s. NEG = the 12 drives that did not move (8 stalled + 4 wheels-up; floor-02 reverse included).
"Floor taught" is the real Breakaway's first learning (asked level plus the raise earned, as `whatif_streak.cpp`; the recording does not answer the raised level, so it shows the first false learning). Real starts:
28 pivots, 7 straight; delay is from the true start; ">0.4 s" counts starts the rule hears after the controller's 0.40 s wait, which makes it learn a floor the rover never needed; "overshoot" is the mean floor taught
over the real starts above the level asked (0 when learned nothing).

| rule | NEG false | floor taught | pivots: missed | delay med/max s | >0.4 s | straight: missed | delay med/max s | >0.4 s | overshoot |
|---|---|---|---|---|---|---|---|---|---|
| **current, streak 2** | 1/12 | 0.50 | 2 | 0.00/0.07 | 0 | 0 | 0.13/0.27 | 0 | 0.000 |
| current, streak 4 | 1/12 | 0.55 | 3 | 0.13/0.20 | 0 | 0 | 0.33/0.67 | 2 | 0.004 |
| current, streak 8 | 1/12 | 0.60 | 18 | 0.33/0.47 | 10 | 4 | 0.93/1.13 | 3 | 0.032 |
| current, streak 12 | 0/12 | - | 19 | 0.60/0.73 | 9 | 5 | 1.23/1.40 | 2 | 0.054 |
| pose moved D10 mm / 2 deg in W4 | 1/12 | 0.55 | 2 | 0.00/0.07 | 0 | 0 | 0.13/0.40 | 0 | 0.000 |
| pose D20 / 4 deg, W8 | 1/12 | 0.55 | 4 | 0.07/0.13 | 0 | 0 | 0.27/0.53 | 2 | 0.003 |
| pose D30 / 6 deg, W4 | 0/12 | - | 4 | 0.13/0.20 | 0 | 3 | 0.63/1.00 | 2 | 0.007 |
| pose D30 / 6 deg, W8 | 1/12 | 0.60 | 4 | 0.13/0.20 | 0 | 0 | 0.40/1.00 | 3 | 0.013 |
| pose D50 / 10 deg, W8 | 0/12 | - | 15 | 0.20/0.33 | 1 | 3 | 0.73/1.40 | 4 | 0.022 |
| gyro over 4 or 8 deg/s x3 (pivots), else streak 2 | 1/12 | 0.50 | 3 | 0.07/0.13 | 0 | 0 | 0.13/0.27 | 0 | 0.000 |
| front-end floor fit D10 mm, W6, 30 inliers, head still | 0/12 | - | 19 | 0.07/0.27 | 0 | 2 | 0.00/0.93 | 1 | 0.011 |
| front-end floor fit D20, W8, 45 inliers | 0/12 | - | 22 | 0.17/0.40 | 3 | 7 | - | 0 | 0.025 |
| streak 2 AND pose D10 W8 | 1/12 | 0.55 | 2 | 0.00/0.07 | 0 | 0 | 0.20/0.40 | 0 | 0.000 |
| streak 2 AND front fit D10 W6 | 0/12 | - | 19 | 0.07/0.27 | 0 | 2 | 0.13/0.93 | 1 | 0.011 |

(`odom/`, `rules_table.txt` and the scripts are in `~/rover-data/maps/2026-12-07/moving-rule/`; "missed" within 3 s of the command. "Missed" pivots are mostly 0.33 s wander pulses: a rule that needs 12 frames or a large
turn cannot see a pulse that is over before it can.)

Reading it:

* **The false "moving" is one drive.** 11 of the 12 not-moving drives, wheels-up included (the filter's v is 0.000 there), are already read correctly by streak 2. The floor-03 stall is the one failure, and it
  comes with the head sweeping.
* **What removes that one drive costs real starts.** Streak 12, pose D30 over W4 and the front end's floor fit all clear the stall; each misses 2 to 5 of the 7 real straight starts or most pivot pulses, or hears a start
  0.6 to 1.4 s late. The straight starts are stick-slip: v sinks under the threshold between lurches, so a long streak breaks, and a 4-frame pose window of 30 mm is more than the rover moves in 0.27 s at 0.35.
  The stall's false slide (35 mm, 9 deg, v up to 0.11 m/s over 0.73 s) is the same size as those real starts, so **the data cannot separate a displacement rule from the current one on the filter's pose**: it is the same
  quantity. The gap D30/W4 finds is one frame wide.
* **Gyro agreement** does not help on this data: the gyro rule (pivots) loses 1 more pulse than the filter's own turn rate and removes nothing, because no pivot was falsely read as moving. For a forward drive the gyro says
  nothing about distance (the stall's own gyro read -7 deg of yaw, the same as real forward starts).
* **The front end's floor fit** separates the stall because it is blind while the head sweeps (head-still gate): on the 4 head-sweeping real forward drives it first answers at 2.6 s and 2.8 s, or not at all.
  On the explorer, which never sweeps during a leg, it would see, but then the stall that it clears was not an explorer situation. On the head-still real starts it misses 2 of 7 straight (it has no motion for a frame or two).
* **Why the false run happened:** the filter's v in the stall (0.06 to 0.11) follows the motor model's target speed while the floor fit reads -5 mm a frame the other way, during the head's sweep (the floor fit is
  spoofed by the sweep, +1 px; the filter has little to go on). So a rule that checks the measurement, not the filter's smoothed state, is the better idea, but only where the head is still, which the explorer's legs are.
* **A correction to the earlier what-if:** `whatif_streak.cpp` (and the table in the layers record) counted |v| over 0.03, so a reverse blip (v = -0.036 at 99.12 s, -0.037 at 99.32 s) started a run. The explorer's rule is signed.
  With the signed rule the stall's streak 2 teaches 0.50 (not 0.45), streak 4 0.55, 8 0.60, 12 nothing. The ordering of the earlier table holds; the floors are 0.05 higher at 2.

## 3. What is chosen, and what it costs

**No change to the explorer.** Streak 2 stays: no start delay (median 0 to 0.13 s), no spurious learning on real starts, one false learning on one head-sweeping stall in 12 not-moving drives. The twin was not run: nothing
changed (a before/after of the same rule would only measure the twin's noise, and the twin cannot make stick-slip starts). The cost of leaving it: on a stall with a sweeping head, a floor 0.15 above the level asked can be learned
(0.50 from 0.35); the controller's relax (-0.02 per easy start) takes it back, and a second drive on the same carpet that moves finds the right level and averages (learn 0.5).

**Test added** (`pi/slam/test_moving_rule.cpp`, in `slam-cv-test`; clips `pi/slam/testdata/real-start-035` (floor-05 1.4 to 4.6 s, 1.2 MB) and `real-pulses` (floor-03 53 to 59.4 s, 2.0 MB), with the existing
`real-stall`, `real-straight`, `real-pivots`): the current rule's measured behaviour is pinned as the baseline: on the real stall the controller learns 0.50 / 0.55 with a streak of 2 / 4 and nothing at 12; on five real starts
(forward 0.35 and 0.45, left and right pivots 0.45, a left pulse) the rule says "moving" within 0.27 s of the command and the controller learns nothing. A better rule has to keep the second and improve the first.

## 4. What recording would settle it

* **Starts on the carpet that does not move at 0.35** (the floor-03 carpet, or the one the explorer will run on), driven by the explorer's ladder or a console ramp (0.35 to 0.7 by 0.05 every 0.2 s), head still, **10 forward,
  10 reverse, 10 left, 10 right**: with the lab camera and the head still the start is a clean frame-level label, and the rover's stick-slip at the breakaway level (the part this data lacks) is seen.
* **10 stalls on that carpet with the head still** (command 0.35 held 2 s, then released), a few with the pan scan too, to see whether the false run needs the sweep. If it needs the sweep, there is nothing to fix in the explorer.
* A floor fit with the **head still** on a real stall, to see whether the front end's translation (the rule that did clear the stall) is quiet then.
* Gyro-absent starts at 0.55 and above (the gyro drops out there, in floor-04) so a pivot rule can be judged without it.

## Not here

A `MotionSeen` header and conf keys were not built: no candidate was clearly better, and the explorer is being changed in parallel (`feat/46-explorer-gyro-dropouts`). The study's scripts are in
`~/rover-data/maps/2026-12-07/moving-rule/scratch/` (not in the repo): `image_signals.py` (the images), `label2.py` (the labels, `odom/drives.json`), `evalrules.py` (the table).
