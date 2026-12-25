# 2026-12-25: why the wheel gains fell in a hold with no range sensor (rover-bot#149)

In the twin's run hold-A 03#2 (2026-12-24, `slam_range_sensor = none`) the odometry's wheel gains fell from 0.088 to 0.061 while the wheels were held. The
next leg's pose read 1.45 times short, and the rover said "parked on the marker" 0.25 m past it (`2026-12-25-held-legs-no-range.md`). PR #282's guard
(`gain_stall_share`) was made to stop such a fall. This record says why it did not. Everything is a replay of recorded inputs: no simulator run, no picture
opened. Scripts and outputs: mira `~/rover-data/analysis/2026-12-25-gains-hold/`.

| question | answer | sure |
|---|---|---|
| Why did the guard not hold? | **It never had enough to judge.** Five floor fits reached the filter in the 4.4 s. Their window held 34 mm of the model's travel, and the guard needs 40. Three of the five taught the gains, each by the step limit | yes: the replay repeats the fall (0.088 to 0.062) |
| How often? | 3 of the 29 recorded holds with `none`: every one in which a fit was used at all. The guard fired in none of the 29 | yes, small sample |
| On the real rover? | **The code path is there, but in no known real stall did it matter**: at most -3 % in 9 stalls. The real profile needs 20 inliers to teach, and real held frames have 27 to 48, enough for STUCK | yes for the old head; the new head is not measured |
| The switches that exist | `gain_fwd_judged` stops it but costs a quarter of the real floor's learning. `slip_stale_s` does nothing here | yes, by replay |

New switch, **off**: `OdomConfig::gain_low_judged`. No twin run has tried it.

## The case, frame by frame

Time is from the start of the hold. "Taught" is the change of the recorded mean gain.

| t, s | fit: inliers, forward, turn | window before the frame | "still"? | taught |
|---|---|---|---|---|
| 0 to 3.05 | 8 to 11, about 0 mm | empties by 1.05 s | on some frames | nothing: a fit needs 12 inliers (`floor_min_inliers`) |
| 3.12 | 12, -0.1 mm, 0.10 deg | 0 entries | yes | 0 |
| 3.19 | 12, -0.3 mm, 0.46 deg | 1, 8 mm | no | 0.0877 to 0.0750 |
| 3.25 | 12, -0.8 mm, 0.68 deg | 2, 15 mm | no | to 0.0633 |
| 3.32 | 12, 0.6 mm, -0.08 deg | 3, 22 mm | yes | 0 |
| 3.39 | 12, 0.4 mm, -0.25 deg | 4, 28 mm | no | to 0.0605, the band's floor |
| 3.45 to 4.4 | 8 to 11 | 5, 34 mm | on some frames | nothing |

Each guard at that moment:
- **The stall window** needs 40 mm of the model's travel (`gain_stall_min_m`) in its last six fits. The model moves 7.9 mm a frame at this level, so six fits
  are needed and five came. The window read -0.3 mm against 34 mm, plainly a stall, but it may not say so. Each lesson also shrinks the model's
  travel (7.9 to 5.8 mm a frame), so the fall itself keeps the window from judging.
- **"The fit reads rest"** holds the gains when the fit shows no motion and no turn. The body did not turn (the gyro: 0.05 deg a frame, median), but a fit with 12 inliers reads
  turns of 0.25 to 0.68 deg a frame out of noise. The limit is about 0.11 (0.03 rad/s). So the three frames were not "still".
- **STUCK** needs fits of 25 inliers, or the front end's "nothing moved". Neither came. No fit in any of the 29 holds had 20.
- **The step limit** (0.2 m/s/V per second) let each frame take 0.013. It was the only bound: the gains' sd was 0.09, because the twin's profile has no cap on it and nothing
  had measured the gains for a long time.
- **SLIP was not set** in this hold, nor in any of the 29. The SLIP latch of `2026-12-24-gains-and-corridor.md` is another fault.

The "2 stalls counted" on that leg are the explorer's (`home_servo_stall_share`, the marker's range against the pose). They hold the leg's scale and tell the odometry nothing.

## How often

Each hold was replayed with the State's range ignored and the gains' sd that the live filter began with. The second row replays the held runs of 2026-12-23 and
2026-12-24, which were driven with the sonar, as if there were none. Those drives would have gone differently, but in the hold the body stands either way.

| held attempts | how many | a fit used in the hold | guard fired | gains fell > 5 % | > 15 % | worst |
|---|---|---|---|---|---|---|
| **recorded with `none`** (arms A, B) | 29 (16, 13) | 3 (3, 0) | **0** | **3** (-11, -15, -31 %) | 1 | -31 % |
| driven with the sonar, replayed without | 154 | 98 | 62 | 42 | 25 | -39 % |

The 154, by what the guard could do:

| in the hold | attempts | fell > 5 % | > 15 % |
|---|---|---|---|
| no fit used | 56 | 0 | 0 |
| fits used, guard never fired (median 2 fits) | 40 | **32** | **21** |
| fits used, guard fired (median 18) | 58 | 10 | 4 |

So the guard works when fits are many, nothing falls when there are none, and **a few fits are the bad case**. Arm B (the cap and both switches) had no fit in any hold, so its "0 of 3 fell" in the
batch says nothing about its switches. Starting the 154 at the prior's sd (0.02) gives the same (43 and 23).

## The real rover

All 113 recordings with frames (old head, 104 min driven) were replayed with `pi/rover.conf`, the State's range ignored.

| known real stall (`2026-12-22-stall-window-real.md`) | frames | inliers, median | frames that taught | gains |
|---|---|---|---|---|
| the seven of 2026-12-10 to 12-12 | 95 | 45 to 48 | 0 | 0 to +0.2 % |
| floor-02, 1.5 s | 23 | 43 | 0 | 0 |
| floor-03, 10 s, the head sweeping | 150 | 27 | 12, all unjudged | -3 % |

- **The same rule is there.** 60 % of the frames that teach (13,310 of 22,004) do so while the window cannot judge: at the usual level the model expects too little travel.
- **It is not reached in a stall.** The rover's profile takes a forward fit only from 20 inliers up (`fwd_min_inliers`; the twin's has this off, so 12 will do). A
  floor that gives 20 on a still body gives nearly enough for STUCK (25), and a real stall has a fit on nearly every frame. With `fwd_min_inliers` 20 the twin's holds have no usable fit at
  all (0 of 183), and nothing falls. What is left is a floor that gives a held body 20 to 24 inliers now and then. None is recorded.
- **It is reached in creeps.** 97 frames in 50 episodes taught the gains down with an unjudged window under 0.3. None was on a still body: 47 moving, 3 undecided.
  The worst are -14 and -12 %, and one frame after the episode the gain is back to -4 and 0 %.
- The rover's cap on the sd (0.04) does not close the path. On the 154 it leaves 21 falls over 15 % (25 without).

## What would have caught it

Falls over 5 / 15 % in the hold, and what each setting costs on the real recordings (72 with over 0.5 m of path, against main).

| variant | 29 with `none` | 154 stand-ins | real: frames that teach | real: end pose moves, median / max | real: all paths |
|---|---|---|---|---|---|
| main | 3 / 1 | 42 / 25 | 22,004 | | 383.5 m |
| `slip_stale_s` 1.0 | 3 / 1 | 42 / 25 | not run | | |
| `gain_fwd_judged` | 0 / 0 | 4 / 0 | **16,212 (-26 %)** | 22 / 297 mm | 372.5 m (-2.9 %) |
| `gain_stall_min_m` 0.02 | 1 / 0 | 16 / 4 | 21,842 | 0 / 54 mm | 383.8 m |
| `gain_sigma_max` 0.02 (twin's cap alone) | 0 / 0 | 14 / 1 | not run | | |
| **`gain_low_judged`** (new) | **0 / 0** | **9 / 2** | **21,936 (-0.3 %)** | **0 / 18 mm** | 383.8 m |
| `gain_low_judged` and the cap 0.02 | not run | 0 / 0 | not run | | |

- `gain_fwd_judged` is right for the hold and wrong for the real floor: it also stops every good lesson at a low level. The gains end 4 % lower (median; 24 % at most).
  Which of the two poses is nearer the truth is not known: the five taped legs, 2 to 4 s long, come out the same with every variant.
- `gain_stall_min_m` 0.02 raises the guard's firings on the real floor to 140, and cannot undo a hold with one or two fits (07#0: one fit, -15 %).

## The switch

**`gain_low_judged`** (`pi/slam/odometry.hpp`, default false): while the stall window cannot judge, a forward fit that, together with the window, reads under
`gain_stall_share` of the model's travel does not teach the gains. Every other fit teaches as before. The speed still takes the measurement.
- The falls it leaves are mostly a hold's first fits, when the window still holds the driving before it, and frames the window judged as motion.
- On 60 free twin attempts it changes nothing (true path over pose path: median 0.984, 10th percentile 0.819, both ways).
- **Off, the filter is main's**: all 113 real recordings give the same `odom.csv`, byte for byte.
- Host tests (`test_odometry`, `test_a_few_fits_on_a_held_body_do_not_teach_the_gains`): five fits on a held body, -31 % off, 0 on; seven fits, 0 either way (the window judges and undoes it); one fit in ten, 0 on; a plant at 0.7
  and 1.3 of the prior is learnt the same on and off.
- `slam-replay` has three new arguments: `--odom-param gain_low_judged` and `gain_sigma0`, and `--no-range` (the State's range ignored, as with `none`).

## What a decision needs

The batch of 2026-12-24 (b) could not decide this. It ran with the sonar, whose range-rate teaches the gains and fills the window, and its deciding bar was the free runs' park error, which was noise. Batch (c) ran with `none`,
but had 3 holds with a fit in arm A and none in B.

1. **Today's batch (S, F, C) runs with `none`.** Replay its held recordings with `replay.sh` and `holdtab.py` before their frames are deleted: more recorded holds, no extra simulator time.
2. **For the twin**, a closed-loop batch with `none`, main against `gain_low_judged` alone. Count the recorded falls over 10 % in holds in which a fit was used. At today's rate (3 of 16 holds) it takes about 32 holds an arm
   to show it (6 against 0, Fisher p 0.02; 16 an arm cannot). A park error will not show it. Free runs: all pass, and the gains end where main's do.
3. **For the real rover**, recordings with the new head: a push stop at a low level, and the inliers of its fits on a plain carpet. If held bodies there give 20 or more on nearly every frame, as on the old head, the switch
   changes nothing that matters. If they come and go round 20 to 24, it is needed.

Until then nothing here argues for a change to the real rover. For the twin the fall is a fault of the test bed: its floor gives fits that the real profile would refuse.

## Not known

- Why a hold recorded with `none` had a fit of 12 inliers on under 1 % of its frames, and one driven with the sonar on 15 %.
- Whether the new head's fits are better or worse than the old one's on a held body.
- Whether the lessons the switch holds back in real creeps were right. There are 68 fewer frames that teach, in 104 min.
- The park error with the switch on. A replay cannot give it.
