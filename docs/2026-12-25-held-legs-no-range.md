# 2026-12-25: held final legs with no range sensor (rover-bot#149)

The twin batch (c) of 2026-12-24 (`2026-12-24-fallback-and-gains-batches.md`) ran go-home with the forced wheel hold and `slam_range_sensor = none`, the
real rover's setting. It left two questions. This record answers them from the recorded runs alone (no simulator run, no picture opened). Scripts and
outputs: mira `~/rover-data/analysis/2026-12-25-held-no-range/`.

| question | cause | sure | real rover |
|---|---|---|---|
| Q1: why 15 of 29 held attempts ended "the marker was not seen" (8 of 52 with the sonar) | **The camera stop took the triangle's own tape for an obstacle**, on 13 of the 15. The other 2 had no final leg | yes: 14 of 14 stops checked against the truth | the rule applies; the size of the pose's run-on is the twin's |
| Q2: why three held legs said "parked on the marker" 0.25 to 0.38 m off | Two: **the hold fell in the blind part**, where the park's check has only the pose. One: the gains fell in the hold and the next leg's pose read 1.45 times short | yes for the two; yes for the gains' fall, 1 case | the blind part is 0.3 m on the new head, not 0.65; real stalls stop the pose |

Two switches, both **off** (`pi/slam/explorer.hpp`): `home_foot_follow` for Q1 and `home_park_closed_m` for Q2. No twin run has tried them.

## Q1: the tape stops the leg

**The rule.** A camera foot within 0.25 m (`home_foot_exempt_m`) of the triangle's place is the tape, not an obstacle. That place is the last
agreed sighting's, in the pose's frame. A sighting needs sharp finds, under 0.10 m/s, and the leg drives at 0.11 or more, so it stays the one the leg began with. In a hold the pose goes on and the body does not. The finds see the triangle move away with the pose
(0.53 to 0.77 m on the 14 stopped legs, 0.07 m at most on the 15 free ones), but the exemption stays where it was.

**What happens.** After 0.31 to 0.55 m of the pose's travel the tape's foot is over 0.25 m from the old place. It becomes an obstacle, and the close
approach remembers it at the pose's inflated travel. The wheels let go, the leg drives on, and the remembered foot stops it short of the marker. The
body then stands inside the blind strip. The search turns all round, sees nothing, and the rover parks by a pose that is wrong by the hold.

Every final leg the camera stopped (`onset.py`; "true" is the foot's distance from the centroid by the twin's truth; the tape reaches 0.17 m):

| leg | pose travel at the first foot not exempt | that foot, true | pose travel at the stop | body at the stop, from the centroid | end, true park error |
|---|---|---|---|---|---|
| A 01#0 | 0.45 m | 0.10 m | 1.24 m | 0.14 m | not seen, 0.41 m |
| A 02#1 | 0.39 | 0.02 | 1.07 | 0.49 | not seen, 0.60 |
| A 05#1 | 0.34 | 0.11 | 0.96 | 0.34 | not seen, 0.46 |
| A 06#0 | 0.40 | 0.02 | 0.94 | 0.55 | another end, 0.66 |
| A 07#1 | 0.55 | 0.13 | 1.06 | 0.18 | not seen, 0.29 |
| A 08#0 | 0.52 | 0.13 | 1.12 | 0.23 | not seen, 0.35 |
| B 01#0 | 0.55 | 0.03 | 1.06 | 0.30 | not seen, 0.42 |
| B 02#0 | 0.49 | 0.03 | 1.18 | 0.19 | not seen, 0.31 |
| B 03#0 | 0.52 | 0.04 | 1.08 | 0.26 | not seen, 0.38 |
| B 03#1 | 0.32 | 0.11 | 0.96 | 0.34 | not seen, 0.45 |
| B 04#0 | 0.31 | 0.12 | 0.93 | 0.38 | not seen, 0.49 |
| B 05#0 | 0.35 | 0.10 | 1.20 | 0.14 | not seen, 0.35 |
| B 05#1 | 0.34 | 0.11 | 0.95 | 0.37 | not seen, 0.48 |
| B 08#1 | 0.51 | 0.03 | 1.13 | 0.23 | not seen, 0.34 |

A 03#1 and B 08#0 had no final leg. The rover began 0.57 and 0.50 m from the marker, nearer than the detector reads, saw nothing all round, twice, and
parked by the pose. The hold came on that last leg. This is not a matter of the range sensor: 6 of the 8 sonar cases had no final leg either.

**Against the sonar** (Fisher's exact test, two-sided; legs and attempts of one run are not independent, so the p values are a little too small):

| | `none` | sonar | p |
|---|---|---|---|
| held attempts that ended "not seen" | 15 of 29 | 8 of 52 (gains batch) | 0.0008 |
| ... without any final leg | 2 of 29 | 6 of 52 | 0.70 |
| final legs of held runs the camera stopped | 14 of 30 | 0 of 46 (gains batch); 0 of 106 (with the fallback batch) | 2e-7 |
| the same, free runs with `none` | 0 of 15 | | 0.0014 |

With the sonar the explorer does not use the camera's stop at all (`camera_range` is off), so it cannot happen there. Arm A against arm B within `none`
(6 of 18 legs stopped against 8 of 12) is not a difference that can be called real (p = 0.13).

**Why other held legs were not stopped.** 3 legs (A 01#1, 03#2, 07#0) were abandoned first: "the map changed under the leg", refused at a place within
0.13 m of the marker's. The rover stood, a home fix put the pose right (0.31 to 0.48 m), and a second leg began from the right place. The place says the refused cells are the tape's own
marks in the map (an inference: the maps were not kept). On the others no foot was remembered in time: the tape was on the picture's bottom row, which is a bound and not a place, or its
foot was not seen twice in a row at the wrong moment.

**A rebuild of the stop.** `replay.py` runs the close approach's memory over the trace's feet. Main's exemption gives 12 of the 14 stops and no false one on the
other 33 legs. With the exemption at the latest find it gives 0 stops on all 47. It is an estimate: the trace is at 10 Hz and has no bottom-row flag, and
the frame's age (0.25 s) was picked among four values (3, 9, 12 and 13 stops rebuilt; 0 with the following exemption at each).

## Q2: what the park's check cannot see

The check compares where the pose is with where the leg would end on the marker by the leg's scale. Both come from the pose once the finds stop.

| leg | off, true | check read | what happened |
|---|---|---|---|
| A 04#1 | 0.38 m short | 0.064 m | The final leg began 0.64 m from the marker, with the body already held (from 0.8 s before the drive). 3 finds in the first 0.05 m of the pose's travel, range 0.603 to 0.600 m, then none, though the body stood there. The pose ran 0.33 m through the hold. No stretch of 0.15 m had finds, so no stall was counted |
| B 06#0 | 0.33 m short | 0.130 m | Began and held at 0.63 m. 5 finds over 0.17 m of pose. The last one showed the stall (counted). The rest of the hold was blind. The check holds only the part the finds showed: 0.13 m, under its 0.15 m limit |
| A 03#2 | 0.25 m past | 0.039 m | The hold was on its first final leg: 2 stalls counted, then the map refused the leg, a home fix put the pose right and a second leg began. In the hold the gains had fallen from 0.088 to 0.061 (-29 %). The second leg's pose read 0.71 m for 1.03 m true (1.45 times; 0.088/0.061 is 1.44). Its finds covered 0.09 m of pose, under the 0.15 m a scale needs |

- **The first two are the same fault.** At about 0.64 m the triangle's near side is under the old mast's picture, so the finds end there. The driven path may
  stage the rover as near as 0.62 m (`home_retrace_min_m`), and then nearly the whole leg is blind. No sonar final leg began a hold nearer than 0.648 m.
- **A 03#2 is the gains' fault**, described in `2026-12-24-gains-and-corridor.md` (`gain_fwd_judged`, `slip_stale_s`; the twin has no cap on the gains' sd). With
  those on (arm B) the gains fell on 0 of 3 held legs, which is too few to say anything.
- The issue's "two of them with the stall counted" is right, but on 03#2 the stalls were on the leg before.
- Claims 0.15 m or more off among held marker-guided legs: 3 of 12 with `none`, 1 of 91 with the sonar on the two batches of that day (p = 0.005). The
  difference is probably real, but it comes from where legs begin (0.60 to 0.85 m here, up to 1.3 m there), not from the park's check.

## What is the twin's and what is the real rover's

- **The size of the run-on is the twin's.** On the twin's final legs with `none`, 0 to 2 % of the odometry's frames have a forward fit from the floor. The pose is the
  motor model alone, so in a hold it goes 0.30 to 0.69 m. On the real rover's two recorded final legs (2026-12-12, 211152 and 211343) 65 and 98 % of the frames
  have one. In seven real stalls the pose moved 0 to 19 mm (`2026-12-22-stall-window-real.md`). With such fits neither fault appears.
- **The exemption's rule is the real rover's too**, and it has little room. On those two real legs, with no stall, the finds' place moved 0.17 and 0.07 m from
  the leg's first. A foot on the tape's near side starts 0.09 m from the centroid, so 0.17 m of drift can already use up the 0.25. Neither leg was stopped
  (38 and 16 feet were exempt).
- **A floor the fits cannot read** puts the real rover in the twin's case: the final leg goes on through VISION_LOST on the wheels alone. How often the new head
  loses a plain carpet on the final leg has not been measured.
- **The new head** finds the triangle from 0.26 m. The blind part is then about 0.3 m, and a hold like Q2's has far less room. Its tape is a measured foot from
  0.30 m on, so Q1 applies as before. No run here used the new head.

## The switches

**`home_foot_follow`** (default false). On the final leg the exemption also holds round the place where the latest find put the triangle, single and blurred finds
included. A find more than 0.25 m to the side of the leg's line is not used. The radius is the same. It exempts nothing the camera has not just seen as
the triangle. After the finds end, the place stays where the last one put it.

**`home_park_closed_m`** (default 0 = off; 0.04 proposed). "Parked on the marker" is said only when the finds showed the range close by at least this much
since the drive began, or since the last stall. Otherwise the end text says "the marker's range was not seen to close ... NOT known to be on it", and the park
error includes the last range. It changes only the words and the error, never the drive. On the recorded claims it refuses:

| | claims | refused | of them wrong by 0.15 m or more |
|---|---|---|---|
| `none`, held and free | 21 | 4 | 2 (A 04#1, B 06#0) |
| sonar, held and free, both batches | 39 | 0 | |

So it costs 2 right claims in 21. It does not catch A 03#2, nor the free legs that are 0.15 to 0.20 m off with an honest pose. The 0.04 was chosen after
seeing these legs, and the smallest closing it lets through is 0.05 m.

**Host tests** (`test_explorer_home`). `home_foot_follow_test`: the tape on the floor, wheels held for 6 s at 0.86, 0.82 and 0.78 m. Off: the camera stops all three, "the marker
was not seen", 0.39 to 0.40 m short, as on the twin. On: no stop, parked 0.04 to 0.08 m from the marker, "NOT known to be on it". A free leg is the
same leg either way, and a pole on the leg still stops it. `home_park_closed_test`: held at 0.615 m, just after the last find. Off: "parked on the marker" 0.46 m short. On: not known
to be on it. With both off, the output of all the older tests is the same, line for line, as main's.

**With the other drafts.** #303 (`home_stall_sliding`) changes when a stall is counted. It cannot count one in the blind part, so it does not help A 04#1. A stall it
counts restarts the closing that `home_park_closed_m` asks for, so on short holds that clear late the two together refuse a little more. #302
(`slam_explore_corridor_margin_mm`) asks the map whether the leg is clear. It does not
read the camera's feet, so it does not cure Q1. If the tape does get marked in the map, its wider corridor and its check at the leg's start may refuse more final legs with `none`: its batch should count them.

## The batch that decides it

By day, under `sim-slot`, with 2026-12-24's scripts (`~/rover-data/analysis/2026-12-24-range-none/`). Arm A: main. Arm B: the same tree with `home_foot_follow` true and
`home_park_closed_m` 0.04. `test_go_home_twin`, old mast, `slam_range_sensor = none`, twin seed = run index, 16 held (`TWIN_HOLD=0.80,4.4,103,xy`) and 6 free runs an arm, and 8 more held
an arm with the hold at 0.64 m (`TWIN_HOLD=0.64,4.4,103,xy`) for Q2. Bars, to be written down before any result is read:

1. The fault is there: the camera stops at least 5 of A's held final legs. If not, the batch decides nothing.
2. The camera stops at most 1 in 15 of B's held final legs.
3. The true park error of B's held final legs has a median no larger than A's, and no more of them (as a share) are past by over 0.15 m.
4. No final leg of B with the hold on it says "parked on the marker" while 0.15 m or more off.
5. B's free runs all pass with no camera stop on a final leg, their median park error is within 0.02 m of A's, and at most 1 in 5 of their parks on a final leg
   loses the claim for the new reason.
6. The gate passes on B.

The two switches can be judged apart: bars 2, 3 and 5's stops are `home_foot_follow`'s, bar 4 and 5's claims are `home_park_closed_m`'s. If 2026-12-24's rate holds (14 of 30), 30 legs
an arm are enough to show bar 2 beyond noise. A second pair of arms on the new head is worth more than more runs on the old one.

## Not known

- Where B's legs end once the tape no longer stops them. The held `none` legs that were not stopped and ended "NOT known to be on it" (7) were 0.02 to 0.26 m off, median 0.08 m,
  but they are not the same legs.
- Whether a stopped leg could do better than turn all round inside the blind strip. Backing off to the staging distance and looking again would find the
  marker. Not built.
- A hold in the blind part that began after the range had closed by 0.04 m is still claimed. On the twin nothing recorded shows it.
- Whether the tape's marks in the map refuse final legs on the real rover, as they seem to on 3 held legs here.
- How the new head behaves in any of this.
