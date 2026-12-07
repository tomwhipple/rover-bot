# The odometry filter on the real carpet, 2026-12-06 (rover-bot#42, next step 2)

The filter of `docs/2026-12-06-slam-odometry-twin.md` was built and tuned on the simulated twin. The same day the
rover drove on carpet with recording on (`floor-02` to `floor-06-wander50`, `~/rover-data/recordings/`). This
record is what changed in the filter because of them, and what was measured before and after.

**There is no ground truth for any of the five recordings** (the lab cameras are not calibrated). Every "real
floor" number below is the filter's own output, the camera's far field (which agrees with the gyro within 1 to 5 %
on pivots), the floor fit, or the sonar. None of them is an error against the truth. Where something is known
independently it is listed with its source (the owner watched `floor-03`'s stall; the lab-camera frames show it in the
same place).

Tuned on `floor-02`, `floor-04-pivots`, `floor-05-straight`. Checked on `floor-03` and `floor-06-wander50`, except
that **`floor-03`'s stall was used to time STUCK** (item 3), and its pan-response numbers are a check of the
constants fitted on `floor-02`. Each item says what was tuned on what.

## 1. The floor fit while the head pans

The fit sees the head's rotation as body motion, so the filter dropped it whenever the head turned more than 0.3
degrees in a frame, which on the wander is most of a cruise. Measured on frames with the wheels off and the head
sweeping 3.5 to 5.5 degrees a frame (`floor-02`, tuning; `floor-06` and `floor-03`'s stall, check):

| | turn per head turn | forward, mm per degree | sideways, mm per degree |
|---|---|---|---|
| floor-02 | 0.867 | -2.64 | +2.32 |
| floor-06 | 0.826 | -2.17 | +2.47 |
| floor-03 stall (lag 0) | about 0.85 | -1.5 | +1.7 |

These are the fit's response, not the camera's measured offset from the pan axis, so they are three constants
(`pan_turn_gain 0.87`, `pan_lever_fwd_m -0.15`, `pan_lever_left_m +0.13`, from `floor-02`) taken out of the fit's turn,
forward and sideways motion, and the far field's turn loses the head's turn (it did before). Their noise adds to the
measurement's: 9 % of the head's turn plus 5 % of the change of its rate since the last frame (the pan's timing: the
far field minus the head is 0.3 to 0.4 degrees rms on constant sweeps, 0.5 to 0.57 at the ends), 4 % on the
turn gain and 3 cm on the lengths. The scatter of the fit during a sweep is about 6 mm a frame, which is
more than a 4 cm/s creep moves in a frame (2.7 mm): the correction makes the fit usable for distance over a cruise, not
frame by frame, and the filter says so by weighting it.

The pan lag default is now 48 ms (`slam_pan_lag_ms`; it was 0 in the conf, the 44 ms of the stand sweep was not applied).
The far-field residual on `floor-03`'s stall is lowest at 50 to 52 ms; 44 ms was one sweep.

Effect on the real cruises (driven frames with the head panning, floor-forward measurements used / frames with a valid
fit): `floor-02` 0 -> 49 of 72 (tuning); `floor-03` 0 -> 150 of 180 (check); `floor-06` 0 -> 108 of 192 (check). There
is no truth for the distances that result: `floor-02`'s end pose is x 6, y 29 mm and heading 6.8 degrees before, x 108, y 20 mm
and -0.9 degrees after; `floor-06`'s x 818, y -884 mm, -104.6 degrees before, x 718, y -843, -121.6 degrees after.
Those are changes, not corrections that anyone can score.

**On the twin** (`line_bare_sweep`, `line_hard_sweep`, `line_carpet_sweep`: the same lines driven while the head sweeps
plus or minus 20 degrees at 80 degrees a second, `sim/slam_drive.py` `fwd_to_sweep`), against the twin's truth, with
`OdomConfig::twin()` (turn gain 1, no forward response, the camera 0.05 m ahead of the pan axis):

| clip | still head (mm/m, end heading) | head sweeping, new | sweeping, fit dropped while the head turns (old) |
|---|---|---|---|
| bare | 25.8, -0.19 deg | 14.5, 0.02 deg | 193, 0.89 deg |
| hard | 64.9, 0.40 deg | 27.9, -0.31 deg | 203, -5.57 deg |
| carpet | 120.8, -0.23 deg | 28.8, 0.92 deg | 558, -0.45 deg |

With the head sweeping the bound is no worse than with it still (the still clips come from a different render,
so the sweeping ones being lower is not a claim). The twin's own head is slow (a servo time constant of 0.2 s,
while the firmware reports the command), which made the far field disagree with State's pan by 1 to 3 degrees a frame;
`sim/rover_twin.py --pan-kp 5` (the sweeping scenarios use it) gives a head 40 ms behind State, and the tests replay those clips with
`pan_lag 40 ms`. The older twin clips are unchanged.

## 2. Gain and deadband on a real carpet

The four power levels each way of `floor-04-pivots` and `floor-05-straight` (steady parts of each 1.5 to 2 s segment,
median of the far field and floor fit; volts at 12.5 V: 2.0, 2.6, 3.2, 4.1, 5.2 for PWM 52, 67, 83, 105, 135):

* Rolling starts at 1.7 to 1.95 V (forward about 1.9, reverse about 1.7); a right pivot at about 1.8 V; a left pivot at 2.3 to
  2.4 V. PWM 52 (2.0 V) creeps straight and pivots right 18 degrees a second, but a left pivot does not move.
* The right wheel is weaker, 0.68 to 0.77 of the left's, forward and back.
* At 0.7 and 0.9 the camera loses the floor in a pivot and the gyro is valid on a few frames.

Offline fits of seven structures to these segments (one deadband; one per direction; breakaway different from rolling;
one per turn direction; per wheel...) had costs within 1.5 % of each other, dominated by floor-fit outlier frames. **The data do
not separate them.** What changed, as simple as the data allow:

* `deadband0` 0.8 -> 1.7 V (sigma 0.2), `deadband_max` 1.3 -> 2.6 V;
* a left-pivot extra of 0.6 V added to the deadband while the right wheel is forward and the left back
  (`left_pivot_extra_v`), a constant, not a state;
* the gains stay per side (they start apart on the data: left above right on all four clips).

Tuned on `floor-04`, `floor-05` and `floor-02`; `floor-03` and `floor-06` checked (their deadband settles at 1.7 to 1.9 V
on its own, which is the prior holding up, not an independent confirmation). The turn weights changed with it, because the
old ones (far turn noise 100 % of the turn, floor turn 10 %) came from the twin's parallax and the real floor
fit is only 0.72 of the far field's turn on a pivot: `far_turn_rel` 0.12 and `floor_turn_rel` 0.4. The pivots of
`floor-04` at 0.45 (filter's heading change against the far field's, head centred; before -> after): left +45.8 -> +42.4 against
+49.4; right -90.3 -> -89.2 against -91.5. At 0.55: left +147.7 -> +59.9 against +61.0 (far field valid on 10 of 22
frames); right -108.8 -> -145.7 against -89.2 (13 of 22 frames; the filter leans on the motor model there, the gyro
is valid on none, and the right-pivot rate at 0.55 is **worse**). `floor-04` is still LOST from 34.1 s (26.1 s before): at 0.7 and 0.9 the camera and
the gyro are both gone and the model alone turns the rover; I could not fix that from this data.

What the data cannot tell: wheel-by-wheel deadbands (one carpet, one pack voltage, a weaker right wheel the same as a higher
right deadband); the track (a pivot's rate against the wheel speeds gives an effective 0.11 to 0.13 m against the nominal
0.18, but the floor scale is uncertain, item 4); the high-PWM pivots; and whether breakaway differs from rolling on a
straight (reverse started lower than forward by 0.2 V, within the scatter).

**These are one carpet, one session, one battery level.** The left-pivot extra of 0.6 V, the deadband of 1.7 V, the
0.12 and 0.4 turn weights and the pan constants were fitted to the floor-02 to -06 recordings: one carpet, recorded in one
session at a pack voltage of about 12.5 V (the volts at the motors are derived from it). They are not known to carry over. What
would show they do not: a different floor (the left pivot starting at a different PWM, or the straight creep at 52 failing to
start on one and starting on another), a pack that has sagged (the same PWM then gives fewer volts and the left pivot
would stop at a command that turned it today), a far-field turn that no longer agrees with the gyro within 5 % (that is what
the 0.12 rests on), or a floor fit whose turn is not 0.7 of the far field's (what the 0.4 rests on). The `real-*` clips would
keep passing in all of those cases, since they are cut from the same session.

The twin's values stay where they were (`OdomConfig::twin()`; `slam_odom_profile = twin` in the conf, and the
twin tests use it), so the twin's bounds hold: `make slam-cv-test` passes. Against the table the test printed before my
changes, the max errors are the same except `line_hard` 31.0 -> 31.9 mm and `edge_cross` settling 1.74 -> 1.14 s (the clip
change from a new rule: a poor fit with the head still holds the gains).

## 3. STUCK on time

`floor-03`'s stall (PWM 52 forward from 98.6 s to 108.6 s, the owner watching, the head sweeping):

| | STUCK raised | after the wheels were driven | displacement the pose showed by 108.6 s |
|---|---|---|---|
| before | 104.1 s | 5.5 s | 172 mm |
| after | 100.3 s | 1.7 s | 58 mm |

What changed and the evidence in a sweep: a sweeping frame says nothing either way (the fit's response to the head
scatters by 6 mm), so the count holds through it and the gyro and the sonar can still end it (a turning gyro or a
moving sonar clears it). The evidence is the quiet frames between strokes: the head within 0.3 degrees, a fit under 4 cm/s (it was 2: the
fit after a stroke reads 17 to 48 mm/s with the camera settling), the gyro still, the residual
under 0.35 px. 0.13 s of those (two frames) after 0.6 s of driving raises it (it was 0.5 s and 1 s of driving). On
this stall the quiet frames come every 0.7 s. The thresholds were set on this one stall, so the 2 s margin is a measurement on
one example: another stall could have its quiet frames later.

Not raised in the cruises that moved: no STUCK anywhere in `floor-05`, `floor-06`; in `floor-04` once (5.5 to 7.5 s: the 0.35
left pivot, which does not move, per the facts above, and was STUCK before too). **Two new STUCKs that I believe are right and
could not verify independently**: `floor-02` 39.1 to 41.1 s and `floor-03` 109.3 to 109.5 and 110.1 to 111.3 s,
both the reverse at command -0.35 (PWM 52) where the floor fit sums to about -1 mm a frame, the gyro and far field read zero. There
are no lab frames cut for them. They are not cruises that moved by the fit, the gyro, or the far field; if the rover did
creep, they are false.

## 4. The 1.6 factor (floor fit against the sonar), `floor-05-straight`

Straight segments with the head centred and no range jump over 4 cm in a frame, 1.5 s or longer, searched in all five
recordings. Only `floor-05` has any (the wander never drives straight at one object for 1.5 s with the head centred):

| segment | sonar range, cm | sonar travel | floor fit sum | ratio | far turn |
|---|---|---|---|---|---|
| 0.35 forward | 141 -> 136 | 50 mm | 87 mm | 1.74 | -5.5 deg |
| 0.35 reverse | 136 -> 142 | 60 mm | 82 mm | 1.37 | +9.7 deg |
| 0.45 reverse | 129 -> 140 | 110 mm | 114 mm | 1.03 | +21 deg |

What can be established:

* The sonar steps are 1 cm, so 50 mm is 50 plus or minus 14 mm and the ratio of the first is 1.4 to 2.4, the second 1.1 to 1.8; the
  third, with the largest travel, is 1.0. That alone does not show a factor.
* A static target ahead gives a sonar change of travel times the cosine of its angle off the travel direction, never more than
  the travel, so a reading below the floor fit can be an oblique wall or the cone's edge; it cannot be read above. The 1.6 would
  need a target 51 degrees off.
* A floor scale error would show on all three; the third is 1.0. A pitch of 1 degree at the floor-fit rows moves features by about
  68 mm at the band centre, which could matter at starts and stops; tilting the camera to make the fit's turn agree with the far field
  (about -3.5 degrees) lengthens the first pair from 82 to 125 mm, which moves **away** from the sonar.
* So the data do not support a scale fix, and none was made. The comparison is too coarse (1 cm steps over 5 to 11 cm, three
  segments, two of them with turns of 5 to 10 degrees).

What would settle it: a drive of a metre or more at a flat wall, head centred, perpendicular, at a steady 0.35 and 0.45, forward and
back, recording as now; the sonar's 1 cm quantization is then 1 % of the travel, the target's angle is known, and a tape measure on
the floor gives the travel independently of both.

## 5. The recordings as gate clips

`pi/slam/testdata/real-stall` (`floor-03`, 97 to 103 s), `real-cruise` (`floor-02`, 13.2 to 17.5 s), `real-pivots`
(`floor-04-pivots`, 12.2 to 19 s, the 0.45 pair), `real-straight` (`floor-05-straight`, 10.4 to 17.2 s, 0.45 forward and
back): 7.6 MB together, `slam-cut` with 0.5 s of preroll. `pi/slam/test_odometry_real.cpp` (in `make slam-cv-test`) replays them with
the shipped defaults and asserts:

* the stall: STUCK within 2 s of the wheels being driven (1.67 s), the gains not taught zero grip, left above right;
* the cruise: no STUCK, and a displacement over 30 mm;
* the pivots: the filter's turn within 10 degrees of the far field's on each (42.2 against 49.4, -88.7 against -91.6);
* the straight pair: no STUCK, left above right (0.116 and 0.069).

The sweeping twin clips (`line_*_sweep`, 0.3 MB each) are in the twin test.

## 6. Cost

`slam-replay --time` on `floor-03` (2102 frames), three runs each, on mira: the odometry step, mean 1.65, 1.71, 2.08 us before and
1.96, 1.99, 2.29 us after; the maximum 5.0 to 9.0 us before, 7.7 to 12.7 us after. The filter is still plain C++ with no heap and no
exceptions (nine states, scalar updates, fixed arrays); the front end is 0.8 ms a frame, so the filter is about 0.3 % of it.

## The map, after rebasing onto the live map publisher (#79)

`test_mapper_twin` and `test_map_live` pass, bounds unchanged. The map clips scored with the true pose are identical
to before (map_a 5.6 % false, 92.7 % axis, 8.8 cm; map_b 18.9 %, 21.7 %, 12.5 cm). With the filter's pose (printed, not bounded) they
moved, because of the STUCK and hold changes, which the twin profile shares: map_a readings used 143 -> 132, false 18.8 -> 12.5 %,
p90 13.8 -> 8.8 cm; map_b used 284 -> 281, false 41.2 -> 35.0 %, axis 21.7 -> 47.8 %. `sim/tests/test_map_bus.py` and
`test_pose_bus.py` pass (one `tour_a` failure in a combined run passed alone and on a rerun). One test edit: `test_map_bus.py`'s
"at most one revision a second" no longer holds the final batch (roverslam's shutdown flush) to the rate; with this filter the last second
of readings changes a tile and that batch came 0.5 s after the one before it. That is the shutdown batch the test itself
waits for, not a violation of the publisher's period; on main the final batch happened to have no change.

## What I did not do

* The SLIP on `floor-06` at 72.1 to 75.3 s (new; the old filter dropped the floor fit on panning frames, so it had no evidence
  to raise it). What the filter saw: from 72.1 s, the end of the 10 s cruise at PWM 74, the model speed was 0.13 to 0.15 m/s
  (a frame is 9 mm); of the floor fits, half were invalid (no fit) and the valid ones, taken with the head panning 4
  degrees a frame, read -5.9, -37, -38, -21, -14, +40, -2.5, -0.7, -18 and +6 mm, about -90 mm where the model
  expected about +150; the gyro read -0.7 to -1.2 deg a frame and the far field agreed (a turn to the right, so the rover was not
  stationary). The measurements used were the gyro, the far-field turn and the floor turn and forward on the valid
  frames; the speed estimate fell to 0.10 m/s and the flag stayed through the reverse command from 73.6 s (the fits there
  read -80 mm of -0.12 m/s expected) until the wheels stopped at 75.1 s. Is it fair? The floor fit is
  scattered by the pan (6 mm a frame and two readings of -37 and -38 are well past that), so frame by frame it is weak; summed over the
  stretch it says the rover advanced less than the model, which a rover turning at 12 to 18 degrees a second at the end of an
  arc on carpet could be doing. I could not tell from the data, there are no lab frames for it, and I changed nothing.
* `floor-04` is LOST from 34.1 s, as before: the high-PWM pivots lose the camera and the gyro.
* Every distance claim above that is not the twin's is against the filter's own earlier output, the far field or the sonar.
