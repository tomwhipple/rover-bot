# 2026-12-07: unequal wheels (rover-bot #46)

The rover's two wheels are not alike, and the explorer, written against a twin whose motors are equal, had never steered it. This record
has the measurements, the fitted per-side model, what the explorer did on it before, what changed, the margins, and the runs to make on the
real rover.

## What was measured (carpet, 2026-12-07)

Recordings: `~/rover-data/recordings/tape-leg1` to `tape-leg7`, `starts-fwd-rev-01`, and the earlier `floor-0*`; notes in
`~/rover-data/tape/2026-12-07/truth.md`. The gyro's heading and turn rate are the truth for turning (the pose's distance scale is 0.65 of the
tape and is being fixed elsewhere).

- Wheels off the floor, forward steps of 0.2 to 0.5: the left wheel turns from the first step, the right not until 0.3, and it stays slower.
  Swapping the motors between the shield's channels changed nothing: it is the right motor and gearbox (more drag), not the driver.
- On the floor, 1 s open-loop pulses: every forward pulse turns right, every reverse pulse turns left. At 0.5 and 0.55 the rover goes 2 cm
  and turns 14 to 17 degrees (it pivots about its right wheel). An open-loop forward leg at 0.6 for 2 s turned 46 degrees right.
- A heading hold with gains of 0.02 to 0.03 per degree and an integral, on a pose 0.25 s old, swung up to +-45 degrees at a 1.2 s period. A
  damped hold (0.05 feed-forward + 0.006 per degree - 0.0015 per deg/s, clamped to 0.15, at 0.6) held 1.5 to 2.5 degrees. A pivot at 0.6
  turns at about 140 deg/s.

## The fitted model

`sim/wheel_model.py` (rigid body, 1.54 kg, yaw inertia 0.014, track 0.18; each side `K (G V - u) - F sign(u)`; body drag and yaw scrub; a
delay from PWM to volts), fitted by `sim/fit_wheels.py` (a hand-written Levenberg-Marquardt, no scipy) to the gyro's turn and the tape's
distances in the `starts-fwd-rev-01` pulses and `tape-leg2` to `tape-leg7`.

| | left | right |
|---|---|---|
| gain G (m/s per volt), MuJoCo twin | 0.1487 | 0.1376 |
| friction F (N), MuJoCo twin | 0.591 | 0.955 |
| gain G, reduced model (C++ tests) | 0.1174 | 0.1005 |
| friction F (N), reduced model | 0.702 | 0.777 |

Reduced model: drag 0.851 N, yaw scrub 0.0102 N m, delay 17 ms. The right wheel's gain is 14 % under the left's and its deadband (F over
K G) is 0.3 V higher. Forward and reverse are the same in this model (the data do not separate them); the lag of the turn rate is the
differential mode's `2 J / (b^2 K)` = 0.13 s plus the delay. The MuJoCo twin has its own fit (`--wheels carpet-2026-12-07`, values above).
The pivot at PWM 90 turns 153 deg/s in the model (owner's figure: about 140).

How well the twin reproduces the open-loop pulses (turn in the pulse, gyro against the MuJoCo twin; `python sim/twin_replay.py`; the fit table of
the reduced model is `python sim/fit_wheels.py`):

| pulse PWM | gyro deg | twin deg | | pulse PWM | gyro deg | twin deg |
|---|---|---|---|---|---|---|
| 38 | -0.5 | -0.3 | | -38 | 0.2 | 0.3 |
| 45 | -1.1 | -0.5 | | -45 | 0.8 | 0.6 |
| 52 | -5.9 | -4.7 | | -52 | 4.4 | 6.1 |
| 60 | -8.4 | -10.7 | | -60 | 7.2 | 11.1 |
| 67 | -10.3 | -11.5 | | -67 | 11.2 | 11.7 |
| 75 | -15.0 | -12.4 | | -75 | 16.1 | 12.4 |
| 83 | -18.9 | -13.5 | | -83 | 18.0 | 13.0 |
| 90 | -13.4 | -14.4 | | -90 | 18.7 | 13.7 |
| 97 | -11.8 | -11.5 | | -97 | 16.4 | 14.3 |
| 105 | -10.6 | -16.4 | | -105 | 13.1 | 11.9 |

Tape legs (turn over the leg, gyro against twin): leg1 (90/90) -40.2 / -27.8; leg2 (114/66) -5.8 / -2.5; leg3 (99/81) -10.8 / -4.8; leg4
(150/30) 56.0 / 58.3; leg5 (89/91) 3.9 / -4.8; leg6 3.9 / -9.6; leg7 1.1 / -7.9. The pulse rms of the turn rate is 1 to 5 deg/s; the model
misses by up to 6 degrees on a pulse, 7 to 12 on the open-loop legs (the open-loop legs have a lot of sensitivity: a few percent of
gain is 10 degrees over 2 s), and the `floor-03` pivots at +-67 (another day's battery; not in the fit) it turns 2 to 3 times too far (in
the reduced-model table 29 against 10 degrees): another battery and a differently loaded floor, which is why the tests run the control
on other floors too. The model gets the signs, the thresholds (nothing under PWM 40, 4 to 6 degrees by 52) and the size of the turn to
within about 30 % across the range; it does not claim more.

## What the explorer did on it before

`pi/slam/test_explorer_lopsided.cpp` runs the explorer's own code (simulated time, a 1 ms plant, pose 15 Hz and 0.08 s old, State at 10 Hz) on the
fitted plant. Before this change (origin/main), 3 m legs on the carpet's wheels:

| filter says (gains) | swing | crossings of +-1.5 | turned again | start (first second) |
|---|---|---|---|---|
| leg5's learned | 10.2 deg, ends +9.9 | 1 | 0 | -2.4 deg |
| leg6's learned | 4.2 | 0 | 0 | -3.2 |
| leg7's learned | 32.6 deg, 0.65 m off the line | 11 | 5 | -16.0 |
| prior | 9.6 | 1 | 0 | -9.1 |
| a wrong learned pair | 32.6 | 11 | 5 | -16.0 |

The explorer follows the filter's two gains to correct for the unequal wheels, and the filter's gains are not trustworthy (0.17 to 1.02
between runs): with leg7's pair it steered 32 degrees off, hunted, and turned the leg again 5 times. Pivots at 90 and 135 degrees ended 5
to 7 degrees short or over after a reversal of the drive (overshoot 8 to 10 degrees); with a pose 0.25 s old a 90 degree pivot never
settled (34 reversals, 6 tries, overshoot 33 degrees). A right wheel 25 % weak left it 1.09 m off line; a weak left wheel, 0.88 m and 7 turn-agains.

## What changed (`pi/slam/explorer.hpp`)

1. **Decision: no per-side deadband, and the learned per-side gains are not steered by.** The explorer mixes one level for both wheels
   (angular + linear); the unequal wheels are one steady angular offset plus a deadband the breakaway ladder already finds. The odometry
   filter's `gain_l`/`gain_r` differ between runs by more than the wheels do, so they now set only the mean (clamped to 1/1.5 to 1.5 times the
   prior 0.07 m/s per volt; was 1/2 to 2) used to turn a speed into a level. What corrects the steering is a **configured trim with a
   learned correction**: an angular level of `trim * linear level`, starting at `steer_trim0 = 0.08` (the carpet's right wheel being 14 % weak at
   equal PWM, a fitted guess to be confirmed on the rover), moved by an integral (2.5 s) of what the heading loop itself had to add, only on a leg at cruise with a good pose, held to
   +-0.25 and kept for the next leg. A wrong start (the other wheel weak) is learned away within the first leg or two.
2. **A heading loop damped on the gyro's turn rate**: `omega = kp (heading error) - kd (turn rate)`, kp 1.5 /s, kd 0.4 (was kp only, 1.5 /s, with
   a rate feed-forward from the filter), rate clamped to +-0.5 rad/s. It runs at the pose rate (about 15 Hz): the pose's `w` is the gyro's
   turn rate. The code structure ticks the explorer every 5 ms but a new pose arrives at the pose rate, and a faster loop on the same
   stale pose would add nothing.
3. **Pivots cut early by the learned coast**: the drive is cut when the angle to go is `rate * coast_tau`, with `coast_tau` learned from the
   angle each pivot went on turning after the cut over the rate at the cut (EMA 0.5, kept within 0.05 to 0.30 s, starts at 0.18 s, which
   on the fitted plant leaves 6 to 9 degrees of coast in the tests; the real coast is 14 to 25 degrees by the laggy pose). The pose heading is carried forward at the turn rate from
   its arrival to now (up to 0.2 s), because a pivot turns 7 degrees between two poses. The gyro-hold rules (PR #104) are unchanged.

The firmware does not change; everything is on the Pi.

### The loop's margins (`python sim/loop_margins.py`)

Loop: `L(s) = (kd + kp/s) k_g / (tau_y s + 1) e^(-s Ld)`, tau_y = 0.132 s (the differential mode's lag), `k_g` the true gain over the one the
explorer assumes. **Delay assumed Ld = 0.173 s**: the drive's 17 ms, roverd and the serial line 15 ms, the Intent's hold 25 ms (mean), the
pose's age 80 ms, half a pose frame 33 ms, the 5 ms tick 2.5 ms. The trim's integral is a separate loop 10 times slower and left out.

| case | k_g | crossover rad/s | phase margin | gain margin | delay margin |
|---|---|---|---|---|---|
| filter mean 0.062 (about today's) | 1.76 | 3.2 | 76 deg | 2.3 (7.3 dB) | 0.42 s |
| prior gain 0.07 | 1.56 | 2.7 | 79 | 2.6 (8.4 dB) | 0.51 s |
| filter mean at the upper clamp 0.105 | 1.04 | 1.2 | 87 | 5.2 (14 dB) | 1.25 s |
| filter mean at the lower clamp 0.047 | 2.33 | 4.8 | 62 | 1.7 (4.8 dB) | 0.23 s |
| k_g 1.76, a pose 0.25 s old | 1.76 | 3.2 | 45 | 1.5 (3.3 dB) | 0.25 s |
| k_g 1.76, no damping (kd 0) | 1.76 | 2.5 | 47 | 2.6 (8.2 dB) | 0.33 s |

(The table's third row is the clamp of 1.5 times the prior; the script prints its own k_g.) The loop is stable with 62 degrees or more at
the extremes of the gain the filter can give, and with a 0.25 s old pose (the laptop's bus lag, not the Pi's) it keeps 45 degrees but only a
1.5 gain margin.

## After

Same tests, same plant, after the change (`build/test/test_explorer_lopsided --table`):

| 3 m leg, carpet | swing | crossings | turned again | start (first second) |
|---|---|---|---|---|
| leg5's / leg6's / leg7's learned, prior, wrong pair | 0.4 to 0.8 deg | 0 | 0 | -0.3 to -0.4 deg |
| 0.25 s old pose | 0.6 | 0 | 0 | |
| noisy pose (0.5 deg, 2 deg/s), also 0.25 s old | 0.6 / 0.7 | 0 | 0 | |
| right wheel 25 % weak | 5.4 | 1 | 0 | |
| left wheel weak (prior's trim has the wrong sign) | 13.7 first half, 5.1 second | 1 | 0 | |
| deep pile (twice drag, 1.5 times friction), also noisy and 0.25 s | 1.4 / 1.6 | 0 | 0 | |

Pivots on the carpet: 30 degrees ends 0.0 off, 90 degrees 2.0, 135 degrees 0.2 (overshoot at most 2.0, no reversals, one try; before:
4.7, 6.7, 5.0 with overshoot 4.7 to 10.2 and a reversal). On the other floors and a noisy pose: error at most 3.0, no reversals. Matched
wheels: a 3 m leg swings 6.0 degrees at first (the carpet's first trim before it is learned away; 3.2 in the second half) where it held 0.0
before, and a 90 degree pivot ends 2.8 off (was 7.4 with overshoot 13.4). The explorer's own room runs are unchanged (9 legs of 9 done).

Known limit, printed and not held to: a pivot with a pose 0.25 s old still does not settle (the pose is 25 degrees behind at 100 deg/s).
Before it was worse (overshoot 33 degrees, 34 reversals; now 21.7, 23). Run the explorer on the Pi, whose pose is 0.08 s old.

## Gate tests

`build/test/test_explorer_lopsided` (in `make pi-test`; simulated time only, so deterministic: no wall clock, no threads, a fixed noise
sequence). Bands: leg heading within 8 degrees of its line (12 on other floors and poses, 16 when the prior trim has the wrong sign),
second half no worse than the first by 2 (3), at most 4 crossings of +-1.5 degrees (6), no leg turned again, ends within 0.25 m of its line;
a start turns at most 10 degrees in its first second and moves 0.03 m; pivots of 30, 90 and 135 degrees end within 7 degrees (9 on other
floors), overshoot at most 12 (15), at most 2 reversals, 3 tries; matched wheels hold 8 degrees on a leg and 7 on a pivot; the room run
completes at least 5 legs with nothing stuck. The explorer's existing `test_explorer` passes unchanged.

## Reversing

The back-off swung the rover on the real one: 15 degrees left on one run and 9 on another, in about a second of reversing (the
carpet, 2026-12-07). Going backward at equal levels the left wheel's greater thrust turns the rover LEFT (every reverse pulse
turns left, above), and `backoff()` sent a plain reverse command with no steering at all. The next pivot then started from the
wrong heading, the no-go mark was laid across a line the rover did not drive, and the pose's uncertainty grew.

The back-off now holds the heading it began with, with the same kind of loop as a leg's: proportional on the heading error, damped
on the gyro's turn rate, clamped to `max_turn_rate`. The forward gains (`kp_heading`, `kd_heading`) are used as they are: the rig
below shows they need not differ in reverse, so there are no separate values. The trim for the weak wheel is applied with the sign
that is right for reverse, and is used but not learned there (the back-off is too short to learn from). Why that sign: roverd's mix
is left = linear - angular, right = linear + angular (`pi/roverd/src/protocol.cpp`), so a positive angular raises the right wheel's
PWM. Going forward the trim is positive and turns left against the natural right turn; going backward the linear level is negative,
`trim * linear` is negative and drives the right wheel's PWM further down -- right against the natural left turn. One formula, both
ways. While the gyro is away the back-off holds the wheels and goes on when the gyro is back (the gyro-hold rules, as a leg's), and
its time budget counts only the time the wheels are driven.

The rig (`build/test/test_explorer_lopsided`): a first leg driven at cruise, so the trim has learned what the floor needs, then the
back-off, triggered by a range stop or by the filter's STUCK. The heading measured is the plant's true one, not the explorer's
estimate. "Plain" is the old behaviour reproduced in the test: the angular command zeroed where roverd mixes it.

| back-off after | wheels | steering | ends off the heading it began with | distance backed |
|---|---|---|---|---|
| a range stop | carpet | plain (the old way) | 10.0 deg | 0.060 m |
| a range stop | carpet | on | 0.4 deg | 0.058 m |
| a STUCK | carpet | plain | 10.5 deg | 0.069 m |
| a STUCK | carpet | on | 0.4 deg | 0.067 m |
| a range stop | matched | on | 0.7 deg | 0.084 m |

The 10 degrees of the plain reverse are the fault the real rover showed (9 to 15); the steered back-off ends within half a degree
of it, and on matched wheels the trim does not swing a healthy rover (0.7 degrees). The distance backed is within 20 percent of
the old one with the steering on (3 percent: 0.058 against 0.060 m, and 0.067 against 0.069 m after a STUCK). With the gyro away
0.3 s in the middle of a back-off the wheels are commanded to zero through the hold (0.40 s with the resume), the back-off
completes, and its driven time is 1.20 s -- the budget counts only the time the wheels are driven.

The gate holds: a back-off after a range stop and one after a STUCK each end within 3 degrees of the heading they began with, where
the same run with the steering switched off ends more than 6 degrees off; on matched wheels within 3 degrees; the distance backed
within 20 percent of the old; the gyro-away case completes with the wheels held. The forward leg, start and pivot numbers above are
unchanged by this (the shared helpers do the same arithmetic as before).

## To check on the real rover (with the owner)

Floor: the carpet, battery fresh, the gyro in. Explore with the box clear. Record each run (`roverslam` recording), judge by the gyro.

1. Three 2 m legs, straight on (start each at rest). Pass: the gyro heading stays within +-6 degrees of the start heading after the first
   second, no oscillation (turn rate under 40 deg/s), the leg's end within 0.15 m of the line, no repivot. The first leg may swing more while the
   trim learns; the second and third should be within 4 degrees.
2. Three starts from rest at the explorer's own level. Pass: turns under 10 degrees in the first second.
3. Four 90 degree pivots (two each way). Pass: ends within 7 degrees of the target by the gyro, at most one reversal of the drive, done in
   one try.
4. One 3 m leg on the other floor (hard floor or a different rug). Pass: the same as 1 within 12 degrees.
5. If anything hunts: record, and read `drive_command` trim and `coast_tau` in the trace. Failing 1 with a steady drift one way means the trim
   is off its learned range: report the direction and size of the drift.

What the model can't tell us and the runs will: the real pose's age on the Pi (the gain margin above assumed 0.08 s), the trim the rover
settles on (the tests start at 0.08), and the pivot coast by the gyro (the model: 6 to 9 degrees at 90 to 100 deg/s).
