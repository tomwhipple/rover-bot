# The explorer with the gyro the real hub delivers (rover-bot#46, #43; 2026-12-07)

The explorer had only been run on the twin with a continuous simulated gyro. The real hub (a BNO085) restarts under motor power and the
gyro is away for 0.3 to 6.5 s at a time (#43; the wiring fix is pending and not certain). This record measures the real gaps, makes the twin's
gaps like them, runs the explorer with them, and adds the cheapest thing that makes the first real run safe. Twin only; nothing was
run on the rover (it is off). Pictures and run directories: `~/rover-data/maps/2026-12-07/gyro-dropouts/` (`figs/*.png`, `rebased/`).

## 1. The real gaps (five recordings of 2026-12-06, 15 minutes)

IMU gyro reports (kEvImu report 2) and State's applied wheel PWM, read from `events.bin`; a gap = more than 0.2 s between gyro samples.
Scripts: `~/rover-data/maps/2026-12-07/gyro-dropouts/scratch/gaps*.py`. PWM in counts (the explorer drives 60 to 110 and pivots at about 68).

- **52 gaps in 15 minutes.** floor-02 none (90 s, almost all at rest), floor-03 5, floor-04-pivots 12, floor-05-straight 12, floor-06-wander50 23.
- **None at rest:** 0 gaps in 360 s with both wheels at 0 (floor-02..06 together). They start when the wheels are driven.
- **With the drive level** (gaps starting per second driven): PWM 1 to 60 about 0.13 (4 gaps in 31 s driven, floor-03), 60 to 80 about 1.0
  (25 gaps in 25 s straight, 6 in 12 s pivoting), 80 to 110 about 0.9 to 1.3, above 110 one in 3 s (n = 1). **No resolvable difference between pivot and
  straight** (0.5 against 1.0 a second at 60 to 80, 1.3 against 0.9 at 80 to 110, n of 6 to 25).
- **Length:** 36 of 52 are 0.29 to 0.31 s (one hub restart), 8 are 0.43 to 1.17 s (restarts back to back), 3 are 3.2 to 4.7 s, **5 are 6.1 to 6.5 s**
  (the reader gave up on the hub and backed off). The 6 s ones carry 56 % of the time the gyro was away, those over 1 s together 72 %.
- **In bursts:** 30 of 41 times between the end of one gap and the start of the next (driven stretches) are under 1 s (about 0.3 s), the rest 2.3 to 4.3 s.
  The worst 16 s window: floor-06 48 % away, floor-04 and floor-05 62 %.
- **After a gap** the first samples are good at once: the true rate (floor-04: -0.98 rad/s while pivoting, 0.002 at rest after a 6 s gap), accuracy flag 0 before and
  after (a calibration period is never flagged), no bias step that can be seen (at rest after the long gaps the rate is -0.002 to 0.000, the bias of floor-02 to -06).
  The hub's "restart" events (33 in floor-06) are more than the gaps over 0.2 s (23): some restarts lose no samples.
- **What the camera does in a gyro gap** (slam-replay CSV): in pivot frames with the gyro, the far-field turn is 0.91, 0.93 and 1.11 of the gyro's turn
  (floor-06, -03, -04; the floor fit 0.52 to 0.76), median 0.02 to 0.09 deg a frame apart. But the gyro-less pivot frames are few at the explorer's pivot
  power: 3 in floor-03 and 3 in floor-06 (all with the far field valid), and 128 in floor-04 (PWM 83 to 135, above the explorer's pivot cap of 82), in
  66 % of which **neither the far field nor the floor fit is valid** (the camera loses the floor in a fast pivot). On the straights the far field was
  valid in 124 of 124 (floor-05) and 183 of 211 (floor-06) gap frames. So the real front end carries a gap at the explorer's power if the pivot is slow; whether it
  does through a 6 s gap in a pivot has no data. (main's note, `docs/2026-12-07-labeller-test-drift.md`: the twin's far field is nearly weightless in a pivot, so
  the twin is the pessimistic case for pivots.)

## 2. What the twin's model was missing

`--gyro-dropouts RATE` (kept, unchanged): a uniform 0.3 to 3 s gap, starting at random with a rate growing with the square of the PWM up to 150.
Against the recordings it had: no 0.3 s quantum and no 6 s tail (uniform 0.3 to 3 s: median 1.65 s against the recordings' 0.30 s, and none of the 6 s gaps that carry
most of the time); a power law that is too gentle at the explorer's levels (PWM 70 gave 0.22 of the rate at 150, the recordings are flat from 70 up and
have almost none below 55); no bursts (Poisson, one every 1/rate seconds); and a rate in "per second at full power" that matched nothing measured.
It had the right things for the restart: no step and no flag (the twin never made one).

New, off by default: `rover_twin.py --gyro-gaps real|worst` (`SimSensors.GAP_MODELS`). Gaps only while driven, the hazard 0 at 40 counts and
((PWM - 40)/30)^2 up to 1 at 70; the wait to the next gap in driven seconds: 73 % about 0.3 s (exponential), the rest 2.2 to 4.4 s; the length from the four kinds
above (69 / 15 / 6 / 10 %); a gap that has begun runs its length whatever the wheels do. `real` is the recordings'; `worst` ignores the power ramp and has a
quarter of the gaps 6 s long. Unit tests (`sim/tests/test_sim_sensors.py`, no waiting): the share of time away, the three length classes, the 6 s share of
the away time, none at rest or at 40 counts, a smaller share at 52, `worst` worse than `real`, repeatability by seed.
In the explorer runs the gyro was away for **33 % (22 to 62) of the driven time with `real`** (the explorer drives at 60 to 110, pivots at 68, and stops often:
below the 50 % of a steady drive) and **49 % (36 to 67) with `worst`**.

## 3. The explorer on it, before any change

`sim/gyro_batch.py` (8 runs a condition, two twins at a time, 900 s of simulated time; doorway_lived and surfaces_lived, starts east, south-east, north-west, east
once more for each world; the same seeds in every condition) and `sim/gyro_analyze.py` (the table; the filter's pose from `trace.csv` against the truth, in
the start frame). Contacts with anything: the twin's truth log. "Before" = the explorer as it was (`--explore-gyro-hold 0 --explore-gyro-max-away 0` on the
same binary), on main at 1627a2f (with the filter's pivot-start fix, #100). Medians, ranges in brackets, 8 runs each.

| condition | coverage % | contacts | pose error at end, m | max heading error, deg | ended | sim time, s | gyro away while driven |
|---|---|---|---|---|---|---|---|
| a. continuous | 97.3 (78.7 to 98.4) | 0 | 0.31 (0.20 to 0.96) | 23 (7 to 55) | 7 done, 1 blocked | 182 (167 to 548) | 0 |
| b. real-like gaps | 96.2 (75.5 to 98.3) | 0 | 0.78 (0.04 to 1.08) | 26 (9 to 63) | 8 done | 227 (32 to 260) | 34 % |
| c. worst | 95.0 (77.6 to 98.6) | 0 | 0.26 (0.21 to 2.14) | 47 (16 to 101) | 7 done, 1 still running at the 900 s limit | 248 (80 to 900) | 49 % |

(The low coverage of 75 to 79 % is the surfaces_lived north-west start in every condition: the run ends in 30 to 110 s on "no reachable frontier", 5 to 6 frontiers
unreachable, a stiff-floor start problem of the surfaces world, not of the gyro.) Reading:

- **No contact in 24 runs and no run lost its pose into a crash:** a gap in a pivot or a leg does not end in a wall, because the sonar stop, the map-change check and
  the heading hold (`repivot_deg` 30) do not use the gyro.
- **The error grows with the gaps**: median pose error at the end 0.31 m (continuous), 0.78 (real), and the maximum heading error 23, 26, 47 degrees; but the
  runs differ widely and n is 8: the medians of `worst` (0.26 m) are no better than the continuous run's, the tails are what moves (heading 63 and 101 degrees,
  2.1 m). The pictures (`figs/worst-off.png`) show the two ways: a run whose **heading drifted to 94 degrees** over its last 120 s, never flagged, and ended "done" on
  a map laid 0.25 m off; and a run that went **LOST in a pivot in a gap at 75 s, with the heading 50 degrees and the position 2 m off, and stayed there
  until the 900 s limit** (VISION_LOST and re-sweeps, 59 lost stops over the condition), a run that neither recovered nor ended. The errors come in steps at pivots and are
  largest with a gap in the pivot (the step of -80 degrees of the first, pre-rebase real-like run at a gap).
- **The head's re-sweep never recovered a run**: 0 of the (9 + 59) lost stops needed a second sweep, the first sweep or the next frame cleared them; the 2-sweep
  fallback was used in no run; the 59 lost stops of `worst` include the run that stayed lost to the limit (not counted per run here).

## 4. What was built: hold the wheels while the gyro is away, end or refuse when the hub is too far gone

Cheapest first. **Nothing** is not safe: the explorer drives on a heading that has no gyro under it, and the tail above (94 degrees, never flagged; a run stuck lost
for 800 s) is what a first run on the real rover must not have. **Shorter or slower legs** do not help with a heading that is wrong at the start of the leg
and cost coverage. **A rest-and-sweep relocalisation after each gap** is not cheap (33 restarts in a minute of floor-06) and the sweep does not use a gyro either.
**Pivots judged by the far field with the head centred** is what the filter already does (it fuses the far-field turn, `far_turn_rel`, whatever the gyro says;
on the real profile it agrees with the gyro within 1 to 5 %): the camera carries a slow pivot, but at 66 % of the fast gyro-less pivot frames of floor-04 it has nothing, and on the twin it is weightless
in a pivot, so the filter does not need a rule from the explorer, the explorer needs to stay out of the situation. **Waiting for the gyro** is cheap because the hub's gaps only start
under power and a gap that has begun ends by itself at rest (the longest wait in the recordings is 6.5 s).

Implemented (`pi/slam/explorer.hpp`, `gyro_watch.hpp`, `explore_service.hpp`; keys in `ExploreConfig`, command line `--explore-gyro-hold 0|1`, `--explore-gyro-max-away X`,
like every explorer setting never from `rover.conf`):

- **Each pose frame says whether the gyro was there** (`ExplorePose::gyro_valid`, from the front end's `gyro_valid`: the 67 ms interval had gyro data).
- **`gyro_hold` (default on): a drive, pivot or back-off asked for while the gyro is away is not sent** (zero instead) **until the gyro has been back for 2 frames**
  (`gyro_resume_frames`). The head, the sweeps, the settling and the planning go on. The phase's timers (the phase's, no-progress, corridor) are held back by the time
  spent waiting, so a wait is not a stalled leg. A pivot interrupted by a gap resumes from where it is (its error is the filter's own, per frame).
- **`gyro_wait_s` 9: the gyro not back after 9 s at rest ends the run**, "the gyro did not come back within 9 s" (the hub's longest gap is 6.5 s).
- **`gyro_max_away` 0.85, `gyro_window_s` 40, `gyro_min_driven_s` 20:** the share of the *wanted* driving (the explorer's own command, held or not) in which the gyro
  was away, as a decaying sum over about 40 s, judged once 20 s of driving were wanted; over 85 % ends the run with "the gyro was away N % of the last 40 s of driving:
  not exploring on this pose". (A first version judged after 8 s and ended a twin run at 19 s on a first burst and one 6 s gap: the minimum is the lesson.)
  The recordings' worst stretch is 62 %; `worst` on the twin reached 45 to 67 %.
- **The console's start is refused** (`REFUSAL_ROBOT_UNFIT`: the schema has no refusal for it, robo-control is read-only here, so it is "unfit" with the reason in the answer and in
  the status line) when the driving the service saw before it (anyone's: the wheels' applied PWM in State; the same watch, the same numbers) had the gyro away over the limit. It reads
  "the gyro was away 100 % of the last 40 s of driving (limit 85 %): not exploring on this pose". At rest the hub says nothing, so a start from rest with no driving
  seen is not judged: **a refusal needs the hub to have been seen failing; the first real run on a rest-only history can only end by the in-run rule**, after 20 s of driving.
- **A gyro that was never there is not "away"** (no IMU configured, the twin's plain runs, a hub dead from the first frame): the hold, the limit and the refusal stay
  out of it until a pose frame has had the gyro once, so such a run explores as before (without a gyro the filter drifts and the run ends on a lost pose, `2026-12-06-explorer-twin.md`).
  Found by the gate: the twin's stop and take tests run without a gyro and ended at once. A rover whose hub never answers is therefore **not** refused by these rules.
- The trace has two columns more (`gyro`, `gyro_away`), the end of a run one line ("explore: gyro: held the wheels N times for S s in all; away N % ...").

Deterministic tests, no luck and no wall time: `test_explorer` (`gyro_hold_test`: the wheels zero and held within a pose frame and an Intent, and driven on when the gyro
is back; a scripted train of 0.3 s gaps every second: the room is explored, 100+ holds, the body moves under 1.2 cm a hold; `gyro_hold` off: it drives through; the gyro never back:
the run ends after `gyro_wait_s`; the gyro away 93 % of the time: ends with the reason; half of the time: does not end), `test_explore_service` (the refusal
with the share; not at rest; not at 50 %; not with under 20 s of driving seen), and the twin's statistics test.

## 5. The three conditions again, with the hold (8 runs each, medians)

| condition | before (hold off) coverage % / pose error m / max heading deg / time s / away while driven | after (hold on) |
|---|---|---|
| a. continuous | 97.3 / 0.31 / 23 / 182 / 0 | **not re-run**: the gyro is never away, so the hold and the limit are never reached (the pre-rebase continuous arm: 95.8 / 0.42 / 23 / 210; its host tests pass) |
| b. real-like | 96.2 / 0.78 / 26 (9 to 63) / 227 / 34 % | 94.5 (75.3 to 97.6) / 0.79 / 30 (13 to 39) / 264 / **6 % (5 to 10)** |
| c. worst | 95.0 / 0.26 (to 2.14) / 47 (16 to 101) / 248 (to 900) / 49 % | 94.4 (78.6 to 100.0) / 0.72 (0.25 to 1.44) / 36 (18 to 76) / 358 (131 to 594) / **10 % (9 to 12)** |

0 contacts in all 40 runs; every run ended on its own (no run to the 900 s limit with the hold; none lost for good).
What changed, and what did not:
- **The gyro is away for 6 to 10 % of the driven time instead of 34 to 49 %** (what is left is the frames it takes to see a gap: a pose frame, an Intent).
- **The tail is cut** (max heading error 63 to 39 degrees in the real-like gaps, 101 to 76 in `worst`; the position error's maximum 2.23 to 2.23 m is the same
  size: one run of each arm), **and the run that stayed lost for 800 s did not happen**; but **the median pose error is not better** (0.78 against 0.79 m;
  `worst` 0.26 against 0.72 m, with n = 8 and the error dominated by single pivots) and the heading error is 23 to 36 degrees median-of-max in every
  condition, continuous included. The continuous run's own error (55 degrees at worst, 0.96 m) is not the gaps': it is a pose that, with a gyro, still drifts at pivots,
  which the first fidelity record named and this change does not touch.
- **Time: 1.2 to 1.45 times** (227 to 264 s; 248 to 358 s), the wait for the gyro (30 to 280 s of holding in a run, 30 to 120 holds). Coverage is 1 to 2 points
  lower, a few percent of it the shorter runs of the surfaces world.
- The picture of a typical and the worst run of each condition: `figs/{real,worst}-{off,new}.png` (the filter's error with the gyro's absence shaded).

## 6. What the first real run must still settle, and what it is told

- Run it with the gyro the rover has that day: with the wiring fixed the explorer is unchanged (the hold never engages); with the hub as recorded it holds the wheels in about
  a third of the time it wants to drive and takes 1.2 to 1.5 times as long. **A start is refused only when a drive before it showed the gyro away over 85 % of 20+ s; otherwise
  the run ends by itself after 20 s of driving if the share is that high**, and says "the gyro was away N % of the last 40 s of driving: not exploring on this pose" (or "the gyro did not come back within 9 s").
  In the console that is the end text of the status; a refusal is the answer's text and the ended status with `REFUSAL_ROBOT_UNFIT`.
- Not settled by the twin: how the **real front end carries a heading through a 0.3 s gap in a pivot at PWM 68** (3 frames in two recordings say the far field is there; no pivot of the
  real rover has been seen to lose its gyro and then be compared against the board); whether the hold's wait hurts the real rover's pivots (the resume restarts a pivot from rest:
  each restart is a breakaway start, `docs/2026-12-07-surfaces-and-breakaway.md`); the real distribution of the gap rate with the wheels under load on the carpet and below PWM 52 (n = 4 gaps);
  whether **the hub's restart storm is also driven by the camera and the Pi's load**, not by motor power alone (nothing says; only the power dependence is measured).
- Seen on the twin and not fixed here: a run **without** the hold can sit in VISION_LOST/LOST with re-sweeps for 800 s without ending (the lost handling ends a run
  after 16 s of LOST or 3 s of VISION_LOST in its tests; in the run something cleared the flag for a frame often enough to restart the clock). With the hold none occurred in 16 runs,
  but the lost handling should be looked at (an issue's worth).
- The continuous arm was not re-run after the change; the 40 s window, the 0.85 and the 20 s minimum are the twin's judgement from 16 runs, not a measurement of the real rover.
