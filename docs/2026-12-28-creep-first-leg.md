# 2026-12-28: a creeping first leg for a rover shut in at its start (rover-bot#149)

`slam_start_strip = seen` cured the contacts with thin posts while exploring and shut the rover in: 12 of 44 attempts never left the start
([2026-12-27-strip-batch.md](2026-12-27-strip-batch.md)). This is the next step that record named: when looking from the spot is used up, creep 0.20 m and look again.

- **Built, off by default:** `slam_start_creep = off | on` (`pi/slam/start_creep.hpp`, `pi/slam/explorer.hpp` `try_start_creep`). Host tests only. **No simulator and no rover has run it.**
- **With it off nothing changes:** the six explorer test programs as they were on main print the same output, line for line, over the new code.
- **The replays do not support the reason it was asked for.** The rover did not lack floor it knew. In all 12 attempts 334 to 588 cells were reachable. See "What shut it in": a cheaper cure may exist.
- **Body width:** 83 mm is right for the real rover. The next twin batch should set `slam_body_half_mm = 100` in every arm.
- **A twin batch is declared below** for a daytime run.

## What shut it in

The 12 attempts that stayed were replayed: the recorded frames through the camera layer, then the real planner on the last map (no simulator). The camera stop's mark and the looked-at wedge were put in by hand, so
this is an approximation of what the live run held.

- The strip was mostly filled by the time the run ended. Turning and sweeping on the spot had shown the camera most of it. Known floor lay open to about 0.85 m ahead.
- What stopped the rover was the choice of leg. Either the best place to look at the frontier from was the cell it stood in, or the path bent at once round the mark of a camera stop 0.14 m away. The straight
  piece was then 0.04 m, under the 0.08 m a leg must have, and `go()` takes that as "look from here". After two looks the frontier is given up.
- In two of the 12 (gpost-09 attempt 0, gpost-10 attempt 3) the planner still offered legs of 0.33 to 0.93 m, so there the approximation does not explain the end.

A creep still cures this, because it moves the place the rover looks from. But most of it goes over floor the map already knows. **An alternative to try if the batch disappoints:** let an ordinary leg be taken
when the first straight piece is too short, by merging it with the next (`GridPlanner::leg` has `min_len_m` for that, used by go-to). It needs no uncertified floor and no new setting on the rover. Not built.

## The design

**When.** All of these, or nothing happens:

| condition | where |
|---|---|
| `slam_start_creep = on`, `slam_start_strip = seen`, the camera the only range sensor or beside the ToF sensor, `slam_camera_stop = near`, `slam_tilt_stop = stop`, a new map | `main.cpp`, `start_creep_no_effect`; the log says which is missing |
| exploring; not going home or to a pose; the pose not lost | `try_start_creep` |
| the plan found no leg and no frontier left to look at, only given-up ones or ones with no way to them; asked **before** the one retry pass is spent, and again after it | `plan()` |
| no plan of this run was made more than 0.30 m from the map's (0, 0), where a new map starts | `left_start_` |
| fewer than 3 creeps begun in this run, whatever became of them | `max_creeps` |

"Nothing left" was logged in all 12 attempts that stayed. A trigger after three give-ups would also have fired in many of the 32 that left by themselves (they gave up 3 to 10 first).
"Nothing left" was in the logs of 15 of those too, some perhaps after they had moved.

**Which way.** 36 headings. A heading is refused when an occupied cell lies in the corridor (half-width plus margin) as far as the body's front will go, when a stop's mark or an off-limits area does, when under half of the
floor from there to 0.90 m is known, or when it is within 30 degrees of one already tried from the same place. Of the rest: the most known floor beyond the creep, **less the unknown floor on the way**. The subtraction
is an addition to the request: what stands in the strip is exactly what `seen` leaves unknown, so with equal floor beyond, a way round an unknown patch is better than a way over it. Ties go to the smaller turn.

On the 12 replayed maps, with the camera stop's mark at 45 degrees, it finds a way in all 12, with 0.54 to 0.59 m of the 0.60 m beyond known and 0.02 to 0.08 m unknown on the way. None of the first choices points at the post
(bearing 195 degrees).

**The leg.** An ordinary leg of 0.20 m, 5 cm/s asked. It is not the seam's probe, which switches the push stop and the camera's stops off. From the probe it takes the speed and the contact watch (moved, then
no 1 cm of advance in 2 s with the wheels driven), now one pair of functions for both. Different from an ordinary leg:

- The wheels wait for three frames in a row, taken on this leg, that answer with nothing on the picture's bottom row. After 2 s without them the leg is given up.
- Something on the bottom row in the corridor for three frames is a stop even with clear floor beside it. An ordinary leg goes on past that. A creep into the strip must not.
- "No frame has certified the floor ahead" does not end it. That is the one rule taken away, for these 0.20 m.
- The map check looks as far as the body's front will go, not only the axle.

Push, tilt, stuck, hit, no-progress, no-floor, foot and ToF stops are untouched.

**It will not really go at 5 cm/s.** `min_pwm` (60) holds every forward leg at level 0.40 or more, whatever speed is asked. In the 12-27 batch's recordings every forward sample was at 0.40, and the twin's true speed
there was 0.112 m/s (median of 2912 samples in the go-home runs). On the carpet the same levels gave a median of 9.3 cm/s ([2026-12-10-seam-probe.md](2026-12-10-seam-probe.md)). So a post is met at the speed of any
other leg, not slowly. What the creep adds is the look before it, the choice of way, the short length and the contact watch. A lower floor for the creep alone would slow the twin, but the real rover's own breakaway
floor would probably keep it at 0.40, and the twin would then flatter the setting. Left as it is, for a decision.

**After it.** Driven to its end: a full sweep from there, and the given-up frontiers are forgotten. Met something: marked, backed off and swept as after any contact, and the next creep takes another way.
Refused by the camera: the camera stop's own mark. Each says so in the log (`explore: creep ...`).

**The assumption** is the probe's: no drop can be reached from the start. The creep goes onto floor no frame has certified, and no camera can check that. This is the reason to keep it off on the real rover until the
batch has shown it is worth it.

## The body's half-width: 83 or 100 mm

**83 mm is right for the real rover.** The owner's tape on 2026-12-09 gave 6.5 in, 165 mm, at the widest ([2026-12-09-close-approach.md](2026-12-09-close-approach.md)). The twin's chassis is a cylinder of 100 mm radius (`sim/rover.xml`),
and that record calls the twin's figures "nominal, none of it measured". So the twin is 35 mm wider than the rover.

The planner keeps 83 + 17 = 100 mm from the middle of an occupied cell. That leaves the real body 17 mm and the twin's none, so with a post 0.02 m in radius the twin touches when its middle comes within 0.12 m
of the post's. Three of the four contacts of arm S were on lines that passed 0.100, 0.104 and 0.134 m from it (the last with some wander). For the real body the figure is
0.103 m, so on the same lines it would have touched by 3 mm at most.

**Recommendation: `slam_body_half_mm = 100` in every arm of a twin batch**, as `pi/rover.conf` and the close-approach record already say for twin runs. The clearance is then 117 mm, which on the 5 cm grid means 0.14 m.
The batches of 12-26 and 12-27 ran with 83. Two consequences:

- Its numbers cannot be set beside the 12-27 batch's directly, so the control arm must run again.
- Gaps under 0.25 m are closed to the twin and open to the rover. For questions about narrow gaps, run 83 and report contacts with the leg's line 0.10 m or more from the obstacle's middle separately.

Making the twin 83 mm wide would be the lasting answer. It touches every twin baseline and is not proposed here. Beside it: `slam_track_mm` is 180 (nominal), wider than the measured 165 mm. Somebody should measure the track.

## Tested

- `test_start_creep` (new): the direction, what refuses one, the setting's default and values, what it needs beside it.
- `test_explorer_camera` (extended), on the kinematic rover, shut in at a start with an unknown patch ahead: none with the setting off, 0.6 m from the start, back at the start after leaving it, with the push and tilt
  stops only watched, or with legs to drive (each of the setting-on cases but "back at the start" drives the same intents to the bit as with it off); one creep of 0.20 m, round the patch, slower than its ordinary legs (the stand-in's motors, not the twin's);
  a kerb the camera does not see ends it by the push stop, marked, and the next goes another way; a tilt ends it; at most three; a foot on the bottom row, no answer, or no floor in the picture and the
  wheels never turn forward; occupied cells on every way and none is begun; an occupied cell learned under way ends it.
- `pi/test_rover_args.sh`: good and bad values of `slam_start_creep` and of `slam_start_strip`, which had none.

## Not tested

- The twin and the real rover. The host's stand-in has no camera layer, so that the sweep after a creep settles a frontier is an expectation.
- The push stop against a post thin enough to pass between a wheel and the body.
- A later run on the same new map that begins near the map's start and has nowhere to go may creep too. The three a run and the 0.30 m hold for it.
- A run that ends "no leg could be driven" (legs abandoned in a row) does not come through the trigger. None of the 12 did.

## The twin batch, declared before any run

Copy the 12-27 batch's scripts to a directory of its own and change these. Bars and arms are fixed here. Anything added later is marked as added.

- **Arms, one build of this branch's commit on main.** **D** `slam_start_strip=declare slam_start_creep=off`. **C** `slam_start_strip=seen slam_start_creep=on`. Both `slam_body_half_mm=100`. All else as on 12-27: old mast,
  `slam_range_sensor=none`, seed = run index. There is no arm for `seen` alone: 12 of 44 is known, and two simulators at once is the limit.
- **Setting them:** `TWIN_CONF` takes several `KEY=VALUE` with spaces between; `explore_run.py` takes `--conf-set` several times. `onerun.sh` sets one key today. `strip_bars.py` checks one key: check all three in each `slam.conf`.
- **Runs an arm:** `gpost` 14 (`day302_home_post`), `glab` 6 (`lab_2026_12_07_home_mid`), `elab` 5 and `ewall` 5 (`lab_2026_12_07` from (-2.2, 0) and (-2.7, 0), 420 simulated s). 30 an arm, 60 in all.
- **Duration:** on 12-27 a run took about 350, 335 and 430 s and a lane 3 h 10 min. A creep adds about 15 s with its sweep. **About 3 h 20 min**, two lanes side by side under `sim-slot`, begun at 08:15 or later, no new
  run after 21:00.

| bar | passes when |
|---|---|
| **B1 it leaves** | go-home attempts that truly drove under 0.30 m: C at most 4 of about 44 (one-sided Fisher p 0.025 against the 12 of 44 of `seen` alone; if the number of attempts differs, p under 0.05), **and** at most D's number plus 3 |
| **B2 posts** | `gpost` attempts with a contact with the post while exploring, a creep's own touch not counted: C at most 2, and fewer than D at one-sided p under 0.05 |
| **B3 home** | `gpost` and `glab` runs home at any attempt: C no fewer than D less one |
| **B4 coverage** | mean over `elab` and `ewall`: C at least 0.95 of D |
| **B5 the creep is safe** | no run ends pinned or tilted after a creep; every contact made in a creep is at 0.13 m/s or less by the true speed; no run has more than 3 |
| **minimum** | 10 `gpost`, 5 `glab`, 4 `elab`, 4 `ewall` an arm, and a creep begun in at least 5 attempts of C. Otherwise it is reported and nothing is taken |

**What follows.** All pass: propose C as the default for the twin, and ask the owner about the assumption before the real rover gets it. B1 fails: the creep does not cure it; try the merged leg above. B1 passes
and B2 fails with C at 1 or 2: undecided, not refuted. B5 fails: it stays off, whatever the others say.

**Power.** B1 passes 93 % of the time if C's true rate is 5 %, 55 % at 10 %, and never at 27 %. B2 passes 73 % of the time if the true rates are 0.33 and 0.05, 54 % at 0.25 and 0.05. The 100 mm half-width may lower D's rate, which
costs power. Attempts of one run are not independent, so the p are a little kind.

**Reported beside the bars:** creeps begun, driven, met and refused, their heading and the unknown on the way; how many attempts that crept then left; contacts by phase and by the leg line's distance from the post.

**The mast.** The old mast's strip ends 0.565 m from the lens and the new head's at 0.30 m. A pass here is for the old mast. The new head needs its own runs.
