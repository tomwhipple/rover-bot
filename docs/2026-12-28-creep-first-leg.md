# 2026-12-28: a creeping first leg for a rover shut in at its start (rover-bot#149)

`slam_start_strip = seen` cured the contacts with thin posts while exploring and shut the rover in: 12 of 44 attempts never left the start
([2026-12-27-strip-batch.md](2026-12-27-strip-batch.md)). This is the next step that record named: when looking from the spot is used up, creep 0.20 m and look again.

- **Judged in the twin since, and not taken:** [2026-12-28-creep-batch.md](2026-12-28-creep-batch.md).
- **Built, off by default:** `slam_start_creep = off | on` (`pi/slam/start_creep.hpp`, `pi/slam/explorer.hpp` `try_start_creep`). Host tests only. **No simulator and no rover had run it when this was written.**
- **With it off nothing changes:** the six explorer test programs as they were on main print the same output, line for line, over the new code.
- **The rover did not lack floor it knew.** The clearance round its own camera stop's mark shut it in. See "What shut it in".
- **A cheaper cure was built, replayed and not landed:** merging a first piece too short to drive with the next one, under every check of an ordinary leg. In all 86 go-home attempts of 12-27 it gave **no leg**.
- **The creep is begun in all 12 shut-in attempts** by the same replay, and in 10 of the 32 that left. Whether the rover then gets away, only the twin can show.
- **Body width:** 83 mm is right for the real rover. The twin batch runs at 83 too: at 100 the creep found no way in any of the 12. (This record first recommended 100.)
- **A twin batch is declared below** for a daytime run. **The declaration was revised on 12-28, before any run.**

## What shut it in

Every go-home attempt of the batch was replayed (no simulator): the recorded frames through the camera layer, then its map and answers, with the recorded poses, into the real `Explorer` set up as `main.cpp` does. In
9 of the 12 attempts that stayed, the replayed explorer made every decision the live one logged, in the same order, with the same bearings and lengths. In 11 it did so until past the point where the creep is asked for.
(A first version of this section used the last map with the mark put in by hand. This replaces it, and it explains the two attempts that one could not.)

- The first leg, 0.18 m to 45 degrees, was stopped by the camera before the wheels moved: something on the picture's bottom row. The stop marks a strip at the body's front, 0.07 m from the middle of the rover's own cell.
- From then on the rover stands inside the clearance of its own mark. Of the 208 times a plan ended in a look or a give-up in these 12, the best place to look from was the rover's own cell 79 times, a cell under
  0.08 m away 26 times, and 103 times the path bent at once round the mark, its first straight piece 0.04 m. A leg must have 0.08 m, so `go()` took each as "look from here". After two looks a frontier is given up.

## The merged leg: built, replayed, not landed

When a path's first straight piece is under 0.08 m, look along the path for a later cell the straight line reaches by every check an ordinary leg passes, and drive there. It was built with a setting and host tests. The code
is on the branch `exp/149-merged-leg`, local to mira's clone and not pushed.

**It never fires.** None of the 86 replayed attempts gave such a leg: 12 shut in, 32 that left with `seen`, 42 with `declare`. In 320 of the 321 plans whose path bent at once the rover's own cell was 0.07 m from the mark.
In the one looked at cell by cell, a straight line to a later cell passes the cell diagonally beside the rover, also 0.07 m from the mark, and the rule for a line asks for more than 0.083 m. The path itself gets by because
it steps straight out first. In drawn worlds none of 8500 paths bent by a mark alone could be merged.

**What would fire.** The rover already stands 0.07 m from the mark. If a line may cross known free floor in the mark's clearance as long as it never comes nearer the mark than the rover stands, a leg comes out in all 12
attempts at about 25 s: 0.15 m, to -31 degrees in 11 and 121 in one. It passes 0.43 m or more from the post. It also comes out in all 32 `seen` attempts that left, before they had moved, and in 24 of the 42 of `declare`,
so it would change much more than the shut-in ones. That is a weaker rule than an ordinary leg's: the line passes nearer the mark than the body is wide, and the mark stands for something the camera saw at the body's front.
Measured in a scratch copy only (mira `~/rover-data/analysis/2026-12-29-first-leg-batch/check/replay/weaker-rule.diff`). **Not built. It needs a decision.**

**What the replay cannot show.** It is open loop: the poses are the recorded ones. It is exact up to the first decision that differs from the live run, and shows that decision, not what follows from it. After a divergence
(58 of the 86 have one somewhere, mostly in attempts that drove) the later plans are for a real map but not the live run's plans. The surface layer was left empty. Nothing after a first new leg can be read from it: whether
the camera would certify the way, whether the look from there settles anything, or whether the rover gets away.

## The design

**When.** All of these, or nothing happens:

| condition | where |
|---|---|
| `slam_start_creep = on`, `slam_start_strip = seen`, the camera the only range sensor or beside the ToF sensor, `slam_camera_stop = near`, `slam_tilt_stop = stop`, a new map | `main.cpp`, `start_creep_no_effect`; the log says which is missing |
| exploring; not going home or to a pose; the pose not lost | `try_start_creep` |
| the plan found no leg and no frontier left to look at, only given-up ones or ones with no way to them; asked **before** the one retry pass is spent, and again after it | `plan()` |
| no plan of this run was made more than 0.30 m from the map's (0, 0), where a new map starts | `left_start_` |
| fewer than 3 creeps begun in this run, whatever became of them | `max_creeps` |

By replay it is begun in all 12 attempts that stayed, 40 to 63 s into a run of 100 s, which leaves 37 to 60 s to explore in. It is also begun in 10 of the 32 that left by themselves, some of which would have left a
little later without it. A trigger after three give-ups would have fired in many more of those (they gave up 3 to 10 first).

**Which way.** 36 headings. A heading is refused when an occupied cell lies in the corridor (half-width plus margin) as far as the body's front will go, when a stop's mark or an off-limits area does, when under half of the
floor from there to 0.90 m is known, or when it is within 30 degrees of one already tried from the same place. Of the rest: the most known floor beyond the creep, **less the unknown floor on the way**. The subtraction
is an addition to the request: what stands in the strip is exactly what `seen` leaves unknown, so with equal floor beyond, a way round an unknown patch is better than a way over it. Ties go to the smaller turn.

By replay it goes to between -27 and -34 degrees in 11 of the 12 and to 125 in one. None goes toward the post (bearing 195 degrees). **The choice is narrow.** In gpost-04, the one looked at heading by heading, the known floor
is a fan of about 170 degrees, the stop's mark refuses the headings within about 65 degrees of it on one side and all of the fan on the other, and 3 of 36 are left.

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

**Recommendation for this batch: 83 in both arms, and grazes told apart.** This record first said 100, as `pi/rover.conf` and the close-approach record say for twin runs. Replayed with 100 (planner, stop corridor and creep), the
creep was refused in all 12 shut-in attempts and begun in 4 of the 32 others: with the wider corridor the stop's mark covers every heading that has known floor behind it. Such an arm would have tested nothing. (With 100 the
replay follows the live run only for about the first 25 s, so this says that the first asking fails, not what a whole run would do.) With 83:

- it is the setting the real rover runs, and the numbers can be set beside the 12-27 batch's;
- the twin still touches where the rover would pass, so each post contact is printed with the leg's line's distance from the post's middle, and those over 0.103 m are marked. They are not taken off the bar;
- the bar on posts counts contacts while exploring only. Three of arm S's four contacts were on the way home, on lines 0.100, 0.104 and 0.134 m beside the post. The fourth, while exploring, was 0.035 m.

For a question about clearances rather than starts, 100 remains right for the twin.

Making the twin 83 mm wide would be the lasting answer. It touches every twin baseline and is not proposed here. Beside it: `slam_track_mm` is 180 (nominal), wider than the measured 165 mm. Somebody should measure the track.

## Tested

- `test_start_creep` (new): the direction, what refuses one, the setting's default and values, what it needs beside it.
- `test_explorer_camera` (extended), on the kinematic rover, shut in at a start with an unknown patch ahead: none with the setting off, 0.6 m from the start, back at the start after leaving it, with the push and tilt
  stops only watched, or with legs to drive (each of the setting-on cases but "back at the start" drives the same intents to the bit as with it off); one creep of 0.20 m, round the patch, slower than its ordinary legs (the stand-in's motors, not the twin's);
  a kerb the camera does not see ends it by the push stop, marked, and the next goes another way; a tilt ends it; at most three; a foot on the bottom row, no answer, or no floor in the picture and the
  wheels never turn forward; occupied cells on every way and none is begun; an occupied cell learned under way ends it.
- `pi/test_rover_args.sh`: good and bad values of `slam_start_creep` and of `slam_start_strip`, which had none.
- With the setting off, main's six explorer test programs print the same output over the new code.

## Not tested

- The twin and the real rover. The host's stand-in has no camera layer, so that the sweep after a creep settles a frontier is an expectation.
- The push stop against a post thin enough to pass between a wheel and the body.
- A later run on the same new map that begins near the map's start and has nowhere to go may creep too. The three a run and the 0.30 m hold for it.
- A run that ends "no leg could be driven" (legs abandoned in a row) does not come through the trigger. None of the 12 did.

## The twin batch, declared before any run

**Revised on 2026-12-28, before any run of it.** Nothing had been run or built. What changed from this record's first version, and why:

- `slam_body_half_mm` is 83 in both arms, not 100: at 100 the creep is not begun (above).
- A third arm for the merged leg was considered and left out: it never gives a leg, so the arm would be `seen` alone, which is known (12 of 44).
- The bars are as they were. B5 also fails when a creep in the log cannot be found in the trace.

The scripts, the declaration to be stamped and "Run it" are in mira `~/rover-data/analysis/2026-12-29-first-leg-batch/`.

- **Arms, one build of main with the setting in it.** **D** `slam_start_strip=declare slam_start_creep=off`. **C** `slam_start_strip=seen slam_start_creep=on`. Both `slam_body_half_mm=83`. All else as
  on 12-27: old mast, `slam_range_sensor=none`, seed = run index. There is no arm for `seen` alone: 12 of 44 is known, and two simulators at once is the limit.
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

**What follows.** All pass: propose C as the default for the twin, and ask the owner about the assumption before the real rover gets it. B1 fails: the creep does not cure it; the weaker rule under "The merged leg" above is then the next thing to decide on. B1 passes
and B2 fails with C at 1 or 2: undecided, not refuted. B5 fails: it stays off, whatever the others say.

**Power.** B1 passes 93 % of the time if C's true rate is 5 %, 55 % at 10 %, and never at 27 %. B2 passes 73 % of the time if the true rates are 0.33 and 0.05, 54 % at 0.25 and 0.05. On 12-27, D had 10 of 30 while exploring (0.33) and S 1 of 31.
Attempts of one run are not independent, so the p are a little kind.

**Reported beside the bars:** creeps begun, driven, met and refused, their heading and the unknown on the way; how many attempts that crept then left; contacts by phase and by the leg line's distance from the post.

**The mast.** The old mast's strip ends 0.565 m from the lens and the new head's at 0.30 m. A pass here is for the old mast. The new head needs its own runs.
