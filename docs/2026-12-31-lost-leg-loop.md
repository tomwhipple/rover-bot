# 2026-12-31: Explore chose a leg the camera had just lost, again and again; now it gives the frontier up at the third stop (rover-bot#332)

Recordings, logs, host tests and 24 simulator runs; no rover. The simulator runs are at the end.

- **The camera has nothing to track where the leg sets off, and standing still hides that.** Any frame in which nothing moves clears `VISION_LOST`. The sweep
  ends, the leg sets off, no frame measures anything, and 8 frames later (0.53 s) it is lost again.
- **The real rover did it once in 79 recorded Explores.** That run stood at two places for 105 s and 150 s.
- **Now** the third stop at one place gives the frontier up until the rover is elsewhere. In the host rig the longest repeat falls from 11 stops to 3.
- **On the twin, 24 runs:** no leg to one heading was stopped more than twice at one place. The rule acted in 3 runs, and those took 47, 55 and 60 s to drive off:
  the loop is bounded, but the issue's 40 s is not met.
- **Since 2027-01-01** no leg sets off after such a stop where the sweep found nothing to track, and the first two stops' headings are remembered too
  ([below](#still-is-not-tracking-2027-01-01)). On the twin, 24 runs: no lost leg was tried again, and 23 drove off within 40 s. One took 43 s, so the issue's bar is narrowly not met.
- **Since 2027-01-02** the sweep is asked after a turn to look too, which the 43 s run was missing ([below](#where-the-43-s-went-2027-01-02)). The 24 runs with it are still to do.

## Why the camera is lost

`Odometry::update_flags` raises `VISION_LOST` after `vision_lost_frames` (8) frames without a camera measurement. A frame judged still counts as one
(`camera_used = true` under `still_`), with or without floor in view. So a stop always clears it, and the explorer takes that for a camera that tracks again.

The frames of the stopped legs, from `odom.csv` beside each trace ("again": the leg before it was stopped within 0.20 m):

| legs stopped by VISION_LOST | measured in no frame | in 1 or 2 | measured, then lost |
|---|---|---|---|
| real, first at a place | 2 | 1 | 32 |
| real, again | 6 | 7 | 10 |
| twin, first | 54 | 86 | 673 |
| twin, again | 371 | 90 | 104 |

A first loss mostly comes under way. The repeats are the other kind: on the twin 461 of 565 had two measured frames or fewer.

All 58 real stops came in the turn, none in a drive, and long turns are the ones lost: none of 346 turns under 30 degrees, 3 of 287 from 30 to 60, 55 of 811 above.
On the twin 909 of 1378 were in the turn.

**Why the same frontier.** The own rule takes the nearest frontier. A lost leg changes neither the map nor the rover's place, and the sweep after it settles only frontier
cells within 0.8 m and inside the sweep, not one behind the rover or farther off. An abandoned leg is not remembered. So the plan comes out the same.

**Inferred, not shown:** that the parity runs of 2026-12-30 are this case. Only their explorer lines are left (`~/code/claude-runs/scratch/gate-pairs-155` on mira): no poses, no
counts from the tracker. Four of those 40 logs have a group of more than three. Nor is it known what is in the picture at such a place.

## How often

`tools/lost_legs.py`: stops within 0.20 m of the first and 30 degrees of its heading.

| | runs | stops | largest group 0 | 1 | 2 | 3 | more |
|---|---|---|---|---|---|---|---|
| real, 2026-12-09 to 12-12, old mast | 79 | 58 | 62 | 11 | 5 | 0 | 1 |
| twin, the batches of 2026-12-23 to 12-29 | 3737 | 1378 | 3166 | 388 | 126 | 44 | 13 |

The real one is `20261210-214519`: 20 stops, in groups of 6 and 5. By place alone they are 9 and 11: an outside director chose, and it named frontiers on all sides, so the
rover turned to and fro. The place crept 0.15 m over the nine stops. Two more runs had 5 stops at one place to different headings.

What the next try of the same leg did on the twin: after one stop 221 of 431 were lost again, after two 56 of 139, after three 14 of 33. A second and a third try are
worth making. Another leg from the same place was lost about as often (224 of 499 after one stop), so giving up bounds the repeating; it does not by itself find a way out.

## The rule

In `explorer.hpp` (`note_lost_leg`, `lost_refuses`, `lost_end`), exploring only:

- Stops are counted by place alone, from the first one's place, so varying headings and small shifts of the pose do not reset the count and a drift does not chain.
- From the third on, the stopped leg's frontier is given up, and no leg goes from there within 30 degrees of its heading. A frontier farther off the same way would
  otherwise bring the same leg back.
- Given up is not for good: offered again 0.5 m away, or over 0.20 m away when nothing else is left.
- With nothing left at that place the run ends "no leg could be driven: the camera loses the floor each time one sets off from here" (`BLOCKED`). It used to say
  "explored" in the host rig once it had crept past.
- `max_blind_legs` stays 0. A go-to and Go home keep their own rule. A director is asked as before, about what is left.

Host tests (`lost_leg_loop_test`, `lost_leg_camera_test`; the rig loses the camera 0.53 s after a leg sets off and clears it at rest):

| | before: most stops of one leg, end | now |
|---|---|---|
| one way blind | 11, away after 95 s, explored | 3, away after 43 s, explored |
| ... the pose shifting between stops | 11, 95 s | 3, 64 s |
| ... with a director | 11, 95 s | 3, 55 s |
| every way blind | 15, still going at 500 s | 3, ends with the reason at 82 s |
| one frontier, blind | 8, "explored" at 156 s | 3, ends with the reason at 31 s |
| camera as the range, every way blind | 54, time limit | 3, ends with the reason |

(Seconds of the run; the camera is lost from about 12 s on in the first three.)

## On the twin: 24 runs (2026-12-31)

| | runs | drove 0.15 m after |
|---|---|---|
| no VISION_LOST stop | 20 | 11 to 23 s |
| stopped twice, the rule not reached | 1 | 40 s |
| stopped 3 or 4 times, frontiers given up | 3 | 47, 55, 60 s |

All 24 passed. `tools/lost_legs.py`: 13 stops, groups of 2: 3, of 3: 0, of more: 0. Before the change 5 of 36 runs looped for 64 to 121 s.

- **The bound holds.** Each of the three left on the first leg after the last giving up.
- **The 40 s does not.** Each stop costs a sweep and a new plan. In two of the three the fourth stop was a leg to the heading of the first (-81 then -85 degrees; -72
  twice): the rule remembers a heading only from the third stop on, so the headings of the first two stay open. Remembering them too would spare that stop, not the first three.
- What would spare the earlier ones is the cause: a leg should not set off when only standing still has cleared `VISION_LOST`.

Logs: `~/rover-data/analysis/2026-12-31-lost-leg-loop/after` on mira.

## Still is not tracking (2027-01-01)

A stop clears `VISION_LOST` by `still_` in `odometry.hpp`: the front end's "no motion", or the rest lock, which asks for no tracked point at all. What tells a
stand with enough to track from one without is not that flag but what the front end keeps while the head sweeps, which moves the picture as a pivot does.

**The measure.** `slam-replay` over the 79 recordings gives each frame's counts (numbers only). It raises `VISION_LOST` on 178 of the 187 frames that had it live, and on 2
others. What is short is the far field, not the floor: standing before a leg, the 35 legs after a stop that were not lost had over 10 far points in 32 cases;
in the loop run 17 of 20 stands had under 5, with 14 to 40 floor points still there. A pivot smears the floor, so its turn is measured by the far field (8 points at least).

**The rule** (`still_view.hpp`, asked by `lost_refuses` in `explorer.hpp`), for an exploring leg after a `VISION_LOST` stop and before any other turn or leg:

- A turn over 30 degrees needs the far field in a quarter of the frames with the head moving, 0 to 45 degrees to that side.
- A shorter turn, and the drive after it, needs the far field or a floor fit (12 inliers, quality 0.3) in a quarter of all frames within 15 degrees of its heading.
- Under that, the leg does not set off and its frontier is given up until the rover is elsewhere. Another frontier is taken; an outside director is not
  asked about those that would be refused.
- With only such legs left, the rover turns 20 degrees and sweeps again, at most 6 times at one place and all the same way round. Then the run ends "no leg could be driven: the camera
  loses the floor here and found nothing to track towards any frontier". Too few frames refuse nothing: the count of three stands behind it.
- A creep off a new map's start (`slam_start_creep`, off by default) that is refused only for this takes the same turns.

The 20 degree turn is not a leg, and `VISION_LOST` stops it like any other. Ending at once would have cost runs: of 38 twin runs with a stop where neither side could be
tracked, 17 drove on 0.9 to 2.8 m later. At the 34 such stops that were followed by more stands at the place, the next stand (15 to 44 degrees round) had a side to
track in 27, and the others by 56 degrees.

**What it would have refused**, by the same code over the replayed frames (626 twin runs have frames; the 118 with a stop were replayed):

| legs after a VISION_LOST stop | lost again | of them refused | not lost | of them refused |
|---|---|---|---|---|
| real, turn over 30 degrees | 23 | 11 | 24 | 1 |
| real, shorter | 0 | 0 | 11 | 0 |
| twin, turn over 30 degrees | 142 | 94 | 118 | 8 |
| twin, shorter | 41 | 29 | 27 | 4 |

- **The cost on the real rover: no leg that went well**, of 1387 exploring legs that were not lost. The one refused had turned 20 of its 136 degrees with 2 of 15 frames measured
  when something else ended it. On the twin 12 of 145 (8 %); 7 of those were tracked and drove 0.14 to 0.92 m, 5 had 3 measured frames or fewer.
- All 11 real refusals are in the loop run, so the real evidence is one place. The other 12 had a far field in more of the sweep and were lost all the same:
  the rule does not see those, and the count of three still bounds them.
- It is not asked of other legs: of all real legs it would have refused 17 of 58 lost ones and 9 that were not.
- A share of 0.15 refuses fewer (twin 94 lost, 6 not), 0.35 more (146 and 18, and real 4 that were not lost).

**The first two headings.** Legs that set off at a place with three stops behind it, over the 79 real traces and 3461 of the twin's:

| heading within 30 degrees of | real: lost, not lost | twin: lost, not lost |
|---|---|---|
| the first or second stop's only | 4, 0 | 15, 5 |
| none of the stops' | 3, 8 | 14, 16 |

So from the third stop on these headings wait behind the others. They are not closed for good: one in four on the twin got through, and a rover with few ways out may have no other. When nothing
else is left they are tried once more, before the run would end. The bound of three stops to one heading holds.

**Host tests** (`test_explorer`, `test_explorer_camera`), the rig of the table above, its sweep now saying what there is to track:

| | the count of three alone | with the sweep asked |
|---|---|---|
| one way blind (80 degrees) | 3 stops, away at 43 s | 1 stop, away at 30 s |
| 120 degrees blind | 9 stops, away at 62 s | 3 stops, away at 43 s |
| every way blind | 9 legs stopped, ends at 83 s | 1 leg stopped, ends at 70 s |

260 degrees blind is the case that gets slower: away at 86 s, not 76 s, as it looks round before it turns.

**The same rig drawn at random** (420 draws: blind sector 40 to 340 degrees, its place and radius, a director, match looks, frame changes), with the sweep asked against not (`min_share` 0):
232 runs explored the room, not 182. 62 explored only with it, 12 only without. In 9 of the 12 at least half of the last legs refused were to headings inside the blind sector; in the other 3 the run ended
on the count of stops. Inferred: without the rule they got through on the half second that the rig lets a blind leg run. More turns do not help them: with 18, a full circle, it is still 11.
The turns first went to and fro over some 20 degrees in some runs (PR #334's review). Keeping them one way changed 2 of the 420 outcomes, both for the worse (234 explored before); it
is kept because six turns then cover the 120 degrees they are bounded for.

**On the twin: 24 runs with the two rules (2027-01-01).** All passed, and `tools/lost_legs.py` finds 14 stops and no group of 2 or more.

| | runs | drove 0.15 m after |
|---|---|---|
| no VISION_LOST stop | 15 | 12 to 21 s |
| stopped once | 4 | 31, 31, 31, 32 s |
| stopped twice, to different headings | 5 | 37, 38, 39, 39, **43** s |

- **Better than the count of three alone** (47, 55 and 60 s in its 3 runs that reached it), but not every run is under 40 s.
- **The sweep was asked and refused legs in all 9 runs with a stop** (1 to 4 each), and each of them then drove off.
- **The 43 s run** (`7b`) lost its first leg, turned to look at a frontier, lost a second leg, and left on the third. The sweep was never asked about its second
  leg ([below](#where-the-43-s-went-2027-01-02)). Each stop costs a sweep and a new plan.
- **Nine runs had a stop, four the day before.** The rules act only after a stop, so they do not explain it; why is not known.
- **Not exercised:** the 20 degree turn and the second try of the first headings came in no run. They rest on the host tests.

The scripts and the replayed counts: `~/rover-data/analysis/2027-01-01-still-not-tracking` on mira. In a trace `tools/lost_legs.py` counts a lost 20 degree turn as a stop; in a log it does not.

## Where the 43 s went (2027-01-02)

The logs have no times. The times below are put together from the order of events in each log and from what the same phases take in 3461 recorded twin runs:
8.6 s for a station with a full sweep (in the runs set up as the camera rover; over all of them the median is about 6.5 s), 6.2 s for one made to look at a frontier (a narrow sweep), 1 to 3.5 s for a turn. **Inferred, not read off a clock:**

| run | stations, in order (s) | standing | turns and the first 0.15 m (the rest) | drove after |
|---|---|---|---|---|
| no stop (13 of the 15; the other two took up to 21 s and are not explained here) | 8.6 | 8.6 | 3 to 4 s | 12, 13 s |
| one stop (`5a`) | 8.6, look 6.2, stop 8.6 | 23.4 | 9 s | 32 s |
| two stops, the second on a turn to look (`9a`, `4a`, `5b`, `7a`) | 8.6, look 6.2, stop 8.6, stop 6.2 | 29.6 | 7 to 9 s | 37, 38, 39, 39 s |
| `7b`: two stops, the second on a leg | 8.6, stop 8.6, look 6.2, stop 8.6 | 32.0 | 11 s | 43 s |

Three quarters of it is standing and sweeping. No sweep was repeated and nothing waited. What `7b` has and the others have not is a second lost **leg**.

**Why that leg set off: the sweep was not asked.** Any turn that was not lost ended the rule, and the turn to look was not lost. The leg after it (to -127, from about
103 degrees: a left turn of 130) went unasked. That a turn was tracked says nothing of the next one the other way.

**Now** the sweeps are asked until the rover stands over 0.20 m from the stop, not only until the next turn. A sweep counts only for the heading it was made at: a plan
made in the middle of a turn (the map's frame moved) asks nothing.

**What it changes in the recordings**, by the same code over the replayed frames: legs from within 0.20 m of a stop, with one or more tracked moves since.

| | lost | of them refused | not lost | of them refused |
|---|---|---|---|---|
| real, 79 runs | 8 | 1 | 82 | 0 |
| twin, 118 runs with a stop | 10 | 8 | 27 | 0 |

- **Nine decisions change, all of them legs that were lost.** The real one is in the loop run. Six of the twin's eight are `7b`'s kind of leg: a turn of 126 to 155 degrees, lost after 21 to 31.
- Of the real rover's 7 lost legs that were let go, 4 had no frame the sweep could judge by. The twin's 10 all come from one day's batches (2026-12-23), so they are not ten separate cases.
- **Away from the stop nothing is asked**, also after a stop of another kind (`LOST`, or a back-off's): found in review, where the run ended after six short turns (`lost_away_from_stop_test`).
- **Two rigs drawn at random**, 1200 draws each. The one above: no draw changes. One with the camera as the range and unknown patches near the rover: 13 change, one gets away
  16 s sooner, one gets away that did not, none later. The case is rare there too, so the first rig shows no harm and no gain.
- Host tests: `lost_then_look_test` (`7b`'s order of events) and `lost_leg_frame_change_test`; each fails without its part of the change.

**Not done: prefer a leg that can be tracked over a turn to look.** In the 24 runs 4 of the 5 turns to look after a stop were lost. The recordings do not bear it
out: of 9 such turns 4 were lost, of 952 legs with a turn over 30 degrees 422, the same share. What other leg there was is not recorded, so its cost cannot be checked.

**What to expect.** One run in 24 had this case. Whether its sweep would have refused the leg is not known (the log has no counts of it); in the four runs of the row above, a sweep from nearly
there saw nothing on the left in any of 13 to 24 frames. Four other runs took 37 to 39 s with two stops, and this does not touch them. So 24 of 24 within 40 s may still fail by a second or two
without anything being wrong: two stops stand for about 30 s, three for about 38 s, before any turn.

Scripts: `~/rover-data/analysis/2027-01-02-look-after-lost` on mira (`run.sh`, `fuzz.sh`).

## How they were run

The issue's bar, 24 runs with the test's old condition: no leg to nearly one heading stopped more than three times at one place, and 0.15 m driven within 40 s.

In a throwaway worktree of robo-control's main (`$RC`), two edits of `tests/test_sim_parity.py` put the old condition back and keep the log. Neither is committed:

```python
wait_until(lambda: math.hypot(twin.xy()[0] - before[0], twin.xy()[1] - before[1]) > 0.15, SLOW, "0.15 m")   # was: ... or abs(angle_delta(...)) > 30.0
print(f"DROVE after {time.monotonic() - asked:.0f} s")   # a new line after it, in the try; and in the finally, `> 30` becomes `>= 0`
```

```sh
RB=<this branch's worktree>; RC=<the robo-control worktree>; OUT=~/rover-data/analysis/2026-12-31-lost-leg-loop/after; mkdir -p $OUT
export ROBO_ROBOT_PATH_ROVER=$RB PYTEST_ADDOPTS="-k driven_seen_and_mapped"
~/code/claude-runs/bin/robo-gate -C $RC rover-built
one() { ~/code/claude-runs/bin/sim-slot ~/code/claude-runs/bin/robo-gate -C $RC parity-test > $OUT/$1.log 2>&1; }
for i in $(seq 1 12); do one ${i}a & one ${i}b; wait; done        # two simulators at a time
grep -c "1 passed" $OUT/*.log                                     # 1 in each of the 24
python3 tools/lost_legs.py --each $OUT/*.log | tail -40           # the last line: "of more: 0"
grep -H "DROVE after" $OUT/*.log                                  # every one 40 or less
grep -H "loses the floor" $OUT/*.log                              # a run that ended for it never drives 0.15 m: the test then fails after 240 s
```

A log has no poses, so the tool takes the place as the same until a leg ends unlost; it can count too many. Look at the log before calling a 4 a failure.
In the runs before the change (the table in the issue) the loop came in 5 of 36, so 24 runs without one say little by themselves: look also for "giving up the frontier" and what came
after it. If no run has it, the rule was not exercised. For the rules of 2027-01-01, with `OUT` a new directory:

```sh
grep -c "VISION_LOST: stop and sweep" $OUT/*.log                  # the runs to look at: 1 or more
grep -H "nothing to track\|sweeping again\|tried once more" $OUT/*.log
```
