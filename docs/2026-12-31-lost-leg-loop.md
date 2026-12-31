# 2026-12-31: Explore chose a leg the camera had just lost, again and again; now it gives the frontier up at the third stop (rover-bot#332)

Recordings, logs, host tests and 24 simulator runs; no rover. The simulator runs are at the end.

- **The camera has nothing to track where the leg sets off, and standing still hides that.** Any frame in which nothing moves clears `VISION_LOST`. The sweep
  ends, the leg sets off, no frame measures anything, and 8 frames later (0.53 s) it is lost again.
- **The real rover did it once in 79 recorded Explores.** That run stood at two places for 105 s and 150 s.
- **Now** the third stop at one place gives the frontier up until the rover is elsewhere. In the host rig the longest repeat falls from 11 stops to 3.
- **On the twin, 24 runs:** no leg to one heading was stopped more than twice at one place. The rule acted in 3 runs, and those took 47, 55 and 60 s to drive off:
  the loop is bounded, but the issue's 40 s is not met.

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
after it. If no run has it, the rule was not exercised.
