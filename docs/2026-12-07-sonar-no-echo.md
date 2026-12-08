# The sonar's no-echo and jumping readings: what the mapper and explorer did, and what they do now (rover-bot#46, 2026-12-07)

On the real floor on 2026-12-07 the sonar was a poor witness: from about 1.2 m off a wall under a desk (cables, a leg, a baseboard) it gave
no echo (the firmware's 999 cm) for minutes with a wall 1.0 to 1.2 m ahead; facing a desk with a bag and cables 2 m away it also gave none;
on five legs toward a wall with a plastic bin in front its range changed by 56 cm and 11 cm for moves of 37 and 36 cm (it jumps between the
bin, the desk and the wall). This record audits what the code did with that, adds a sonar fault model to the twin, and makes the mapper and
the explorer safer against it. Twin and host replays only; nothing was run on the rover.

## 1. The audit: what the code did

**No echo never reached the mapper.** The firmware's 999 becomes `valid=false` in roverd, so `BusState.have_range` is false and
`Mapper::on_state` is not given a reading: nothing is drawn, no cell is freed, no frontier is made by it. Replays of every real recording show
"no-echo rays 0" and no change: tape-leg7 and starts-fwd-rev-01 (almost all no echo) draw *nothing at all* (0 readings). So the feared
"free floor out to 3.7 m through a wall" does not come from the 999. The worry in the brief is real but arrives by other roads:

1. **A far valid reading is trusted as free space.** A flip to the desk or wall behind (or a 373 cm valid maximum: 58 of 2798 readings in
   tape-leg6, 16 of 2792 in tape-leg7) frees the whole cone out to `clear_reach_m` (3.0 m) at the nested weights (-2/-4/-6 per reading),
   *through* a nearer wall or bin that other readings had marked. The planner drives through cells at or under -8 and treats occupied as
   at or over +8, so a few far readings over a thin marked wall give a free corridor through it, and a frontier (a free cell next to unknown)
   appears beyond. The existing jump rule (250 ms, 8 degrees of pan, 15 cm) discounts a lone flip but not a run of them (bursts of about two).
2. **A wall the sonar never sees is met by contact.** With no echo ahead nothing slowed the rover (the creep is for cells not known free and the
   last 0.25 m of a leg). The sonar stop (32 cm, two readings in a row, head centred) needs a valid near reading. The breakaway ladder then
   pushed: cap 0.73, +0.05 per 0.2 s, "blocked" after 1 s at the cap, or STUCK (the odometry filter, about 0.75 s). Real speeds are 0.14 to
   0.3 m/s because of `min_pwm` (carpet stall), so contact is at 0.14 to 0.3 m/s and the push lasted about 1.4 to 3 s with the level rising to 0.70.
   The body has no bumper; the chassis is what touches.
3. **The range stop is late for thin things.** x-leg1 stopped at 26 cm on a 32 cm threshold: two readings of a 20 Hz sonar at 0.2 m/s is 1 cm,
   but the second reading and the 50 ms Intent plus wheel run-on and the target jumping in from 45 cm (thin legs are first heard at about 45 cm)
   cost the rest.
4. **Thin objects are not drawn.** x-leg1's map has *no* chair frame: free where it stands, one far wall at about 1.9 m marked. A chair leg
   returns lone near readings which the jump rule discounts, and a lone near dip is also real (23 cm in 381 at rest). The only mark a leg's
   legs leave is the STUCK/range-stop no-go capsule.
5. **The camera floor layer is off by default and is not a wall detector.** Nothing else sees a wall.

## 2. The twin: a sonar fault model (option)

`rover_twin.py --sonar-faults floor-2026-12-07` (`sim/sonar_faults.py`, off by default; `--sonar-graze DEG` overrides the angle). Per ray of the
31-ray fan:

| fault | rule | rate source |
|---|---|---|
| soft zone | a geom whose name starts `soft` never answers (a desk front with cables, a curtain): the 999 | tape-leg6/7, starts-fwd-rev-01: no-echo episodes were 100 % inside the cluttered-desk zone and 0 of about 12 000 readings in the open floor sweeps (floor-0x) |
| grazing | a surface seen more than 60 degrees off its normal does not answer | a guess (the doorway tests and the bench sweeps give 45 to 60 working); change it with `--sonar-graze` |
| jumps | when two objects answer, the next one farther answers instead of the nearest with probability 12.6 % per reading, in bursts of mean length 2 | tape-leg1 at rest at 1.51 m: 27 of 215 readings flipped to the far wall, bursts of about 2 |

The sensor model keeps its 4 m maximum. `sim/worlds/softpanel.xml` is the doorway world with a thin `soft_desk` panel across room A (parts/softpanel.xml);
the `softpanel_east` and `doorway_faulty` named runs in `sim/explore_run.py` use the fault model (`make explore-twin EXPLORE_RUNS="softpanel_east doorway_faulty"`).
The deterministic host twin of this (pi/slam/test_sonar_faults.hpp, a C++ copy) runs in `test_explorer_sonar` in simulated time with seeded noise.

## 3. What changed

**Mapper (`mapper.hpp`, `MapConfig`)**
- `shadow_scale` 1/3: free evidence from a reading is scaled to a third for cells beyond a cell already held as occupied on the axis, so a far
  flip cannot wash out a wall that stands in the way (7 to 23 readings affected on the real recordings: x-leg1 7, floor-03 14, floor-06 23).
- `free_trust_m` 2.0 and `far_floor` -6: a reading alone never frees a cell farther than 2 m from the sonar below -6 (planner: not drivable until -8).
  Farther floor becomes drivable only when a nearer look (a later station, another bearing) adds the rest. Sweeping 2.0 / 1.5 / 1.2 in the closed
  loop: 1.5 gave the least false free (8.7 %) but left a scenario unfinished ("no leg could be driven" at 87 %); 1.2 cost 20 % in time. 2.0 kept.
- Both settable in `slam-replay --map-param shadow_scale= free_trust_m= far_floor=`, counted in the map summary.

**Explorer (`explorer.hpp`, small and local)**
- Hit rule: moved over 0.07 m/s on three pose frames, then still 1.2 s with the wheels driven and no SLIP, within 1 s of the fast run, ends the leg
  as STUCK does (stop, back off, no-go mark, sweep, plan), counted `hit_legs`. This is what makes an unseen wall cost about 1.2 s of push, not 1.4 to 3 s.
  Shorter times (0.6, 0.8 s) caused false hits in the lopsided-floor stress legs.
- Speed-scaled range stop: the stop and slow distances grow by `stop_lead_s` (0.4 s) times the speed, still two readings in a row.
- Blind creep: with the head centred and no valid range for `blind_s` (0.8 s) the speed is the creep. A far *valid* range is not blind.
- No clearance logic. The owner steer is that the rover may drive under furniture with enough clearance; nothing here penalises floor under
  furniture. If a clearance rule is ever added its height must be a configuration value; it needs measuring (highest point is the pan head with the
  camera, about 0.17 to 0.20 m; lens at 0.165 m).

## 4. Real maps, before and after (replays of the recordings)

`slam-replay` of each recording with the old and the new mapper. Free cells (5 cm) and occupied cells:

| recording | free before | free after | occupied before | after |
|---|---|---|---|---|
| x-leg1 | 2469 | 2347 | 24 | 22 |
| tape-leg1 | 2606 | 1687 (-35 %) | 42 | 41 |
| tape-leg4 | 1109 | 1109 | 27 | 27 |
| tape-leg5 | 1324 | 1007 | 36 | 34 |
| tape-leg6 | 769 | 769 | 15 | 15 |
| floor-03 | 5331 | 4211 | 160 | 169 |
| floor-06-wander50 | 4803 | 3702 | 82 | 92 |

Walls and marked objects are the same; what goes is floor beyond 2 m from a single look (held grey, "maybe"). Pictures (white free, grey unknown,
black occupied, blue path; no-echo arcs would be orange but there are none, see section 1): `docs/img/2026-12-07-sonar-<name>-before.png` and
`-after.png` for tape-leg1, floor-03 and x-leg1. In the floor-03 pair the room's rim is unchanged and the cone beyond it fades to grey. x-leg1's
chair frame is not drawn before or after; the new rules do not add thin-object marks (section 6).

## 5. Twin results (before = old rules, after = new)

Closed-loop host test, `test_explorer_sonar` (simulated time, seeded, 3 x 3 m room, panel the sonar cannot hear with the wall behind it answering, 3 seeds):

| scenario | before | after |
|---|---|---|
| soft panel | contacts 3 to 5, first touch 0.17 m/s, pushed 1.42 to 1.48 s at level 0.70, false free 24 to 30 % | contacts 3 to 4, first touch 0.14 to 0.17, pushed 1.23 to 1.29 s at level 0.60 to 0.65, false free 18 to 24 % |
| faulty sonar, no panel (jumps, grazing) | coverage 100 %, 180 s, false free 19.6 % | coverage 100 %, 183 s, false free 13.6 % |
| perfect sonar | coverage 100 %, 203 s | coverage 100 %, 179 s |

The rover still touches the invisible panel (an invisible wall with a hard wall behind it cannot be told from open floor by this sonar); the rules cut the
time pushed, the speed at first touch and the false free share. Real-time MuJoCo runs (`make explore-twin`, 300 s cap, `sim_total` is the time to the end):

| run | sim time | coverage | contacts | false free |
|---|---|---|---|---|
| softpanel_east before / after | 266 s / 158 s | 96.8 % / 80.0 % | 0 / 2 (both at the panel, 0.09 to 0.12 m/s, -1 mm) | 22.4 % / 9.6 % |
| doorway_east before / after | 96 s / 216 s | 81.5 % / 86.7 % | 0 / 0 | 0.5 % / 3.3 % |
| doorway_faulty before / after | 132 s / 211 s | 82.1 % / 85.1 % | 0 / 0 | 1.5 % / 4.5 % |

Reading: the new rules make the explorer need more stations (about twice the time in the doorway world) for the same coverage, as expected from the far-floor
rule; coverage is not lower. In the soft panel run the old build never touched the panel by luck of its path (it lost its pose before the end, 266 s);
the new run touched it twice and ended with its frontiers declared unreachable (80 % coverage). This is a result of three runs, not a rate; the closed
loop above is the one with seeds and numbers. The "pose is lost" ending of the older runs is the doorway world's known visual-tracking ending, not the new rules.

## 5b. What stops the rover at a wall the sonar does not see (checked against main after #114)

Nothing in the sonar or the odometry can know the wall is there; what stops it is what notices the body not moving, and that depends on the camera:

| camera | what stops it | after how long |
|---|---|---|
| tracking well (a still, good floor fit) | the filter's STUCK (positive evidence: still good fits, wheels driven 0.6 s, head centred), then the explorer's blocked/STUCK leg end; the new hit rule is the backstop (pose speed falls under 0.03 m/s after the filter zeroes it) | about 0.75 s of drive plus the still frames; the hit rule 1.2 s after the speed fell |
| lost (VISION_LOST after 8 frames) | the explorer's VISION_LOST stop (stop and sweep, back off if a wall is under 80 cm ahead) | well under a second of frames |
| marginal (fits poor or few, neither still nor lost) | **nothing but the end of the leg**: since #114 STUCK needs positive evidence, the filter's speed coasts on the wheel model, the breakaway controller reads "moving", the explorer's no-progress rule (5 cm in 4 s) reads progress, and the hit rule never sees a still pose | the leg's length: up to 1.0 m, that is 7 s at the 0.15 m/s cruise and about 16 s at the creep the blind rule now sets (0.06 m/s), pushing at the level that moved the rover before |

So the marginal-camera case is a gap that this change does not close and the blind creep makes longer in time (shorter in speed at contact: 0.06 against 0.15 to 0.3 m/s). The twin
tests above use a plant whose pose really stops, so they do not exercise it. Fixes that fit: a time cap on driving blind (leg of at most 0.4 m while no valid range and the
camera not tracking well), or a motor-current/voltage-sag reading if the hub can give one. Neither was done; the first real run should be watched for it (a long push at a wall
with `no progress` and `hit something` never logged and the leg ending by arrival). Note also (#114): the real "2.5 s stall" on run x-a was a creep of 3 to 5 cm/s, not a stall;
the hit rule's 0.03 m/s still threshold is under that, and `hit_fast_mps` (0.07) means a creep alone never arms it.

The range stop came late on the real rover (26 cm and 19 cm against 32): the reading jumped from far to near in one step, so there was no earlier reading to lead from. The speed-scaled
lead helps only when the readings come down gradually; a one-step jump onto a thin object can only be stopped after it arrives (the stop distance at 0.2 m/s is about 5 cm of travel).
The creep before a wall that was heard late is what keeps the contact at 0.06 m/s.

## 6. What remains

- **An invisible wall with a hard wall behind it is not detectable** by the sonar; the only defence is contact (hit rule, STUCK) at 0.14 to 0.3 m/s.
  A camera or other evidence of a wall is the real fix (the camera floor layer, off by default, is not one).
- Frontiers beyond unconfirmed floor are not ranked last (the far-floor rule makes them unreachable instead).
- A contact mark is not written into the occupancy map (only the planner's no-go capsule remembers it).
- Thin objects (chair legs) are first heard at about 45 cm and not drawn; the stop on them can only be late.
- The creep is mostly moot on carpet because of `min_pwm`.
- The unsteered reverse back-off (it swung 15 degrees left) is someone else's.

## 7. What to watch in the first real exploring run

- Stops from the hit rule on carpet mid-leg stalls (`hit something` in the log, `hit_legs`): a false one wastes a leg and drops a no-go mark.
- Blind creep (`blind_creep_ticks`) slowing legs in a large open room: no echo beyond 4 m is normal.
- More stations needed (free beyond 2 m only after a near look): the run may take longer or end with "no reachable frontier" earlier.
- Speed at contact (0.14 to 0.3 m/s) and the push time at an unseen wall (about 1.2 s).
- Under a desk with the sonar silent: the rover should creep and stop on touch, not cross. Driving under furniture is allowed; whether the pan head clears is
  not judged by the code and must be measured.
- Tune with `--map-param shadow_scale= free_trust_m= far_floor=` on replays before touching the code.

## 8. Tests

- `pi/slam/test_mapper.cpp`: real clips `pi/slam/testdata/sonar/tape-leg6.txt` (no-echo and 373 cm readings) and `tape-leg1-flips.txt` (flips), with the rules on and off.
- `pi/slam/test_explorer_sonar.cpp` (new): the closed-loop scenarios above in simulated time, seeded.
- `sim/tests/test_sonar_faults.py`, the `softpanel` world in `test_worlds.py`.
- `test_explorer.cpp`'s kerb test accepts the hit rule where it required STUCK.
