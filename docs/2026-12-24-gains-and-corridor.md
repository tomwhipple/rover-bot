# 2026-12-24: why the wheel gains fell on the G legs, and the chair-leg contact (rover-bot#149)

Two questions that `2026-12-24-held-legs-past.md` left open, answered from recordings and code (no simulator run). Q1: why the odometry's wheel
gains fell on the four "G" legs. Q2: whether the one chassis contact in three batches (2026-12-20 `05-fix#0`, `chair_leg2`) is a twin artefact.
Scripts and outputs are on mira in `~/rover-data/analysis/2026-12-24-gains-corridor/`.

**Method.** `slam-replay` (not a simulator) re-ran the filter over the go-home recording of every attempt of 2026-12-23: 44 with the forced hold,
37 free. It wrote the stall window per frame (`--stall`) and the sonar's range (`--csv`). Replayed against recorded, the mean gain on the final leg
differs by a median of 0.017 and at most 0.040, because the live run's frame timing is not the replay's. On 0.3 12#1 after the hold the two agree
within 0.001. `k`, the body's true travel over the pose's travel from the hold's end to the leg's end, is read from the replay against
`truth.csv`. It is open-loop: a closed-loop twin would have stopped the drive elsewhere.

## Q1: what let the gains fall

Line numbers are those of `pi/slam/odometry.hpp` on this branch.

**0.3 12#1, after the hold: the sonar, through a gain sd that nothing bounded.** This happened in four steps (`frames.py`, `merge.py`,
`m-03-12-1.txt`).
1. In the hold the window worked. The floor fits taught the gains down to 0.0605 between 0.81 and 1.01 s. The window then saw the stall and put
   them back to 0.0877 (`stall_window_restore`, line 1503).
2. SLIP was set at 1.95 s into the hold by fits reading no motion. It stayed set until the leg ended, for 203 frames. SLIP ends only on 3
   consecutive driven frames whose comparable fit reads 0.8 of the model or more (line 1737), and a driven frame with no fit starts that count
   again. After the hold there was no floor fit at all, so nothing could end it.
3. SLIP multiplies the gains' process noise by 3 (line 1036). The twin's profile has no cap on the gains' sd (`gain_sigma_max = 0`, line 467; the
   rover profile caps it at 0.04, line 1626). For 2.4 s after the hold no forward measurement came, and the sd went from 0.080 to 0.110. The twin
   prior is 0.02.
4. From 6.92 s the sonar's range-rate was used on 32 of the next 70 frames. With an sd that large, every frame moved the gains by the full step
   limit, ±0.013 (0.2 m/s/V per second × 67 ms, line 1169): 17 steps down, 15 up. The window was judged and open: the sonar read 50 to 90 mm over
   55 to 70 mm of the model's travel, which is no stall, and that was right.

   The fault is that the range closed at 0.68 of the body's travel (208 to 149 cm while the body went 874 mm; 0.75 on the frames used). It also
   reads in whole centimetres against 12.5 mm of travel a frame. The twin's beam is a 30° half-angle cone with its axis 8° off
   (`sim/rover_twin.py` `BEAM_*`), so the nearest reflector can lie well off the heading. `sonar_update` (line 1440) assumes a surface straight
   ahead.

So the gains reached the band's floor, 0.0605 = 0.0877 / 1.45, by 7.58 s and stayed near it. The filter's speed read 0.13 m/s against a true
0.187, and the replay gives k = 1.22. The model's own speed (0.182) was right all along.

**The 0.2 arm in the hold: two rules.** The table counts attempts whose gain fell by over 15 % in the hold. The replay shows 5 such attempts of
44 (`a-base-held.txt`).
- **The floor fit teaches while the window cannot judge.** This covers 0.2 05#0 (−31 %) and 03#0 (−33 %). The forward measurements in the hold
  came one frame in ten: the sonar's jump gate (0.06 m, line 295) refused the twin's flicker between 207, 241 and 257 cm, and the fits were
  sparse. So the 1.5 s window held 0 to 3 entries, 10 to 30 mm of the model's travel, under `gain_stall_min_m` (40 mm), and could not judge (line
  1498). The sonar is "consider" while the window cannot judge (line 1440, PR #282). The floor's forward fit has no such rule (line 1401): each
  fit read 0 to −1 mm against the model's 10 mm and moved the gains by the step limit (05#0: 2.23, 4.24 and 4.31 s).
- **The sonar's flicker hides the stall, and the restore ratchets.** This covers 0.2 11#1 (−28 %) and 0.3 05#2 (−16 %). With the body still,
  the sonar read 246 and 251 cm in turn (the twin's echo model flips between two objects). A "closing" of +40 to +50 mm passes the gate, and an
  opening of −50 mm does not, because the gate is centred on the predicted +10 mm. The window takes the mean of its frames' measurements
  (line 1460), so it read 90 to 150 mm of motion over 65 to 70 mm of the model's: motion, not a stall. Meanwhile the frames that read 0 taught the
  gains down at the step limit. When the window did see the stall (11#1: 1.26, 2.54 and 4.35 s), the restore went back only to the oldest of
  its 6 entries, not to the gain at the hold's start: 0.122 → 0.115 → 0.092 → 0.079.
- 0.2 07#0's recorded fall (19 %, one sonar frame) does not occur in the replay.

**Twin-only or real?** The sonar parts are the twin's alone. The real rover runs `slam_range_sensor = none` or `tof`, and then the filter ignores
the State's range (`pi/slam/main.cpp` lines 956 to 958): its only forward measurement is the floor fit. The floor-fit rule and the SLIP latch apply
to the real rover too. But the rover profile caps the gains' sd at its prior (0.04), which bounds what a latched SLIP can do there.

**Is it wrong?** Three of these rules are faults:
- SLIP stands on no evidence.
- The floor fit teaches the gains when the sonar, under the same rule, may not.
- The twin's sd has no bound.

The sonar's off-axis, centimetre range-rate is the twin's sensor model. It is not the filter's fault, but it is why the twin's go-home batches
(sonar) differ from the real rover (none or tof).

**Replayed on the recorded legs** (`variants.sh`, `variants-summary.txt`). "Held" counts the 44 held attempts, "free" the 37 free ones.

| variant | held: gain fell >15 % in the hold | after the hold | k > 1.15 | k < 0.85 | free: k < 0.85 | free: gain fell >15 % |
|---|---|---|---|---|---|---|
| main | 5 | 6 | 3 | 9 | 6 | 2 |
| `gain_fwd_judged` | 3 | 7 | 1 | 7 | 5 | 3 |
| `slip_stale_s` 1.0 | 5 | 6 | 3 | 9 | 6 | 2 |
| both | 3 | 7 | 1 | 7 | 5 | 3 |
| twin `gain_sigma_max` 0.02 | 0 | 0 | 2 | 6 | 4 | 0 |
| **both + `gain_sigma_max` 0.02** | **0** | **0** | **0** | **5** | **3** | **0** |
| `sonar_gains` off (diagnostic) | 2 | 0 | 2 | 15 | 11 | 0 |

The cap does most of the work. With it, the two switches finish the job: 12#1 goes from k 1.22 to 1.00, 05#0 from 1.24 to 1.01, 03#0 from 1.15
to 0.94, and 11#1 from 0.99 to 0.94. `slip_stale_s` alone ends SLIP on 12#1 but the sd stays at 0.093 (k 1.26): the cap is still needed. Taking the
sonar's teaching away makes the pose over-read (k < 0.85 on 15 of 44 attempts), so the twin needs the sonar to teach its gains.

**The change on this branch** behaves exactly as main does by default:
- `OdomConfig::gain_fwd_judged` (default false): the floor's forward fit teaches the gains only while the stall window can judge, as the sonar's does.
- `OdomConfig::slip_stale_s` (default 0): a driven frame with no comparable fit neither counts toward ending SLIP nor starts the count again, and
  SLIP ends once no comparable fit has come for that long.
- `slam-replay --odom-param` accepts both, and `sonar_gains`.

Host tests in `test_odometry.cpp`:
- `test_sparse_fits_on_a_held_body_do_not_teach_the_gains`: a 4 s hold with a fit every tenth frame. 0 % with the switch, −32 % without. With the
  switch, fits every frame still teach a plant at 0.7 of the prior: 0.066 against the prior 0.088.
- `test_slip_ends_when_the_fits_stop`: SLIP ends 1 s after the last fit, and the gain sd after 3 s is 0.069 against 0.085.

The twin's cap is not changed here, because every twin test runs that profile. All three need the batch below.

**The batch that decides it** (by day, under `sim-slot`, as 2026-12-23's `onerun.sh`/`lanes.sh`). Arm A is main. Arm B is a second worktree with
`gain_fwd_judged = true`, `slip_stale_s = 1.0` and, in `OdomConfig::twin()`, `gain_sigma_max = 0.02`. Both arms run `test_go_home_twin`, old
mast, `TWIN_HOLD=0.80,4.4,103,xy`, twin seed = run index: 16 held and 6 free runs an arm. If `fix/149-stall-fallback-scale` has landed, run both
arms on it with the same `home_stall_fallback_m` in each.

Bars, written before any result is read. Take B only if:
1. In B's held legs the gains fall by over 15 % (from the hold's start to the leg's end) on at most 1 in 8 legs, and on fewer legs than in A.
2. B's held legs off the centroid by over 0.15 m either way number no more than A's.
3. B's free runs all pass, and their true park error median is within 0.02 m of A's.
4. `test_odometry_twin` and the twin tours in the gate pass on B.

Separately, the twin's go-home batches should also run once with `slam_range_sensor = none`, as the real rover does: the sonar's range-rate is
behind most of the G legs.

## Q2: the chair-leg contact

Read from the code and from `trace.csv` of the run; scripts in `q2/` (`legsonar.py`). The run kept no recording and no map (`roverslam.log`: not
recording, `map_saves = 0`), so its sonar map was rebuilt from `trace.csv` at about 10 Hz by `mapper.hpp`'s rules. The rebuild leaves out the
per-reading pose weight and the shadow rule.

**(a) The chair legs were not in the map.** That run's map was the sonar's alone (`slam_range_sensor = sonar`, camera floor layer not used).
- Of 96 readings with `chair_leg2` inside the 30° cone, 32 returned the leg's range, 29 something nearer and 35 something past it. The twin's sonar
  sits 0.280 m up (`sim/rover.xml`) and the legs' tops are at 0.28 m (`lab_2026_12_07.xml`), so it hears them only now and then, a twin artefact.
- In the rebuilt map the leg's own two cells read −50 (free) and 24 to 25 of the 25 cells within 0.10 m of it were free. A 4 cm post fills part of
  one 5 cm cell, and the free cones of the readings past it outweigh its weak arc. The run logged no map abandons.
- On the real rover (`none` or `tof`) only the camera's floor layer can mark a post. It marks only while the post is ahead, within 1.0 m
  (`floor_layer.hpp` `max_mark_m`). A post beside the body is not seen by anything.

**(b) The corridor check does not keep the body clear of a post beside the leg.**
- `corridor_blocked` (`pi/slam/explorer.hpp` lines 3564 to 3599, the predicate of #199) samples three lines, `{-r, 0, +r}` with r =
  `plan.body_radius_m` (0.10 in the twin, `grid_planner.hpp` line 62; the real rover's `slam_body_half_mm` 83). The planner's `margin_m` (0.08) is
  not added.
- With `leg_rules`, samples within r + `leg_foot_extra_m` = 0.15 m of the current pose are skipped (line 3574), so whatever stands abreast of the
  body is never looked at.
- `home_final` (lines 2626 to 2693) starts the final leg without asking `leg_refused`; retrace legs do ask (line 2430). The abandon check then
  leaves out the leg's last 0.35 m (`leg_check_len`).
- In this run, at the leg's start (by the pose), `chair_leg2` was 0.063 m along the leg and 0.129 m to its left: its face 0.109 m from the
  centre line, 9 mm past the r line. With all four legs' cells set to occupied (+100), the check refused 0 of 132 final-leg rows: the leg's cells
  are reached only by samples inside the 0.15 m skip. The true contact came with the pose about 0.3 m ahead of the truth.

**A real-rover risk, not only the twin's.** A post the map does not hold cannot be avoided, and on the real rover nothing sees a post beside the
body. Even a perfectly marked post beside the leg's start passes the check. The twin's part is only how unreliably its sonar hears the legs.

What should change (in `explorer.hpp`; the switches and the batch first):
1. With `leg_rules`, also sample at ±(r + `plan.margin_m`), the planner's own clearance.
2. Skip only the cells within r of the leg's start, not a 0.15 m disc round the current pose at every check.
3. Ask `leg_refused` of the final leg in `home_final` before `begin_turn`, as the retrace legs do, and stage again from a sideways offset if it
   is refused.

Point 3 touches the lines that `fix/149-stall-fallback-scale` changes in `home_final` (around line 2669), so it waits for that branch. All three
help only when the map holds the post, so a staging pose whose straight line to the marker keeps r + margin clear of marked cells is the stronger
form. The case is rare: on the final legs of 2026-12-21 (65 attempts) and 2026-12-23 (37 free) the nearest chassis clearance to a chair leg was
0.34 m and 0.59 m.
