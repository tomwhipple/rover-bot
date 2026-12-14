# The camera's marks: lifted by the frames that contradict them, and the no-floor face carried to the next run (rover-bot#159, 2026-12-14)

Exploring runs ended "blocked: no leg could be driven" while open floor was still reachable: on 2026-12-11, 12 of 13 runs not stopped by a person
(`tools/blocked_runs.py`, `docs/2026-12-14-probe-trigger.md`). The boxed-in record of that afternoon
(`~/rover-data/analysis/2026-12-11-boxed-in/RECORD.md` on mira) found two parts to the loop: the run's own stop marks (33 of 43 "the map changed under the
leg" abandons had one in the corridor; they lived until the second look or the run's end, whatever the camera saw afterwards), and no memory across runs
(each new run planned the same legs into the same corner: the marks lived only in the run's explorer, never in the map).

## What was chosen, and why

The record lists three candidates for this step.

- **Option 1, learn the floor from views of other places and times.** It changes what the floor model *certifies*: the floor-model study measured 28 to 42 % of
  not-floor patches let in by every loosening of brightness, and the record's a/g split (real obstacle against refused carpet) is open by 37 stops. It
  touches the one rule that keeps the rover off floor nothing certified, and needs a height test that does not exist. Not this step.
- **Option 3, a creeping probe at an "unknown, floor-like" stop.** The probe exists (#123) but is never offered at a no-floor stop, its trigger does not
  tell a seam from an obstacle (`docs/2026-12-14-probe-trigger.md`), and offered there it would drive at pictures the model did not describe at all. Not
  this step either.
- **Option 5, remember the no-floor face, with an age.** Chosen, with one change of form. The record's own risk for it is that a false mark (the hallway's
  darker carpet) walls the rover in for good. Written into the occupancy grid it would: the saved map is the fused grid, a loaded map is the sonar's grid to
  start from (`mapper.hpp` `load_grid`), and the camera never lowers a sonar cell held at 8 or more (`floor_layer.hpp`). So the face is not a grid cell. It
  is a mark of the explorer's kind (a no-go capsule) that (a) a contradicting frame lifts, and (b) the explore service carries from run to run while it
  runs, as long as the floor model that refused the picture lives (that model is not saved with the map either; persisting both is the record's option 2).
  Its age is therefore the evidence, not a clock: the face lives until a frame follows the floor through it, a probe crosses it, or the service restarts with
  a model declared afresh.

Nothing here changes what the rover may drive onto. A mark only shapes the plan; a lifted mark lets the planner send a leg there, and that leg is stopped by
the camera exactly as every leg is (the no-floor rule, the bottom-row bound, the foot, the 0.30 m of unvouched travel). Marks made by contact (STUCK, the push
and tilt stops), by the sonar or by the time-of-flight sensor are never lifted by the camera.

## The rule (`pi/slam/explorer.hpp` `contra_of`, `contradict_marks`)

A camera mark (a camera stop's capsule, a leg's refusal mark in the camera mode, a carried face) is lifted after `mark_contra_frames` (3) frames in a row,
head within `pan_centred_deg` (12 degrees), each one followed by the floor model, answered, with the picture's bottom row floor (no bottom-row bound) and the
floor followed clear (to the foot, or to `clear_to_m`) at least `mark_contra_margin_m` (0.10 m) past the mark's far edge; the mark's middle ahead of the lens
within the body's corridor (`body_radius_m + margin_m` either side) and its far edge plus the margin within `trust_m` (1.0 m). A frame that has the mark in
view and does not follow the floor through it (no floor in the picture, a bottom-row bound, a foot short of it) starts the count again; a frame that does
not have it in view says nothing. A no-floor mark is 0.30 m from the lens, inside the blind strip (0.55 m): it is judged by the bottom row, the evidence
every leg's start already rests on. Three in a row is the no-floor rule's own count: three frames made the mark, three unmake it.

Faces: a no-floor stop's capsule is also remembered (`carry_faces`, at most 32, oldest dropped). `ExploreService` copies them out of each run and seeds the next
(`seed_faces`): an exploring run starts with them as marks; a go-home or go-to run keeps them without planning round them (a stale face must not cost the way
home). The second look forgets them for its run only. `run.txt` counts `marks_lifted`, `faces_marked` and `faces_carried`; `tools/blocked_runs.py` prints them.

## Evidence

**Host tests** (`pi/slam/test_explorer_camera.cpp`):

- `mark_lift_rule_test`: the rule on hand-fed frames: no floor, a foot short of the mark, a bottom-row bound, two clear frames then a no-floor one, a panned
  head, another heading, a pose beyond the mark: each leaves the mark; three frames that follow the floor past it lift it, for the run and for the faces.
  Off with `mark_contra_frames = 0`; faces kept without marks in a go-home run; none with `carry_faces` off or with the sonar.
- `stale_mark_loop_test`, **the loop**: a ring of six no-floor marks 0.47 m round the rover (the doorway corner's state: five or six alive at once), the
  floor then one the model follows. Marks kept: the run ends after 10 s, "open floor the camera could not certify: 1 frontiers, none with a way to them",
  0 legs driven. Marks lifted: 3 lifted, 7 legs, "explored: no frontier left" after 130 s, 5.1 m. The same with the second look on (a run the planner ends
  has no aborted legs to earn it). Then a run with no floor in any picture keeps all 4 of its faces, and the next run starts with them as marks.

**Replay on the real recordings** (computed measures only; scripts and tables in `~/rover-data/analysis/2026-12-14-stale-marks/` on mira: `lift_1211.py` -> `marks_1211.csv`, `faces_cross.py` -> `faces_cross.csv`).
The closed loop cannot be replayed (a lifted mark or a carried face changes the legs that follow), so these count what the rule and the faces would have
acted on in the recorded runs, not the runs that would have followed.

- Within a run, 2026-12-11 afternoon (the only session with per-frame camera verdicts of the model the rover ran: the record's carried replay): of 145
  stop marks 19 would have been lifted before the second look or the run's end (15 of 123 no-floor, 4 of 21 blind-strip); 99 were in view but never had
  three good frames in a row, 27 never in view. Of the 33 abandons over an own capsule, 1 had it lifted first. The corner's pictures stayed undescribed
  (3657 of 8853 frames of the first instance "no floor"), so lifting alone does little there: it is the safety valve that keeps carried faces from walling
  the rover in (43 of the 123 no-floor faces would have been lifted before the service instance ended).
- Across runs of one service instance, the stops that came within 0.35 m of a face an earlier run left (legs the carried face keeps the planner from
  planning): 2026-12-11, 110 of 185 camera stops (59 %), 96 of the 158 stops of the runs that ended blocked (61 %); the afternoon with lifts applied, 88 of
  137 (64 %). 2026-12-10: 58 of 453 (13 %; 310 of its stops are from instances without the no-floor rule). 2026-12-12: 8 of 72 (an upper bound: runs
  grouped by map where the log was missing).

## The twin's count (rover-bot#159 Next 1, by day)

Run the regression check's command (`docs/2026-12-10-explore-regression-check.md`) on two worktrees of main: the commit just before this change and this
change's commit: `sim/explore_run.py lab_norange OUT/sN --seed N --conf-set slam_range_sensor=none --conf-set slam_body_half_mm=100`, N = 1 to 16, two at a
time. For each side count the runs whose `result.json` explorer reason says "no leg could be driven" (the Done-when measure: at most 1 of 16 on the fix's
side), and those that say "open floor the camera could not certify" with frontiers left (the loop's other ending, as in the host test); and per run the
"the map changed under the leg" lines in roverslam's log, and on the fix's side `marks_lifted` from `run.txt`. Each seed is one run of a fresh roverslam, so
the batch measures the lift rule only: carried faces need runs in a row on one service (the real check, #159 Next 3, counts them with
`tools/blocked_runs.py`, which prints `marks lifted` and `faces carried`).
