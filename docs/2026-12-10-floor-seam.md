# Floor seam: one floor covering meeting another (rover-bot#123)

Part of #123. The doorway record (`docs/2026-12-10-doorway.md`) found that the camera reads the lab carpet meeting the hallway's darker
carpet as "the floor ends here". The owner answered the question that record waited on ("the rover cannot reach any stairs"), so admitting a
new floor is allowed in this house. Refusing a drop stays a design property (the rover will be used elsewhere, a ToF sensor is on order), but its
absence does not block this work.

**Status of this PR (A): a classifier, its evidence, and the seam's effects behind a setting that ships as `observe`. It does not meet the
bar it was asked to meet.** Read "What it cannot do" before anything else.

## What was built

- `pi/slam/floor_seam.hpp`: `floor_seam_classify()`, run by `FloorLayer` after the follower on frames that have enough feet and a model
  that describes the floor. Fixed storage, integer cell statistics, no allocation. For each frame:
  1. The eligible feet are FOOT bands 0.45 to 1.6 m from the lens whose foot row is at least 1.
  2. A pair-consensus line `x = a + b y` **on the floor plane** (the feet projected through the camera model), at most 3 candidates. A line needs a
     span of at least 0.30 m, at least 8 bands and 75 % of the feet in its span within max(3 cm, 0.75 cell rows) of it.
  3. The far side: the median provisional prototype of the cells 2 to 5 rows beyond the line (a second appearance model, learnt from the far
     side), at least 75 % of those cells held by it; then followed up the band with the follower's own rule for 0.45 m of floor-plane distance
     (at least 0.25 m of picture must remain), 70 % of the bands passing.
  4. Texture: the far side's `t` at least 6 (a smooth painted wall is not a carpet) and within 60 % to 400 % of the near floor's.
  5. No strong vertical edges rising from the line (`edge_t` 60 over 6 rows, at most 10 % of the inner bands).
- `slam_floor_seam = off | observe | cross` (`pi/rover.conf`, default `observe`):
  `off`: not looked for. `observe`: looked for and logged (`slam-replay --seam-log`), nothing else changes. `cross`: a confirmed seam's bands
  are made CLEAR up to the line (no foot, so no capsule and no `object_giveup` count), the floor beyond is drawn at the existing far-floor class
  (-6: "floor, unconfirmed kind", unknown to the planner), `CameraRangeIn` says `seam`, and a leg that reaches the end of certified floor at a seam
  ends as a leg done ("explore: seam: the end of certified floor"), not an abandoned one. The third such leg in a row is abandoned (until the
  crossing leg of PR B exists the rover cannot go on from there, and a run must not re-plan the same leg for ever).
- Tools: `slam-replay --floor-dump/--seam-log`, `tools/seam_study_run.sh`, `tools/seam_study.py` (`summary`, `table`, `list`),
  `tools/frame_sheet.py`, `tools/frame_jpeg.py`, `tools/plane_motion.py`, `tools/seam_motion.py`.
- Test: `pi/slam/test_floor_seam.cpp` on a real clip cut from the doorway run (`testdata/real-seam-doorway-b`, 1 MB) and six committed negative
  clips (a bin, a chair's legs, the yellow tape, open carpet).

## Evidence

Replayed with the service's settings (`tools/seam_study_run.sh`), 23 recordings, 28 565 followed frames, about a million foot bands. A "seam" is
counted when the classifier accepts a candidate; "in the corridor" is a seam band inside the stop corridor (0.10 m each side).

| recording | used frames | foot bands | of them seam | frames with a seam | in the corridor | nearest seam in the corridor (m) |
|---|---|---|---|---|---|---|
| 20261209-204602 | 574 | 18967 | 0 | 0 | 0 | - |
| 20261209-204920 | 1347 | 46882 | 0 | 0 | 0 | - |
| 20261209-205533 | 821 | 31723 | 0 | 0 | 0 | - |
| 20261209-205925 | 798 | 30836 | 0 | 0 | 0 | - |
| 20261209-233118 | 1522 | 49788 | 0 | 0 | 0 | - |
| 20261209-234020 | 2158 | 75012 | 167 | 14 | 14 | 0.99 |
| 20261210-001129 | 864 | 26041 | 0 | 0 | 0 | - |
| 20261210-001645 | 2253 | 78940 | 0 | 0 | 0 | - |
| 20261210-002726 | 2307 | 81492 | 0 | 0 | 0 | - |
| 20261210-003452 | 2287 | 85705 | 0 | 0 | 0 | - |
| 20261210-004214 | 2614 | 92894 | 96 | 7 | 7 | 0.82 |
| 20261210-175939 | 430 | 12177 | 0 | 0 | 0 | - |
| 20261210-182031 | 605 | 21483 | 0 | 0 | 0 | - |
| 20261210-182507 | 2318 | 78992 | 0 | 0 | 0 | - |
| 20261210-183738 | 952 | 37814 | 0 | 0 | 0 | - |
| 20261210-184015 | 651 | 23413 | 0 | 0 | 0 | - |
| 20261210-184219 | 1766 | 63712 | 0 | 0 | 0 | - |
| 20261210-184900 | 943 | 35604 | 0 | 0 | 0 | - |
| 20261210-185312 | 1869 | 65391 | 60 | 6 | 6 | 0.97 |
| 20261210-185958 | 166 | 5846 | 92 | 5 | 5 | 0.96 |
| 20261210-190244 | 352 | 12498 | 32 | 2 | 2 | 0.93 |
| 20261210-190556 | 963 | 31700 | 66 | 4 | 4 | 0.57 |
| 20261210-191339 | 5 | 162 | 39 | 2 | 2 | 0.56 |
| **total** | 28565 | 1007072 | 552 | 40 | 40 | |

**Doorway runs** (`-185958`, `-190244`, `-190556`, `-191339`): the seam is recognised in 13 frames in the corridor, at 0.93 to 0.96 m from the
lens (0.56 and 0.57 m in `-190556` and `-191339`, at the edge of the visible floor). The rover stops at a foot about 0.12 m (stop distance) plus its
rest gap short of what it sees, so the stop is at a foot distance of about 0.6 to 0.7 m: **a seam seen at 0.95 m is recognised some 0.25 to 0.35 m
before the stop**, which meets the 0.3 m bar in 3 of 4 runs only on that reading, and with the caveat that the classifier fires in only 2 to 7
of the frames in which the seam is in view (it flickers: 5 of 166 followed frames in `-185958`). The three runs the brief named as starting in
the hallway (`-1919*`, `-192*`) do not exist in the recordings directory; only `-191339` does.

**Hand drive** (the lab server's rover video, 278 frames of the drive out, 12:28:35 to 12:29:43): no recording, so no run's model and no pose;
the classifier was run on single frames with a model learnt from each frame's bottom rows. One frame (index 42) is recognised, at 0.95 m.

**False seams: the bar is not met.** Of the 64 frames with a seam in the corridor before the last tightening and 40 after it, 13 are the
doorway; the rest are:

- the plywood panel leaning against the wall, with the black fan and a cable at its foot (`20261209-234020`, `20261210-004214`,
  `20261210-185312` t 262 to 264): about 25 frames. A smooth brown board with a straight foot line, floor-like in its texture and colour for the
  0.4 m the cells reach up it. Viewed with the Read tool.
- the lab wall's skirting heater behind a backpack and a chair (`20261210-185312` t 65 and 207): 2 frames, viewed.
- Before the share of far cells that the provisional model must hold went from 60 to 75 %, a cardboard box (`-205533`), boxes and a tripod
  (`-002726`) and two more frames (`-182507`, `-184015`) were also called seams; those are gone, at the cost of 2 of the doorway's 7 frames in
  `-185958`.
- Not viewed: the 3 frames of `20261209-233118` and 1 of `-001645` that were seams before the tightening (none after it).

No single-frame cue found separates the plywood panel from the hallway: the same line geometry, the same texture, the same far-model share, a
vertical streak measure (`aniso`) that is 80 to 230 on the panel and 80 to 170 on the doorway. A foot line seen once cannot tell a board from a
carpet; **that is why the setting ships `observe`**.

### The ground-plane cue under motion (item 2)

Measured with `tools/plane_motion.py` (direct ZNCC of the far region between frames 10 to 20 cm of travel apart, the near floor fitted for the
pitch and the travel, then the far scale `s` scanned; the floor gives s = 1, a wall s = d_foot/D). On the hand drive, hallway carpet at 0.8 to
1.5 m: s = 1.13 to 1.17 with a sharp peak (ZNCC 0.8): the floor's, within the pitch's uncertainty (0.5 degrees is +-0.15 in s). On the walls
and panels the fit's near ZNCC was 0.1 to 0.4 and s scattered 0.4 to 3.0 (the panel in `-234020`: 1.3 to 2.8; in `-004214`: 0.6 to 1.6), and
the doorway's own recordings gave 0.5 and 1.4 depending on whether the near fit was allowed to move the pitch. **It has a signal on the best
frames and none you could gate on at 10 to 15 cm: it is shipped as an observation in the tools, not as a gate.**

## Twin (rover_twin, level camera: the real-mount camera option is not on main)

Worlds `seam_carpets` (two carpets, same height), `seam_mat` (a dark mat on the same carpet) and `seam_step` (the hallway 6 cm lower) in
`sim/worlds/`, 240 s each, `--sensors truth`, `slam_floor_seam=cross`. In none did the classifier fire and in none did the rover reach the doorway:
the farthest it went was x = -0.34 m (carpets), -0.69 m (step), -1.71 m (mat: six camera stops at the dark mat's edge, which the camera reads as a foot as the doorway's seam was); each was
stopped by camera stops about 0.3 m short of what it saw and gave frontiers up. So the twin says nothing about a drop: **the classifier does not recognise the twin's seam, and so neither crosses nor refuses
anything there**. The twin's speckled carpets with a level camera are a poor stand-in (the first runs, without truth poses, lost the pose in
under 100 s).

## Cost

20 us per frame on which the classifier runs on this x86 host (19 to 20 us mean per frame taken), against about 30 us for the follower alone and
about 275 us for the JPEG decode. On the Pi 4's Cortex-A72 expect 3 to 5 times that: under 0.1 ms of a 66 ms frame.

## What made the owner's slow hand drive teach the rover (and the fast one not)

Not established from recordings: neither hand drive is in a run recording, so there are no frames with the model's state. From the code
(`floor_layer.hpp`): driven-over learning takes a snapshot of the patch every 0.08 m of travel (or 1 s), keeps 24, and teaches a snapshot's bands
only once the body has driven 0.55 m past it, within 0.15 m sideways and 0.45 rad of turn, with no stuck flag; frames while turning faster than 30
degrees a second are dropped. A slow drive makes many sharp snapshots per metre; a fast one makes few and blurred ones (the camera's motion blur
at 15 frames a second), and a hand-pushed rover that slips or pivots trips the turn and stuck gates. That is the hypothesis; the run recording of
the next hand drive (`slam_record_dir`) would settle it. It suggests the seam classifier's main job is just what the coordinator proposes: let
the rover creep over a classified seam slowly so that driven-over learning gets clean frames (PR B).

## What it cannot do

**It flickers and is not a usable trigger.** In the doorway run it fires in 5 of 166 followed frames; after main's floor-model change
(chroma limit 20 to 32, `0b78021`) it fires in none of the committed doorway clip's frames. `test_floor_seam` therefore logs that clip's
result and asserts only the negative clips and what is deterministic (observe never changes the explorer's input; cross says seam only where
the classifier found one).

- It does not separate a seam from a smooth wall-like board with a straight foot; it cannot be a gate in `cross` mode yet on this evidence.
- Its recall at the doorway is low (it flickers), so `cross` mode's effect holds for a frame or two; a seam memory (as `ApproachMemory` does for
  feet) is needed before the explorer can lean on it, and PR B's crossing leg is the physical check (a creep with the IMU watched) that single
  frames cannot give.
- The twin shows nothing about it.
- The floor model is in memory only: every restart forgets the hallway carpet. Persisting the prototypes with the map is a **named follow-up**
  (it changes the map file's format and loading; it does not belong in the classifier's PR).
