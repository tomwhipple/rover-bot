# The creeping probe's trigger on the floor model's "unknown, floor-like" (rover-bot#123 Next 1, #159 Next 2)

**Result.** The probe (`slam_floor_seam = cross`, `pi/slam/seam_probe.hpp`, record `docs/2026-12-10-seam-probe.md`) now triggers only on the floor
model's own answer, "unknown, floor-like" (model v2's soft state, `docs/2026-12-11-floor-model.md`), on every foot band across the body's corridor,
on each of the last 3 frames with a foot in the corridor. The v1 rule (wide, nothing upright, textured above) is gone: under `slam_floor_model = v1` no
probe is begun, and roverslam says so at start-up. The shipped setting stays `observe` (nothing drives). **Measured on the labelled stops of 2026-12-11,
no share of soft bands tells the hallway's carpet from a real obstacle, so the camera's answer is not a seam test**: `cross` stays off until the
time-of-flight sensor can say "nothing standing there" (#123 Next 2, #143).

Computed measures only: the replays and the labels below; no frame was opened.

## What was replayed

- `tools/seam_study_run.sh OUT "--floor-param model=2" <recordings>` (the service's camera settings, model v2, the seam log), with this branch's
  `slam-replay`, over every recording of 2026-12-09 to 2026-12-12 (85 with frames; each recording starts its own model from its first 3 frames).
- The two service instances of the afternoon of 2026-12-11 as one recording each (`~/rover-data/analysis/2026-12-11-boxed-in/replay/inst1`, `inst2`:
  the runs' frames joined, so the model is carried from run to run as the service carried it, and as a continued map now carries it since #207).
- Labels: the 145 camera stops of that afternoon, classed in `~/rover-data/analysis/2026-12-11-boxed-in/RECORD.md` from computed measures and a local
  vision model (not by a person; the record's own caveat: the split between "real obstacle" and "plain carpet refused" is uncertain, 57 to 96 obstacles).
  a: real obstacle (70), b: the hallway's carpet beyond the door, the true seam (15), d: the white desk foot (3), f: the blind strip after a turn (12),
  g: plain carpet the model refused (44), c: sun or shadow (1).
- `tools/probe_trigger_study.py OUT frames|stops|sweep CENSUS` computes every number below. The seam log's two verdict columns are the old v1 rule and
  this trigger on one frame; the "3 in a row" is computed from them as the explorer does it.

## Per frame (frames with a foot in the corridor within 1 m)

| replay | frames | old v1 rule | soft, one frame | soft, 3 in a row (shipped) |
|---|---|---|---|---|
| 85 recordings, model per recording | 57 283 | 21.1 % | 7.7 % | 3.4 % |
| 2026-12-11 afternoon, model carried (inst1 + inst2) | 4 930 | 11.7 % | 7.1 % | 1.6 % |
| the run that starts in the doorway facing the hallway (20261210-191927) | 318 | 0.0 % | 63.2 % | 55.0 % |
| the lab doorway runs (20261210-185958, -190244, -190556, -191339) | 1 543 | 9.2 % | 11.8 % | 6.2 % |

Requiring three frames in a row removes 55 % (per recording) to 77 % (carried) of the one-frame qualifications and keeps 87 % of them on the
hallway run, where the answer is steady. That is the only part of this change the frames support.

## At the labelled stops (2026-12-11 afternoon)

The probe reads the last frame with a foot in the corridor no older than 1.5 s at the stop (`explorer.hpp` `begin_probe`), and is never offered at a
"no floor in the picture" stop (123 of the 145). Model carried; in brackets the stops the explorer would offer a probe at:

| class | stops | with a foot frame in the 1.5 s | old v1 rule | soft, one frame | soft, 3 in a row |
|---|---|---|---|---|---|
| a real obstacle | 70 | 26 | 4 (1) | 3 (0) | 0 (0) |
| b hallway carpet (true seam) | 15 | 12 | 0 | 0 | 0 |
| d desk foot | 3 | 3 | 0 | 1 (1) | 0 |
| f blind strip after a turn | 12 | 11 | 0 | 0 | 0 |
| g plain carpet refused | 44 | 22 | 1 (0) | 2 (0) | 0 |

With the model per recording: a 1, b 0, d 0, f 1 (offered 1), g 0 for one frame; 0 everywhere for three in a row.

So at the place the probe was built for, the doorway of 2026-12-11, it would not have been offered once: the stops there were "no floor in the
picture", and where the frame had a foot the hallway's carpet was soft on only part of the corridor (a median of about two thirds of the feet).

**Is there a share of soft feet that separates?** (`sweep`: the last foot frame, wide and none clear, with at least that share of its feet soft; after
the slash, each of the last 3 frames; model carried.)

| share | a (70) | b (15) | d (3) | f (12) | g (44) |
|---|---|---|---|---|---|
| 0.3 | 19 / 10 | 6 / 4 | 1 / 1 | 8 / 7 | 16 / 9 |
| 0.5 | 16 / 8 | 6 / 4 | 1 / 1 | 7 / 5 | 12 / 7 |
| 0.7 | 12 / 8 | 4 / 0 | 1 / 1 | 4 / 3 | 7 / 2 |
| 0.8 | 10 / 5 | 2 / 0 | 1 / 1 | 2 / 1 | 4 / 1 |
| 0.9 | 7 / 3 | 0 / 0 | 1 / 0 | 1 / 0 | 3 / 0 |
| 1.0 | 3 / 0 | 0 / 0 | 1 / 0 | 0 / 0 | 2 / 0 |

No. At every share the real obstacles that pass outnumber the seams (by rate as well from 0.8 up), and the desk foot, the one thing the camera truly
misses, passes up to 0.8 on three frames. The soft state says "what lies beyond has a floor's colour and grain"; a dark bin, a plywood panel and the
desk's white foot on beige carpet have that too. The camera cannot say whether the thing has height; that is the time-of-flight sensor's question.

## How the exploring runs end (#159 Next 2, by the recordings)

`tools/blocked_runs.py ~/rover-data/recordings 20261210 20261211 20261212 --replay OUT --census CENSUS` (exploring runs only: no go-home runs, no hand drives):

| day | exploring runs | stopped by a person | ended "no leg could be driven" | of the runs not stopped by a person |
|---|---|---|---|---|
| 2026-12-10 | 34 | 7 | 15 | 56 % |
| 2026-12-11 | 17 | 4 | 12 | 92 % |
| 2026-12-12 | 7 | 1 | 1 | 17 % (four ended on the time limit) |

- With no real obstacle: on the labelled afternoon of 2026-12-11 every one of the 9 blocked runs had real-obstacle stops (3 to 13 each) and at least one
  in its last three; between 40 and 62 % of each run's stops were not at an obstacle (plain carpet refused, the hallway, the blind strip). So none of them
  ended with no obstacle at all, and about half of what boxed them in was not one. The other days have no labels.
- Would model v2 have avoided the stops? At each camera stop of the blocked runs, the replay's v2 model (per recording) at the stop's frame: 2026-12-11
  afternoon, 120 stops: a floor end within 0.75 m 21, followed with no floor end that near 5, still not described 94. 2026-12-12 (20261212-164722, 22 stops):
  9, 1, 12. v2 does not remove the "no floor in the picture" stops that boxed the rover in; it is a white-balance fix, not a darker-carpet one.
- The twin's half (16 seeds, camera only, at most 1 of 16 ending this way) needs a simulator batch, which a night run may not start; the command is in #159.

## Changes

- `pi/slam/seam_probe.hpp`: the trigger is the soft state on every foot band, wide, none clear; `frames = 3`; the v1 rule is `seam_probe_v1_rule()`, kept for
  the seam log's column only.
- `pi/slam/explorer.hpp`: counts the frames in a row (none more than 1.5 s after the one before; the count carries into a new leg, the decision waits for a
  frame of the leg); the probe's log line names the count.
- `pi/slam/main.cpp`: `cross` with model v1 is said at start-up ("no probe is begun").
- `pi/slam/test_explorer_camera.cpp`: the decision function on the soft state; a second carpet whose soft answer flickers is never probed; the second
  carpet, the box and the narrow foot as before (same counts as main).
- `tools/probe_trigger_study.py`, `tools/blocked_runs.py`.
