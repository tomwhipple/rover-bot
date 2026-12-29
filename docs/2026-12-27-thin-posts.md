# 2026-12-27: why the rover met the thin post: the start's blind strip was called free floor, not the floor follower (rover-bot#149, #44)

The corridor-margin batch (`2026-12-26-corridor-margin-batch.md`) left a question: in 14 of 44 camera-only attempts in the twin the rover drove into one 4 cm post, and the camera
reported floor past it. The guess was that the floor follower runs past narrow upright things. **It does not.** The post stood 0.45 m from the start, nearer than the camera
can see floor, and the map had declared that ground free before the rover moved.

- **The post's foot was in the picture in 0 frames before any of the 14 first contacts.** Its upper part was, over the picture's bottom edge, in 4 to 78 frames an attempt, and the
  follower called the picture's nearest row "not floor" there in 13 of the 14 attempts.
- **The map cleared it.** `declare_strip` makes the blind strip in front of the lens free at the start. In all 14 the post's four cells were at -24, the most free a cell can be, and
  without that rule they stay unknown in all 14.
- **A contained fix is written, off:** `slam_start_strip = seen`. By replay the leg that hit the post would not have been offered in 13 of the 14. It costs floor at the start: about a
  fifth less ground to begin on in the real recordings, and 4 of 56 real starts nearly shut in. A twin batch has to judge it; the plan is below.

Replays and host tests only: no simulator, no rover. Data and scripts: mira `~/rover-data/analysis/2026-12-27-thin-posts/` (its README has the commands).

## The camera side

The replays are exact: the pose agrees with the recorded one to 1 mm in every attempt's first run. The post is placed in each picture from the twin's true pose.

Old mast: lens 165 mm up, looking 4.7 degrees up, so the nearest floor in the picture is 0.565 m from the lens. The post is 0.45 m from the start behind the rover (bearing 195 degrees), and no run got
far enough from it, facing it, to see its foot before touching it.

| attempt | contact, s into its recording | frames with the foot in the picture | frames with only its upper part | its distance from the lens in those, m | its width, px of 324 | of the followed ones, nearest row "not floor" on it |
|---|---|---|---|---|---|---|
| A 03#0 | 54.0 | 0 | 6 | 0.12 | 141 to 164 | 5 of 5 |
| A 03#1 | 54.1 | 0 | 4 | 0.04 | over 500 (cut by the edge) | 0 of 3 |
| A 04#0 | 55.7 | 0 | 25 | 0.10 to 0.13 | 120 to 177 | 14 of 14 |
| A 07#1 | 61.3 | 0 | 40 | 0.25 to 0.28 | 57 to 80 | 30 of 30 |
| A 08#1 | 60.5 | 0 | 43 | 0.05 to 0.30 | 50 to 401 | 20 of 20 |
| B 01#1 | 87.2 | 0 | 18 | 0.06 to 0.13 | 127 to 357 | 10 of 10 |
| B 01#2 | 72.8 | 0 | 69 | 0.04 to 0.29 | 58 to 449 | 58 of 58 |
| B 03#1 | 87.1 | 0 | 19 | 0.03 to 0.13 | 127 to 786 | 13 of 13 |
| B 04#0 | 77.1 | 0 | 22 | 0.25 to 0.30 | 50 to 71 | 13 of 13 |
| B 04#1 | 65.6 | 0 | 22 | 0.24 to 0.31 | 50 to 70 | 12 of 12 |
| B 05#0 | 76.3 | 0 | 52 | 0.03 to 0.25 | 64 to 528 | 34 of 37 |
| B 06#0 | 54.8 | 0 | 67 | 0.18 to 0.30 | 57 to 99 | 44 of 44 |
| B 07#0 | 58.3 | 0 | 73 | 0.07 to 0.30 | 58 to 318 | 56 of 56 |
| B 08#1 | in the home run | 0 | 78 | 0.05 to 0.29 | 59 to 263 | 70 of 70 |

Widths over about 160 px are partly outside the picture.

**When a thin leg's foot is in the picture, the follower finds it.** All 28 recordings, every 4 cm leg of the world (the post, the armchair's four, the desk's four), followed frames in which the foot is in view; "at its foot" is within 3 cell rows:

| leg | distance from the lens | width | at its foot | nearer | past it |
|---|---|---|---|---|---|
| post (wood) | 0.57 to 0.8 m | 20 px | 35 | 0 | 0 |
| armchair (wood) | under 1.0 m | 19 to 30 px | 1016 | 131 | 9 |
| armchair | 1.0 to 2.0 m | 10 to 16 px | 324 | 422 | 0 |
| desk (white) | under 1.6 m | 11 to 22 px | 1522 | 75 | 0 |
| desk | 1.6 to 2.2 m | 8 to 10 px | 697 | 2451 | 556 |

The losses "past it" are of two kinds. White legs beyond 1.6 m cover only about half of each 8 px band; nothing is marked beyond 1 m, so the map loses nothing by it. The 9 armchair frames are one standing view in one replay whose
floor model held the wood's own colour. That replay begins in the middle of an attempt with the post in front of the lens, and the start's first three frames are declared floor whatever is in them. The service did not start there, so this
did not happen in the batch, but a run begun with a chair leg in the lower picture would teach the model that leg. Looked into since: [2026-12-27-start-patch.md](2026-12-27-start-patch.md) (on a new map it is the first frame alone, not three).

**Why the trace said "floor to 149 cm".** `cam_foot_cm` is the nearest foot in the 0.20 m corridor straight ahead. With the post beside the body or under the picture, that is the carpet beyond it. The stop also leaves
out a nearest-row foot when other bands of the corridor are clear (`camera_stop.hpp`, since 2026-12-10, because that row flickers on the real carpet). That rule is unchanged here.

## The map side

Until the rover has moved 0.15 m, `declare_strip` (`floor_layer.hpp`) marks the blind strip free, because no earlier frame can have seen it. It gives each cell the state of the band at the same **sideways distance** at the strip's
far edge. Something standing in the strip does not show there: it shows along its own **bearing**. A post 0.30 m ahead of the lens and 0.10 m to the left fills the bands at 18 degrees, but its cell was judged by the band
at 10 degrees, where the carpet beyond is clear. While the rover turned on the spot, every followed frame with clear carpet at that sideways distance took 4 off its cells (six of them are enough for -24), and the frames that showed the post put nothing back.

At the first contact, the post's four 5 cm cells (-8 or less is free to the planner):

| | all four at -24 | all four unknown |
|---|---|---|
| as it is | 14 of 14 | 0 |
| replayed with `declare_strip` off | 0 | 14 of 14 |

For B 08#1 this is the map at the end of its first run; the contact came in the second, and a replay cannot carry the map over.

The last leg before each contact was then asked of the replayed map with the planner's rules (its line free, 0.100 m from occupied cells, 0.083 m from unknown ones): as it is, all 14 are offered, as they were; with `declare_strip` off, none.

`declare_strip` cannot just be turned off: without it the planner has nowhere to go from the start in any of 28 twin and 90 real recordings.

## The fix, off by default

`slam_start_strip = declare | seen` (`FloorConfig::strip_seen`). With `seen` a cell of the strip is free only when every band it spans, **seen from the lens**, has floor in the picture's nearest row: the camera looked over the cell at the floor behind it.
- **What it certifies:** nothing taller than `h (1 - x / strip)` stands there: about 82 mm half way out on the old mast, 60 mm on the new head, less nearer the strip's edge.
- **What was not looked over** stays unknown; it is not marked occupied, because one frame does not say where along the line the thing stands. (Marking it was tried: 32 of 642 cells the twin then drove over became obstacles, and 74 of 1910 real ones.)
- **Within 0.25 m of the axle at the start** the old rule holds where the picture does not reach: no head angle looks beside the lens. Without that, 35 of the 90 real recordings had no way out of the start. (Until 2026-12-29 the circle travelled with the axle over the first 0.15 m driven and freed ground nothing had looked over: [2026-12-29-new-head-post.md](2026-12-29-new-head-post.md).)
- The lens is taken where the mount has it. The layer draws 50 mm short of it (27 mm on the new head), which at 0.3 m is several degrees.

With `declare` the replays are byte for byte what they were: the camera layer after every frame in all 28 twin and 90 real recordings. Host test: `test_start_strip` (posts at 0.30 to 0.60 m on both heads, open carpet, a start with no turn, the setting). It also holds the fault itself.

### What it does, by replay

| | declare | seen |
|---|---|---|
| the leg into the post offered, of 14 | 14 | 1 |
| ... arm A of the batch / arm B | 5 of 5 / 9 of 9 | 0 of 5 / 1 of 9 |
| the attempts' second recordings (another start): thin legs 0.25 to 0.75 m from it called free | 4 of 13 | 1 of 13 |
| ... legs under 0.25 m from it, nearly touching the body | 9 of 10 | 8 of 10 |

- **It does not see the post farther off.** It stops the map from saying the ground is clear. The post was in the picture at 0.03 to 0.30 m from the lens, mostly while the rover still stood at its start.
- **The leg still offered** (B 08#1) passes 0.10 m beside the post's middle. The post's own cells are unknown but for one that only its edge enters. The twin's chassis is 100 mm in radius and the batch ran with `slam_body_half_mm` 83, the real rover's, so a leg may pass
  a known post and still graze it.
- **What is held out, and what is not.** The rule comes from the geometry, and its one number (0.25 m) was set on the real starts; 0, 0.20, 0.25 and 0.30 m all give 13 of 14. But the lens's place and the span of a cell were corrected after looking at contacts of both arms,
  so the 14 are not an independent test. The second recordings were looked at only afterwards: 4 to 1 is in the right direction and small. All of it is one world.

### What it costs

When the rover has moved 0.15 m from its start, within 0.8 m of it (mean cells of 5 cm):

| | twin (28), declare | seen | real (90), declare | seen |
|---|---|---|---|---|
| free | 621 | 558 | 360 | 300 |
| reachable by the planner's rules | 529 | 410 | 272 | 189 |
| occupied | 6.0 | 6.7 | 12.7 | 13.3 |
| of the cells the body then drove over: occupied | 1 of 642 | 2 | 0 of 1910 | 0 |
| ... unknown | 73 | 150 | 201 | 266 |

- **No false obstacle on ground the real rover drove over.** The new rule never adds a mark. The few more occupied cells are feet the old rule had paid down.
- **Less room to begin.** Of the 56 real explorer runs that moved, the median start keeps 0.80 of its reachable cells (quartiles 0.71 and 0.85). Four keep almost none (6, 0, 3 and 7 cells against 62 to 169); in three of them the camera had followed only 10 to 25 frames. Such a rover would
  look again or give up. Most of these runs continued a saved map, which a replay does not have, so the service may have had more.

## What the twin makes easier or harder

- **Easier:** the twin's carpet is flat and pale (brightness about 450 of 1020) and the wood dark (about 220): the nearest row tells them apart almost every time. A pale leg on a pale carpet is a known miss of the real follower, and `seen` cannot help where the follower takes the leg for floor.
- **Harder for the real rover:** its nearest row flickers and it meets shadows and cables. Each costs free floor under `seen`; the real recordings above include that.
- **All of the data is the old mast.** The new head's strip ends 0.30 m from the lens, not 0.565 m, so much less is declared and a post 0.45 m from the start can show its foot. The fault is in the same code, and the host test shows it there, but there is no recording of the new head.
- **Not established:** that a real rover has hit anything for this reason; how often something stands within 0.6 m of a real start; what the explorer does with the unknown patch. It may go round it, look at it as a frontier, or run out of places to go.

This also narrows what the 12-26 record concluded. "Expect it to bump thin posts while exploring" is shown only for things that stand in the blind strip at the start; a leg first seen from 0.6 m or more was found.

## The daytime twin batch

One build of this branch, two arms by configuration: **D** `slam_start_strip = declare`, **S** `= seen`. Everything else as the 12-26 batch's arm A (old mast, `slam_range_sensor = none`, seed = run index, `slam_body_half_mm` 83 so that the numbers compare). Written before any run.

| kind | world | runs an arm |
|---|---|---|
| gpost | `day302_home_post` (12-26 batch's `world/`), go home | 14 (about 32 attempts) |
| glab | `lab_2026_12_07_home_mid`, go home | 6 |
| elab, ewall | exploring, 420 simulated s, the two worlds of the 12-26 batch | 5 each |

About 4 hours, two lanes side by side. No pilot is needed: every kind has run before.

| bar | |
|---|---|
| P1 | gpost attempts with a post contact: S at most 2, and fewer than D by a one-sided Fisher p under 0.05. The number to beat is 5 of 23 |
| P2 | go-home runs home at any attempt, gpost and glab: S no fewer than D less one |
| P3 | explore coverage: S at least 0.95 of D |
| P4 | runs that drove under 0.30 m in all: S no more than D plus one |

- **Take:** all four pass: `seen` becomes the default. P1 passes and P3 or P4 fails: the fix is right and too dear; the next step is more looking at the start, not a looser rule. P1 fails: read where the contacts were before anything else.
- **Power.** With 32 attempts an arm P1 passes about 69 % of the time if the true rates are 0.22 and 0.02, and 92 % if D's is 0.32 (both arms of 12-26 together); at 0.05 for S it is 46 % and 73 %. So a failed P1 with S at 1 or 2 contacts is undecided, not a refutation.
- **Report beside the bars:** the distance of each contact from the start, whether the post's cells were free, unknown or occupied, and contacts that are a graze (the leg's line 0.10 m or more from the post's middle), which this setting cannot prevent at a body half-width of 83 mm.
