# 2026-12-27: a chair leg in front of the rover at the start is learned as floor, for good; a setting that leaves it out, off (rover-bot#149, #44)

With no range sensor the floor follower begins by declaration: what the lower picture shows at the start is floor. `2026-12-27-thin-posts.md` saw one replay in which that taught the model a chair leg's
wood, and did not look further. This does.

- **The hazard is real when it happens.** In the twin, a start with a wood leg over 64 to 319 of the patch's 640 cells makes the follower run past 56 % of the wood-leg feet it later sees within 1 m (0.1 % of leg and box feet
  after a start on open carpet). For the tripod it is 79 %.
- **It is not unlearned.** Nothing takes a wrong colour out again. In replays the model still held the leg's colour at the end of the recording in 288 of 312, and the model is saved with the map.
- **How often a real start has it is not known.** Of 113 real recordings' first pictures, 19 hold a second surface of 5 % or more of the patch, and 12 one of 20 % or more. There is no truth to say which are objects.
  Of the 56 twin recordings used here, 3 begin with something in the patch: a chair leg over 10 and 19 cells (harmless), and a wall's skirting over 175, which the setting does not catch.
- **A contained fix is written, off:** `slam_start_learn = floor`. It learns the patch without the narrow upright things in it, and never refuses or delays a start. In the twin the 56 % becomes 1.5 % and the 79 % becomes 0. It would have
  left something out at 5 of the 113 real starts; none of the 5 lost its floor.
- **It does not help against a wall** or anything wide in the patch. That is learned as before.

Judged since in a driving twin, and the default: [2026-12-28-start-leg-batch.md](2026-12-28-start-leg-batch.md).

Replays and host tests only: no simulator, no rover, no picture looked at. Data and scripts: mira `~/rover-data/analysis/2026-12-27-start-patch/` (its README has the commands).

## What is learned

| question | answer (`floor_layer.hpp`, `floor_follower.hpp`) |
|---|---|
| from which picture | The first frame with a pose that is not LOST, not blurred by turning, and not while stuck. On a **new map that is one frame, not three**: the condition is "the model is empty", and after one frame it is not (one frame in all 92 real and 56 twin replays). On a **continued map** the saved model is loaded and up to three frames are added to it |
| from which part | The nearest 16 cell rows over the **whole width** of the picture: 640 cells. On the old mast that is the floor 0.57 to 0.84 m ahead |
| what | Up to 6 prototypes of brightness, two colour shares and texture. A cell that fits none opens a cluster; a cluster of 6 cells (1 % of the patch) becomes a prototype |
| protection against outliers | Those 6 cells. Nothing asks whether a cluster is most of the patch, or where in it it lies |
| how far a prototype reaches | Further than what taught it: the follower's limits are wider than the learning ones. A band half leg and half carpet makes a rough prototype of a colour between the two, and that alone holds the leg |
| is it unlearned | Not on purpose. Weights fade but nothing is removed for it. A prototype goes only when all 6 places are taken and driving teaches a new one. `floor.rvfm` carries the model to the next run of the map |
| guards at the start | The pose, blur and stuck conditions above, and the assumption that the rover is put down facing open floor. `mismatch_min` drops a picture that is not like the model; here the thing is in the model. `slam_start_strip = seen` is about the blind strip, not the colours |
| `slam_floor_model = v2` | Learns the same way; it changes how a picture is followed |

## How often it matters: the twin

Every third frame of the 28 corridor-batch recordings was taken as a start (5052 starts, old mast). The world's boxes, projected from the true pose, say what stood in the patch, and what stood in every ninth frame of the recording. The table
counts the frames in which a thing of the same kind has its foot in view within 1 m, and gives the share the follower runs **past**. "Clean" is a model taught only by the bands with nothing in them: the best any such rule could do.

| in the patch at the start | starts | past, as it is | with the setting | clean | starts that lose over 20 % of the feet: as it is, with the setting |
|---|---|---|---|---|---|
| nothing | 3885 | 0.1 % (all legs and boxes) | 0.1 % | 0.1 % | |
| wood leg, under 16 cells | 116 | 0.0 % | 0.0 % | 0.0 % | 0 of 101, 0 of 100 |
| wood leg, 16 to 63 | 231 | 20.6 % | 0.0 % | 0.0 % | 50 of 178, 0 of 180 |
| wood leg, 64 to 319 | 574 | 55.7 % | 1.5 % | 0.0 % | 317 of 416, 15 of 422 |
| tripod, 16 to 63 | 55 | 60.0 % | 0.0 % | 0.0 % | 37 of 45, 0 of 45 |
| tripod, 64 to 319 | 22 | 78.6 % | 0.0 % | 0.0 % | 13 of 13, 0 of 13 |
| white desk leg, 16 to 63 | 7 | 60.9 % | 6.5 % | 0.0 % | 5 of 7, 1 of 7 |
| white desk leg, 64 to 319 | 11 | 56.9 % | 0.0 % | 0.0 % | 5 of 8, 0 of 5 |
| box, 64 to 319 | 17 | 63.0 % | 8.8 % | 0.0 % | 16 of 17, 2 of 17 |
| wall or skirting, 64 to 319 | 49 | 56.6 % | 57.5 % | 17.3 % | 49 of 49, 49 of 49 |

The starts are moments of a drive, so the counts say how the follower behaves after such a start, not how often a run begins with one.

**It stays learned.** The layer was run on from 346 of those starts, driving lessons included. With a leg or the tripod in the patch the model held its colour after the start in 312, and still at the recording's end in 288. Of the 86 that had
60 s or more to go, 80 still held it. With the setting: 9 at the start, 6 at the end.

**A second set of recordings**, not looked at before the rule had its thresholds (one guard was added later, see below; 2026-12-14 floor-fit gate, 2026-12-17 new-head error; 28 recordings):

| world, head | in the patch | starts | past, as it is | with the setting | clean |
|---|---|---|---|---|---|
| lab, new head (lens 0.114 m, level) | wood leg, 64 to 319 | 35 | 65.4 % | 3.6 % | 3.6 % |
| lab, new head | tripod, 64 to 319 | 83 | 82.5 % | 2.1 % | 2.0 % |
| lab, old mast, floor-fit gate | wood leg, 64 to 319 | 55 | 66.5 % | 19.2 % | 23.6 % |
| doorway (speckled carpet and tile) | wood leg, 64 to 319 | 12 | 72.7 % | 24.5 % | 12.2 % |
| doorway | nothing | 206 | 25.2 % | 25.2 % | 25.2 % |

In the last three rows feet are missed after a clean start too, for reasons this does not touch.

## How often it matters: the real floor

113 real recordings (92 of 2026-12-09 to 12-12, 21 by hand on 12-07), each at the frame its replay learns from. Second surface: the patch's cells in a prototype group clearly apart from the largest.

| recordings | first pictures | second surface 5 % or more | 20 % or more |
|---|---|---|---|
| 12-09, 12-10 | 46 | 5 | 1 |
| 12-11, 12-12 | 46 | 6 | 5 |
| 12-07, by hand | 21 | 8 | 6 |

These stand in for starts; they are not all starts. The service learns its model when it starts, 10 s to minutes before the first recording of a map, and the 92 recordings belong to 11 maps. At places where the rover merely stood during
a run (1659 pictures) the share is higher: 350 with 5 % or more, 216 with 20 % or more. A second surface can be a leg, a carpet edge, a tape or a shadow; nothing recorded says which.

## The setting

`slam_start_learn = patch | floor` (`FloorConfig::start_floor_only`, `floor_start.hpp`). With `floor` the patch is first learned into a scratch model and its prototypes are joined into surfaces. The largest is the floor. Another is left out if it

- **stands up**: nothing beyond its lowest cell in its bands is floor again. A tape, a cable or a spot has the floor behind it and is learned as before;
- **is narrow**: at most 20 of 40 bands. A wider one may be a wall or the next room's floor, and the picture does not say which;
- **leaves a clear floor**: the largest surface has half of the cells that belong to any surface, its prototypes would hold half of the patch, and a quarter of the patch remains.

The band on each side goes with it, for the half-covered cells. When any of this fails the whole patch is learned as before, so **no start is refused or delayed**. The log says "something stands in the start's patch: N cells in M columns not learned
as floor", or, when nothing was left out and the largest surface has under 90 %, "the start's patch is not one surface".

Refusing to declare was not built. A second surface of 5 % would have stopped 19 of the 113 real starts, and carpets with an edge or a dark, mottled picture would be among them.

## What it costs

Each picture taken as a start, and the next 60 s followed with the model as it is and with the setting's.

| | real first pictures (113) | places at rest (1659) |
|---|---|---|
| something left out | 5 (3 of 46, 0 of 46, 2 of 21) | 128 |
| no followed frame left | 0 | 1 |
| some left, but under half of them | 0 | 4 |
| share of pictures not described up by over 10 points | 0 | 14 |
| the same, down by over 10 points | 0 | 9 |

Whole replays of the 92 with the setting on: 89 are byte-identical to off. The other three:

| recording | left out | followed frames | free cells |
|---|---|---|---|
| 20261209-205925 | 55 cells, 4 bands | 966 to 967 | 10655 to 10771 |
| 20261210-212737 | 244 cells, 19 bands | 739 to 703 | 7881 to 6977 (11 % less) |
| 20261210-230641 | 154 cells, 10 bands | 314 to 313 | 5035 to 4998 |

Whether what was left out there was an object is not known.

**Off, nothing changes.** `slam-replay` of this branch and of main wrote identical files (odometry, map, summary) for all 148 recordings: 92 real, 56 twin. `test_floor_start` pins the default, the fault as it is, the fix, what must not be left
out (tape, shadow, wide other floor, mottled floor), the continued map and the known limit below.

## What was held out, and how often it was looked at

The rule changed three times after a look at held-out data, so the numbers above are not from one untouched set.

1. Tuned on twin arm A and the real recordings of 12-09 and 12-10; held out were twin arm B and the real ones of 12-11 and 12-12.
2. Arm B's misses showed the half-covered bands. The side bands were added and the colour distance went from 24 to 20. Arm B is no longer held out; the second twin set above was opened only after this.
3. The held-out real recordings showed three starts badly hurt (131 followed frames to 0, 363 to 93, 16 to 1): dark, mottled pictures where the floor needs every prototype. The "half of the patch" condition was added.
   After it, only the 21 recordings of 12-07 were still unseen. They gave 2 of 21 with something left out and none without floor. The second twin set was run again with this condition; no threshold was changed for it.

The colour distance has little room: 12 to 20 give the same result on legs, 23 lets the white desk leg on bright carpet through.

## Not established

- **That it helps on the real floor.** No real start is known to have had a leg in the patch, and the twin's colours are synthetic.
- **How often a run starts that way.** The rover's rule is to be put down facing open floor.
- **Anything about a driving rover.** These are replays: what the explorer would do with the other floor is not in them. Before `floor` becomes the default a twin batch should start in front of a leg, with an arm that starts on open carpet.
- **Walls and wide things** in the patch are still learned as floor.
- **A thing over most of the patch** is taken for the floor, and the strip of floor beside it for the thing (`test_floor_start` keeps this case).
- **A colour already saved** in a map's `floor.rvfm` is not removed by the setting. A new map is the only cure.
