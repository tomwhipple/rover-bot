# The camera's floor in the map

2026-12-06 · rover-bot#44, Next step 4 (the floor follower and its marks). Code: `pi/slam/floor_follower.hpp` (features, model,
follower), `floor_layer.hpp` (geometry to the map, the camera layer, the fusion), `floor_feed.hpp` (a JPEG to cells to the mapper),
`floor_draw.hpp` and `floor_replay.hpp` (pictures and `slam-replay --floor`), `mapper.hpp` (the three grids), `slam_app.hpp` and
`main.cpp` (`roverslam --floor`). Tests: `test_floor_follower`, and the camera cases of `test_mapper_twin`.

**Summary.** The camera now says where the floor is, per column, and the map takes it. On the real floor the follower puts the foot
where the frames show the wall's skirting, the bin's base and the desk's legs for about 85 % of the columns by eye, calls floor an
obstacle (stops early) for about 13 %, and calls an obstacle floor (runs on) for about 1.5 %. On the twin the camera's marks, as first
designed (full weight to 0.7 m, falling beyond, the sonar held at 24), **erased walls**: in a whole exploration run the share of
free cells that are not free in the world went from 24 % to 52 %, because a dark skirting board taken for floor paints free floor
through the wall. The design was changed (nothing marked beyond 1 m, the sonar held at the planner's 8) and the same run then gave
28 % (24 % without the camera), coverage 97 % against 95 %, 95 % of the room reached in 60 s against 240 s, no contacts; the tours'
scores are unchanged to the cell and 0 to 3 solid cells were made free. The gain is therefore small and what it costs is
margin, and `roverslam --floor` is **off by default** (below). What is not established is listed at the end: the real recordings
barely move, so learning from the floor the rover drove over never ran on the real floor, one exploration pair is not a result,
and nothing here has run on the Pi.

## Method

### What is measured on a frame

The frame is decoded at half size (324 x 243) in colour (libjpeg-turbo on the Pi, `TJPF_RGB` with the fast DCT and fast upsampling;
`GreyDecoder::decode_half_rgb`, new). It is cut into **cells of 8 x 2 pixels**: 40 bands across, up to 48 cell rows up the image, to
2.4 m ahead (the geometry is the camera model's: 0.165 m up, level; a floor point at distance d is 104/d pixels below the horizon).
Each cell has four integers (all integer arithmetic, so the fast and the reference loops agree bit for bit):

| feature | what | why |
|---|---|---|
| `y` | 4 x mean luma | the brightness; a shadow or a lighting gradient moves it |
| `cu`, `cv` | 256 (B - Y) / (Y + 24), 256 (R - Y) / (Y + 24) | chroma **normalised by brightness**: a shadow darkens the floor but keeps its hue, so chroma moves little where luma moves a lot |
| `t` | 4 x mean absolute horizontal green difference | texture: carpet has it, a painted wall and a smooth board have less; used one-sided (a cell is not floor when it is much *more* textured than the floor) |

Chosen because they are sums of bytes over a 16-pixel cell: a row pass (accumulate R, G, B and the green differences into 16-bit
column sums, vectorises) and a band pass (sum 8 columns). A colour histogram or a filter bank would cost more than the decode.

### The model: learned only from certified floor

A library of up to 6 prototypes (y, cu, cv, t, a weight; slow forgetting). It learns from the **patch**: the 16 nearest cell rows
(0.43 to 0.7 m ahead) in every band, and only when the patch is **certified** floor:

* **sonar certificate**: the sonar's range was at least 0.8 m over the frame and its neighbours (nothing within 0.8 m, so the patch is
  floor). It refreshes prototypes the model already has, and makes the first ones when there are none.
* **driven-over certificate**: a snapshot of a patch's cells is kept as the rover moves (a ring of 24); when the rover's body has driven
  over where a snapshot looked (at least 0.55 m along, within 0.15 m sideways, turned less than 0.45 rad), that patch is certified as
  floor **and may add a new prototype**. A flat patch of another colour that the rover drives over is learned this way; a box that the
  sonar sees as clear (too low or too thin for it) is not, because the rover never drove over it.

### Following a column

From the nearest row of a band upward, a cell is **floor-like** if it is within the model (y, cu, cv within the prototype's limits,
t not much above it), **or** it is close to the band's running reference (a gradual change: the reference moves toward each
floor-like cell, with a bounded drift from where the band started). A material change that is gradual along the column (the carpet
to the board's edge in soft light) is followed; a sharp step is not. The **foot** is the first non-floor-like row from which 3 of the
next 4 rows are also non-floor (it must stay left: a single odd cell, a cable or a speck, ends nothing). A band ends as:

* **foot**: the cell row where the floor stopped;
* **clear**: floor to the limit of what was decided (the band is followed to 2.4 m or to the top of the floor area);
* **unknown**: no model, or the band's nearest rows are not in the model. Unknown **marks nothing**, never free.

The frame as a whole is not used (and the follower says why) when there is no pose for it, the tracker is LOST, the body turns plus
the head pans faster than 30 deg/s (blur), there is no model yet, or fewer than 40 % of the bands' nearest rows are in the model.
Frames are taken at most once in 0.25 s.

### Into the map: distances, weights, the error budget

A foot at image row v is at ground distance x = h f / (v - cy). A tilt error e moves it by sigma(x) = x^2 e / h. With the level-by-eye
camera (e = 1 deg, rover-bot#39) that is **3 cm at 0.5 m, 11 cm at 1 m, 45 cm at 2 m**. A 5 cm cell can be trusted while sigma is at
most a cell: **to about 0.7 m**. So every mark's weight is full out to 0.7 m and falls as cell / sigma(x) beyond it, and **nothing is
marked beyond 1.0 m** (`max_mark_m`: sigma is 11 cm, two cells, there). The hard cap came from the twin's exploration run (below): the
weights alone let a camera that took a dark skirting board for floor paint free floor through the wall, because a point 8 cm up the
wall projects to about twice the wall's distance whatever the tilt, and the small weights add up over many frames.

For each cell of the camera's fan (its bearing from the pan, the pose and the camera model; its distance from the cell's place) the
layer finds the band and the cell row the cell projects to, then:

* **free** where the cell's row is below the band's foot and its distance is at most (foot distance - sigma(foot distance)): weight 4
  at full weight, subtracted from the camera layer (clamped at -24);
* **foot** within one cell beyond the foot distance: weight 3 at full weight (clamped at +12);
* nothing for **unknown** bands, nothing beyond what the band followed ("clear" bands mark free to their reach, not past it), nothing
  beyond the top of the image rows that were decided.

### How camera and sonar evidence combine

The mapper holds three grids when the camera is on: `sonar_` (what it always made), `cam_` (the camera layer), and the published grid
`grid_` (the **fusion**; the tiles on the bus, the planner, the frontier finder, the saved map all read it, so the tile format and
every reader are unchanged). The fusion of one cell (`floor_fuse`) is: the sum of the two, **except that the camera's free never
lowers a sonar cell that is already at 8 or more** (the planner's "occupied"; it was 24, the image's, in the first design, and the
exploration run below shows why that was too weak). A camera foot always adds. With the camera off
there is one grid and the mapper is bit-identical to before.

Why a separate layer fused this way and not the camera's evidence written into the sonar's cells: (1) the camera must **not erase a
sonar obstacle it cannot see** (glass, a thin leg, something above the field of view near the rover): the sonar's held cells are
beyond the camera's reach. (2) The camera's marks are weak, level-limited (-24 to +12), and uncertain with distance; kept apart they
cannot saturate or flip a sonar cell by accumulating. (3) The planner reads occupied at +8 or more and free at -8 or less: a camera
foot alone (up to +12) is occupied to the planner and **not** drawn as occupied in the map image (24), so the planner is the more
careful reader; a camera free alone (to -24) is free to the planner. (4) Each layer can be seen on its own (`slam-replay --floor`
writes `OUT/sonar` and `OUT/camera`). The cost is that sonar marks below 8 can be carved by the camera: that is the sharpening of
the wide arcs, and also where the dangerous error comes from (see the twin).

## Evidence on real frames

`slam-replay DIR --map OUT --floor --floor-overlay DIR2` draws, on each frame the layer dealt with, a green line over the floor
followed for each band, a red bar at the foot, a cyan line where the floor was followed to the limit, a grey tick where unknown;
magenta ticks at the left are 0.5, 1, 1.5 and 2 m ahead. I looked at 44 of them (evenly spaced through the frames that were used:
floor-02 12, floor-05-straight 12, floor-06-wander50 12, floor-04-pivots 8) and the contact sheets are in
`~/rover-data/maps/2026-12-06/floor/frames/` (`floor-02_0..2.png`, `floor-05-straight_0..2.png`, `floor-06-wander50_0..2.png`,
`floor-04-pivots_0..1.png`, four frames each). I did not draw a ground truth: this is by eye, columns counted per frame and rounded,
**to about plus or minus 5 %**. 40 bands a frame, 1760 bands:

| | bands | right | stop early (floor called obstacle) | run on (obstacle called floor) |
|---|---|---|---|---|
| floor-02 (12 frames) | 480 | ~410 | ~65 | ~5 |
| floor-05-straight (12) | 480 | ~420 | ~50 | ~10 |
| floor-06-wander50 (12) | 480 | ~400 | ~70 | ~10 |
| floor-04-pivots (8) | 320 | ~270 | ~45 | ~5 |
| all (44 frames, 4 recordings) | 1760 | ~1500 (85 %) | ~230 (13 %) | ~30 (1.7 %) |

floor-03 is not in the table: the rover sits on or beside the board for most of the recording, the carpet model does not describe the
floor under it, and the follower used 2 frames of 526 (302 were skipped as "model does not describe the floor", 216 as turning). That is
the safe answer (nothing marked) and not a useful one.

Causes, by kind:

* **Right**: the wall's skirting, the bin's base (the foot slants with the bin's face), the desk and cabinet feet, the box's base, the
  caster wheels of the chair at their base, the door's bottom edge.
* **Stop early, the large kind** (~12 bands of every floor-02 frame): the **board with the tag** on the floor at the bottom right and
  its edge. It is a different material and the follower calls its edge a foot, as designed (a material change is a weak foot, not
  an obstacle; the model has not driven over it). The same board at the bottom of floor-04's frames. **The follower's way with it is
  to stop** and the map gets a weak foot there.
* **Stop early, the other kinds**: a shadow or a darker patch of carpet near the rover (floor-06, chair frames: every band to the right
  of the chair's shadow stopped at the bottom row until the limits were widened; one frame is still like it); single bands along the
  wall's skirting and at cables (one or two bands at a time, about 3 cm to 10 cm nearer than the true foot); the paper stack and the
  box's flaps (their lower edge is floor-coloured at the base, so the foot is a little too near, on the safe side); the first frame of
  floor-02 (looking from on the board): a foot along the bottom row in every band.
* **Run on, the dangerous kind (~30 bands)**: **pale objects on pale carpet**: the white binder in floor-06's frames (the follower
  walked up its white face for 2 or 3 bands, to its top edge); cardboard boxes' pale faces at floor-05's frames' left side (the foot at
  the box's top flap and not at its base for a band or two); a cable crossing pale carpet is the right size to be missed. These
  stay "floor" in the camera layer; the sonar sees these boxes and binders (they are higher than the beam) and the fusion does not
  let the camera lower a sonar cell that is held (at 8 or more in the final design).
* **Blur**: a pivot frame of floor-04 and one of floor-05 went through the blur gate (30 deg/s, the gate is on the body's turn plus the
  pan's rate, and the image is a frame behind) and its feet were roughly right anyway. They are not a pass of the gate.

(The counts were made with the first design. The follower's decisions did not change after; only the marks did, below.)

**The maps**, with and without the camera (the pictures were remade with the final design): `~/rover-data/maps/2026-12-06/floor/<recording>/side.png` is **sonar only | camera + sonar
(the published, fused map) | the camera's layer alone**, at 8 pixels a cell, for floor-02, -03, -04-pivots, -05-straight and -06-wander50
(`fused-big.png`, `sonar-big.png`, `camera-big.png` are the three alone; `summary.txt` has the counts). Looking at them: the fused map
is the sonar's with faint texture inside the free area (the camera's free, sharpening the arc-edge a little), the sonar's arcs and
wedges are still there, and **the camera's feet do not show as walls or furniture feet in the picture**: a foot is +3 a frame up to +12,
and the picture draws only 24 and up as occupied. In the camera's own layer the floor's reach is a patch at most 1 m deep (nothing
is marked beyond; the wall in these rooms is 2 to 3 m away). So on this evidence the camera does not turn the sonar's rings into walls;
to the planner (+8) its feet are obstacles, and its free floor is free.

## Evidence on the twin

The twin's camera (looked at: `~/rover-data/maps/2026-12-06/floor/frames/twin-camera-frames.png`) renders a **grey, noisy, carpet-like
floor** and **grey checker or noise-textured walls**, a table with four dark legs, no colour and no shadows. The floor has texture
(carpet noise), which makes the follower's texture feature work harder than on the real floor; there is **no chroma at all**, so the
brightness-normalised chroma feature is idle. The walls and the floor differ in brightness and texture, enough for the follower to
find their base. So the twin test is not "too easy" in the way a flat-coloured floor would be, but it is **too easy where colour and
shadow matter** and **too hard where its noisy carpet fools the texture limit** (below: stops early on carpet noise). These are the
plain worlds; the `*_lived` worlds of #46 (landed, main 700af5f) are in the next sub-section and are the more realistic.

`test_mapper_twin` (map_a, tuned on; map_b, held out), true pose, the same scores as the sonar map's, sonar only against sonar + camera
(printed by the test; the camera cases are asserted):

| clip, pose | camera | occupied cells | false occupied | axis recall (10 cm) | wall thickness p90 | solid cells made free by the camera |
|---|---|---|---|---|---|---|
| map_a, true | off | 36 | 5.6 % | 92.7 % | 8.8 cm | |
| map_a, true | on, final design | 36 | 5.6 % | 92.7 % | 8.8 cm | 0 |
| map_a, true | on, first design | 39 | 12.8 % | 92.7 % | 8.8 cm | 12 |
| map_b, true | off | 37 | 18.9 % | 21.7 % | 12.5 cm | |
| map_b, true | on, final design | 37 | 18.9 % | 21.7 % | 12.5 cm | 3 |
| map_a, filter pose | off / on (final) | 16 / 16 | 12.5 / 12.5 % | 49.1 / 49.1 % | 8.8 / 8.8 cm | 0 |
| map_b, filter pose | off / on (final) | 20 / 20 | 35.0 / 35.0 % | 47.8 / 47.8 % | 8.8 / 8.8 cm | 1 |

**Truly occupied cells marked free** (new in `map_score.hpp`, and printed by `test_mapper_twin`): cells whose centre is inside a world
shape or within half a cell of its face, that the map calls free (planner's free, -8 or lower). The sonar alone already calls many
of them free (58 of 764 on map_a, 204 of 1161 on map_b: its free cone is carved up to the surface of thick walls), so the figure that
matters is the **cells the camera made free that the sonar's own layer had not**, the last column. The camera made no cell occupied
that the sonar had not in the final design (3 in the first). It put 32 and 40 frames on the map (45 and 42 skipped: blur and model
mismatch). The first design's 12 were the table's four dark legs: **the follower runs through them to the wall behind** (their grey
and texture sit inside the dark carpet's model; a leg is one or two bands wide), and the sonar had marked them only weakly. An
object whose appearance is inside the floor model is not seen: the same run-on as the real frames' pale boxes. The final design
(sonar held at 8, nothing beyond 1 m) takes the legs' marks away because most of them are beyond 1 m or held by the sonar. The follower
also stops early at random places in the twin's noisy carpet (`frames/twin-map_a.png`).

What the twin says: the camera does not sharpen the sonar's scores (recall and thickness are unchanged: they are the axis points,
which the camera's marks do not touch); at best it is neutral.

### The lived worlds, with the gyro (after rebasing on #46's twin fidelity, main 700af5f)

The plain worlds above are the hard case (grey, no skirting). The `doorway_lived` world (colour: blue and green checks, brick, plaster,
skirting boards, a brown table with four legs) was toured as `tour_a` and `tour_b` (`sim/slam_drive.py tour_a_lived|tour_b_lived
--sensors`, new scenarios, 62 and 45 s, the twin's gyro in the recording), replayed with `slam-replay --conf slam.conf --truth ...
--world doorway.walls [--true-pose] [--floor]`. Frames looked at: `~/rover-data/maps/2026-12-06/floor/frames/lived-tour_a.png`: the feet land
on the skirting and at the table's legs' bases, the bands between legs go to the skirting; the back pair's legs are partly
run on (two bands cyan). The follower learned 106 patches by the sonar's certificate and 26 by driving over them: **the driven-over
learning does fire here**.

Final design (first design in brackets where it was different); "solid cells" are all cells on or inside a shape in the map's tiles
(920 on tour_a, 1161 on tour_b); the sonar alone calls 214 to 246 of them free, so the camera's figure is the difference:

| tour, pose | camera | occupied | false occupied | axis recall 10 cm | thickness p90 | solid cells marked free | camera frames used |
|---|---|---|---|---|---|---|---|
| tour_a_lived, true | off | 86 | 2.3 % | 83.8 % | 8.8 cm | 246 | |
| tour_a_lived, true | on | 86 [89] | 2.3 % | 83.8 % | 8.8 cm | 247 (+1) [+40] | 108 of 236 |
| tour_a_lived, filter + gyro | off | 65 | 3.1 % | 67.6 % | 8.8 cm | 231 | |
| tour_a_lived, filter + gyro | on | 65 [70] | 3.1 % | 67.6 % [69.4] | 8.8 cm | 228 (-3) [+21] | 112 of 236 |
| tour_b_lived, true | off | 66 | 4.5 % | 72.7 % | 8.8 cm | 214 | |
| tour_b_lived, true | on | 67 [68] | 4.5 % | 72.7 % | 8.8 cm | 214 (0) [+1] | 69 of 173 |
| tour_b_lived, filter + gyro | off | 55 | 9.1 % | 67.3 % | 8.8 cm | 220 | |
| tour_b_lived, filter + gyro | on | 58 [57] | 10.3 % [10.5] | 67.3 % | 8.8 cm | 217 (-3) [+3] | 70 of 173 |

The camera changes the sonar's scores by under 2 points either way and makes no solid cell free beyond one. As on the plain world:
**no gain in the scores**; its safety margin is now the sonar's. That the follower's feet are right in the frames and the scores no
better says the sonar map's limits here are its pose and its arcs, which a free-floor layer within 1 m does not sharpen.

**An exploration run, with and without the camera** (`sim/explore_run.py doorway_south_east OUT --lived --sensors gyro [-- --floor]`, the
explorer driving, the filter's pose with the gyro, real time; a pair only, so it is not a result): without 95.0 % coverage in 249 s,
`false_free` 24.3 %, 95 % reached at 240 s; **with the first design 99.1 % in 289 s, `false_free` 51.6 %**, the walls mostly gone from
the map (`~/rover-data/maps/2026-12-06/floor/lived/explore-on-first-design-path.png` against `explore-off-path.png`); **with the final
design 97.2 % in 319 s, `false_free` 28.1 %, 95 % reached at 60 s**, no contacts in any of the three
(`explore-on-final-path.png`). The camera's free floor, where it is marked, lets the explorer finish its frontiers sooner; the
`false_free` rise from 24 % to 28 % is the margin it spends. The live path (the frame thread's ring, `rs-map`'s decoder) ran in the
two camera runs: in the first, 1076 frames taken, 419 followed, none dropped by the ring, none failed to decode.

## Cost

Measured on mira (`slam-replay --time`, this host's CPU, one thread, libjpeg IFAST decode), floor-05-straight, 263 frames taken, twice
(mean per frame taken): **decode 0.29 to 0.30 ms; cells 0.050 ms; follow 0.031 ms; marks and fusion 0.027 ms: 0.41 ms per frame
taken**, at most 4 a second: 0.16 % of one mira core. The same replay's front end is 0.61 ms a frame on mira (2 threads) and
4.32 ms on the Pi (`docs/2026-12-06-slam-front-end.md`, replay), **7.1 times** (live, with the camera, the encoder, `roverd` and the IMU
sharing the cores: 7.6 to 8.1 ms, **12 to 13 times**). From those ratios the camera's floor on the Pi is **expected at about 2.9 ms
per frame taken (replay-like) to about 5.3 ms (live-like)**, at 4 frames a second: **1.2 % to 2.1 % of one core, of the four**.
It is a budget of 10 ms per taken frame, all on `rs-map`. The decode is the largest part (70 %) and the Pi's is libjpeg-turbo
with fast upsampling (`tj_decoder.cpp`, **not compiled or timed on this host**: the cross-build compiles it); its ratio to the
host's libjpeg is not measured.

**Where the work happens, and what the frame thread does.** The frame thread, per frame, reads the clock (`FloorFeed::due`) and
for one frame in 0.25 s copies the JPEG into a slot of an `SpscRing<FloorJpegSlot>` made at construction (4 slots of 128 KB, the
keyframes' size: a 648 x 486 frame is 10 to 40 KB): no allocation, no lock, a full ring drops the frame and counts it. `rs-map` decodes, cuts the cells,
and the mapper follows and marks. Nothing runs on `rs-core`. The loops allocate nothing (`test_floor_follower` counts the heap
across `floor_features` and `floor_follow`); the layer allocates tiles for the camera layer as the map grows, as the sonar's do.
The decoder is a second instance of the libjpeg-turbo handle, for `rs-map` only.

**Vectorised for NEON** (cross-compiler: `aarch64-linux-gnu-g++ 14`, `-O3 -mcpu=cortex-a72 -fopt-info-vec`, in the reviewed cross image):

| loop | vectorised? |
|---|---|
| `floor_features`: red, green, blue column sums over a row (the widening accumulate) | **yes**, 16-byte and 8-byte vectors |
| `floor_features`: the green difference accumulate | **no** ("more than one data ref": the byte pairs at stride 3), left scalar (its share of the cells' 0.05 ms is not measured) |
| `floor_features`: per-band sums of the column sums | **yes** (16-byte vectors) |
| `floor_follow`: the model-membership test for a row over the bands (per prototype) | **yes** (16-byte vectors) |
| `floor_follow`: the foot search (3 of 4 non-floor rows) over the bands | **yes** (16-byte vectors) |
| `floor_follow`: the reference walk up a band (a recurrence over rows with control flow) | no, by nature; it walks 40 bands x up to 48 rows |
| `floor_cell_from_sums` (a few integer divides per cell) | no ("not profitable") |

Each loop has a scalar reference (`floor_features_reference`, `floor_follow_reference`) and `test_floor_follower` checks they agree on
random noise, on a made-up scene and on frames of the committed real clip (`testdata/real-straight`, 3 frames at least), cell by cell and
band by band, exactly.

## Wiring

* `roverslam --floor` (default **off**; `--no-floor` says so): the frame thread's ring, `rs-map`'s decoder and feed, the mapper's three
  grids, a status line at the end (frames taken, followed, skipped by reason, ring drops). The tiles on the bus, the saved map and the
  planner read the fused grid: **the format is unchanged**. It does not touch `rover.conf` (there is no key).
* `slam-replay --map OUT --floor [--floor-param K=V ...] [--floor-overlay DIR --floor-every N]`: the same feed as a frame tap; `OUT/map.png`
  is the fused map, `OUT/sonar`, `OUT/camera` the layers.
* **Off by default, because** (1) the first design erased walls on the twin and the fix (nothing beyond 1 m, the sonar held at 8) was
  made on the strength of one exploration run; the error is the follower's blind spot (dark skirting and legs inside the floor model;
  pale objects on pale carpet on the real floor) and is only bounded, not removed; (2) the real evidence is the 44 frames above and 5 recordings that barely move (path lengths
  0.2 to 3 m) so the driven-over learning, the only way the model gets another floor than the carpet it started on, never fired on
  real data (once, on floor-06); (3) no run on the Pi; (4) its gain, a sharper free area, is small in the pictures. The camera should
  be on when the planner needs the sharper free area or the narrow gaps, after a first run on the real floor with the rover driving.

## What is not established

* Anything on the Pi: the cost is a ratio; the Pi's turbojpeg decode (`tj_decoder.cpp`) is compiled by the cross-build, not here; no
  `roverslam --floor` run live on the Pi (it ran live on the twin through `sim/explore_run.py`). **Needs the real Pi** (and the rover powered on): a drive with `--floor`, the printed status, the
  ring's drops, `rs-map`'s load.
* Learning from driving over a flat patch on the real floor: the recordings do not drive enough. The twin's four learns by driving
  (map_a) show it fires; whether a board is learned on the lab floor is not shown.
* A tilt calibration (rover-bot#39): the weights assume 1 degree; a rover whose camera is 3 degrees off would put every foot 3 times
  further wrong (the weights would need 3 degrees; the limit would fall from 0.7 m to 0.25 m).
* The by-eye counts are mine, not a ground truth, from 44 frames of 4 recordings, not 40 *different* views (the rover sits still for
  long stretches: floor-02 and floor-05 are the same view many times).
* Exposure: the camera's auto exposure moves y between views; a model learned earlier can mismatch later. It is refreshed when the
  sonar certifies a patch, and the frame is skipped meanwhile.
* The sensitivity limits (`in_y` 48, `in_c` 20 and others) were set looking at floor-06's chair frame and floor-02; they are not
  validated on other floors, and the pale-on-pale run-on is a consequence of them (tighter limits stop early more).
* Thin dark objects on dark carpet (the twin's table legs; a dark table leg on the lab's carpet is the same kind) are the follower's
  blind spot; so are glass and anything above the camera's field of view. The sonar must see them.
