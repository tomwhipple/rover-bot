# The surface and stuck layers on the bus (2026-12-07, #44)

Since #95 the mapper keeps a `surface` layer (wheel grip where the rover drove) and a `stuck` layer (where a leg ended stuck or blocked), saves them
with the map and lets the planner use them (docs/2026-12-07-surfaces-and-breakaway.md). Nothing published them. Now `roverslam` puts them on
`robot/<id>/map/tiles` beside occupancy, so the console's Map tab (which already has the toggles and the colouring) can draw them. **Twin and
recordings only: the rover was off.** No change in robo-control.

## On the wire, and why

| layer (tile's `layer`) | schema (`LayerSpec`, robo-control's `slam.layer_spec`) | the saved byte becomes |
|---|---|---|
| `occupancy` | int8, scale 0.1, `log-odds` | itself |
| `surface_gain` | uint8, scale 0.01, `m/s/V`, 0 = not known | `round(gain / 0.01)`, with gain = `gain_lo + (byte - 1) / 126 * (gain_hi - gain_lo)` (0.02..0.20: the byte 1..127 is 2..20 on the wire) |
| `stuck` | uint8, scale 1, 1 = an obstacle found by getting stuck | 1 where the byte is above 0, else 0 |

* **One revision counter for the whole map.** The console's `MapModel` has one `revision` for the map, takes an incremental only when its
  `base_revision` is the revision it holds (otherwise `needs_full`), and keys its tiles `(layer, tx, ty)` with the revision each came in. A counter per
  layer would make every message a gap for it. The map's revision is the **sum** of the occupancy grid's, the surface grid's and the stuck grid's own
  revisions (`Mapper::map_revision()`): each only rises, so the sum rises with every change in any layer, and with no layer written it is the occupancy
  grid's own revision (so nothing that read it changed). Every tile of a batch carries the batch's revision (the publisher sends the tiles newer than its last message).
  The pose's `map_revision` is that revision too.
* **Same machinery.** rs-map's batch (once a second, so "at most one revision a second" holds for each layer as for the map) copies the changed tiles
  of the three grids into the one ring (`MapTileMsg::layer`), the publisher's mirror holds them (up to 256 tiles a layer, 3 MiB), and converts the byte when
  it is applied. Incremental messages carry the layers that changed and describe just those; a `full` message (first map, every 60 s, a redraw after a
  correction) carries every tile of every layer and describes all three, as the schema says. A tile of a layer that never changed is not sent.
* **`MapRequest`** may name layers: the answer is a `full` message with those layers' tiles only (`seen` is not a layer here: not answered; a layer
  this map does not have: not answered; empty: all three). A console that asks for two layers while holding occupancy would find `MapModel._finish_full`
  drop its older occupancy tiles (a full message replaces the whole map, whatever layers it names): ask for all of them, or for a fresh model.
* **The layer grids stamp their tiles.** Until now the surface and stuck grids never began a revision (all their tiles said 0), so a change could not be
  found. `Mapper` now begins a revision on each healthy surface stamp, each stuck mark and each fade; `load_layers` brings the counters up to a loaded
  map's, and the first publish sends every tile of a loaded layer. `station_keeper` also saves when only a layer changed.
* **Not published: the camera floor (`--floor`).** The schema has no kind for it (`occupancy`, `surface_gain`, `stuck`, `seen`); it is fused into the
  occupancy grid and goes out inside it, as before.
* **Cost.** Nothing on the camera's per-frame path (rs-core still copies one event); all of it is on rs-map (a 4 KB copy a changed tile) and the bus thread
  (the conversion, 4096 bytes a tile, and the put). Nothing allocates (`test_map_publish` counts). A full message of 7 tiles with the three
  layer specs and a 64-byte id is 29052 bytes (32 KiB limit).

### Bytes a second (the link is Wi-Fi from a Pi)

From the twin run recorded for the console picture (`surfaces_lived`, 95 s of exploring, 94 map messages; incremental messages only, in this run the full maps
were every 8 s, 60 s is the default): per second, occupancy 1.56 tiles (6.4 KB), **surface 0.26 tiles (1.1 KB), stuck 0.03 tiles (0.1 KB)**: the layers
add about **1.2 KB/s (+17 %)** to a run that was at 7.6 KB/s. A full map with them is 12 tiles (49.7 KB) where occupancy alone was 6 (about 25 KB): at 60 s
that is **+0.4 KB/s**. So about **+1.6 KB/s, 9 KB/s (75 kbit/s) in all** on a typical exploring run. The worst case is a rover driving at a steady pace over a
tile border: both surface tiles change every second, 2 x 4 KB = **+8 KB/s** while it drives (still under 100 kbit/s). A parked rover sends nothing but
the 60 s full map. Not measured on the Pi's Wi-Fi.

## Tests

* `pi/slam/test_map_publish.cpp` (`make pi-test`): the conversion, the one revision counter, an incremental of one layer, requests by layer, the largest
  message, no allocation, and the encoder against the same cases as before. `sim/tests/test_map_wire.py`: the C++ bytes for full, partial and incremental
  messages with layers equal robo-control's serialisation (the cases of before and five with layers), and the `MapRequest` reader's layer mask.
* **In the gate: `sim/tests/test_layers_bus.py`.** The explorer drives `surfaces_lived` with its **first leg scripted** (`roverslam --explore-first-leg 0,1.5`, twin tests
  only: 0.9 m of carpet, then into the deep patch, where it stalls at the cap and the leg ends blocked through the explorer's own give-up code, which stamps
  the stuck mark), one run, no retries, 40 s of simulated time (the explorer's planner choosing the first leg was luck: a retry loop of four tries, #77); what
  it does after the first leg is not asserted. The late client waits until a map message has reached it before it asks (a session that has only just opened
  does not know roverslam's queryable yet: a query sent at once was lost in 3 runs of 10). With a console-side `MapModel` listening from before the first message. Held to: the model's occupancy, surface and stuck cells are the mapper's own
  (`--map-dump`, every tile, cell for cell; the surface in the schema's unit, stuck as 1), so the new traffic left occupancy as it was; the first message is full and
  describes the three layers; each incremental's base is the revision before it; at most one revision a second; every message under 32 KiB; each incremental
  revision dropped in turn (31 and 78 of them in two runs, 7 to 53 of them carrying a surface or stuck tile) is seen as a gap and healed by the next full message,
  for all three layers; a late client asks for the whole map and gets all three layers equal to the listener's at that revision, and one that asks for the two
  layers gets those alone. `test_map_bus.py` (the tours) now accepts the layers in the messages.
* Occupancy equals `slam-replay --map` of the recording for the tours (`test_map_bus.py`, unchanged).

## A continued map, end to end, on the twin (`make layers-continued`, opt-in, about 6 minutes)

`sim/layers_continue.py`. `explore_run.run_explore` can now **save** (`maps_dir=`: no `--no-save`) and take a console-side `tap`. Run 1 explores `surfaces_lived`
from the stiff lane (240 s of simulated time) and saves; run 2 starts with `--continue-map` with the twin put at run 1's true last pose (the stations record: a
continued map takes the rover to be where it was left, nothing checks it, poses carry `MAP_UNVERIFIED`; on the twin the rover really is there, so the pose is
valid and the map **can be driven on**; the flag does not stop the explorer) and run 1's explorer box. Results of `~/rover-data/maps/2026-12-07/layers-bus/continued2`:

* Restored: "continuing map ... saved revision 11 (map revision 8241, 6 tiles, 10 stations, 50 keyframes)"; the floors **forward 0.59, reverse 0.56, pivots 0.00**
  (run 1's last line said `floors fwd 0.59 rev 0.56 left 0.00 right 0.00`). Run 2's first forward drive: "broke away at level 0.59 (asked 0.46)": it started at the
  restored level, where run 1's first forward breakaway had climbed from 0.40 to 0.60. Run 2 learned a left pivot floor 0.45 and wrote all of it into its own revisions.
* Layers (run 1's `--map-dump` against run 2's): surface 364 cells in 4 tiles -> 475 in 4 tiles: 342 equal, 22 blended by new passes, 0 lost, 111 new;
  stuck 11 cells (1 mark's strip) -> 21: **all 11 of run 1's cells are at exactly half the value** (rounded up: a loaded mark is trusted half as much) and 10 new
  ones from run 2's own stuck leg; occupancy 6 tiles in both, 6381 -> 6663 cells.
* Picture: `~/rover-data/maps/2026-12-07/layers-bus/pictures/continued-run2.png` (looked at). The stuck mark of run 1 is at the south end of the stiff lane
  (orange rings), well away from run 2's start by the board; run 2's first paths (magenta, 25 s) go east and the nearest it came to a mark of run 1 was
  **1.15 m**: so this pair **does not show the planner steering around a restored mark**, only that the mark is there to steer around (the unit tests
  `test_explorer` / `test_planner_accept` do show the cost). To show it a run 2 would have to start near run 1's marks.

## Rendered in the console (robo-control's `make console-shots`, through `robo-gate`)

`robo-gate -C ~/code/robo-control console-shots PY=<wrapper> CONSOLE_SHOTS=<dir>`: the wrapper (a script outside robo-control) passes the target's
`--slam-recording` command its own file (the twin run's recorded pose and map messages, robo-control's `recorded_map` format) and skips the other shots;
robo-control is not changed. `~/rover-data/maps/2026-12-07/layers-bus/shots/map-recorded-1220x760.png` is the real Map tab (1220 x 760): occupancy and the
"stuck here" layer (**red marks beside the rover, at the board**, in the map's frame) on the dark map, the layer panel listing "occupancy", "surface gain",
"stuck here", "seen how often" with occupancy and stuck ticked. **Surface gain is not ticked in it: robo-control would need** the screenshot options to tick a
layer box (`--press` walks attributes with `getattr`, and the boxes are in `MapTab.layer_boxes`, a dict; a `--check map_tab.layer_boxes.surface_gain:5` option, or the
surface layer in `DEFAULT_LAYERS`) or `fake_session` letting the console process import a module from outside the tree (`PYTHONPATH` is reset for it). To see the
layer anyway, `pictures/console-model-layers.png` colours the same recording with the console's own `MapModel.tile_rgba` (the Map tab's painting code, no Qt) with
all three layers on: purple-blue stripes along the driven path (the gain on the stiff lane is 0.02 to 0.06 m/s/V, the bottom of the console's 0 to 0.6 ramp) and red
marks where the legs ended stuck.

## The spurious "moving" frame (a report, no change)

`slam-replay --odom` of the real stalls fed to the real `Breakaway` with the explorer's "moving" rule at a streak of N frames (`whatif_streak.cpp`, kept in
`~/rover-data/maps/2026-12-07/layers-bus/scratch/`), the recording not answering the raised level (so "moving" stays false where the rover stood still). A level
of 0.50 is the carpet's real need; times are from the start of the drive.

| stall | streak | ladder reaches 0.45 / 0.50 / 0.55 / 0.60 | "moving" runs seen | floor learned |
|---|---|---|---|---|
| floor-03 forward 0.35 (98.6 s) | 2 | 0.66 / 2.06 / 2.26 / 2.46 s | 2 (11 frames) | 0.45 |
| | 3 | 0.66 / 0.86 / 2.06 / 2.26 s | 1 (9) | 0.50 |
| | 4 | 0.66 / 0.86 / 1.06 / 2.06 s | 1 (8) | 0.55 |
| | 5 | 0.66 / 0.86 / 1.06 / 2.06 s | 1 (7) | 0.55 |
| | 6 / 8 / 10 | 0.66 / 0.86 / 1.06 / (2.06 / 1.26 / 1.26) s | 1 (6 / 4 / 2) | 0.55 / 0.60 / 0.65 |
| | 12 | 0.66 / 0.86 / 1.06 / 1.26 s | 0 | none |
| floor-04-pivots left 0.35 (4.95 s) | 2 to 5 | 0.65 / 0.85 / 1.05 / never s | 0 | none |
| floor-02 reverse 0.35 (38.9 s) | 2 to 5 | 0.62 / 0.82 / 1.02 / 1.22 s | 0 | none |

* The "spurious" frame of the surfaces record is not one frame: in floor-03 the filter reads v over 0.03 m/s for a run of **11 frames** (99.4 to 100.3 s; v up to
  0.11 m/s, the pose slides 3.5 cm and the heading 9 degrees) while the rover was commanded 0.35 and, by the record, not rolling. A streak of **2 to 10
  frames does not make the false learning go away**: it only makes it later, so the floor learned is higher (0.45 at 2, 0.55 at 4 to 6, 0.65 at 10): a false
  floor that costs a rover that moves at 0.5 an extra 0.05 to 0.15 on every later start (the relax of 0.02 an easy start takes it back a little at a time).
  **Only a streak of 12 (0.8 s) removes it** on this stall, and the other two stalls are unaffected by any streak from 2 to 5 (no "moving" run at all: their
  ladder is the same, 0.20 s a step).
* **Cost in ladder delay.** On a stall the ladder climbs 0.05 every 0.2 s while the rover is not seen to move and *holds* while it is: with a streak of 2 the false
  run held it at 0.45 for 1.4 s (0.50 at 2.06 s instead of 0.86 s), at 3 and more it is not held. On the other two stalls no streak from 2 to 5 changes anything. The
  price of a longer streak is on a real start: the rover is recognised as moving N frames after it starts (0.066 s each), and the ladder climbs 0.05 per 0.2 s meanwhile,
  so each extra frame of streak is about 0.017 more on the floor learned (0.1 at 12 frames), on top of the overshoot the twin already shows (about 0.09). So a longer streak
  trades a false floor for a high one; a better rule is a **displacement** (the 11 false frames moved the pose 3.5 cm and 9 degrees without the rover rolling: require the
  pose to have moved some centimetres in the same frames, or the gyro to agree), to be tried on recordings of real starts: these recordings are of stalls.

## What the real rover must settle

* The 0.03 m/s and 0.07 rad/s "moving" thresholds and the streak: the table above says 2 to 5 frames is not what separates a twitch of the filter from a start, the pose
  slide of a stalled rover is (floor-03). A displacement rule, and a recording of real starts at several levels, would settle it.
* The surface layer's gain range (0.02..0.20): on the console's 0 to 0.6 ramp the whole range is the dark end, and the wire's unit (0.01) keeps only 19 of the 127 saved levels
  (0.0014 per saved step, 0.01 per wire step). If the real gains span 0.05 to 0.10 the console shows six shades. Either a finer wire unit (the schema's scale is robo-control's),
  or a console ramp from the layer's own range, once real gains are known.
* The stuck mark's size on a real board (the twin's marks are a 15 cm strip of 40, halved on a continued map), and whether run 2 should trust a loaded mark at half.
* The continued map's pose: on the twin the rover is exactly where run 1 left it; on the rover `--continue-map` is an assertion until station matching places it.
* Wi-Fi: 9 KB/s on a typical exploring run, 8 KB/s more at the worst; the Pi's CPU for the conversion (4096 bytes a tile) is not measured.

## Not here

The console's colouring (robo-control) is untouched; the `seen` layer; the camera floor as a layer of its own; compression (`TILE_ZLIB`).
