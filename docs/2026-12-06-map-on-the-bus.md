# The sonar map on the bus (2026-12-06, #44, second slice)

`roverslam` now builds the sonar map while it runs and publishes it as robo-control's `MapTiles` on
`robot/<id>/map/tiles`. The console's Map tab draws it. This note says what runs where, what goes on the
wire, what was measured on mira, and what only the Pi can tell.

## What runs where

```
rs-core (camera path)  --MapEvent ring (SPSC, 2048)-->  rs-map  --MapTileMsg ring (SPSC, tiles+end)-->  rs-bus
 one event per valid pose and per State                  mapper + once a period a batch                  MapPublisher + zenoh
 (a plain copy into a slot: no lock, no allocation)      of changed tiles (4 KB copies)                   mirror <= 256 tiles
```

- **rs-core** only copies one small record per State and per valid pose into a ring, in the order the core sees
  them. That is the order `slam-replay --map` feeds the mapper in (`MapFeed`), and the mapper is deterministic,
  so the live map is a function of the events alone. `test_map_live` shows it on two real clips: the live chain
  (event ring, worker thread, tile ring, publisher, a consumer) ends with the replay's grid cell for cell, the
  same tile revisions and the same mapper counts; and `sim/tests/test_map_bus.py` shows it on the twin: the
  tiles roverslam dumps at the end equal what `slam-replay --map` makes from the recording of the same run
  (0 cells differ, tour_a and tour_b).
- **rs-map** runs `Mapper::on_state` / `on_pose`, which is cheap (below) but not free, so it is off the camera
  path. A full ring drops events and counts them (`map_events_dropped`, 0 in every run here). Once a period
  (1 s: the schema says "at most one revision a second") it copies the tiles changed since the last batch into a
  second ring and ends the batch with a marker carrying the revision, the time of the newest change and the tile
  count. A batch is put only when the ring has room for all of it; otherwise it waits and is counted
  (`map_batches_deferred`, 0), so tiles are never dropped and a batch is whole or absent.
- **rs-bus** takes a batch only once its end marker is visible, applies it to a mirror (the tiles as last
  published, at most 256 tiles = 1 MiB) and sends the messages. The mirror always holds the map at the revision of
  the last message, so a query between batches gets a consistent full map and never a half batch. This is the
  snapshot scheme: the mapper's grid belongs to rs-map alone and is never read by another thread.

## On the wire

- Layer: `occupancy`, `INT8`, scale 0.1, unit `log-odds`, unknown raw 0: robo-control's `slam.layer_spec`. The
  mapper's clamp is [-50, +100] and fits `int8`, so the raw value is the grid's byte and the value is raw x 0.1
  (-5.0 to +10.0). These are uncalibrated evidence units, not probabilities (docs/2026-12-06-sonar-map.md); the
  console draws raw > 0 as occupied, < 0 as free and 0 as unknown.
- `TILE_NONE`: a tile is 4096 bytes. No zlib, no new dependency. 7 tiles fit a message (29007 bytes at the
  largest, 64-byte map id and the largest numbers; the schema's limit is 32 KiB), so more tiles go in `parts`.
- The first message is `full` (base revision 0). After each batch with changed tiles an incremental with
  `base_revision` = the revision of the previous message. A batch that changed no tile sends nothing and does
  not advance the published revision. A `full` map every `--map-full` seconds (default 60) while the map has
  tiles, and as the answer to a `MapRequest` query (a Zenoh query on the same key, replies are `full` messages).
  A query is not answered when its bytes are not a request, it names another map, it does not list occupancy,
  or another was answered less than a second ago.
- `stamp_ns` is the UTC time of the newest change in the message; `Header.source_time_ns` the time of
  publication; `Header.seq` counts every message, answers included.
- The pose carries `map_id` (`map-YYYYMMDD-HHMMSS` of the start, `--map-id` to choose) and `map_revision` (the
  last message's).
- Options: `--no-map`, `--map-id ID`, `--map-full S`, `--map-dump DIR` (writes the mapper's tiles at the end, in
  `slam-replay`'s format; the tests use it).

## Checks

| Check | Where |
|---|---|
| bytes equal robo-control's classes for 126 cases (full, incremental, parts, empty, long id), `MapRequest` read, 2000 random buffers, junk refused | `sim/tests/test_map_wire.py` with `test_map_publish --emit` / `--decode-requests` |
| publisher rules: no marker no take, parts 7+5, base 5 -> 9, empty batch, timed full, throttle, late joiner, no allocation; the three threads together (ASan/UBSan, and ThreadSanitizer run once by hand: clean) | `pi/slam/test_map_publish.cpp` |
| live equals replay on two clips, no drop, no gap, late asker gets the same map | `pi/slam/test_map_live.cpp` (needs OpenCV: `make slam-cv-test`) |
| the twin, roverslam as a program, robo-control's Python client into the console's `MapModel` | `sim/tests/test_map_bus.py` (about a minute each, real time) |

The twin test (tour_a and tour_b, `--map-full 8` so that fulls repeat in a short run) holds: the first message is
full; each incremental's base is the revision before it; at most one revision a second (1.00 s at the closest);
every message under 32 KiB, `TILE_NONE`, parts 1..n; the console's model ends with the tiles of the mapper
(3 and 4 tiles, cell for cell) and of the replay; a client that joins 12 s late and asks gets the whole map in
one message, equal to the listener's map at that revision; a request for another map, for layers the rover does
not have, and a second one within a second are not answered, one a second later is; each incremental message
dropped in turn (7 and 17 cases) is seen as a gap (`needs_full`) and the model equals the stream's again at
the next full message; tiles and pose agree on `map_id` and every pose's `map_revision` is a revision the tiles had.

A map that needs `parts` is not reached by the twin's rooms (3 to 4 tiles of 64 x 64 cells at 5 cm = 3.2 m
square each). It is tested at the unit level: 12 tiles go out as parts 1..2 of 7 + 5 tiles, an incremental of 9
tiles as 7 + 2, and the largest message is 29007 bytes. The same test decodes them with the consumer that
follows the schema's rules.

## Measured (mira, x86-64; the Pi's cost is not measurable today)

From roverslam's own summary lines in the two twin runs (tour_a / tour_b), 47 to 62 s each:

| | tour_a | tour_b |
|---|---|---|
| map events / dropped | 2161 / 0 | 1647 / 0 |
| tiles at the end | 3 | 4 |
| messages on the bus (with the 2 answers) | 18 | 26 |
| bytes on the bus | 154 KB | 237 KB |
| rate over the run | 0.26 messages/s, 2.2 KB/s | 0.51 messages/s, 4.2 KB/s |
| message size, median / largest | 8.3 / 12.4 KB | 4.2 / 16.6 KB |
| incremental revisions, apart | 1.00 s at the least | 1.00 s at the least |
| mapper update per event (mean / max) | 9.1 / 66.8 us | 8.1 / 47.3 us |
| a batch copy on rs-map (mean / max) | 1.9 / 3.2 us | 2.9 / 8.7 us |
| encode a message (mean / max) | 3.4 / 19 us | 3.0 / 8.9 us |
| zenoh put of a message (mean / max) | 298 us / 4.9 ms | 211 us / 4.8 ms |
| apply a batch to the mirror (mean / max) | 1.0 / 3.9 us | 1.0 / 2.9 us |

On the two clips of `test_map_live`: update 8.0 and 5.9 us a event, a batch 0.9 and 2.1 us.

Reading the numbers: a tile is 4 KB and a message carries what changed in a second (one or two tiles), so the
steady rate is a few KB/s, and a full map (every 60 s) is one 4 KB tile per tile of the map; a room of 40
tiles would be 160 KB a minute in 6 messages. All of it is small next to the camera stream. The put dominates
the cost and is zenoh's, on the bus thread, which the pose also uses, so a slow put delays pose by that long: the
bus thread polls every 5 ms, and pose publication at 15 Hz leaves it idle; 5 ms is the worst put seen.

On the Pi: not measured. Everything above ran on mira's x86-64. The Cortex-A72 will be slower by a factor
the repo has not measured for this code (the front end is measured, `docs/2026-12-06-slam-front-end.md`); the
mapper's work per event is a few ray steps over a 64 x 64 grid, the copy a 4 KB memcpy per changed tile. The
cross-build (`make cross-gate`) proves it compiles for aarch64 with the Pi's flags and that `test_map_live`
is built for the Pi (passed, 2026-12-06); running it, `test_map_publish`, the systemd service with `rs-map`, the Wi-Fi bus and a console
on another machine still need the Pi.

## Not here

Saving and loading the map (another slice: `map_store.hpp`), frontier exploration, stations and corrections,
the other layers (`surface_gain`, `stuck`, `seen`), keyframes, objects, compression (`TILE_ZLIB` is in the
schema; a tile is 4 KB, and the map is small, so it can wait for a measurement that wants it).

## Picture

robo-control PR 111 adds a console-shots scene that plays back the messages roverslam published in the tour_b run
(`robo/testing/recorded_map.py`, written by `MAP_BUS_CAPTURE_DIR=dir pytest sim/tests/test_map_bus.py`) into the
real Map tab: `~/rover-data/console-shots/2026-12-06/map-roverslam-tour_b-1220x760.png` on mira.
