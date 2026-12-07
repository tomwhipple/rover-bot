# Stations, keyframes and the saved map (2026-12-06, #45, first slice)

`roverslam` now recognises stations (the body still while the head sweeps a wide arc), keeps a few keyframes at
each with ORB descriptors, announces them on the bus, serves their JPEGs over HTTP, saves the whole map to disk
at every station and at shutdown, and starts on a saved map when told to. Not built: matching, the pose graph's
corrections, joining maps, landmarks (end of this note). Measured on mira, the lab server (x86-64); nothing
here is measured on the Pi.

## What runs where

```
rs-frame (camera)  --KeyFrameSlot ring (64)--> rs-map  (keeper drains it into a 224-frame history)
rs-core            --MapEvent ring---------->  rs-map  mapper + StationDetector on the same events
                                               rs-map on a finished station: choose keyframes, full-size decode,
                                               ORB, write objects, commit a revision  --KeepMsg ring--> rs-bus
rs-bus   publishes MapStations / Keyframe;   rs-http  serves GET /keyframes/<id>.jpg (own thread)
```

Station work is on rs-map, never on rs-core or the camera's thread. rs-frame's only addition is copying a
JPEG of at most 128 KB into a ring slot with its sharpness (computed from the half-size grey it already has:
no allocation, no lock). If rs-map is busy for a station (the largest was 40 ms on mira) its rings absorb the
events: 0 events dropped in every run.

## The station rule (pi/slam/station.hpp)

A station is a place where the body has been still and the head has swept wide. Exactly:

1. Rest: for at least 0.4 s the filter's speed is under 0.03 m/s, its turn rate under 0.15 rad/s and the wheels
   are not driven. The pose then at the rest's end is the station's anchor.
2. Still: the pose stays within 0.08 m and 8 degrees of the anchor. Leaving that ends the candidate.
3. Wide sweep: since the stop the head has covered at least 100 degrees of pan (max - min of the pan seen in
   `State`) and at least 30 sonar readings were taken (the wanders and the twin's tours sweep +-70).
4. Done when the pan has settled (under 4 degrees of movement for 1 s), or the body moves (a station is then
   made from what was seen if rules 1 to 3 held), or 15 s after the sweep qualified. It fires once per anchor.
5. No repeats: a station within 0.15 m and 30 degrees of the last one is not a new station (counted as a repeat).
6. An invalid or `LOST` pose ends the candidate; no station is made from a pose the filter does not trust.

A station holds its id (0, 1, 2, ... never reused, also across a continued map), the pose and 3x3 covariance
at the anchor, the sweep (time, pan, range of every State since the stop, up to 2048 samples), and its
keyframes. The rule's settings are in `StationConfig`; `slam-replay --station-param K=V` changes them.

Counts, with `slam-replay --stations` over the first segment of each recording (the replay is the live code):

| recording | wide scans in it | stations | repeats | stops without a wide sweep |
|---|---|---|---|---|
| floor-06-wander50 | 4 | 3 | 1 | 4 of 8 stops |
| floor-02 | 3 | 1 | 2 | 2 of 5 |
| floor-03 | 4 | 2 | 2 | 13 of 17 |
| twin tour_a | 5 | 4 | 0 | 2 |
| twin tour_b (4 sweeps) | 4 | 4 | 0 | 2 |

The repeats are the rover scanning again where it had not moved: floor-02's rover did not move between its
three scans (one station, two repeats), floor-03 had two scans in each of two places, floor-06's fourth scan
repeated the third place. The count of stations equals the count of distinct places scanned in the three
recordings. tour_a scripts five sweeps and the rule finds four stations (its replay shows 6 stops, 4 stations, 2
stops without a wide sweep): the fifth sweep makes no station, and I did not find out why (the filter reports
VISION_LOST five times in that replay, so rule 6 is the likely cause, but this is not confirmed; it is open for the
next slice). The stops without a wide sweep are pauses (the wanders' own stops for the sonar or for a turn) and make no
station. The twin test therefore expects 4 for tour_a.

## Keyframes

At a finished station, five targets across the sweep: from `pan_min + 10` to `pan_max - 10` degrees in equal steps
(about -60, -30, 0, 30, 60 for a +-70 sweep). Within 8 degrees of each target the sharpest frame wins (the mean
squared difference of neighbouring pixels on every second row of the half-size grey; the pan of a frame is the
sweep's pan at its exposure minus the pan lag); no frame is used twice; a sweep spanning under 40 degrees gets one
frame, at its middle. The frames come from the history of the last 224 (15 s at 15 a second).

A keyframe is: the camera's JPEG as it came (the same bytes, not re-encoded; frames over 128 KB are not kept),
its pan, the station's pose, the capture time (UTC, from the sensor's boot time and the clock offset the pose
uses), and up to 500 ORB features (32-byte descriptors and keypoints) of the full-size grey image, found at the
station and never per frame (`cv::ORB`, 8 levels, scale 1.2, edge 31, Harris; OpenCV 5.1.0's `features`, already
in the reviewed build: no build change, no new dependency; brute-force Hamming later).

Measured on mira with `slam-replay --stations --keyframes` (the same choice, decode and ORB code as the live
program; the frames are the real 648x486 JPEGs):

| recording | keyframes | JPEG mean / max | features mean | full decode mean | ORB mean / max |
|---|---|---|---|---|---|
| floor-02 | 5 at 1 station | 21.6 / 26.6 KB | 406 | 0.28 ms | 3.4 / 3.9 ms |
| floor-03 | 10 at 2 | 21.1 / 26.8 KB | 406 | 0.28 ms | 3.3 / 4.0 ms |
| floor-06-wander50 | 15 at 3 | 18.2 / 26.0 KB | 350 | 0.25 ms | 3.0 / 3.8 ms |
| twin tour_a, live (small grey images) | 20 at 4 | 7.7 KB | 374 | 0.3 ms max | 3.5 ms mean, 4.7 max |

A station's whole work (choice, 5 decodes, 5 ORB runs, writing, commit) was at most 40 ms on mira in the twin.
On the Pi's Cortex-A72 the ORB cost will be larger (not measured: the first run of the service reports
`keyframe_orb_ms_mean` and `_max` in its status; expect several times mira's, tens of ms per keyframe, which is
off the camera's path and once per station).

The bus message is the schema's `Keyframe` (`map_id`, `id` rising from 0, `station_id`, `pose`, `pan_rad`,
`capture_ns` with `capture_clock = UTC`, `camera` with `name = "mast"`, width/height/fx/fy/cx/cy, `mount_x_m`,
`mount_height_m`, `mount_pitch_rad`, `image_url`, `map_revision`: the revision that holds the keyframe), byte-checked
against robo-control's Python classes (`sim/tests/test_station_wire.py`, 30 messages). robo-control's
`docs/labeller.md` ("What the labeller needs from a keyframe message") agrees with the schema on every point and
the messages meet it: non-empty `map_id` as on `map/tiles`; rising `id`; pose and pan at the exposure, counter-clockwise;
UTC `capture_ns`; the camera fields as listed (distortion not sent, it is ignored); `image_url` is http, the full-size
JPEG, and the file stays on disk for as long as the map does (more than the 15 minutes asked); a few keyframes per
station, so five arrive together within a second of a station's end and then none until the next station (stations
are at least several seconds apart; the "few a minute" of the note is met on average, not as a steady rate);
`station_id` and `header` are sent and not used. The one place the note needs something the Pi cannot guarantee: `rover.local` must
resolve from the lab server (the URL's host is `<hostname>.local`; `slam_keyframe_host` or `--keyframe-host` set
another), which is not tested here.

## The HTTP endpoint (pi/slam/keyframe_http.hpp)

Port **8081** (`slam_http_port` in rover.conf, `--http-port`; 0 turns it off), on all interfaces, its own thread
`rs-http`. `GET /keyframes/<1 to 9 digits>.jpg` only (HTTP/1.0 or 1.1); every other method gets 405, every other path 404, a
malformed request 400. The id is looked up as `objects/kf-NNNNNN.jpg` under the maps directory with that number only:
nothing a client sends reaches the file system as a path, the file is opened with `O_NOFOLLOW` and must be a regular
file. One connection at a time (backlog 8): the request has 1 s to arrive and 2 KiB at most, the answer 5 s to be
sent, then the connection closes (`Connection: close`). A slow or silent client costs rs-http at most those seconds
and nothing to rs-core or rs-map (tested with a silent client and ten at once). Served and refused counts are in
the status (`http_served`, `http_not_found`).

## Saving (pi/slam/map_dir.hpp)

```
<root>/<map_id>/objects/  st-NNNNNN.rvst  kf-NNNNNN.jpg  kf-NNNNNN.rvkf        written once, never changed, CRC-32
<root>/<map_id>/rev-NNNNNNNNN/            tiles.rvmap  manifest                 one revision, committed by one rename
```

Root: `/var/lib/rover/maps` (`slam_maps_dir`, `--maps-dir`; the deploy makes it and gives it to `robot`).
Everything is written in the store's manner: a temporary file, `fsync`, `rename`, `fsync` of the directory. A
revision is built in `rev-N.tmp` (tiles through `map_store.hpp`, then a text manifest ending with a CRC line
naming the stations, keyframes, tile revision, last pose, `clean` flag) and renamed into place only when whole;
the map directory is then fsynced. A save happens on rs-map at each station and at a clean shutdown (a power cut
loses at most the work since the last station) and never on rs-core or the camera's thread. The newest 5
revisions are kept; objects are never deleted (a revision names the objects it needs). Loading takes the newest
revision whose manifest, tiles and every object it names check out, and falls back to older ones.

There is one on-disk tile format now: `map_store.hpp`'s per-tile record, written by `FileMapSink` too (the replay
viewer's tiles), and one CRC-32 function (`crc32.hpp`) used by the store, the files and the objects.

Measured (mira's disk, twin, tour_a): 5 revisions (4 stations + the clean one), save 4.5 ms at most (the map store
alone: 25 tiles, 103 KB, 1.9 ms), last revision 16.6 KB of tiles and manifest; objects 636 KB for 4 stations with
20 keyframes (the twin's grey images are small; with the real recordings' sizes above a station is about 5 x (22 KB
JPEG + 500 x ~56 B features) = about 250 KB of objects, plus the revision). SD-card times are not measured: fsync on
the Pi's card could be tens of milliseconds a file; it is on rs-map, so it costs a late station, not a late frame.

## Starting again: the rule

**A start is a new map unless told otherwise.** The old map stays intact on disk, and the log says how to continue it.
`--continue-map` (or `slam_map_start = continue`) is the operator saying the rover was not moved since it stopped;
`--map-id ID` picks which saved map, else the newest valid one. Why: nothing records the rover's movement while
`roverslam` is down and nothing can match a station against the saved ones yet (#45's matching), so the rover cannot
know where it is on the old map; continuing by default would draw new readings into the old map at a wrong place
whenever it was carried or pushed, and one wrong place spoils a map that took a long time to make. A new map is
joined to an old one later, when matching exists.

When continued: the same `map_id`, tile and station ids and revisions go on (the next is the saved one plus one), the
saved tiles are on the bus at once (a `full` map), the filter's start (0, 0, 0) is taken to be the saved last pose
(`FrameOrigin`: the filter itself is unchanged; the map pose is the carried one, `odom_pose` the filter's own), and
every pose carries the flag `MAP_UNVERIFIED` until a match confirms the place. A new map's id that already exists is
made unique (`-2`, `-3`, ...). A map that cannot be loaded (no valid revision) starts a new one, says why, and leaves the files.

## Tests

Pure C++ in `make pi-test`: `test_station` (the rule, with a swinging sweep, a repeat, motion, LOST, determinism),
`test_keyframe` (the choice), `test_map_dir` (round trip; a damaged tile, a missing keyframe or a cut manifest fall
back to the older revision; leftovers; pruning; 40 rounds of fork and SIGKILL during saves: the newest revision that
loaded was whole every time), `test_station_publish`, `test_keyframe_http`, the deploy script's tests (the maps
directory made and given to `robot`, its contents untouched by a second deploy), `tools/test_pull_maps.sh`.
On the twin, `sim/tests/test_stations_bus.py` (real roverd, twin, controller, roverslam, robo-control's `MapModel`):

- tour_a gives 4 stations, tour_b 4; 20 keyframes each; ids 0..3; chain of 3 `odometry` edges; the model shows them;
- every announced keyframe was fetched over HTTP at once, and is byte-identical to the camera's frame in the run's
  recording and to the file on disk; the paths that must not be served are not (404/400);
- the saved map after a clean shutdown is the last revision, `clean`, and says what the bus said;
- SIGKILL of `roverslam` at 3 random moments of tour_a (seeded: 9.1, 32.2, 39.3 s), each time started again with
  `--continue-map`: it loaded the newest complete revision on disk (revisions 1, 3, 3), kept every station announced
  before the kill, published the old map as a full map at once, flagged `MAP_UNVERIFIED`; the map ended with 4 stations
  and 20 keyframes, ids never reused;
- a start with `--new-map` beside that map left its files byte for byte as they were (a digest of the tree) and made another.

The labeller itself (`robo.labeller` with its stub Ollama) was not run against roverslam's keyframes: see the PR.

## Copies on the lab server (tools/pull_maps.sh, `make pull-maps`)

rsync over ssh (`ssh -o BatchMode=yes`), `PI_HOST:/var/lib/rover/maps` into `~/rover-data/maps/<map_id>/`. The Pi's
revisions are listed first, then `objects/` is copied (added only), then the listed revisions (each once, into a
temporary name and renamed): a revision committed meanwhile waits for the next run, so no copy names a missing
object. The newest `KEEP` (default 20) revisions are kept per map; the Pi keeps 5. Nothing on the Pi is changed.
Tested against a directory standing in for the Pi (`tools/test_pull_maps.sh`: commit in progress not copied, objects
added, KEEP, a second run copies nothing, unreachable Pi fails with a message). Not installed. To run it by itself on
the lab server: a cron line or systemd user timer calling `make -C <rover-bot> pull-maps` every 5 minutes (the Pi is
often off; the run then fails quickly and does nothing); that needs the lab server's ssh key to reach `rover.local`
(the repo's other targets already use it). Not run against the rover (it is off).

## What needs the real Pi

SD-card save and fsync times; ORB and decode cost on the Cortex-A72 (the service's status prints them); `rover.local`
resolving from the lab server (the labeller's fetch, `make pull-maps`); the deploy creating `/var/lib/rover/maps`
(tested with stand-ins); a real wander through the stations rule on the live service (the rule is checked on three real
recordings, replayed, and the twin).

## What remains of #45

- Matching: ORB descriptors of a station's keyframes against stations nearby (brute-force Hamming, geometric check),
  the sweep fit as a veto; placing the rover on a loaded map at start (until then `--continue-map` is an assertion).
- The pose graph: loop-closure edges (`match` kind), solving, redrawing the grid from the stations' sweeps after a
  correction (the stations keep their sweeps for it), publishing corrected poses (`map_pose` apart from `odom_pose`).
- Joining maps: a new map joined to a saved one when a station matches; choosing a map to load from the console.
- Landmarks (tags or recognised things with a known size) as edges.
- Smaller: a keyframe's descriptors are saved but not yet used; `MapStations` edges are only the odometry chain.
