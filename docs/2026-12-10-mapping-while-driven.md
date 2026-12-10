# Mapping while a person drives (2026-12-10, rover-bot#46)

## What the owner saw

He drove the rover by hand about 2.7 m down a hallway while the mapper was idle on a continued map, and said object recognition and plotting did
not look like they ran. The pose followed (x 2.19 y -1.57 to x 4.80 y -2.84), `stations 0`, no keyframe was announced.

## What the record says (lab session `bus.mcap`)

The drive is identified by its poses and the control holder changing (clock of the lab server, 12:28:35 to 12:29:43; the times the owner
gave differ from that machine's clock).

- Map tiles: the occupancy layer changed 1457 cells during the drive, none farther than 1.2 m from the driven path. The floor and obstacles
  were drawn.
- Keyframes announced: 0. Stations: 0. Objects: unchanged, nothing for the labeller.

## What gates what (from the code)

| Work | Gated on a run? | Why it did or did not happen |
|---|---|---|
| pose, floor model, certification by driving over, occupancy | no | ran; `certify_by_driving` certifies the driven floor |
| stations | no, but needs a 0.4 s rest and a head pan span of at least 100 degrees (80 with no range sensor) | a person driving does not sweep the head |
| keyframes | only made by `Keeper::on_station` | no station, so none |
| labels | follow keyframes | nothing to label |

A panned stop (pan span met) makes a normal station with no run: checked in the code and by the twin test (a final stop with a +-70 degree
sweep made a station and its keyframes during a hand drive).

## What was built

`ViewKeyframer` (rule, `pi/slam/view_keyframe.hpp`), `Keeper::on_view` (keeps the nearest frame within 80 ms as the JPEG it came as, announces it,
commits at most every 10 s and on a 5 s pause), `HandDrive` (episode, status text, recording via the existing `RunObserver` with `RunBegin.hand`),
all on the map thread, fixed storage. Settings and the station-versus-view argument are in `docs/slam.md`. A view is not in the pose graph
(argued there); a lighter graph node is the follow-up. MapStatus has no field for a mapping text, so `end_text` carries it; a proper field
(for example `string activity`) would be the robo-control proto change, not made here.

## Tests and cost

- `pi/slam/test_view_keyframe.cpp`: rule (rest, slow drive, too fast, stop, turn, pan, sweep, run and grace, station reference, zig-zag bound),
  episode, keeper files and manifest, and the rule over the real poses of `~/rover-data/recordings/20261210-190244` (2850 poses, 190 s, 4.0 m:
  18 views, never two within 2 s). Cost 37 ns per State and pose on mira.
- `sim/tests/test_hand_drive_twin.py`: a scripted person (ROLE_HUMAN) drives through roverd's control path with no run: tiles grow, 5 view keyframes
  and a station are announced, JPEGs match the recording's frames, status says "mapping (driven by hand)", the drive is recorded.
- Limit: at the sharp limit of 0.10 m/s a hand drive faster than that gets keyframes only when it slows or stops.
