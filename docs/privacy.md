# Camera images stay on the local network

The owner, 2026-12-11: "make sure that no images are leaving my local network without my approval." What he meant:
"that's video images from these floor sessions. Diagrams in design documents may continue to go to github." and
"analyizing images on a local model (hosted on Mira/Mac) is OK."

This is the rover side. The model side (the labeller, the judge, the director, the agent and its MCP server, and the host
and model rules they share) is [robo-control's privacy.md](https://github.com/tomwhipple/robo-control/blob/main/docs/privacy.md).
Both repositories are public: a commit pushed to either, on any branch, has left the network.

## What counts as a camera image

A frame, a video, a keyframe or a crop from a floor session of the real rover: a JPEG or MJPEG stream, a recording's
`frames.bin` (JPEGs one after another), pixel strips cut from frames, and a figure or screenshot that shows one. Not:
plots, diagrams, CAD renders, the simulated twin's frames, odometry, IMU and sonar events, map cells.
`tools/image_guard.py` tells them apart by content (`photo_like()`: a photograph has many 32x32 tiles with more than 300
distinct colours, a drawing has few) and by where a file is kept.

## What is enforced

| Where | Rule | By | Proved by |
|---|---|---|---|
| Tracked files | Every tracked picture, video, PDF with pictures, container of frames (`.bin`, `.npz`, `.zip` ...) and text carrying a base64 picture is a row of `tools/tracked_images.tsv` (path, sha256, kind, note). An unlisted file, a checksum mismatch, a `diagram`/`plot`/`map` that looks like a photograph, a `data-not-image` container that holds JPEG or PNG bytes, a stale row, and a `camera` row without `before-rule 2026-12-11` (for a file that was in the repository when the rule was made, checked against the commit named in the manifest) or `approved by the operator <date>: <where the approval is recorded>` all fail. | `make image-guard` (`tools/image_guard.py --check-tracked`), the second step of `make prepush`, so of the pre-push hook | `sim/tests/test_image_guard.py` |
| Claude Code sessions in this repository | A project hook (`.claude/settings.json`) runs `tools/image_guard.py` before Read, SendUserFile, Bash, Write, Edit, NotebookEdit and MCP calls. For a session whose model is in the cloud it refuses to read a camera image, send one, base64 or upload one, push commits that add one, write the approval lists, or add a `camera` row to the manifest. A session whose model is served on the local network is not restricted. | `tools/image_guard.py` (hook mode) | `sim/tests/test_image_guard.py` |
| The same guard in both repositories | `tools/image_guard.py` is byte-identical to robo-control's. | a test that compares the two when `ROBO_CONTROL_DIR` has the file | `sim/tests/test_image_guard.py` |
| Where recordings and maps are copied from or to | `make slam-fetch`, `make pull-maps` (`tools/pull_maps.sh`), `make deploy` (`pi/deploy-send.sh`, which sends `pi/`, with the real clips in `pi/slam/testdata`, to the Pi) and `make pi-bench` (which sends two frames) refuse a `PI_HOST` that is not on the local network or approved by the operator, before ssh or rsync is started. The rule is robo-control's: loopback, private, link-local and Tailscale (`100.64.0.0/10`) addresses, `localhost`, names ending `.local`, `.lan` or `.ts.net`, and hosts in `~/.config/robo-control/image-egress-approved` (`host <name-or-ip>`). | `tools/local_host.py` | `sim/tests/test_image_guard.py`, `tools/test_pull_maps.sh`, `pi/test_deploy.sh` |

## How the owner approves

Only the owner writes these files; the code only reads them, and no make target or test writes the real ones.

- `~/.config/robo-control/image-egress-approved`: a line `host <name-or-ip>` per host the rover's data may be copied from or
  to; `#` starts a comment. For tests, `ROBO_IMAGE_EGRESS_APPROVED_FILE` names another file.
- `~/.config/image-egress/approved`: what the Claude hook lets through (an absolute path, a directory prefix ending in `/`, or
  `sha256:<hex>` per line).
- A camera file in the repository: the owner adds the `camera` row with the note
  `approved by the operator <date>: <where the approval is recorded>`. Nobody else does.

## Audit: what in this repository opens a network connection or copies files between machines

Read 2026-12-11 from `pi/`, `tools/`, `sim/`, `mk/` and the Makefile. "Picture" means a camera frame, keyframe or crop.

On the rover (all of it listens on the local network, none connects out):

| Program | Connection | Picture on it? |
|---|---|---|
| `rovercam` (`pi/rovercam.cpp`) | listens on every interface (IPv6 dual stack), `stream_port` 8080 (`pi/rover.conf`): `GET /snap.jpg`, and a multipart MJPEG stream for any other path; with `?from=<seq>`, the frames of the last 180 s too, from a ring in its memory (never written to disk; README, rovercam). No authentication. | Yes: the live camera, and the last 180 s of it |
| `roverslam` keyframe server (`pi/slam/keyframe_http.hpp`) | listens on every interface (`INADDR_ANY`), `slam_http_port` 8081: the keyframes' JPEGs from the map directory | Yes: keyframes |
| `roverslam` frame source (`pi/slam/frame_source.hpp`) | connects to `slam_stream_url`, default `http://127.0.0.1:8080/mast.mjpg` (rovercam, on the same machine) | Yes, on the loopback |
| `pi/rover.cpp` (`rover snap`) | connects to `127.0.0.1` | Yes, on the loopback |
| `roverd` (`pi/roverd`), `roverslam`'s bus (`pi/slam/bus_source.hpp`, `main.cpp`) | the bus (zenoh): `roverd` listens on `tcp/[::]:7447` and answers multicast scouting; `roverslam` connects to `tcp/127.0.0.1:7447`. The messages carry poses, maps, stations and `Keyframe` with an `image_url` string; the picture stays on HTTP (robo-control `schemas`, `Keyframe`). | No |
| `roverslam --record` and the service's runs (`slam_record_dir`) | write to the Pi's disk | Yes, on the Pi only |
| `imu_dump`, `tof_dump`, `rover` serial | the board's serial port, I2C | No |

On the machine that runs make (reach the rover over ssh as `PI_HOST`, default `rover.local`):

| Target or tool | Connection | Picture on it? | Local-host check |
|---|---|---|---|
| `make slam-fetch` | ssh and rsync from `PI_HOST` to `~/rover-data/recordings` | Yes: whole recordings | yes |
| `make pull-maps` (`tools/pull_maps.sh`) | ssh and rsync from `PI_HOST` (or `SRC`) to `~/rover-data/maps` | Yes: keyframe JPEGs | yes |
| `make deploy` (`pi/deploy-send.sh`) | rsync of `pi` and `firmware`, then the programs, then ssh to `PI_HOST` | Yes, by accident of layout: `pi/slam/testdata` holds real clips | yes |
| `make pi-bench` | scp of `BENCH_A` and `BENCH_B` (two JPEGs under `~/rover-data/calibration`) and ssh to `PI_HOST` | Yes: two calibration frames | yes |
| `make slam-record`, `slam-runs`, `slam-list`, `deployed`, `hw-check`, `drive-check`, `firmware`, `upload`, `firmware-deps`, `imu-dump`, `tof-dump`, `pi-*-check`, `pi-remove-build-tools` | ssh to `PI_HOST`, commands run there; `firmware-deps` makes the Pi download `arduino-cli` | No picture is sent from here; `slam-record` records on the Pi | no |
| `tools/hw_check.py` | HTTP GET of the camera URL the rover announces on the bus, ssh to `PI_HOST` for `--restart` | Yes: reads the live stream, saves one frame under `build/hw-check` | no (the URL comes from the rover's own `Info`) |
| `sim/` (the twin and its tests) | HTTP and the bus on `127.0.0.1` | The twin's frames, on the loopback | n/a |
| `tools/*.py` analysis scripts | read recordings on disk; open no connection | n/a | n/a |

Finding for the owner: nothing in this repository sends a picture to a host that is not on the local network when `PI_HOST`
is the rover. Two things could, if `PI_HOST` named another host: `make deploy`, which sends the sources including the real
clips in `pi/slam/testdata`, and `make pi-bench`. Both now refuse such a host (they did not before this change). Both servers
on the rover listen on every interface without authentication: anything that can route to the rover can read the live
camera and the keyframes; that is the network's boundary, not the program's.

## What is not enforced

- A script someone writes that uploads a file, or a program that opens its own connection. The checks cover the make targets
  and tools above, not what a person or an agent can code.
- `PI_HOST` by its spelling: no name is resolved, so a `.local` name that someone points at an outside address, or an ssh alias
  in `~/.ssh/config` whose real host is not local, passes or is refused by its alias.
- A session whose model is in the cloud that does something the hook does not recognise (a shell command that copies bytes in a
  way it does not parse). The shell part of the hook is best effort. The hook does not run where the project's hooks are not
  trusted or `python3` is missing; without Pillow a raster that is not in a camera store is refused, not passed.
- A PDF's pictures are not measured: a `diagram` row for a PDF is the author's statement, not a test result.
- Pictures already in the repository's history, and in the public copies of it. The files in `tools/tracked_images.tsv` marked
  `before-rule 2026-12-11` were public when the rule was made; what happens to them is the owner's decision. Removing a file
  from the tree does not remove it from history.
- Programs that read the rover's bus or its HTTP servers from elsewhere on the network (the console, robo-control's labeller):
  their rules are robo-control's.
