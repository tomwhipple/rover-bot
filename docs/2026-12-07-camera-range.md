# The camera as the range sensor: what it can and cannot do (2026-12-07, rover-bot#123, Part 1)

The ultrasonic sensor burned on 2026-12-07 and there is no replacement; the owner's decision is to run the next experiments on the camera alone.
This is the measurement of how well the camera can stand in for it, on the recordings that exist, before any behaviour changes. Nothing was
run on the rover. Code: `pi/slam/camera_range.hpp` (the floor follower's columns as distances and the range straight ahead),
`floor_range_study.hpp` (`slam-replay --floor --range-csv`), `tools/range_study_run.sh` and `tools/range_study.py` (`make range-study` runs
both and prints the tables below), `floor_follower.hpp` / `floor_layer.hpp` (two opt-in additions the measurement needed: the exposure
compensation and the declared start, below). Test: `test_camera_range` (geometry, corridor, exposure, and what the follower says on the
real taped clips). The base is PR #120 (floor tracking on carpet, merged while this was built). Part 2, the mode, is the section "The mode" below.

## The short answer

**The camera can drive the rover only as a conservative sensor**: it vouches for the floor out to about **1.0 m** (not the 2.4 m the picture
reaches), sees nothing nearer than **0.55 m from the lens** (a blind strip the rover has to cover with what it saw before), is right about where
the floor ends to about **+-0.1 m inside 1 m** and not at all beyond 1.3 m, and says "blocked" on open carpet about **1 frame in 20** on the
carpet it knows and far more on a carpet that is lit differently. It misses the dangerous things in the way you would expect: a thin leg, a
pale object on a pale carpet, a dark underside (the chair). So a stop on the camera is a stop on what it sees at 0.6 to 1.0 m; everything
nearer, and everything it cannot see, is the backstops' (STUCK, the hit rule, the IMU's rest witness, off-limits, the run's limits).
With that: **a speed cap of 0.10 m/s, a stop when the nearest foot in the body's corridor is nearer than 0.62 m plus the run-on (0.4 s of
travel), a slow-down at 0.90 m, and a rule that a leg never goes more than 0.30 m without the camera vouching for the way** (Part 2).
Beyond 1 m the camera is not a range sensor: its boundary is a floor-colour guess, and a wall seen from 2 m is called a foot at 1.0 to 1.5 m
(early, the safe side) or, when the 4.7 degrees of up-tilt and the stop's own pitch go the wrong way, 0.2 to 0.4 m too far (the dangerous side).

## What was measured, and how

Every recording of 2026-12-06 and 2026-12-07 (`~/rover-data/recordings`: `tape-leg1..7`, `x-leg1`, `x-a`, `floor-02..06`, `starts-fwd-rev-01`;
read-only) was replayed through `slam-replay --floor` with the measured camera (`--set slam_cam_mount=pan`), every frame taken (the layer's
own rate is 4 a second; here 15), three ways:

| variant | what the layer learns the floor from |
|---|---|
| `sonar` | the sonar's clear readings, as shipped (the sonar was working in every recording but the last seconds of `tape-leg6`/`7`) |
| `none` | no sonar at all: the model is DECLARED from the patch in front of the first 3 frames (the rover is put down facing open floor), then only driving over a patch certifies it |
| `exp` | `none` with the exposure compensation (below): this is the one the mode would use and the tables use it unless they say otherwise |

For every frame: per image column (40 of them, 8 px at half size) the follower says where the floor ended (a FOOT: the cell row), or that it
followed it as far as it decided (CLEAR), or that it does not know. `floor_range_study.hpp` puts each at a floor point twice: with the
**level camera** (the geometry `floor_layer.hpp` has used: lens 0.165 m, looking level) and with the **measured camera** (the mount of
`docs/2026-12-07-pan-mount.md`: 4.7 degrees up at pan 0, rolled 2.1, both changing with the pan). The **range ahead** is the nearest foot in a
corridor along the rover's heading, the body's half width plus a margin (0.10 + 0.06 m), measured from the lens along the floor. With no foot
in it, the shortest followed distance of the clear columns in it ("clear to"); with nothing, no answer.

Truth: the taped legs 2, 3, 5, 6 and 7 (`~/rover-data/tape/2026-12-07/truth.md`: the camera's place before and after each leg; between them,
the odometry's progress scaled to those two readings) against a wall 116 in from the start line, with a bin in front of it whose face is at
**109.5 in** (the board on it was 1.27 m from the lens with the camera at 59.5 in, by its markers; the tape's note says 9 to 10 in in front
of the wall, i.e. 106.5: three inches apart, and three inches is the tape's own error: **every distance below carries 0.08 m of it**). The
sonar, where it worked, is the reference on the other recordings, with all its faults (`docs/2026-12-07-sonar-no-echo.md`). **A "frame" below is
a frame of a recording: a stop of 3 s is 45 nearly identical frames, so the counts are not independent samples; the medians are what to read.**

## Range ahead against the tape

`docs/img/camera-range-legs.png`: every answered frame of the five taped legs, the nearest foot (y) against the tape's distance to the bin
(x); blue the measured camera, orange the level one.

![the nearest foot against the tape, measured and level camera](img/camera-range-legs.png)

Error of the **nearest foot in the corridor** against the bin's face (the wall is 0.17 m behind it). `ok` = within 15 % or 0.10 m of the bin or
the wall; `early` = nearer than the bin by more (safe); `late` = farther than the wall by more (dangerous):

| truth: lens to the bin | frames | measured camera: median error | p10 to p90 | ok / early / late | level camera: median error | ok / early / late |
|---|---|---|---|---|---|---|
| 0.70 to 1.00 m | 114 | -0.08 m | -0.17 to -0.05 | 68 / 46 / 0 | -0.42 m | 0 / 114 / 0 |
| 1.00 to 1.25 m | 14 | -0.22 m | -0.31 to -0.04 | 5 / 9 / 0 | -0.52 m | 0 / 14 / 0 |
| 1.25 to 1.50 m | 155 | +0.18 m | +0.04 to +0.20 | 151 / 4 / 0 | -0.45 m | 0 / 156 / 0 |
| 1.50 to 1.75 m | 13 | -0.62 m | -1.14 to -0.30 | 0 / 13 / 0 | -1.04 m | 0 / 13 / 0 |
| 1.75 to 2.00 m | 131 | -1.28 m | -1.28 to -0.60 | 0 / 131 / 0 | -1.41 m | 0 / 131 / 0 |
| 2.00 to 2.25 m | 288 | -1.49 m | -1.49 to -0.45 | 0 / 288 / 0 | -1.77 m | 0 / 289 / 0 |
| 2.25 to 3.00 m | 92 | -1.6 m | -1.9 to -1.2 | 0 / 92 / 0 | -1.9 m | 0 / 92 / 0 |

(`make range-study` prints the full tables, including the median foot in the corridor, which is not pulled in by the tape measure on the floor:
-0.03 m at 0.7 to 1.0 m, **+0.35 m at 1.25 to 1.50 m**, and 1.2 m short beyond 1.75 m.)

What the table says:

* **The level camera reads 0.3 to 0.5 m too near at 1 to 1.5 m, in every frame**: the camera looks up 4.7 degrees and the level model puts a
  floor point at row v below the horizon at `h / tan(atan(v/f))` where the floor is at `h / tan(atan(v/f) - 4.7 degrees)`, so a foot at the
  level model's 1 m is at 1.8 m (the test pins 1.5 to 2.2). The level model is wrong in the safe direction, and by a factor that is not a
  calibration: at the picture's bottom row it says 0.43 m where the floor is 0.565 m. **The measured camera must be used for any distance**.
* **The measured camera is right to about +-0.1 m inside 1 m** (68 of 114 frames within 15 %, 46 `early`: the tape on the floor, below), and
  **0.2 to 0.35 m too far at 1.25 to 1.5 m** (the dangerous direction, on the median foot: the follower's foot at the bin is right at 0.9 to 1.0 m
  and over-reads by a fifth at 1.25 m). The cause that can be named: the pitch of the camera at a stop is not the mount's alone. At the end of
  leg 7 the bin's foot is at image row 405 with the board 0.98 m by its markers, which is exactly 4.9 degrees up (the mount's 4.7); at the end of
  leg 6 the bin's foot is at row 350 with the board 1.27 m, which is 2.2 degrees up (what `docs/2026-12-07-tape-drive.md` found); the body's own
  pitch by the IMU is the same at both stops (-2.2 +- 0.1 degrees), so it is not the body, and the cause is **not established**. One degree is
  0.35 m at 2 m and 0.12 m at 1 m, which is the 1/d^2 budget of `floor_layer.hpp`, and it is why a foot is not believed beyond 1 m.
* **Beyond 1.5 m the nearest foot is not the bin or the wall.** In legs 2, 3 and 5 the first frames show the follower stopping at 1.1 to 1.5 m on
  plain carpet with the wall at 2.7 m (frame 1 of `docs/img/camera-range-frames.png`: the feet are 40 to 60 px below the skirting; the carpet
  brightens toward the wall and the follower's step and drift limits end it), and the tape measure itself is a yellow, black and white strip
  down the middle of the picture that the follower calls an obstacle (it is one: 2 cm high, a different material), 0.55 to 0.9 m from the lens at
  the picture's bottom. Both are stops on open carpet: safe, and a measure of **reach**: **about 1.0 m for a foot you can believe**.

## The exposure: why a carpet that was floor becomes "blocked"

The follower learns the carpet as a set of brightness and hue limits (`in_y` 48 quarter-levels, 12 of 255). The camera's automatic exposure moves
the carpet's brightness by more than that between one stop and the next, and a stop with a bright wall in view makes the carpet look 10 to 40 %
brighter. The model then holds half the bands' nearest row no longer, and the follower puts a foot in the bottom row of each of them: "blocked at
0.55 m" on open carpet (frame 2 of `docs/img/camera-range-frames.png`: the end of leg 3). In the `none` variant that is
`tape-leg3` 118 of 168 frames, `tape-leg5` 105 of 164, `starts-fwd-rev-01` 194 of 1010 (and with the sonar certificate, which needs an echo of
0.8 m or more, the model of `starts-fwd-rev-01` and of `tape-leg7` was never made: 0 frames followed; a rover with no echo had no camera floor
at all).

`floor_follower.hpp` now has an opt-in **exposure compensation** (`FloorParams::expose_pct`, 0 = off, 45 in the `exp` variant): a frame whose
nearest rows the model does not hold is tried at a gain, found from the ratio of the near cells' brightness to the prototype whose hue and
texture they match; it is taken only when it makes the model hold 15 % more of the patch and at least 40 % in all (a wall of another hue has
no common ratio and is not compensated into floor; 3 frames of integer arithmetic over 640 cells, no allocation). Frames with at least 30 % of the
bands blocked at the bottom row, of the frames the follower answered, `none` against `exp`:

| recording | `none` | `exp` |
|---|---|---|
| tape-leg3 | 118 of 168 | 0 |
| tape-leg5 | 105 of 164 | 0 |
| starts-fwd-rev-01 | 194 of 1010 | 33 |
| floor-06-wander50 | 223 of 823 | 50 |
| floor-03 (on the board) | 528 of 808 | 267 |
| floor-02 | 65 of 658 | 65 |
| x-a, x-leg1 (a box in front; under a chair) | 143 of 166, 66 of 127 | 143, 65 (true: see below) |

It does not cure everything: `tape-leg2` goes from 167 answered frames to 85 (the other 82 are "the model does not describe the floor": a
frame the follower will not answer, which is the safe state and the "no answer" the explorer must live with), and floor-03, where the rover
sits on the calibration board, stays mostly unanswered, correctly (the carpet model does not describe the board).

## What the camera sees that the sonar did not, and does not

`x-a` ends 19 cm from a cardboard box and `x-leg1` 26 cm from an armchair's thin wooden frame (frames 4 and 5 of
`docs/img/camera-range-frames.png`, the last frame of each):

* **The box is seen**: in the last frames 17 to 22 of the 40 columns have a foot in the bottom row (the box's flap and its barcoded foot fill the
  bottom right of the picture, the left columns see the floor out to the tower fan's foot). In the last second the camera says "blocked in the
  nearest row" while the sonar says 1.8 m (the head was swept away from the box) and then 17 cm. The last 20 frames of the clip
  `real-x-a-creep` all have the same feet in the bottom row (nearest foot 0.55 m, the bottom row), so **the box is a foot at 0.55 m (the blind strip's
  edge) and the follower gave no earlier range for it**: its pale flap is followed as floor from the side (the run-on kind), and it is a foot
  only when its base is in the bottom rows. This is pinned as the expected miss: a camera-only stop on this leg is the hit rule's.
* **The chair is not seen**: under the chair the picture is dark and the carpet model does not describe anything ("model does not describe the
  floor", 38 to 61 of the 243 frames): no answer, correct, and the thin legs are 2 cm wide at 0.3 m (under the half-size picture's
  resolution at that range). The camera cannot judge the chair; the sonar missed it too (it read 26 cm after 95 to 373 cm: `docs/2026-12-07-sonar-no-echo.md`).
  **Pinned as an expected miss**: a camera-only stop on this leg is ended by the hit rule, the STUCK flag and the IMU's rest witness, not by a range.

## Against the sonar on the other recordings

(`make range-study`, `sonar` table). A frame counts when the sonar had an echo of 20 cm to 2.5 m. **Dangerous** = the sonar says under 0.5 m
and the camera says no foot, or a foot beyond 0.8 m. **Safe** = the sonar says over 1.2 m and the camera says a foot under 0.7 m (blocked on open
carpet; the sonar is a 60 degree cone, so a thing off to the side is not an error, and the tape measure is in the corridor in the taped legs).

| | frames with a sonar echo | dangerous: sonar < 0.5 m, camera does not say so | safe error: sonar > 1.2 m, camera says < 0.7 m |
|---|---|---|---|
| x-leg1 (chair) | 242 | 25 of 39 | 13 of 93 |
| x-a (box) | 298 | 0 of 0 | 94 of 178 |
| floor-02 | 899 | 0 of 0 | 8 of 164 |
| floor-03 (on the board) | 1403 | 21 of 40 | 284 of 830 |
| floor-04-pivots | 747 | 7 of 7 | 22 of 525 |
| floor-05-straight | 704 | 0 of 0 | 0 of 301 |
| floor-06-wander50 | 1407 | 23 of 23 | 33 of 455 |
| the lab recordings together | 5700 | 76 of 109 | 454 of 2546 (18 %; 5 % without floor-03 and x-a) |

* **The dangerous errors are all inside the blind strip.** Every one of the 76 is a frame where the sonar says an object is under 0.5 m: the camera
  cannot see the floor nearer than 0.55 m from the lens, so it cannot say anything about an object that is there already. What protects the rover
  is that the object was a foot at 0.6 to 1.0 m a second earlier, which the camera does see: on the taped approaches the bin's foot is called at
  0.9 to 1.0 m (the first table). A thing that is NOT seen from 0.6 to 1.0 m (a thin leg, a cable, a pale object, the box above) is not seen
  at all, and that is the 1.5 % "runs on" of the floor follower's evidence, now with a name. The 76 are not "frames the camera should have
  caught": they are the share of the sonar's near frames in which the camera, alone, would not have stopped the rover.
* **The safe errors** are mostly (a) the board's edge and the tape on the floor, (b) a dark patch or the exposure above, (c) the head turned (the
  corridor is the head's direction, the sonar is the same): 4 to 7 % of the frames of floor-02, -04, -06, 0 % of floor-05, 14 % of x-leg1, 18 % over everything.
* **Camera against sonar where both answer** (the nearest foot over the sonar's reading): 0.98 at a sonar range of 0.4 to 0.6 m (96 % within
  25 %), 0.77 at 0.6 to 0.8 m (89 %), 0.66 at 0.8 to 1.0 m (9 %), and not agreeing beyond 1.0 m (21 % at 1.5 to 2 m; the sonar sees the far
  wall, the camera a false foot at 1.0 m): the two agree to 0.8 m and not after.

## The tracked points that do not move as floor

With the gyro taking the head's rocking out (PR #120) a tracked point in the floor band that does not move as the floor does is standing
above it. `tools/range_study.py points` (the front end's floor fit: the share of the pairs that are not RANSAC inliers, on frames the rover was
moving):

| | moving frames | share not floor: median / p90 | frames with a share of 0.3 or more |
|---|---|---|---|
| open carpet (floor-02, -04, -05, -06, starts) | 7 800 | 0.00 to 0.03 / 0.11 to 0.22 | 3 to 7 % |
| x-leg1 (under the chair) | 301 | 0.10 / 0.56 | 23 % |
| x-a (the box) | 393 | 0.06 / 0.39 | 14 % |
| taped legs, 1.0 to 1.25 m from the bin | 14 | 0.40 | **71 %** |
| taped legs, 0.7 to 1.0 m from the bin | 36 | 0.00 | 8 % |
| taped legs, 1.25 m and farther | 738 | 0.00 | 5 to 15 % |

It is a **weak, frame-level cue**: it says that something stands in the floor band (0.6 to 1.2 m) while the rover moves, not where; it is
silent when the rover is still, and its false alarm on open carpet is 3 to 7 % of moving frames. As a stop it would stop open-carpet legs once
in 15 to 30 frames. It is not used as one. It is recorded as the evidence for a backstop (a share of 0.3 or more for 5 frames in a row while
the camera says clear ahead is worth a slow-down: Part 2) and not as a range.

The other cues (the far field's parallax, the growth of the thing ahead, time to contact) were not built: they need a thing to grow, and
the taped legs show a bin and a wall the follower already calls; the rover's own speed (0.1 to 0.2 m/s) makes the far field's parallax under
a pixel a frame at 1 m. Not measured is not "does not work".

## The reach and the blind strip

Pan centred (|pan| under 5 degrees), measured camera (`make range-study`, `reach` table):

| | |
|---|---|
| nearest floor the picture shows (the bottom row), from the lens | **0.54 to 0.60 m** across the picture and the recordings (0.43 m for the level model, which is why it must not be used) |
| the same from the body's front | about 0.53 m: the lens is 0.13 m ahead of the axle, the body reaches about 0.10 m |
| feet the follower calls: median distance per recording | 0.58 to 1.5 m; its p90 0.9 to 1.9 m |
| clear columns, followed to | 1.9 to 2.5 m (the follower's own limit: 2.4 m) |
| a foot to be believed | to 1.0 m |

**The blind strip is 0.55 m long.** It is covered by what the camera saw from farther back (the camera layer's free cells from 1.0 m, which
stay in the map: Part 2's rule is that the rover drives only into floor seen clear from at least 0.55 m behind), by the three backstops, and by
speed: at 0.10 m/s the rover covers the strip in 5.5 s, so a thing that appears in it (a person, a pet) is the hit rule's and the IMU's at a
speed at which contact is gentle.

## Latency and cost

* **Latency from the frame to an answer**: the frame's exposure to the core is 35 ms (`core_frame_latency_mean_ms` 34.6, max 42.8), the decode,
  cell features and the follower are 0.37 ms on this machine (decode 0.31, cells 0.04, follow 0.02: `slam-replay --time`, floor-05, one thread)
  and 2.6 to 4.8 ms on the Pi (the repo's ratios, 7.1 times for a replay and 12 to 13 times live: `docs/2026-12-06-floor-follower.md`), the
  frame interval is 67 ms (15 fps; the recordings run at 9.8 to 15 a second) and the explorer's Intent period is 50 ms. So **a foot that
  comes into view is an answer 40 to 50 ms after its exposure and a stop command at most 120 ms later**. The mapper path waits for the
  pose and for a State 100 ms after the frame (`drain_floor`); the range does not need the pose and does not wait.
* **Cost**: at 15 frames a second instead of the layer's 4: 4 to 7 % of one Pi core (2.6 to 4.8 ms times 15), all on `rs-map`. The exposure
  compensation adds a pass over the 640 cells of the near patch on a frame the model does not hold: 3.5 us a frame on average here
  (`--time`, floor-06: follow and marks 28.3 us without, 31.8 us with). The whole camera floor is 0.35 ms a frame on this machine.

## What this says about driving on the camera alone

* **Speed**: the rover goes on for about 0.4 s of travel after the reading that should stop it (`stop_lead_s`, measured on `x-leg1`), so at
  0.10 m/s it stops 4 cm after a stop reading and at 0.2 m/s, which is where the rover really drove (0.2 to 0.3, not the 0.15 asked), 8 cm. The
  stop distance is not what limits the speed; what does is **the share of what is in the way that the camera sees at 0.6 to 1.0 m**: a thin
  leg, a cable, a pale box is not, and the contact then happens at the cruise speed. The hit rule needs the rover over 0.07 m/s to know it was
  moving (`hit_fast_mps`), so the cap is 0.10: above the hit rule's threshold and as gentle as a contact can be.
* **Stop distance**: the nearest foot in the corridor nearer than **0.62 m + 0.4 s of travel** from the lens stops the leg. 0.62 is the blind
  strip (0.55) plus 0.07 m: a foot first seen at 0.62 is a foot that was in the picture, not already under it. With the foot's +-0.1 m inside
  1 m, the rover stops 0.5 to 0.6 m from the thing: it can never come closer than about 0.5 m to a wall or a leg it has seen, so a narrow gap
  (a door) is out of reach for a camera-only run and the planner must keep its 0.2 m clearance beyond that.
* **Slow-down**: a foot nearer than 0.90 m + the run-on: the creep (0.06 m/s).
* **What it cannot see**: a thin leg (2 cm), a cable, glass, a pale object on pale carpet (the binder), a dark underside (the chair), anything
  in the blind strip, anything when the carpet is lit so that the model does not describe it (no answer), and a foot beyond 1.3 m (the camera's
  distance is wrong by the pitch's uncertainty).
* **Which cue**: the **floor boundary of the measured camera, to 1.0 m, with the exposure compensation**, for the range, the stop and the slow-down; the
  not-floor points as a quiet second witness; the filter's STUCK, the hit rule, the IMU's rest witness as the real stop for everything the
  camera does not see. The level camera must not be used for any distance.

If this is judged too risky for the real rover the conservative version is the same with everything cut down: creep only (0.06 m/s), legs of at
most 0.5 m, every leg into floor already seen clear, a stop at 0.8 m. What would lift the limit: a second sensor looking at the strip in front
of the rover (a time-of-flight sensor 0.1 to 0.5 m down) or a camera that sees the floor from 0.2 m (a lower pitch, or a mirror), and a
calibration of the camera's pitch per stop (the IMU does not give it: 2.5 degrees unexplained).

## The mode: `slam_range_sensor = none` (Part 2)

`slam_range_sensor = auto | sonar | none` (`pi/rover.conf`; `roverslam --range-sensor`). **The default (`auto`, a missing key) follows the
profile**: `none` on the real rover (`slam_odom_profile = rover`: its Ping))) burned on 2026-12-07, the owner's decision is the camera alone,
with a VL53L8CX time-of-flight sensor only if the camera proves not enough; `make deploy` never overwrites `/etc/rover.conf`, so the default,
not a file edit, is what makes the first run right), `sonar` on the twin profile and under simulated sensors (every twin test is unchanged).
An explicit key or `--range-sensor` always wins. The start-up line says which applies and why (`roverslam: range sensor: camera (the default on
the real rover: ...)`); `make deployed` shows the shipped commented line `# slam_range_sensor = none`. `pi/rover_conf.hpp`
`range_sensor_is_none()`, tested in `test_range_sensor` for the four cases (real/twin x key present/absent) and the precedence. With `sonar`
nothing changes: every test that existed passes untouched. With `none` roverslam needs the map and a JPEG decoder (it refuses to start without them) and sets:

| what | value | why |
|---|---|---|
| camera layer | on, 7.5 followed frames a second (`period_s` 0.1 against 15 fps), `sonar_certifies` off, declared start from the first 3 frames, exposure compensation 45 % | the sections above: no certificate exists without a sonar, and the plain carpet's exposure decides whether the model holds |
| camera geometry | the measured mount (`slam_cam_mount = pan`), forced, one line says so (not under the twin's simulated sensors: its camera is level) | the level model reads the floor 0.3 to 0.5 m too near |
| explorer's range | `camera_stop.hpp`: the nearest foot in the body's corridor (0.16 m each side of the heading, from the lens) | the table in "What this says about driving on the camera alone" |
| stop | trusted foot (answered, a foot, not farther than 1.0 m) nearer than 0.62 m plus 0.5 s of travel **at the speed it really drives** (below), on two different frames, head centred | the blind strip is 0.55 m; the foot is good to +-0.1 m inside 1 m |
| slow-down | 0.90 m plus the same run-on: creep | the same |
| speed | 0.10 m/s is asked; the stop is for the larger of the filter's speed and 0.20 m/s | the breakaway controller drives at the larger of the speed asked and its learned floor: 0.2 to 0.3 m/s on the carpet |
| "the camera cannot vouch" | no answered frame for 0.8 s: creep; over 0.30 m of travel since the last answer: the leg ends | replaces the no-echo creep: the rover never drives more than the blind strip's worth on what it has not seen |
| mapper | free floor beyond 0.75 m from the lens is held at -6 (not yet free for the planner, which needs -8) until a nearer view confirms it (`far_confirm_m`); at the start the blind strip is declared free where the nearest row beyond it is floor (`declare_strip`, only while the rover has not moved 0.15 m) | the twin's dark-skirting failure: a boundary that runs on paints free floor through a wall with nothing to contradict it; and the planner will not start from a position whose strip is unknown |
| station sweep | 45 degrees each side at 25 degrees a second (the sonar's: 70 at 55); `look_r_m` 0.4 | the layer drops frames while the head pans faster than 30 degrees a second: the old sweep gave it 475 followed frames of 3136, the new one 2683; the camera confirms floor to 0.75 m only, so a frontier farther than 0.4 m from a station is not settled by its sweep |
| livelock guard | the third "looking at the frontier from here" in a row gives that frontier up | the camera cannot always settle a frontier; the first twin run looked at one 30 times in a row |
| end reason | with no frame ever answered the run waits 10 s and ends "no camera evidence: nothing seen (no frame answered)"; it is never "explored" | on main, a run with no range sensor ended 8 s in as "explored: no frontier left", the map empty |
| status and trace | `run.txt` has `range_sensor` (camera or sonar) and the camera counters; a stop's note says "explore: camera range N cm: stopped"; the shutdown line ends `range sensor camera` (appended at the end: `sim/explore_run.py` parses the line before it) | |

The mapper keeps the sonar grid and the camera grid apart as before; with no sonar the sonar grid stays empty and the fused map is the camera's.

### At the speed it really drives (third part)

The 0.10 m/s cap is a request. The real rover's sustained speed is 0.2 to 0.3 m/s (`docs/2026-12-07-sonar-no-echo.md`; the tape legs). So the
stop and slow-down distances use `effective_speed = min(0.8, max(filter speed, 0.20))` and a run-on of 0.5 s of it (0.04 s exposure to answer,
0.13 s for the second of two frames, 0.05 s Intent period, 0.28 s wheel coast: the x-leg1 stop came 6 cm after its reading at 0.2 m/s).
A frame vouches for the way ahead (resets the 0.30 m "blind travel" count) if it shows a trusted foot, or the floor is followed clear for at
least `need = stop + 0.10 (the foot's error) + v * 0.133 s` (capped by the 1.0 m trust limit). Where `need` would pass 1.0 m, nothing vouches and
the existing 0.30 m rule makes the drive short legs (pulses) that re-look from where they stand, rather than trusting a foot beyond 1 m.

| speed | stop distance | needs the way clear to | margin to the 1.0 m trust limit |
|---|---|---|---|
| 0.10 (asked; real floor 0.20) | 0.72 m (at 0.20) | 0.85 m | 0.15 m |
| 0.20 | 0.72 m | 0.85 m | 0.15 m |
| 0.25 | 0.745 m | 0.90 m | 0.10 m |
| 0.30 | 0.77 m | 0.96 m | 0.04 m |
| 0.40 | 0.82 m | 1.03 m | -0.03 m: cannot vouch, pulses |
| 0.60 | 0.92 m | 1.12 m | pulses of at most 0.30 m |

Tests: `test_explorer_camera` (a plant that will not go slower than 0.25, 0.30, 0.60 m/s: stops with no contact, the wall never nearer than
0.69, 0.70, 0.78 m to the lens; open floor at 0.60 m/s ends in 0.33 m legs, at 0.25 m/s drives a long leg), and `test_camera_range` on the real
clips at the speed it really drives (tape-leg7 now stops at 0.69 m; open carpet vouched on every frame to 0.40 m/s, on 4 of 69 at 0.50).

### Why `doorway_east` ended "the pose is lost" (third part)

The camera run on the twin profile had no gyro. Runs, seed 1..3, doorway_east, 200 to 300 s, `--range-model none`: no gyro, lost at 72, 85 and 85 s
(coverage 17, 24, 25 %). With the gyro (`--sensors gyro`, the real profile as the rehearsal runs it), seed 1: 300 s, coverage 49 %, 15 legs, 26
stations, no loss. With the sonar and no gyro: seed 1 explored in 139 s, seed 2 200 s clean, seed 3 **also lost the pose at 192 s** (3 VISION_LOST
events, then LOST). The camera mode with the old sweep (70 degrees at 55 per second) lost it at 50 s. So the cause is not the missing range term,
the slow sweep or the pivots of the explorer: it is the filter's heading with no gyro, which the sonar runs also lose, and which the camera mode
meets sooner (it drives shorter legs and stands longer at stations, 3 to 4 `VISION_LOST` stops before the loss: the front end loses its tracks on
the doorway's plain walls while the heading has nothing but the wheels). Evidence for the filter's owner (`fix/42-filter-heading`): runs
`build/rc/dw_cam_nogyro`, `dw_cam_s2`, `dw_cam_s3` against `dw_sonar_s3` and `dw_cam_gyro` (seed, `--sim-limit`, no `--sensors gyro`). I did not
touch `odometry.hpp`. Not found in the explorer or the sweep, so nothing changed there.

### The twin without the sonar

`rover_twin.py --range-model none` (the lab-rehearsal option; the firmware sees 999 for ever), the real filter profile (`--rehearse-real-profile`),
420 s of simulated time, seed 1, `lab_norange` against `lab_rehearsal` (sonar with its faults), and `doorway_east` (the twin's profile) both ways.
`false free` is the twin scorer's (`sim/explore_run.py`, free cells that are not floor in the world's truth, in the filter's frame, so the pose
drift of the rehearsal is in it for both).

| run | sim time | coverage | contacts | legs (done) | stations | false free |
|---|---|---|---|---|---|---|
| lab_rehearsal, sonar | 292 s (explored) | 98.2 % | 0 | 27 | 28 | 2907 of 7560 (38 %) |
| lab_norange, camera, first build | 421 s | 26.7 % | 0 | 10 | 56 | |
| lab_norange, camera, sweep 45 degrees at 25 per second | 421 s | 33.6 % | 0 | 10 | 43 | |
| lab_norange, camera, with the frontier give-up (shipped) | 420 s | 42.1 % | 0 | 23 (12) | 39 | 384 of 2267 (17 %) |
| doorway_east, sonar | 139 s (explored) | 75.5 % | 0 | 9 | 12 | 102 of 3383 (3 %) |
| doorway_east, camera | 106 s (ended: the pose is lost) | 25.0 % | 0 | 4 | 8 | 0 of 1034 |

The first runs of the mode ended after 8 s with nothing driven because the planner cannot plan from a position whose blind strip is unknown (the
strip is now declared at the start), then drove into a corridor and stopped as "explored" with 20 % of the room, because the sonar-sized station
sweep settled every frontier the camera had not been able to confirm (`look_r_m`), then lost most of its frames to the head's pan.

What the twin says: **the camera mode drives, makes no contact, and maps no more false free floor than the sonar does, but it explores at about a
third of the sonar's rate: 42 % of the lab in 420 s against 98 % in 292 s**. It is a mode for short, supervised legs, as Part 1 said, not a
replacement. The runs end on the time limit, not on "explored".

## What is not established

* **The pitch at a stop** (4.9 degrees at the end of leg 7, 2.2 at the end of leg 6, the mount's 4.7): it makes the foot 0.2 to 0.35 m late at
  1.25 to 1.5 m. Not the body's pitch. A taped session at 3 or 4 distances with the board and the IMU would settle it (below).
* **The bin's face on the tape** (3 in), and the odometry's progress between the two readings of a leg (the estimate is 0.65 to 0.9 of the tape).
  Only the standing frames are good truth; the moving ones carry the odometry's error.
* **Any other carpet, other light, another day**: every number is one carpet, one room, one evening.
* **The model's declared start**: `none` and `exp` assume the rover is put down facing open floor; nothing checks it (a wall within 0.6 m
  is learned as floor and then every wall is "floor").
* **What the missing range does to the filter and the matcher.** The filter's sonar term needs a reading of 0.2 to 3.5 m: the firmware's 999 is
  outside it, so the term is simply off; its STUCK test reads an unchanging range as "sonar still", which is no evidence either way, so STUCK
  rests on the gyro and the floor fit. The matcher's sonar veto (`sweep_check.hpp`) gets no points and says "inconclusive": no veto, no support, so
  a loop-closure match stands on the picture alone. Neither breaks; the veto's protection against a wrong match is gone. On the twin's `doorway_east`
  (the twin's profile, no gyro) the camera run ended at 106 s "the pose is lost" where the sonar run did not; whether the lost sonar term is the
  cause (that profile leans on the range rate) or the slower sweep was not separated, and the rehearsal profile (the real one, with the gyro) did not lose it.
* **The speed cap is a request.** The breakaway controller drives at the larger of the speed asked and the floor it has learned: on the twin's
  plant 0.10 m/s asked gave 0.11 m/s. On the real carpet the floors were 0.2 to 0.3 m/s at the ladder's level, which would void the 0.4 s
  run-on; the first creep on the real rover must measure the speed it really drives.
* **Exploration speed**: 42 % of the lab in 420 s on the twin against 98 % in 292 s with the sonar; the pan sweep, the 0.4 m look radius and the
  3-look give-up were tuned on one seed of one room.
* **Cost on the Pi**: a ratio from the repo's replay benchmarks, not a measurement; the libjpeg-turbo decode on the Pi was never timed.
* **Whether the exposure compensation is right on another carpet**: it was tuned on this one; it leaves 82 frames of `tape-leg2` unanswered
  that the plain follower answered.

## What to do first on the real rover

1. **Standing checks at taped distances, no driving**: the rover on the carpet facing the bin and wall, the head centred, the camera at 0.7, 1.0,
   1.3, 1.6 and 2.0 m from the bin's face (tape, read at the lens, to the nearest centimetre this time), 3 s recorded at each, the IMU on; then the
   same with a cardboard box, a chair leg, a cable and the binder in place of the bin, at 0.6 and 1.0 m. `make range-study` on those recordings
   gives the table above on truth with no odometry in it, and the pitch at each stop.
2. **A creep**: one Explore of the open carpet at the cap, a person at the switch, the camera mode (`slam_range_sensor = none`, Part 2), starting
   in the middle of the open floor facing the long way, with the run's time limit at 120 s and an off-limits rectangle round the furniture.
3. Only then legs toward a wall, and never from closer than 1.5 m the first time.
