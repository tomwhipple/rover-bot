# Measurements for the SLAM design

2026-12-04 · record of a session with the rover on the floor and on the bench (wheels up, bench
supply). Nothing here was tuned afterwards. The frames, sweep data and scripts are on the lab
server in `~/rover-data/calibration/2026-12-04/`; the recorded session is
`~/lab-sessions/robo/20261204-191742Z-rover`.

## The Pi

Raspberry Pi 4 Model B rev 1.5, 8 GB, Debian 13 (trixie), kernel 6.18. Four Cortex-A72 cores at
1.8 GHz; CPU features `fp asimd crc32` (NEON, nothing newer). With `roverd` and `rovercam` running
and nothing else, `rovercam` and its `rpicam-vid` take about 9 % of one core each. 221 GB free on
the card. I2C is off. Video devices present: the ISP with two capture outputs, a hardware JPEG
encoder (`bcm2835-codec-encode_image`), H.264 encode and decode. No Mesa Vulkan, GLES or OpenCL
packages are installed.

## Camera motion on the carpet

One straight approach from the morning's driving (PWM about 90, 11 s), recorded at 5 frames a
second, analysed with the nominal focal length (643 px) and height (0.28 m), nothing calibrated.

- Floor band: 300 corners found in every frame, 200 or more tracked in most; fewer than 50 in
  frames where the rover was steering hard.
- Turn per frame from the floor points and from the points above the horizon agreed to within 1 to
  2 degrees on most frames.
- Forward travel summed from the floor points: 2.11 m. The sonar's range fell 1.73 m over the same
  time, on a target that changed as the rover steered. Per frame the travel scattered between
  -5 and +12 cm around an expected 4 cm. Five frames a second and nominal numbers are not enough
  for the distance; the full 15 are needed.

## Motors running, rover still (wheels up)

`make drive-check ARGS=--wheels-up` at level 0.3 (all steps passed) and at 0.6 for 4 s a move.

- Image: the frame-to-frame shift of 200 tracked corners was at most 0.17 px with the motors at
  PWM 90 (0.02 to 0.05 px rms) against 0.01 px with them off; sharpness unchanged. The stream
  held 15.00 frames a second with no frame late.
- Sonar: no zero or no-echo readings. With the motors off and nothing moving the reading still
  alternated between 181 to 183 cm and 245 to 247 cm: two objects in the cone.
- Serial: 5 bad lines from the firmware and 2 seen by it in about 16 s of running at PWM 90
  (rover-bot#30).
- Supply: 11.2 V at rest, 10.7 to 10.9 V with the motors on; at level 0.6 the firmware refused
  once for low pack, which failed the forward step. On the bench supply, not on a pack.

## Head sweep at a known target

The printed board (ChArUco 5 x 7, 36 mm squares) on the face of a 30 cm wide bin, 0.87 m in front
of the camera; the head stepped from -60 to +60 degrees in 2 degree steps, half a second of range
readings and one frame at each. No wheel motion.

**Camera.** 23 frames showed the whole board (pan -20 to +26). With the focal lengths equal, the
centre fixed and one distortion term: focal length 632 px, k1 -0.011, reprojection error 0.16 px.
Freeing or fixing terms moves the focal length between 625 and 646 px (53.3 to 54.8 degrees
across): views that differ only by the pan do not separate focal length from distortion. The
nominal 53.5 degrees is inside that. Provisional, until a set of views with the board tilted and at
several distances.

**Pan.** The board's bearing in the image followed the reported pan to within 0.7 degrees over
-20 to +24, with a scale within 4 % of one.

**Sonar.** The camera put the board 0.871 m from its centre; the sonar read 87 to 88 cm.

| Pan | Reading |
|---|---|
| -60 to -50 | 145 cm (144 to 146) |
| -48 | 89 and 145 (the edge) |
| -46 to +36 | 87 to 91 cm, the bin |
| +38 to +60 | 208 to 209 cm |

The bin held the reading across 82 degrees of pan. It is about 20 degrees wide seen from the head,
so the beam reaches about 30 degrees to each side of its axis for this target at this range. The
window is centred near -5 degrees while the board sat about 3 degrees left of the image centre at
pan 0: the sonar's axis and the camera's are not the same line. Each edge is one step wide.

## Capture times

In the morning's session the first frames' capture times were 22 hours behind their arrival times
(26 minutes behind after a later restart of the stream) and correct, about 45 ms before arrival,
once the Pi's clock had synchronised. Frames stamped before the sync carry the unsynchronised
clock.
