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

## Tracking cost on the Pi

Debian's OpenCV 4.10.0 (NEON baseline, TBB, built `-O2`), libjpeg-turbo 2.1.5, g++ 14.2; two
648 x 486 frames from the head sweep; median of 200 runs, in ms. `roverd` and `rovercam` were
running. The core went from 53 to 63 C over the 100 s of the run and was not throttled.

| Step | 1 thread | 4 threads |
|---|---|---|
| JPEG to grey, full size | 1.3 | 1.3 |
| JPEG to grey, half size (in the decoder) | 1.2 | 1.2 |
| Pyramid, 3 levels, half / full size | 0.6 / 2.6 | 0.4 / 1.9 |
| Corners (Shi-Tomasi), 150 at half / 300 at full | 4.5 / 24.8 | 4.4 / 25.6 |
| Corners (FAST), half size | 0.8 | 0.8 |
| Lucas-Kanade, 150 points at half size, forward | 7.6 | 2.1 |
| Lucas-Kanade, 150 points, forward and back | 15.2 | 4.3 |
| Lucas-Kanade, 300 points at full size, forward | 16.6 | 4.6 |
| Motion fit (RANSAC, 150 pairs) | 0.1 | 0.1 |
| ORB, 500 features, half / full size | 10.7 / 26.9 | 10.6 / 25.7 |
| Matching 500 against 500 descriptors | 9.7 | 2.6 |
| A 64 x 64 tile of 8-bit cells, saturating add | 0.0014 | 0.0014 |
| **One tracked frame at half size**: decode, pyramid, 150 points forward and back, fit, new corners | **21.9** | **11.2** |

Building the benchmark itself with `-mcpu=cortex-a72` changed no figure by more than 3 %: the time
is inside the libraries.

### With OpenCV 5.1.0 built from source

The same benchmark (`pi/bench`, run on the Pi by `make pi-bench`; at the time built there) and frames against the build of
`pi/build-opencv.sh`: 5.1.0, static, six modules, NEON baseline with no dispatch,
`-march=armv8-a+crc -mtune=cortex-a72`, OpenCV's own pthreads pool, no acceleration layer
(KleidiCV and Carotene are off). The build took 35 minutes on the Pi at three jobs. Median of
200 runs, in ms; `roverd` and `rovercam` were running; the core ended at 69 C, not throttled.

| Step | 1 thread | 2 threads | 4 threads |
|---|---|---|---|
| JPEG to grey, full size | 1.3 | 1.3 | 1.3 |
| JPEG to grey, half size (in the decoder) | 1.2 | 1.2 | 1.2 |
| Pyramid, 3 levels, half / full size | 0.5 / 2.5 | 0.4 / 2.0 | 0.3 / 1.8 |
| Corners (Shi-Tomasi), 150 at half / 300 at full | 3.9 / 22.6 | 3.9 / 23.0 | 3.9 / 23.0 |
| Corners (FAST), half size | 0.8 | 0.8 | 0.8 |
| Lucas-Kanade, 150 points at half size, forward | 7.4 | 3.8 | 2.0 |
| Lucas-Kanade, 150 points, forward and back | 14.9 | 7.7 | 4.0 |
| Lucas-Kanade, 300 points at full size, forward | 16.3 | 8.3 | 4.3 |
| Motion fit (RANSAC, 150 pairs) | 0.2 | 0.2 | 0.2 |
| ORB, 500 features, half / full size | 9.1 / 24.6 | 9.1 / 23.5 | 9.2 / 23.8 |
| Matching 500 against 500 descriptors | 6.6 | 3.3 | 1.7 |
| **One tracked frame at half size** | **21.3** | **14.0** | **10.5** |

- Against 4.10.0: the tracked frame is 3 % faster on one thread and 6 % on four; matching is
  a third faster, ORB and the corner finder about 13 %; Lucas-Kanade, most of the frame, is
  unchanged. The same 147 of 150 points track, and the same 141 survive the forward-and-back check.
- Two threads take a third off the frame (14.0 ms of the 67 ms between frames); four take half.
  The 90th percentile at four threads is 12.1 ms against 10.5 ms median: the pool competes with
  `roverd` and `rovercam`. `roverslam` starts with two.
- Peak memory of the benchmark: 27 MB.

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
