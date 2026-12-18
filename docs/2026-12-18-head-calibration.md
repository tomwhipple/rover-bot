# The head's calibration in one command: the fit, and what it says of the old mast (2026-12-18, rover-bot#39, #226)

`make head-calibration` (`tools/head_calibration.py`) joins up what was four tools and copied numbers: `board_truth.py`'s board and recording reader, the model of
`pi/slam/pan_mount.hpp`, the mount files. The operator's steps are in [head-calibration.md](head-calibration.md). It has not run on a recording of the new
head: there is none yet. This is the evidence from the old mast's recordings and from drawn ones.

## The fit

A stop is a pause of the head (State's pan unchanged for 0.25 s, no wheel driven for 0.5 s) that sees 8 or more of the board's 24 corners. All stops go into one
least-squares fit in pixels: the mount (axis pitch and roll, camera pitch and roll, gain, height), the board's pose for each stand of the rover, and for each
stop a small error of the head in pan and tilt, whose sizes are estimated from the data (the pan's is taken as 0.3 degrees or more). Those are in the sds; so are 10 px of focal
length, 3 mm of the lens's place ahead of the axis, and half the change when that place is left free.

**What ties the board to the floor.** A pan sweep gives the camera against the pan axis and the gain whatever the board does. The axis's tilt and the lens's height need the
floor: a ruler at the board's lowest squares and at the lens (the board's lean is then fitted; 1 mm of ruler is 0.1 degree of pitch at 0.6 m), or a tag on the floor.

**The gain and the lens's place ahead of the axis** do almost the same to the picture at one distance. Drawn sweeps with the truth at 27 mm gave 28 and 27 mm when that place
was left free, and 8 and 11 mm when the 0.3 px of lens distortion was left out of the drawing. So the place is given, not fitted; only when the free place is more than
45 mm off does the gain keep its setting.

## The old mast

`make head-calibration REC=floor-02 FLOOR_TAG=3`, the same for `floor-03`, and `DIR=~/rover-data/calibration/2026-12-04` (the stand sweep, stills). Degrees, with the sd; pitch
is positive down. The recordings name no mount, so the lens is held 50 mm ahead (`pi/mounts/mast-2026-12-06.conf`, a guess).

| | published | floor-02 | floor-03 | stand 12-04 |
|---|---|---|---|---|
| stops / different pans / range | | 18 / 5 / -47..0 | 15 / 5 / -47..0 | 25 / 13 / -22..+26 |
| corners, rms | | 0.38 px | 0.45 px | 0.26 px |
| pitch at pan 0 | -4.7 (runs -4.0 to -5.1) | -5.18 ± 0.28 | -5.30 ± 0.29 | no floor |
| roll at pan 0 | +2.2 | +2.25 ± 0.12 | +2.14 ± 0.11 | no floor |
| axis pitch / roll | -2.04 / -0.15 (± 0.19) | -2.44 ± 0.43 / +0.70 ± 0.28 | -2.97 ± 0.45 / +0.77 ± 0.24 | no floor |
| camera on the head, pitch / roll | -2.9 / +2.0 (pairs), -2.66 / +2.34 (lines) | -2.74 ± 0.32 / +1.55 ± 0.27 | -2.33 ± 0.41 / +1.36 ± 0.22 | -2.65 ± 0.05 / +1.85 ± 0.02 |
| lens over the mat | 150 ± 5 mm (147 by the tag) | 145.1 ± 2.8 | 144.4 ± 2.6 | no floor |
| gain, lens held 50 mm ahead | 1.016 | 0.941, kept | 0.933, kept | 0.952, kept |
| gain, lens free | | 1.014 (at -11 mm) | 1.006 (at -4 mm) | 1.061 (at -46 mm) |

- **Pitch, roll and height agree with the published ones**: the pitch is 0.5 to 0.6 degrees further up, 2 sds. The published pitch is from the room's vertical lines, this one from the
  tag, which that record found 0.5 to 0.6 degrees apart.
- **How the roll splits between axis and camera differs** from the published fit by 0.8 to 0.9 degrees on the floor recordings (2.5 sds); their sum at pan 0 does not. The stand sweep, the best of
  the three for the camera on the head, has +1.85.
- **The published gain of 1.016 and a lens 50 mm ahead of the axis do not go together.** What a board 0.7 to 0.9 m away shows is their sum, about 1.00. With the lens 50 mm ahead the gain would be 0.93 to 0.95; 1.016
  needs it at or behind the axis. It is the old mast's 50 mm, a guess, that does not fit: features far away, where the
  lens's place hardly counts, gave a gain of 1.011, 1.001 and 1.003 (± 0.013) on `floor-02`, `floor-03` and `floor-06`. So expect about 1.00 on the new head
  if its drawing's 27 mm is right and the servo is the same. That is an expectation, not a measurement.
- Refused, rightly: `floor-04-pivots` and `floor-06-wander50` (one stop each), `floor-05-straight` (the board never seen), the stand sweep (no floor).

**The ruler's route on the same data.** The tag fit puts the lowest squares' edge 75.6 mm (left) and 69.4 mm (right) over the mat in `floor-02`. With those as `BOTTOM`, `HEIGHT=147.1`, `LENS_AHEAD=0` and no
tag, `floor-03` gives pitch -5.28 ± 0.20 and roll +2.17 ± 0.16 at pan 0, against -5.33 and +2.21 by its own tag. The numbers came from a tag, so this
checks the route, not a ruler.

## The new head, drawn

`tools/test_head_calibration.py` (in `pi-test`, 45 s): the printed page drawn through a known mount with the lens 119 mm up, in roverslam's recording format.

| the board's distance (lowest squares 15 / 75 mm up) | corners at pan 0 | pans with 8 corners or more |
|---|---|---|
| 0.40 m | 24 / 16 | -20..+20 |
| 0.50 m | 24 / 20 | -20..+25 / -20..+20 |
| 0.60 m | 24 / 24 | -20..+25 |
| 0.80 m | 24 / 24 | -20..+25 |

- A sweep at 0.6 m (truth: axis +0.80 / -0.50, camera -0.90 / +1.10 degrees, gain 1.010) came back as +0.80 ± 0.19 / -0.49 ± 0.32, -0.93 ± 0.05 / +1.09 ± 0.03 and 1.010 ± 0.016.
  Pitch at pan 0: ± 0.19, roll ± 0.32, from the ruler's errors.
- Over 6 draws for the ruler and 6 for the tag (servo 0.3 degrees, tilt 0.05, corners 0.2 px, focal 10 px, the ruler's errors), the error over the sd was 0.3 to 1.4 rms for every number.
- The tag flat on the floor at 0.45 m is found, its corners within 1 px. Lighting, blur and a page that is not flat are not drawn.
- Refused, each with its reason: no floor, too few stops, a narrow sweep, 1.3 m, 55 degrees, wheels driven, a board slid 2 cm and tipped 4 degrees half-way, a camera loose by 1.2 degrees.
  A board slid 1 cm sideways is not noticed, and costs under 0.1 degree.

## The sweep on the rover

Nothing in the system sweeps the head in steps with the wheels still: the explorer sweeps at 55 degrees a second between drives, and `make hw-check` pans only with the drive motors unpowered.
The stand sweep of 2026-12-04 was a script of its own (`pansweep.py`, beside its data), the kind the owner has since ruled out; the 2026-12-06 stops are the looks between drives. So the operator
steps the head from the console (Q and E, 5 degrees a press) while `make slam-record` records. A sweep asked for by a command on the bus would need a new `MapCommand` in robo-control.
