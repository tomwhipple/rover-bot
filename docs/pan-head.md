# Pan head: the camera and the time-of-flight sensor on the pan servo

One printed part sits on the pan servo's horn and carries the Pi camera and the VL53L8CX
time-of-flight carrier (#143) side by side, both looking forward. Parallax's aluminium bracket and
the Ping))) come off.

![The head on the servo, boards fitted](img/pan-head.png)

| | |
|---|---|
| ![From behind](img/pan-head-rear.png) | ![The printed head](img/pan-head-part.png) |

Orange is the printed head; the boards and screws are drawn to the dimensions below. The horn and
the servo are stand-ins (a four-arm horn, the guide's overall case size): nothing in the head
depends on their outline. `make pan-head` builds it into `build/cad/` (`pan_head.stl`,
`pan_head.step`, and `pan_head_assembly.step` with the boards, the horn and the servo, for a look in
FreeCAD) and re-renders the three pictures.

## The part

`cad/pan_head.py` builds it: 42.4 x 50.0 x 31.5 mm, 7.7 cm3. It is modelled as it is mounted and as
it prints, base down: every wall is upright; the only spans are the top of the 4-pin window (3.2 mm)
and the small cross holes.
`make slice-pan-head` slices it with the robot repo's OrcaSlicer driver and
`cad/print_settings.json` (PETG, AD5M Pro, 0.2 mm layers) into `build/gcode/pan_head.{3mf,gcode}`:
about 27 minutes and 8.7 g, no supports.

- **Base**, 3 mm, flat underneath, lies on the horn's top face. A 9 mm hole over the pan axis leaves
  the horn's centre screw reachable, so the head and the horn come off the servo as one piece.
- **Four radial slots** in the base, 2.3 mm wide, from 6 to 14 mm out from the axis, on the
  diagonals (45 degrees from forward): the horn's arms lie across the head's corners. An M2 self-tapping screw goes down through each into one of the horn's own holes,
  at whatever radius that hole is. The slots also allow about a degree of turn before the screws are
  tightened, to square the head on the horn.
- **Face plate**, 2.8 mm, upright across the front of the base, with a gusset at each end. Each
  gusset has a 3.5 mm hole for a cable tie: the ribbon's and the sensor's wires are tied to the head
  there, so the pan pulls on the loop behind the mast and not on a connector.
- **Camera seat.** Two upright rails, 3 mm proud of the plate and 18 mm apart, with 1.8 mm pilot
  holes on the camera's 21 x 12.5 mm pattern (0.6 mm of rail inside each pilot, 1.6 mm outside). The camera goes on connector up, as `camera_rotation = 180` in
  `pi/rover.conf` has it; the plate is low behind it, so the ribbon folds back over the plate's top.
  The lens is on the pan axis sideways, 27 mm ahead of it and 18.5 mm above the horn's top face.
- **Time-of-flight seat.** The carrier stands upright to the left of the camera, its back flat on
  the plate, held by two M2 self-tapping screws through its mounting holes (on its outer edge). The
  sensor's centre is at the lens's height, 20.8 mm left of the pan axis; its face is 23.2 mm ahead
  of the axis. Both header rows come out of the back of the plate through windows (the 9-pin row
  through a slot open at the top, beside the camera; the 4-pin row through a window between the two
  screws), so the wires plug on from behind with crimped housings.

Nothing of the head is in front of the sensor's face except the camera's lens holder, 68 degrees off
the sensor's axis; the field's half diagonal is 32.5 degrees. The head sweeps a circle of 34.6 mm
radius about the pan axis.

## Before printing: measure

Parallax's guides give the spline and the case's overall size but no drawing of the horn. Three
things are assumed (`MEASURE` in the script):

1. **The horn.** It must have a hole on each arm of two lines at right angles through the axis, between
   6 and 14 mm from it (`SLOT_R`), and a top face that is flat out to 19 mm, or smaller than the
   base. The four-arm horn in Parallax's photos has several holes along each arm. Measure the
   holes' radius and diameter: an M2 screw must bite in them.
2. **The horn's centre screw**: its head and the screwdriver have to pass a 9 mm hole
   (`HORN_SCREW_ACCESS_D`).
3. **The lens holder's size** on the camera in the kit (`CAM_LENS_HALF`, `CAM_LENS_H`: 8 mm square,
   5.5 mm proud). Only the field check above uses it.

## Assembly

1. Solder the carrier's two header strips with the pins leaving the **back** of the board (the side
   without the sensor), the plastic on the back.
2. Unscrew the horn's centre screw and lift the horn off with the bracket. Take the bracket off the
   horn.
3. Lay the head on the horn, the face plate square between two arms (the arms under the slots,
   at 45 degrees), and screw four M2 x 6 self-tapping
   screws down through the slots into the horn's holes. Check that none comes out of the underside
   of the horn far enough to touch the servo's case; use M2 x 5 if one does.
4. Screw the carrier to its seat with two M2 x 5 or 6 self-tapping screws, pins through the windows,
   the edge with the mounting holes outward. Take the liner off the sensor's face.
5. Fit the ribbon to the camera, then screw the camera to the rails with four M2 x 6 screws,
   connector up.
6. With the servo at pan 0 (the firmware's centre), press the horn onto the spline so the head
   looks straight ahead, and refit the centre screw through the 9 mm hole. The spline has 25 teeth,
   so it sets the direction in steps of 14.4 degrees; the slots and the head's zero (below) take up
   the rest.
7. Tie the ribbon and the sensor's cable to a gusset each, with a loop behind the mast that reaches
   both ends of the pan's travel.

Hardware: ten M2 self-tapping screws (six M2 x 6 for the camera and the carrier, four M2 x 5 or 6
for the horn), two small cable ties.

## What changes on the rover when it is fitted

- **The camera's mount is a new one.** Its height, its distance ahead of the pan axis and its
  angles change, so the `slam_mount_*` and `slam_cam_*` keys and the head's zero are measured again
  ([2026-12-06-mount-calibration.md](2026-12-06-mount-calibration.md),
  [2026-12-07-pan-mount.md](2026-12-07-pan-mount.md)). By design the lens is 27 mm ahead of the axis
  and level, and 119 mm above the floor (design 114 mm until 2026-12-17; 165 mm on the old mast, which is
  `pi/mounts/mast-2026-12-06.conf`). Measured with the head fitted (the owner's ruler,
  2026-12-14): the lens is 118.5 mm above the floor; the rover's `/etc/rover.conf` has
  `slam_cam_height_mm = 119` and `slam_mount_height_mm = 119`. The settings' defaults are the head's values since rover-bot#226 (the height the ruler's 119 mm since 2026-12-17),
  and everything that depends on the height is computed from them
  ([2026-12-14-new-head-geometry.md](2026-12-14-new-head-geometry.md)); what the mount is on the rover is the calibration's answer.
- **The time-of-flight mount** in `tof_geometry.hpp` (`TofMount`): by design `ahead_m` 0.023,
  `left_m` 0.021, the lens's height, no pitch, roll or yaw (settings `slam_tof_ahead_mm`, `slam_tof_left_mm`, `slam_tof_height_mm`).
- **The sensor's picture.** The carrier stands with its long side upright. Bench step 6 of
  [2026-12-09-tof-pi-side.md](2026-12-09-tof-pi-side.md) (a hand over one side) shows whether rows
  and columns then come out as rows and columns. The reader can flip either; it cannot swap them. If
  they come out swapped, the reader gets a swap; the field is square, so the head does not change.
- **The cable.** Pololu advises wires under about 8 cm to the carrier; the head is further from the
  Pi's header than that. The bench steps decide the length that works; the head does not shorten it.
- **The sonar is gone.** Nothing on the head ranges but the VL53L8CX.

## Dimensions and where they come from

| Dimension | Value | Source |
|---|---|---|
| VL53L8CX carrier | 12.7 x 22.86 x 1.02 mm; sensor face 1.8 mm above the board | Pololu's dimension drawing for item 3419, 2024-02-14 (`datasheets/pololu-3419-vl53l8cx-carrier-dimensions.pdf`) |
| Carrier's holes | two, 2.18 mm, for M2, both 2.54 mm from one long edge and 2.54 mm from each end | same drawing; the positions agree with Pololu's STEP model (holes at 10.16, 2.54 and 10.16, 20.32 mm) |
| Carrier's headers | 9 pins 1.27 mm from one long edge; 4 pins 1.27 mm from the other, between the holes; 2.54 mm pitch | same |
| Sensor's place and field | centre 6.3 mm from the 9-pin edge, 11.4 mm from one end; 45 degrees each way, 65 on the diagonal | same drawing; Pololu's product page |
| Camera board | 25 x 24 mm, four holes on 21 x 12.5 mm, 2 mm from the edges, the lens level with the pair nearer the connector | Raspberry Pi's v2.1 drawing and a third-party diagram of the Rev 1.3 board; the pattern measured on the rover's camera 2026-11-27: about 21.2 x 12.6 mm |
| Servo | spline "3F 25-tooth"; about 55.8 x 19 x 40.6 mm without the horn | Parallax 900-00005 guide v3.0 (`datasheets/parallax-900-00005-standard-servo-v3.0.pdf`); the older servo's guide v2.2 gives the same size and no spline |
| Horn | not dimensioned by Parallax | to measure (above) |
