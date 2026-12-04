# IMU holder: the BNO085 on the top deck

The spare GY-BNO085 breakout (#43) sits in one printed part screwed flat to the back of the top
deck through the slot along its rear edge, square to the body, with an arrow pointing exactly
forward.

![The holder on the deck, board fitted](img/imu-holder.png)

![The printed holder](img/imu-holder-part.png)

Orange is the printed holder; the board, header and screws are drawn to the dimensions below.
`make imu-holder` builds it into `build/cad/` (`imu_holder.stl`, `imu_holder.step`, and
`imu_holder_assembly.step` with the board and a deck disc, for a look in FreeCAD) and re-renders the
two pictures.

## The part

`cad/imu_holder.py` builds it: 30.4 x 35.0 x 6.2 mm, 2.7 cm3. It prints as it is mounted, flat
side down, with no supports and no bridges.
`make slice-imu-holder` slices it with the robot repo's OrcaSlicer driver and
`cad/print_settings.json` (PETG, AD5M Pro, 0.2 mm layers) into `build/gcode/imu_holder.{3mf,gcode}`:
about 8 minutes and 3.2 g.

- **Base plate**, 2.4 mm, flat underneath.
- **Mounting tab** at the rear of the plate: two 3.4 mm holes for M3 screws, side by side 26 mm
  apart across the rover, so both go through the deck's rear edge slot (about 1 mm of slot
  left beyond each), with nuts under the deck
  (M3 x 10 suits a deck up to about 4 mm thick). The holes are symmetric about the board's
  centreline: on the rover's centreline both sit at the same depth in the slot, whether it is
  straight or an arc around the deck's centre, and the slot holds the holder square.
- **Arrow**, raised 0.6 mm between the two screws: it points along the rover's forward axis.
- **Pocket** walled on three sides, 0.35 mm clear of the board's outline on each side. The walls
  locate the board; its pad edge faces forward and is open, so the wires run forward to the Pi.
- **Seat**, 2.0 mm above the plate: two screw bosses under the board's holes and a 1.2 mm ledge
  under each short edge. Nothing supports the 3.5 mm strip along the pad edge, and a slot through
  the plate under it takes the header's tails and the solder joints.
- **Two M2 self-tapping screws**, 4 or 5 mm long, hold the board through its holes in 1.8 mm pilots
  (the camera riser's screws). The stack is 5.2 mm, so a 6 mm screw would come out of the bottom.

The board's centre is 14.7 mm ahead of the M3 screw line, and its top is 5.2 mm above the deck.
With a header soldered pins up, Dupont jumpers go straight on; wires soldered to the pads work the
same way.

## On the deck

- **Where.** At the back, on the rover's centreline, the two M3 screws in the slot along the rear
  edge. Away from the turning axis (midway between the wheels) a pivot adds a centripetal
  acceleration of ω²r, which the tilt reads as a lean; the filter has to allow for that offset, so
  measure it and put it in `/etc/rover.conf` with the axes.
- **Square to the body.** The two screws in one slot set the yaw; the arrow then points forward.
  Off the centreline an arc slot turns the holder by about the offset over the slot's radius.
- **Axes.** Their mapping to the body goes in `/etc/rover.conf` (#43), read off a tilt test, not
  the silkscreen.

## Dimensions and where they come from

| Dimension | Value | Source |
|---|---|---|
| GY-BNO085 board | 15.5 x 25.4 x 0.8 mm; 10 pads at 2.54 mm along one long edge | biped repo, 2026-07-27: the pad pitch and a perspective-corrected photo of the board (`cad/common/dimensions.py` and commit 97789bf3 there) |
| Board holes | two, 3.15 mm, 20.8 mm apart, 12.9 mm from the pad edge | same photo, two estimates agreeing to about 0.25 mm |
| Deck | about 200 mm across | `robo/robot.json` `body_radius_m`; the disc in the pictures is a stand-in, and its position against the holder is a guess |
| Rear edge slot | 3.24 mm wide, 31.19 mm long over its rounded ends: screw centres up to 27.95 mm apart | Tom, calipers, 2026-12-04 (widest reading); its distance from the deck's edge was not measured |

### Measure before printing

The board was never measured with calipers. Before printing, check its outline (15.5 x 25.4) and
its hole spacing (20.8) and distance from the pad edge (12.9). The pocket allows 0.35 mm a side; an
M2 screw in a 3.15 mm hole allows about 0.5 mm of hole error. Also check that nothing on the board's
underside sits within 1.2 mm of its short edges, where the ledges are.
