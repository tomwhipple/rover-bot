# IMU holder: the BNO085 on the top deck

The spare GY-BNO085 breakout (#43) sits in one printed part that is taped flat to the top deck,
square to the body, with an arrow pointing forward.

![The holder on the deck, board fitted](img/imu-holder.png)

![The printed holder](img/imu-holder-part.png)

Orange is the printed holder; the board, header and screws are drawn to the dimensions below.
`make imu-holder` builds it into `build/cad/` (`imu_holder.stl`, `imu_holder.step`, and
`imu_holder_assembly.step` with the board and a deck disc, for a look in FreeCAD) and re-renders the
two pictures.

## The part

`cad/imu_holder.py` builds it: 34.0 x 35.0 x 6.2 mm, 3.1 cm3. It prints as it is mounted, flat
side down, with no supports and no bridges.

- **Base plate**, 2.4 mm, flat underneath, taped to the deck.
- **Pocket** walled on three sides, 0.35 mm clear of the board's outline on each side. The walls
  locate the board; the pad edge faces the rear and is open, so the wires leave backwards.
- **Seat**, 2.0 mm above the plate: two screw bosses under the board's holes and a 1.2 mm ledge
  under each short edge. Nothing supports the 3.5 mm strip along the pad edge, and a slot through
  the plate under it takes the header's tails and the solder joints.
- **Two M2 self-tapping screws**, 4 or 5 mm long, through the board's holes into 1.8 mm pilots (the
  camera riser's screws). The stack is 5.2 mm, so a 6 mm screw would come out of the bottom.
- **Arrow**, raised 0.6 mm on the plate in front of the pocket: it points along the rover's
  forward axis.

The board's top is 5.2 mm above the deck. With a header soldered pins up, Dupont jumpers go
straight on and run to the Pi's header; wires soldered to the pads work the same way.

## On the deck

- **Where.** As near the turning axis (midway between the wheels) as the Pi and the wiring leave
  room for, and away from the motors. In a pivot an IMU off that axis reads a centripetal
  acceleration of ω²r, which the tilt sees as a lean. The design keeps the very centre of the deck
  for a lidar (design.md), and the holder fits beside it.
- **Square to the body.** Line the arrow up with the rover's fore-aft line, by eye along the deck's
  centreline or against an edge already square to the body. The axes' exact mapping goes in
  `/etc/rover.conf` (#43), read off a tilt test, not the silkscreen.
- **Fixing.** A square of thin double-sided tape (VHB-type) under the plate. The deck's own holes
  were never measured, so the holder does not use them; a version with screws through the deck
  needs their positions first.

## Dimensions and where they come from

| Dimension | Value | Source |
|---|---|---|
| GY-BNO085 board | 15.5 x 25.4 x 0.8 mm; 10 pads at 2.54 mm along one long edge | biped repo, 2026-07-27: the pad pitch and a perspective-corrected photo of the board (`cad/common/dimensions.py` and commit 97789bf3 there) |
| Board holes | two, 3.15 mm, 20.8 mm apart, 12.9 mm from the pad edge | same photo, two estimates agreeing to about 0.25 mm |
| Deck | about 200 mm across | `robo/robot.json` `body_radius_m`; the disc in the pictures is a stand-in |

### Measure before printing

The board was never measured with calipers. Before printing, check its outline (15.5 x 25.4) and
its hole spacing (20.8) and distance from the pad edge (12.9). The pocket allows 0.35 mm a side; an
M2 screw in a 3.15 mm hole allows about 0.5 mm of hole error. Also check that nothing on the board's
underside sits within 1.2 mm of its short edges, where the ledges are.
