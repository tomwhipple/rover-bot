# Assembly: power wiring

How to wire the rover's power: the 3S pack, the fuse and switch, the 5 V buck converter that feeds
the Pi, the motor shield's supply and the pack-voltage divider. Why it is built this way is in
[design.md](design.md), section Power; the full schematic is [wiring.svg](wiring.svg).

![Power harness](img/power-harness.svg)

## The buck converter

One module from the AKEYSRC 5 V 3 A six-pack (Amazon B0GYJDP96Q; listing facts in
[datasheets/akeysrc-b0gyjdp96q-listing.md](datasheets/akeysrc-b0gyjdp96q-listing.md)). It is a bare
board, about 17.6 × 12.3 mm, with four solder pads at its corners and no enable pin. The output is
fixed at 5 V; there is nothing to adjust.

![Buck pads](img/buck-pads.svg)

The pad names are printed on the underside: `IN+`, `IN-`, `OUT+`, `OUT-`, with an arrow from input to
output. **Go by the print on the board in hand, not by a picture.** Two of the listing's photos
disagree on which input pad is positive when the board is seen from the component side.

The listing rates it 3 A maximum and recommends 1.6 to 1.8 A without a heatsink. The Pi's typical
0.6 A plus the pan servo's brief 0.5 A is inside that.

## Parts and tools

| Part | Notes |
| --- | --- |
| 1 AKEYSRC 5 V buck module | Five spares in the pack |
| XT60 male pigtail | Mates with the pack's XT60 |
| Inline blade fuse holder, 5 A fuse | Goes in the positive lead |
| Chassis toggle switch | Read its rating on the body: it must carry 5 A DC (open question in design.md) |
| USB-A-to-C cable | Cut; the C half becomes the Pi's power lead |
| 10 k and 4.7 k resistors | Pack-voltage divider to A0; spares from the biped power board's parts order (biped-robot `pcb/power-lite`) |
| 20 AWG wire, red and black; heat-shrink | 20 AWG or heavier for everything that carries pack voltage or its return |
| Power resistor, 4.7 Ω, 10 W | Test load: about 1.06 A and 5.3 W at 5 V |

Soldering iron, multimeter, wire strippers.

## Before starting

- The pack stays unplugged until step 6. A LiPo delivers hundreds of amps into a short; the fuse only
  protects what is downstream of it.
- Nothing is plugged into the Pi until step 8.
- Insulate every joint as it is made.

## Steps

1. **Pack lead.** Solder the fuse holder into the red wire of the XT60 pigtail, as close to the
   connector as the wire allows. From the fuse go to one switch terminal. The other switch terminal
   is **VBAT**. The pigtail's black wire is **GND**. Leave the fuse out for now.

2. **VBAT and GND branches.** VBAT has three branches and GND has three returns. Join each set at one
   point (a soldered splice under heat-shrink), so every return runs straight back to the pack
   negative:

   | From | To | Wire |
   | --- | --- | --- |
   | VBAT | buck `IN+` | 20 AWG red |
   | VBAT | shield EXT\_PWR `+M` | 20 AWG red |
   | VBAT | 10 k resistor | light wire |
   | GND | buck `IN-` | 20 AWG black |
   | GND | shield EXT\_PWR `GND` | 20 AWG black |
   | GND | 4.7 k resistor | light wire |

   Do not screw the EXT\_PWR wires into the shield yet.

3. **Buck input.** Solder the VBAT branch to `IN+` and the GND branch to `IN-`. If a pad's hole will
   not take 20 AWG, lay the tinned wire flat on the pad and solder it there.

4. **Pi lead.** Cut the USB cable about 5 cm from its A plug and strip both cut ends. Plug the A stub
   into any USB charger and meter its red wire against its black one: it must read about +5 V, red
   positive. That confirms the colours for this cable; the C half has the same wires. If the colours
   differ, note which wire is +5 V and which is ground and use those. Solder the C half's +5 V wire
   (red) to `OUT+` and its ground wire (black) to `OUT-`. Cut the other wires (data, shield) back and
   insulate each one on its own.

5. **Divider.** Join the 10 k and 4.7 k resistors in series: VBAT to the 10 k, the 4.7 k to GND. Run a
   wire from the joint between them to A0. Leave the A0 end unconnected for now.

   A0 passes through the motor shield. The shield's analog header pins plug into the aLaMode's analog
   sockets, so the shield covers the aLaMode's own A0 pins. Land the wire on the shield instead. In the
   shield's bottom-right corner, just above its analog header pins, is a block of 3 × 6 holes. Its
   rows are marked `Gnd`, `+5` and `A0-5` from the top. A0 is the left end of the `A0-5` row, the end
   nearest the `5V Gnd 9V` power pins. Solder a single header pin into that hole so the wire can plug
   on with a crimped socket, or solder the wire in directly.

   ![A0 on the motor shield](img/a0-on-shield.svg)

   Leave the `Gnd` and `+5` holes alone. The 4.7 k returns to the pack negative with the other GND
   branches (step 2). The firmware reads A0 against the ATmega's 5 V supply, so the aLaMode's AREF
   header (`3V3`, `AREF`, `5V0`; datasheet p. 8) takes no jumper or the one to `5V0`, never `3V3`.

6. **Check the harness with nothing connected.** Fuse still out, switch off, pack unplugged.
   - Meter continuity from the XT60's `+` pin to the fuse holder's near contact, and from its `-` pin
     to `IN-` and to the EXT\_PWR GND wire.
   - Meter resistance between VBAT and GND: it must not read as a short. The divider alone is 14.7 k;
     the buck in parallel can lower the reading.
   - Fit the 5 A fuse, plug in the pack, switch on.
   - VBAT to GND at the EXT\_PWR wires: the pack voltage, 10.5 to 12.6 V, red positive.
   - Buck `OUT+` to `OUT-`, no load: 4.9 to 5.1 V (the listing gives ±0.1 V).
   - Divider joint to GND: 0.320 × the pack voltage. 12.6 V gives 4.03 V, 11.1 V gives 3.55 V,
     10.5 V gives 3.36 V.

7. **Check the buck under load.** Connect the 4.7 Ω resistor across `OUT+` and `OUT-` for a minute.
   The output must stay between 4.75 and 5.25 V. The resistor gets hot. The Pi flags under-voltage
   below 4.63 V, so a module that sags under 4.75 V here is not used: take a spare. Switch off.

8. **Connect.** Switch off, pack unplugged.
   - Cover the buck's underside and its four pads with insulating tape so nothing can touch the
     chassis, leave the component side open to the air (the listing says it cools by air alone), and
     fix it on the lower deck.
   - On the motor shield, check that the PWR jumper is **removed**, then screw the VBAT branch into
     EXT\_PWR `+M` and the GND branch into EXT\_PWR `GND`.
   - Connect the divider's wire to A0 on the shield (step 5).
   - Unplug the Pi's wall supply and plug the buck's USB-C lead into the Pi's power port. Route it
     clear of the pan head.

9. **Power up.** Wheels off the ground. Plug in the pack, switch on. The Pi boots. Then, from the
   laptop:

   ```sh
   ssh rover.local vcgencmd get_throttled
   ```

   `throttled=0x0` means the Pi has seen no under-voltage since boot. Pan the head and run it again:
   any other value means the 5 V rail sagged, and the servo needs its own supply (design.md, Servo).

10. **Pack reading.** Compare the pack voltage on the meter with the `pack` value the console shows.
    The firmware refuses to drive below 10.5 V on this reading, so it has to agree with the meter.

## Afterwards

- Switch off and unplug the pack whenever the rover is not in use. Nothing disconnects a low pack; a
  rover left on ruins it.
- `make hw-check` needs the motors unpowered, so it no longer runs with the pack connected and
  switched on.
