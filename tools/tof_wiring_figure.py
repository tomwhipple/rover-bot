#!/usr/bin/env python3
"""Draws docs/img/tof-wiring.svg: the Pololu VL53L8CX carrier (3419) and the BNO085 breakout on the
software I2C bus they share, on the aLaMode's GPIO header (docs/2026-12-09-tof-pi-side.md, "Wiring";
docs/assembly.md, "The IMU").

    python3 tools/tof_wiring_figure.py            # writes docs/img/tof-wiring.svg

The carrier is drawn to scale from Pololu's dimension drawing (docs/datasheets), seen from its back
(the side with the printed names), as it stands on the pan head seen from behind (docs/pan-head.md).
The breakout's outline and pin row are docs/imu-holder.md's. Standard library only.
"""
import os
from xml.sax.saxutils import escape

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
W, H = 1400, 740

# The carrier
S = 16.0                                   # px per mm
BX, BY = 250.0, 240.0                      # the board's top left corner
BW, BL = 12.7 * S, 22.86 * S
ROW9 = ["CORE/IOVDD", "AVDD", "VIN", "GND", "SDA", "SCL", "MISO", "CS", "INT"]   # top to bottom
ROW4 = ["GND", "SPI/I2C", "LP", "SYNC"]    # level with GND..MISO of the other row
X9, X4 = BX + BW - 1.27 * S, BX + 1.27 * S
HOLE_X, HOLE_Y = BX + 2.54 * S, (BY + 2.54 * S, BY + BL - 2.54 * S)

# The header: odd pins in the lower row, even pins above them
HDR_X0, HDR_PITCH, EVEN_Y, ODD_Y = 620.0, 70.0, 180.0, 245.0
HDR_LABEL = {1: "1 3V3", 2: "2 ✕", 3: "3 ✕", 4: "4 ✕", 5: "5 ✕", 6: "6 GND", 7: "7 SDA", 8: "8",
             9: "9", 10: "10", 11: "11 SCL", 12: "12 ✕", 13: "13", 14: "14"}
KEEP_OFF = (2, 3, 4, 5, 12)

# The IMU breakout (GY-BNO08X): 15.5 x 25.4 mm, ten pads at 2.54 mm
SI = 10.0
IX, IY = 1185.0, 300.0
IW, IL = 15.5 * SI, 25.4 * SI
IMU_ROW = ["VCC", "GND", "SCL", "SDA", "ADO", "CS", "INT", "RST", "PS1", "PS0"]
IMU_X = IX + 1.27 * SI

RED, BLACK, YELLOW, BLUE = "#d32f2f", "#111111", "#f2b600", "#1565c0"
# signal: colour, header pin, the carrier's pin, the breakout's pin, the colour's name
NETS = [("3V3", RED, 1, "VIN", "VCC", "red"), ("GND", BLACK, 6, "GND", "GND", "black"),
        ("SDA", BLUE, 7, "SDA", "SDA", "blue"), ("SCL", YELLOW, 11, "SCL", "SCL", "yellow")]
HDR_FILL = {pin: colour for _, colour, pin, _, _, _ in NETS}
# The breakout's wires leave the header upward and come down beside it, the first net outermost.
IMU_LEVEL0, IMU_COL0, IMU_STEP = 84.0, IX - 30.0, 15.0
# Drawn in this order, so that SDA bridges SCL where the two cross beside the breakout.
IMU_DRAW_ORDER = ("3V3", "GND", "SCL", "SDA")


def y9(i):
    return BY + (1.27 + 2.54 * i) * S


def imu_y(i):
    return IY + (1.27 + 2.54 * i) * SI


def hdr(pin):
    return HDR_X0 + ((pin - 1) // 2) * HDR_PITCH, ODD_Y if pin % 2 else EVEN_Y


def text(x, y, s, cls="t", anchor="start", extra=""):
    return f'<text x="{x:.1f}" y="{y:.1f}" class="{cls}" text-anchor="{anchor}"{extra}>{escape(s)}</text>'


def lines(x, y, rows, cls="s", dy=18):
    return "\n".join(text(x, y + i * dy, r, cls) for i, r in enumerate(rows) if r)


def wire(points, colour, width):
    d = "M " + " L ".join(f"{x:.1f} {y:.1f}" for x, y in points)
    return (f'<path d="{d}" class="w" stroke="#ffffff" stroke-width="{width + 4}"/>\n'
            f'<path d="{d}" class="w" stroke="{colour}" stroke-width="{width}"/>')


def figure():
    o = [f'<svg xmlns="http://www.w3.org/2000/svg" width="{W}" height="{H}" viewBox="0 0 {W} {H}" '
         'font-family="Helvetica, Arial, sans-serif" font-size="14">',
         "<title>Wiring the Pololu VL53L8CX carrier (3419) and the BNO085 breakout to the software I2C "
         "bus (GPIO4 and GPIO17) on the aLaMode's GPIO header</title>",
         f'<rect width="{W}" height="{H}" fill="#ffffff"/>',
         """<style>
  .pcb { fill: #1f6b3a; stroke: #111; stroke-width: 1.5; }
  .imu { fill: #5b2a6e; stroke: #111; stroke-width: 1.5; }
  .hdr { fill: #f1f3f1; stroke: #333; stroke-width: 1.5; }
  .pad { fill: #e6c34a; stroke: #6b5a14; stroke-width: 1; }
  .hole { fill: #ffffff; stroke: #111; stroke-width: 1.5; }
  .w { fill: none; stroke-linecap: round; stroke-linejoin: round; }
  .t { fill: #111; }
  .s { fill: #333; font-size: 13px; }
  .h { fill: #111; font-weight: bold; }
  .red { fill: #b71c1c; font-weight: bold; }
  .lt { fill: #ffffff; font-size: 13px; font-weight: bold; }
  .ld { fill: #b9d8c3; font-size: 13px; }
  .li { fill: #d9c3e4; font-size: 13px; }
  .x { fill: #b71c1c; font-size: 13px; }
</style>""",
         text(24, 32, "The time-of-flight carrier and the IMU on I2C bus 3 (GPIO4, GPIO17), on the aLaMode's "
              "GPIO header", "h", extra=' font-size="19"'),
         text(24, 56, "VIN is 3.3 V from pin 1, never 5 V. The shorting block on GND and SPI/I2C must be "
              "fitted. Wire with the rover switched off.", "red")]

    # the carrier, from behind
    o.append(text(BX, BY - 34, "The carrier, seen from behind the pan head", "h"))
    o.append(text(BX, BY - 14, "the side with the printed names; the pins point at you", "s"))
    o.append(f'<rect x="{BX}" y="{BY}" width="{BW:.1f}" height="{BL:.1f}" rx="4" class="pcb"/>')
    for hy in HOLE_Y:
        o.append(f'<circle cx="{HOLE_X:.1f}" cy="{hy:.1f}" r="{1.09 * S:.1f}" class="hole"/>')
    tof_used = {n[3] for n in NETS}
    for i, name in enumerate(ROW9):
        o.append(f'<circle cx="{X9:.1f}" cy="{y9(i):.1f}" r="9" class="pad"/>')
        o.append(text(X9 - 16, y9(i) + 5, name, "lt" if name in tof_used else "ld", "end"))
    for j, name in enumerate(ROW4):
        y = y9(3 + j)
        o.append(f'<circle cx="{X4:.1f}" cy="{y:.1f}" r="9" class="pad"/>')
        o.append(text(X4 + 16, y + 5, name, "lt" if j < 2 else "ld"))
    # the strap: a shorting block over the short row's GND and SPI/I2C
    o.append(f'<rect x="{X4 - 13:.1f}" y="{y9(3) - 14:.1f}" width="26" height="{2.54 * S + 28:.1f}" rx="5" '
             f'fill="#111" fill-opacity="0.85" stroke="#fff" stroke-width="1.5"/>')
    sy = (y9(3) + y9(4)) / 2
    o.append(f'<path d="M {X4 - 13:.1f} {sy:.1f} L 226 {sy:.1f}" stroke="#111" stroke-width="1.5" fill="none"/>')
    o.append(text(24, sy - 44, "Shorting block", "h"))
    o.append(lines(24, sy - 24, ["across GND and SPI/I2C", "(or a solder bridge).", "Without it the carrier",
                                 "starts in SPI mode and", "nothing answers at 0x29."]))
    o.append(lines(BX, BY + BL + 26, [
        "Camera to the right, mounting screws (white holes) to the left.",
        "Leave open: CORE/IOVDD, AVDD, MISO, CS, INT, LP, SYNC.",
        "Match by the printed names; the positions are Pololu's drawing."]))

    # the header
    px0, px1 = HDR_X0 - 40, HDR_X0 + 6 * HDR_PITCH + 50
    o.append(text(px0 - 12, 162, "The GPIO header,", "h", "end"))
    o.append(text(px0 - 12, 180, "pins 1 to 14 (not to scale)", "s", "end"))
    o.append(f'<rect x="{px0}" y="{EVEN_Y - 32}" width="{px1 - px0}" height="{ODD_Y - EVEN_Y + 64}" rx="6" '
             'class="hdr"/>')
    for pin in range(1, 15):
        x, y = hdr(pin)
        cls = "x" if pin in KEEP_OFF else ("h" if pin in HDR_FILL else "s")
        # beside the pin, clear of the wires: they leave straight down and straight up
        o.append(text(x + 12, y + 24 if pin % 2 else y - 12, HDR_LABEL[pin], cls))

    # the IMU breakout
    o.append(text(IX, IY - 34, "The IMU (GY-BNO08X)", "h"))
    o.append(text(IX, IY - 14, "already fitted: the thin wires", "s"))
    o.append(f'<rect x="{IX}" y="{IY}" width="{IW:.1f}" height="{IL:.1f}" rx="4" class="imu"/>')
    for hy in (IY + IL / 2 - 104, IY + IL / 2 + 104):
        o.append(f'<circle cx="{IX + 129:.1f}" cy="{hy:.1f}" r="13" class="hole"/>')
    o.append(f'<rect x="{IX + 75:.1f}" y="{IY + IL / 2 - 26:.1f}" width="52" height="52" fill="#111"/>')
    imu_used = {n[4] for n in NETS}
    for i, name in enumerate(IMU_ROW):
        o.append(f'<circle cx="{IMU_X:.1f}" cy="{imu_y(i):.1f}" r="8" class="pad"/>')
        o.append(text(IMU_X + 15, imu_y(i) + 5, name, "lt" if name in imu_used else "li"))
    o.append(lines(IX - 60, IY + IL + 26, [
        "VCC to pin 1, GND to pin 6,", "SCL to pin 11, SDA to pin 7.",
        "Leave open: ADO, CS, INT, RST,", "PS1, PS0 (it answers at 0x4B)."]))

    # the breakout's wires: up from the header, over, down beside the breakout
    by_name = {n[0]: n for n in NETS}
    order = [n[0] for n in NETS]
    for name in IMU_DRAW_ORDER:
        _, colour, pin, _, ipin, _ = by_name[name]
        k = order.index(name)
        x, y = hdr(pin)
        level, col = IMU_LEVEL0 + k * IMU_STEP, IMU_COL0 - k * IMU_STEP
        ty = imu_y(IMU_ROW.index(ipin))
        pts = [(x, y)]
        if pin % 2:     # from the near row: step sideways between the far row's pins
            pts += [(x, ODD_Y - 30), (x + 40, ODD_Y - 30)]
            x += 40
        pts += [(x, level), (col, level), (col, ty), (IMU_X, ty)]
        o.append(wire(pts, colour, 3))
        o.append(f'<circle cx="{IMU_X:.1f}" cy="{ty:.1f}" r="4" fill="{colour}" stroke="#fff" stroke-width="1"/>')

    # the carrier's wires: down from the header, nested, so none crosses another
    for _, colour, pin, cpin, _, cname in NETS:
        x, y = hdr(pin)
        ty = y9(ROW9.index(cpin))
        pts = [(x, y)]
        if not pin % 2:   # from the far row: step sideways between the near row's pins
            jy = (EVEN_Y + ODD_Y) / 2 - 6
            pts += [(x, jy), (x + 40, jy)]
            x += 40
        pts += [(x, ty), (X9, ty)]
        o.append(wire(pts, colour, 5))
        o.append(f'<circle cx="{X9:.1f}" cy="{ty:.1f}" r="5" fill="{colour}" stroke="#fff" stroke-width="1"/>')
        o.append(text(BX + BW + 22, ty - 9, f"{cpin}: {cname}, to pin {pin}", "s"))

    for pin in range(1, 15):
        x, y = hdr(pin)
        o.append(f'<circle cx="{x:.1f}" cy="{y:.1f}" r="9" fill="{HDR_FILL.get(pin, "#c9c9c9")}" stroke="#555"/>')

    o.append(lines(640.0, 500.0, [
        "Thick wires: the new sensor's. Thin wires: the IMU's, already there.",
        "Both sets meet at pins 1, 6, 7 and 11: two wires on a pin, or a small",
        "block next to the header. Not through the IMU's board.",
        "",
        "Odd pins are the row nearer the microSD socket. Pin 1 is at the",
        "microSD end, by the Pi's corner (red dot).",
        "",
        "✕ keep off: 2 and 4 are 5 V; 3 and 5 are I2C bus 1 (motor noise);",
        "12 is the ATmega's reset."]))
    o.append(lines(24, H - 40, [
        "Cable: four conductors, SDA twisted with a ground wire and SCL with a ground wire, slack for the whole pan, "
        "away from the motor and servo leads.",
        "Pololu advises under about 8 cm; the head is further than that, so the bench steps find the length that works."]))
    o.append("</svg>")
    return "\n".join(o) + "\n"


if __name__ == "__main__":
    out = os.path.join(ROOT, "docs", "img", "tof-wiring.svg")
    with open(out, "w", encoding="utf-8") as f:
        f.write(figure())
    print("wrote", out)
