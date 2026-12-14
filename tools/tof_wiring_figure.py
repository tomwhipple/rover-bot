#!/usr/bin/env python3
"""Draws docs/img/tof-wiring.svg: the Pololu VL53L8CX carrier (3419) wired to the IMU's software I2C
bus on the aLaMode's GPIO header (docs/2026-12-09-tof-pi-side.md, "Wiring").

    python3 tools/tof_wiring_figure.py            # writes docs/img/tof-wiring.svg

The carrier is drawn to scale from Pololu's dimension drawing (docs/datasheets), seen from its back
(the side with the printed names), as it stands on the pan head seen from behind (docs/pan-head.md).
Standard library only.
"""
import os
from xml.sax.saxutils import escape

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))

S = 16.0                                   # px per mm
BX, BY = 250.0, 150.0                      # the board's top left corner
BW, BL = 12.7 * S, 22.86 * S
ROW9 = ["CORE/IOVDD", "AVDD", "VIN", "GND", "SDA", "SCL", "MISO", "CS", "INT"]   # top to bottom
ROW4 = ["GND", "SPI/I2C", "LP", "SYNC"]    # level with GND..MISO of the other row
X9, X4 = BX + BW - 1.27 * S, BX + 1.27 * S
HOLE_X, HOLE_Y = BX + 2.54 * S, (BY + 2.54 * S, BY + BL - 2.54 * S)


def y9(i):
    return BY + (1.27 + 2.54 * i) * S


RED, BLACK, YELLOW, BLUE = "#d32f2f", "#111111", "#f2b600", "#1565c0"
# carrier pin, colour, header pin, the wire's corners after the header pin
HDR_X0, HDR_PITCH, EVEN_Y, ODD_Y = 640.0, 60.0, 132.0, 197.0


def hdr(pin):
    return HDR_X0 + ((pin - 1) // 2) * HDR_PITCH, ODD_Y if pin % 2 else EVEN_Y


WIRES = [("VIN", RED, 1, "red"), ("GND", BLACK, 6, "black"), ("SDA", BLUE, 7, "blue"),
         ("SCL", YELLOW, 11, "yellow")]
HDR_LABEL = {1: "1 3V3", 2: "2 ✕", 3: "3 ✕", 4: "4 ✕", 5: "5 ✕", 6: "6 GND", 7: "7 SDA", 8: "8",
             9: "9", 10: "10", 11: "11 SCL", 12: "12 ✕", 13: "13", 14: "14"}
HDR_FILL = {1: RED, 6: BLACK, 7: BLUE, 11: YELLOW}
KEEP_OFF = (2, 3, 4, 5, 12)


def text(x, y, s, cls="t", anchor="start", extra=""):
    return f'<text x="{x:.1f}" y="{y:.1f}" class="{cls}" text-anchor="{anchor}"{extra}>{escape(s)}</text>'


def lines(x, y, rows, cls="s", dy=18):
    return "\n".join(text(x, y + i * dy, r, cls) for i, r in enumerate(rows) if r)


def figure():
    o = ['<svg xmlns="http://www.w3.org/2000/svg" width="1100" height="660" viewBox="0 0 1100 660" '
         'font-family="Helvetica, Arial, sans-serif" font-size="14">',
         "<title>Wiring the Pololu VL53L8CX carrier (3419) to the IMU's software I2C bus (GPIO4 and "
         "GPIO17) on the aLaMode's GPIO header</title>",
         '<rect width="1100" height="660" fill="#ffffff"/>',
         """<style>
  .pcb { fill: #1f6b3a; stroke: #111; stroke-width: 1.5; }
  .hdr { fill: #f1f3f1; stroke: #333; stroke-width: 1.5; }
  .pad { fill: #e6c34a; stroke: #6b5a14; stroke-width: 1; }
  .hole { fill: #ffffff; stroke: #111; stroke-width: 1.5; }
  .w { stroke-width: 5; fill: none; stroke-linecap: round; stroke-linejoin: round; }
  .t { fill: #111; }
  .s { fill: #333; font-size: 13px; }
  .h { fill: #111; font-weight: bold; }
  .warn { fill: #b71c1c; font-weight: bold; }
  .lt { fill: #ffffff; font-size: 13px; font-weight: bold; }
  .ld { fill: #b9d8c3; font-size: 13px; }
  .x { fill: #b71c1c; font-size: 13px; }
</style>""",
         text(24, 32, "VL53L8CX carrier to the IMU's I2C bus 3 (GPIO4, GPIO17) on the aLaMode's GPIO header",
              "h", extra=' font-size="19"'),
         text(24, 56, "VIN is 3.3 V from pin 1, never 5 V. The shorting block on GND and SPI/I2C must be "
              "fitted. Wire with the rover switched off.", "warn")]

    # the carrier, from behind
    o.append(text(BX, BY - 34, "The carrier, seen from behind the pan head", "h"))
    o.append(text(BX, BY - 14, "the side with the printed names; the pins point at you", "s"))
    o.append(f'<rect x="{BX}" y="{BY}" width="{BW:.1f}" height="{BL:.1f}" rx="4" class="pcb"/>')
    for hy in HOLE_Y:
        o.append(f'<circle cx="{HOLE_X:.1f}" cy="{hy:.1f}" r="{1.09 * S:.1f}" class="hole"/>')
    used = {w[0] for w in WIRES}
    for i, name in enumerate(ROW9):
        o.append(f'<circle cx="{X9:.1f}" cy="{y9(i):.1f}" r="9" class="pad"/>')
        o.append(text(X9 - 16, y9(i) + 5, name, "lt" if name in used else "ld", "end"))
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
    o.append(text(px0, 90, "The GPIO header, pins 1 to 14 (not to scale)", "h"))
    o.append(f'<rect x="{px0}" y="100" width="{px1 - px0}" height="126" rx="6" class="hdr"/>')
    for pin in range(1, 15):
        x, y = hdr(pin)
        fill = HDR_FILL.get(pin, "#c9c9c9")
        o.append(f'<circle cx="{x:.1f}" cy="{y:.1f}" r="9" fill="{fill}" stroke="#555"/>')
        cls = "x" if pin in KEEP_OFF else ("h" if pin in HDR_FILL else "s")
        if pin % 2:
            # beside the pin: a wire leaves downward
            o.append(text(x - 8, y - 15, HDR_LABEL[pin], cls))
        else:
            o.append(text(x, y - 15, HDR_LABEL[pin], cls, "middle"))

    # wires: nested, so none crosses another
    ys = {name: y9(ROW9.index(name)) for name in used}
    for name, colour, pin, cname in WIRES:
        x, y = hdr(pin)
        ty = ys[name]
        if pin % 2:
            d = f"M {x:.1f} {y:.1f} L {x:.1f} {ty:.1f} L {X9:.1f} {ty:.1f}"
        else:   # from the far row: step sideways between the near row's pins
            jx, jy = x + HDR_PITCH / 2, (EVEN_Y + ODD_Y) / 2 - 6
            d = (f"M {x:.1f} {y:.1f} L {x:.1f} {jy:.1f} L {jx:.1f} {jy:.1f} L {jx:.1f} {ty:.1f} "
                 f"L {X9:.1f} {ty:.1f}")
        o.append(f'<path d="{d}" class="w" stroke="#ffffff" stroke-width="9"/>')
        o.append(f'<path d="{d}" class="w" stroke="{colour}"/>')
        o.append(f'<circle cx="{X9:.1f}" cy="{ty:.1f}" r="5" fill="{colour}" stroke="#fff" stroke-width="1"/>')
        o.append(text(BX + BW + 22, ty - 9, f"{name}: {cname}, to pin {pin}", "s"))

    o.append(lines(640.0, 410.0, [
        "Odd pins are the row nearer the microSD socket. Pin 1 is at the",
        "microSD end, by the Pi's corner (red dot).",
        "",
        "✕ keep off: 2 and 4 are 5 V; 3 and 5 are I2C bus 1 (motor noise);",
        "12 is the ATmega's reset.",
        "",
        "Pins 1, 6, 7 and 11 already carry the IMU's four wires. Join the two",
        "sets at the header (two wires on a pin) or at a small block next to it,",
        "not through the IMU's board."]))
    o.append(lines(24, 618, [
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
