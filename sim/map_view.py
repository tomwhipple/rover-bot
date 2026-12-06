#!/usr/bin/env python3
"""Enlarges a map image from `slam-replay --map DIR` for looking at: nearest-neighbour, SCALE times, with a
metre grid and, for a twin run, the world's shapes drawn over it.

    map_view.py DIR OUT.png [--scale 8] [--path] [--walls FILE --truth truth.csv]

DIR holds map.png, path.png and image.txt (written by slam-replay). --path enlarges path.png instead of
map.png. With --walls and --truth the world's shapes (sim/world_walls.py) are drawn in blue in the map's
frame, whose axes are the first truth row's pose (the replay's first frame). The grid lines are 1 m apart,
labelled at the corners in metres. Needs PIL (the repo's Python).
"""
import argparse
import math
import pathlib

from PIL import Image, ImageDraw


def read_kv(path):
    d = {}
    for line in pathlib.Path(path).read_text().splitlines():
        k, v = line.split()[:2]
        d[k] = float(v)
    return d


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("dir")
    ap.add_argument("out")
    ap.add_argument("--scale", type=int, default=8)
    ap.add_argument("--path", action="store_true")
    ap.add_argument("--walls")
    ap.add_argument("--truth")
    a = ap.parse_args()
    d = pathlib.Path(a.dir)
    info = read_kv(d / "image.txt")
    cell, x0, y1 = info["cell_m"], int(info["x0"]), int(info["y1"])
    img = Image.open(d / ("path.png" if a.path else "map.png")).convert("RGB")
    s = a.scale
    img = img.resize((img.width * s, img.height * s), Image.Resampling.NEAREST)
    dr = ImageDraw.Draw(img)

    def px(mx, my):  # metres in the map frame -> pixel in the enlarged picture
        return ((mx / cell - x0) * s, (y1 + 1 - my / cell) * s)

    # a metre grid
    lo_x, hi_x = x0 * cell, (x0 + info["width"]) * cell
    hi_y, lo_y = (y1 + 1) * cell, (y1 + 1 - info["height"]) * cell
    for gx in range(math.ceil(lo_x), math.floor(hi_x) + 1):
        dr.line([px(gx, lo_y), px(gx, hi_y)], fill=(160, 200, 160), width=1)
        dr.text((px(gx, lo_y)[0] + 2, img.height - 10), "%d" % gx, fill=(0, 100, 0))
    for gy in range(math.ceil(lo_y), math.floor(hi_y) + 1):
        dr.line([px(lo_x, gy), px(hi_x, gy)], fill=(160, 200, 160), width=1)
        dr.text((2, px(lo_x, gy)[1] + 2), "%d" % gy, fill=(0, 100, 0))
    if a.walls and a.truth:
        row = pathlib.Path(a.truth).read_text().splitlines()[1].split(",")
        ox, oy, oyaw = float(row[2]), float(row[3]), float(row[4])
        c, sn = math.cos(-oyaw), math.sin(-oyaw)

        def to_map(x, y):
            return (c * (x - ox) - sn * (y - oy), sn * (x - ox) + c * (y - oy))

        for line in pathlib.Path(a.walls).read_text().splitlines():
            f = line.split()
            if not f or f[0].startswith("#"):
                continue
            if f[0] == "box":
                cx, cy, hx, hy = map(float, f[1:5])
                pts = [to_map(cx + sx * hx, cy + sy * hy) for sx, sy in ((-1, -1), (1, -1), (1, 1), (-1, 1), (-1, -1))]
                dr.line([px(*p) for p in pts], fill=(0, 60, 255), width=1)
            elif f[0] == "cyl":
                cx, cy, r = map(float, f[1:4])
                pts = [to_map(cx + r * math.cos(t / 12 * math.pi), cy + r * math.sin(t / 12 * math.pi)) for t in range(25)]
                dr.line([px(*p) for p in pts], fill=(0, 60, 255), width=1)
    img.save(a.out)
    print("%s: %dx%d" % (a.out, img.width, img.height))


if __name__ == "__main__":
    main()
