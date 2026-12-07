#!/usr/bin/env python3
"""Draws, for run directories of batch.py, the occupancy map with the surface layer (colour by learned grip: green = grips, blue = poor; the saved byte is
the forward gain, 1..127) and the stuck layer (red, stronger = more marks) over the TRUE patches (dashed boxes) and the board (orange), plus the true path.

    pictures.py OUTDIR RUNDIR [RUNDIR ...]
"""
import json
import math
import pathlib
import struct
import sys

import numpy as np
from PIL import Image, ImageDraw

CELL = 0.05
SCALE = 8
PATCHES = {"stiff": (-2.8, -1.4, -0.4, -0.6), "deep": (-2.0, 0.6, -1.2, 1.4)}
BOARD = (-1.60, -0.45, -1.54, 0.45)
ROOM = (-3.0, -2.0, -0.05, 2.0)


def tiles(d):
    out = {}
    for p in sorted(pathlib.Path(d).glob("tiles/t_*.bin")):
        b = p.read_bytes()
        if len(b) != 4116:
            continue
        tx, ty = struct.unpack("<ii", b[:8])
        out[(tx, ty)] = np.frombuffer(b[16:16 + 4096], dtype=np.int8).reshape(64, 64)
    return out


def lookup(t, cx, cy):
    out = np.zeros(cx.shape, dtype=np.int16)
    for (tx, ty), cells in t.items():
        m = (cx // 64 == tx) & (cy // 64 == ty)
        out[m] = cells[cy[m] % 64, cx[m] % 64]
    return out


def to_start(start, x, y):
    sx, sy, yaw = start[0], start[1], math.radians(start[2])
    c, s = math.cos(-yaw), math.sin(-yaw)
    return c * (x - sx) - s * (y - sy), s * (x - sx) + c * (y - sy)


def main():
    out = pathlib.Path(sys.argv[1])
    out.mkdir(parents=True, exist_ok=True)
    for rd_arg in sys.argv[2:]:
        rd = pathlib.Path(rd_arg)
        res = json.load(open(rd / "result.json"))
        start = res["start"]
        occ, sur, stk = tiles(rd / "map"), tiles(rd / "map/surface"), tiles(rd / "map/stuck")
        corners = [to_start(start, x, y) for x, y in ((ROOM[0], ROOM[1]), (ROOM[2], ROOM[1]), (ROOM[2], ROOM[3]), (ROOM[0], ROOM[3]))]
        x0, x1 = min(c[0] for c in corners) - 0.3, max(c[0] for c in corners) + 0.3
        y0, y1 = min(c[1] for c in corners) - 0.3, max(c[1] for c in corners) + 0.3
        w, h = int((x1 - x0) / CELL) * SCALE, int((y1 - y0) / CELL) * SCALE
        ys, xs = np.mgrid[0:h, 0:w]
        mx, my = x0 + (xs + 0.5) / SCALE * CELL, y1 - (ys + 0.5) / SCALE * CELL
        cx, cy = np.floor(mx / CELL).astype(int), np.floor(my / CELL).astype(int)
        o, s, k = lookup(occ, cx, cy), lookup(sur, cx, cy), lookup(stk, cx, cy)
        img = np.full((h, w, 3), 140, np.uint8)
        img[o <= -8] = (232, 232, 232)
        img[o >= 24] = (40, 40, 40)
        known = s > 0
        t = np.clip((s.astype(float) - 1) / 126.0, 0, 1)
        grip = np.stack([60 + 0 * t, 120 + 120 * t, 255 - 175 * t], -1)  # blue (poor) to green (grips)
        img[known] = (0.35 * img[known] + 0.65 * grip[known]).astype(np.uint8)
        kk = np.clip(k.astype(float) / 127.0, 0, 1)
        m = k > 0
        img[m] = (img[m] * (1 - 0.3 - 0.6 * kk[m, None]) + np.array([230, 20, 20]) * (0.3 + 0.6 * kk[m, None])).astype(np.uint8)
        im = Image.fromarray(img)
        dr = ImageDraw.Draw(im)

        def pix(x, y):
            return ((x - x0) / CELL * SCALE, (y1 - y) / CELL * SCALE)

        def box(b, colour, width=2):
            pts = [pix(*to_start(start, x, y)) for x, y in ((b[0], b[1]), (b[2], b[1]), (b[2], b[3]), (b[0], b[3]), (b[0], b[1]))]
            dr.line(pts, fill=colour, width=width)

        for name, b in PATCHES.items():
            box(b, (0, 90, 200) if name == "stiff" else (120, 0, 160))
        box(BOARD, (255, 140, 0), 3)
        import csv
        rows = list(csv.DictReader(open(rd / "truth.csv")))
        dr.line([pix(*to_start(start, float(r["x"]), float(r["y"]))) for r in rows[::4]], fill=(220, 30, 30), width=1)
        name = rd.parent.name + "_" + rd.name + ".png"
        im.save(out / name)
        print(name, "surface cells", int((s > 0).sum() / SCALE / SCALE), "stuck cells", int((k > 0).sum() / SCALE / SCALE))


main()
