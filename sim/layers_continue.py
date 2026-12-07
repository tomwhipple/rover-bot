#!/usr/bin/env python3
"""A continued map, end to end, on the twin (rover-bot#44, docs/2026-12-07-layers-on-the-bus.md). Opt-in: `make layers-continued`.

Run 1 explores surfaces_lived and SAVES its map (roverslam --maps-dir); run 2 starts where run 1 ended (the twin is put at run 1's true last pose, so
the saved last pose is where the rover really is) with --continue-map and the explorer's box of run 1. Then:

  * what the continued map kept: run 1's layers (its --map-dump) against run 2's (cells equal, changed, new; the stuck marks halved on load);
  * the drive floors run 2 restored (its log) against run 1's last line;
  * a picture of run 2: occupancy, the surface layer (blue = low gain, green = high), the stuck layer (red), run 1's stuck marks as orange rings, the
    true patches (blue stiff lane, purple deep patch) and board (orange box), run 1's path (grey), run 2's path (red; its first 25 s thick magenta).

    layers_continue.py OUTDIR [SIM1_S [SIM2_S]]        (needs the repo's Python, mujoco, PIL, robo-control on PYTHONPATH, as explore_run.py)
"""
import csv
import json
import math
import pathlib
import re
import struct
import sys

import numpy as np

HERE = pathlib.Path(__file__).resolve().parent
REPO = HERE.parent
sys.path.insert(0, str(HERE))
import explore_run  # noqa: E402

CELL = 0.05
SCALE = 8
PATCHES = {"stiff": (-2.8, -1.4, -0.4, -0.6), "deep": (-2.0, 0.6, -1.2, 1.4)}
BOARD = (-1.60, -0.45, -1.54, 0.45)
START1 = (-1.0, -1.0, 90.0)   # facing north on the stiff lane


def tiles(d):
    out = {}
    for p in sorted(pathlib.Path(d).glob("tiles/t_*.bin")):
        b = p.read_bytes()
        if len(b) != 4116:
            continue
        tx, ty, rev = struct.unpack("<iiQ", b[:16])
        out[(tx, ty)] = (rev, np.frombuffer(b[16:16 + 4096], dtype=np.int8).reshape(64, 64))
    return out


def lookup(t, cx, cy):
    out = np.zeros(cx.shape, dtype=np.int16)
    for (tx, ty), (_, cells) in t.items():
        m = (cx // 64 == tx) & (cy // 64 == ty)
        out[m] = cells[cy[m] % 64, cx[m] % 64]
    return out


def compare(root):
    lines = []
    for layer in ("map", "map/surface", "map/stuck"):
        a, b = tiles(root / "run1" / layer), tiles(root / "run2" / layer)
        count = (lambda c: int((c != 0).sum())) if layer == "map" else (lambda c: int((c > 0).sum()))
        same = diff = only1 = only2 = halved = 0
        for k in set(a) | set(b):
            x = a[k][1] if k in a else np.zeros((64, 64), np.int8)
            y = b[k][1] if k in b else np.zeros((64, 64), np.int8)
            same += int(((x == y) & ((x != 0) | (y != 0))).sum())
            diff += int(((x != y) & (x != 0) & (y != 0)).sum())
            only1 += int(((x != 0) & (y == 0)).sum())
            only2 += int(((x == 0) & (y != 0)).sum())
            halved += int(((x > 0) & (y == (x + 1) // 2)).sum())
        lines.append("%-12s run 1: %d tiles %d cells; run 2: %d tiles %d cells; cells equal %d, changed %d, only in run 1 %d, only in run 2 %d%s" % (
            layer, len(a), sum(count(c) for _, c in a.values()), len(b), sum(count(c) for _, c in b.values()), same, diff, only1, only2,
            ("; run 1's marks at exactly half (rounded up) in run 2: %d" % halved) if layer == "map/stuck" else ""))
    return lines


def picture(root, dest, first_s=25.0):
    from PIL import Image, ImageDraw
    cont = json.load(open(root / "continue.json"))
    start = cont["start1"]
    r2 = root / "run2"
    occ, sur, stk = tiles(r2 / "map"), tiles(r2 / "map/surface"), tiles(r2 / "map/stuck")
    stk1 = tiles(root / "run1/map/stuck")
    room = explore_run.ROOM_A
    corners = [explore_run.to_start_frame(start, x, y) for x, y in ((room[0], room[1]), (room[2], room[1]), (room[2], room[3]), (room[0], room[3]))]
    x0, x1 = min(c[0] for c in corners) - 0.3, max(c[0] for c in corners) + 0.3
    y0, y1 = min(c[1] for c in corners) - 0.3, max(c[1] for c in corners) + 0.3
    w, h = int((x1 - x0) / CELL) * SCALE, int((y1 - y0) / CELL) * SCALE
    ys, xs = np.mgrid[0:h, 0:w]
    mx, my = x0 + (xs + 0.5) / SCALE * CELL, y1 - (ys + 0.5) / SCALE * CELL
    cx, cy = np.floor(mx / CELL).astype(int), np.floor(my / CELL).astype(int)
    o, s, k, k1 = lookup(occ, cx, cy), lookup(sur, cx, cy), lookup(stk, cx, cy), lookup(stk1, cx, cy)
    img = np.full((h, w, 3), 140, np.uint8)
    img[o <= -8] = (232, 232, 232)
    img[o >= 24] = (40, 40, 40)
    t = np.clip((s.astype(float) - 1) / 126.0, 0, 1)
    grip = np.stack([60 + 0 * t, 120 + 120 * t, 255 - 175 * t], -1)
    known = s > 0
    img[known] = (0.35 * img[known] + 0.65 * grip[known]).astype(np.uint8)
    kk = np.clip(k.astype(float) / 127.0, 0, 1)
    m = k > 0
    img[m] = (img[m] * (1 - 0.3 - 0.6 * kk[m, None]) + np.array([230, 20, 20]) * (0.3 + 0.6 * kk[m, None])).astype(np.uint8)
    im = Image.fromarray(img)
    dr = ImageDraw.Draw(im)

    def pix(x, y):
        return ((x - x0) / CELL * SCALE, (y1 - y) / CELL * SCALE)

    def box(b, colour, width=2):
        pts = [pix(*explore_run.to_start_frame(start, x, y)) for x, y in ((b[0], b[1]), (b[2], b[1]), (b[2], b[3]), (b[0], b[3]), (b[0], b[1]))]
        dr.line(pts, fill=colour, width=width)

    for yy, xx in np.argwhere(k1 > 0)[::3]:
        dr.ellipse((xx - 2, yy - 2, xx + 2, yy + 2), outline=(255, 140, 0))
    for name, b in PATCHES.items():
        box(b, (0, 90, 200) if name == "stiff" else (120, 0, 160))
    box(BOARD, (255, 140, 0), 3)
    rows = list(csv.DictReader(open(root / "run1" / "truth.csv")))
    dr.line([pix(*explore_run.to_start_frame(start, float(r["x"]), float(r["y"]))) for r in rows[::4]], fill=(150, 150, 150), width=1)
    rows = list(csv.DictReader(open(r2 / "truth.csv")))
    t0 = float(rows[0]["sim_t"])
    pts = [(float(r["sim_t"]) - t0, pix(*explore_run.to_start_frame(start, float(r["x"]), float(r["y"])))) for r in rows[::2]]
    dr.line([p for _, p in pts], fill=(220, 30, 30), width=1)
    dr.line([p for t_, p in pts if t_ <= first_s], fill=(220, 0, 220), width=4)
    im.save(dest)
    # how near run 2's path came to run 1's marks (map-frame metres)
    marks = [(float(x0 + (xx + 0.5) / SCALE * CELL), float(y1 - (yy + 0.5) / SCALE * CELL)) for yy, xx in np.argwhere(k1 > 0)]
    near = min((math.hypot(mx_ - (px / SCALE * CELL + x0), my_ - (y1 - py / SCALE * CELL)) for _, (px, py) in pts for mx_, my_ in marks), default=float("nan"))
    return near


def main():
    out = pathlib.Path(sys.argv[1])
    sim1 = float(sys.argv[2]) if len(sys.argv) > 2 else 240.0
    sim2 = float(sys.argv[3]) if len(sys.argv) > 3 else 100.0
    maps = out / "maps"
    maps.mkdir(parents=True, exist_ok=True)
    common = dict(world="surfaces_lived", roverd=str(REPO / "build/roverd/roverd"), roverslam=str(REPO / "build/roverslam/roverslam"),
                  lib=str(REPO / "build/librover_core.so"), wall_limit_s=2400.0, sensors="gyro", maps_dir=str(maps))
    box1 = explore_run.box_in_start_frame(START1)
    explore_run.run_explore("run1", out, start=START1, sim_limit_s=sim1, **common)
    last = list(csv.DictReader(open(out / "run1" / "truth.csv")))[-1]
    end = (float(last["x"]), float(last["y"]), math.degrees(float(last["yaw"])))
    print("run 1 ended at world pose x %.3f y %.3f yaw %.1f deg" % end, flush=True)
    # the explorer's box is in the map's frame, which a continued map keeps: run 1's own
    explore_run.run_explore("run2", out, start=end, sim_limit_s=sim2, box=box1, slam_extra=("--continue-map",), **common)
    json.dump(dict(start1=START1, end1=end, box1=box1), open(out / "continue.json", "w"))
    for line in compare(out):
        print(line)
    for r in ("run1", "run2"):
        text = (out / r / "roverslam.log").read_text()
        for pat in (r"continuing map[^\n]*", r"drive floors from map[^\n]*", r"floors fwd[^\n]*"):
            for m in re.finditer(pat, text):
                print("%s: %s" % (r, m.group(0)[:300]))
    near = picture(out, out / "continued.png")
    print("picture: %s; run 2's path came within %.2f m of a stuck mark of run 1" % (out / "continued.png", near))


if __name__ == "__main__":
    main()
