#!/usr/bin/env python3
"""Contact sheets of the labelled floor set for the eye check (rover-bot#123): a random sample of one class, each tile the half-size frame with the patch
boxed in yellow and a caption (number, recording, time, distance, y cu cv t of the patch).

usage: floor_set_sheets.py TABLE.npz OUTDIR CLASS N [--seed S] [--per-sheet 20] [--surface lab|hallway] [--light sun|shade|wb|normal]
CLASS is floor, foot, nofloor or horizon. Writes OUTDIR/<class>_<k>.png and prints the sample's table so that a verdict can be written down per number.
"""
import argparse
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from floor_set_images import Frames, patch_rect, sheet, tile  # noqa: E402
from floor_set_lib import read_dump  # noqa: E402

RECS = os.path.expanduser("~/rover-data/recordings")
CLASSES = {"floor": 0, "foot": 1, "nofloor": 2, "horizon": 3}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("table")
    ap.add_argument("outdir")
    ap.add_argument("cls")
    ap.add_argument("n", type=int)
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--per-sheet", type=int, default=20)
    ap.add_argument("--surface")
    ap.add_argument("--light")
    ap.add_argument("--dumpdir", default="build/fd")
    ap.add_argument("--start-number", type=int, default=1)
    a = ap.parse_args()
    z = np.load(a.table)
    d = {k: z[k] for k in z.files}
    m = d["kind"] == CLASSES[a.cls]
    if a.surface:
        m &= d["surface"] == a.surface
    if a.light:
        light = np.load(a.table.replace(".npz", "_light.npy"))
        m &= light == a.light
    idx = np.nonzero(m)[0]
    rng = np.random.RandomState(a.seed)
    pick = rng.permutation(idx)[: a.n]
    os.makedirs(a.outdir, exist_ok=True)
    geoms = {}
    frames = {}
    tiles = []
    k = 0
    for j, i in enumerate(pick):
        rec = str(d["rec"][i])
        if rec not in geoms:
            geoms[rec] = read_dump(os.path.join(a.dumpdir, rec + ".fdmp"))[0]
            frames[rec] = Frames(os.path.join(RECS, rec))
        g = geoms[rec]
        half = frames[rec].half(int(d["t_ns"][i]))
        if half is None:
            continue
        med = np.median(d["cells"][i], axis=1).astype(int)
        if d["kind"][i] == 3:
            x0 = g["x0"] + int(d["b0"][i]) * g["band_w"]
            y0 = int(d["y_top"][i])
            rect = (x0, y0, x0 + 4 * g["band_w"], y0 + 6)
        else:
            rect = patch_rect(g, int(d["r0"][i]), int(d["b0"][i]))
        num = a.start_number + j
        cap = "#%d %s %.1fs x%.2f y%d u%d v%d t%d" % (num, rec[-6:], d["t_ns"][i] / 1e9 % 10000, d["gx"][i], med[0], med[1], med[2], med[3])
        tiles.append(tile(half, rect, cap, scale=0.8))
        if len(tiles) == a.per_sheet:
            sheet(tiles, 5, os.path.join(a.outdir, "%s_%d.png" % (a.cls, k)))
            tiles, k = [], k + 1
    if tiles:
        sheet(tiles, 5, os.path.join(a.outdir, "%s_%d.png" % (a.cls, k)))
    print("sample of", a.cls, "indices", list(map(int, pick[:5])), "...")


if __name__ == "__main__":
    main()
