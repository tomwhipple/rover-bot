#!/usr/bin/env python3
"""The ground-plane consistency cue on the seam classifier's candidates, over replayed recordings (docs/2026-12-10-floor-seam.md).

For each frame B of a recording in which the single-frame rules accepted a seam (SEAM in OUTDIR/<rec>/seam.csv), take the frame A that was taken 0.10 to 0.20 m
earlier along the heading (the replay's pose: dump.bin), fit the camera's motion on the NEAR floor of the same bands (cell rows 0..5) by tools/plane_motion.py's direct
method (half-size images, as the rover has them) and scan the translation scale s on the FAR cells (rows foot+2 .. foot+7). s = 1 is the floor plane.

usage: seam_motion.py OUTDIR REC_NAME [--every N] [--csv out.csv]
"""
import csv
import os
import sys

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import plane_motion as pm  # noqa: E402
from board_truth import Recording  # noqa: E402
from floor_dump_io import read_dump  # noqa: E402
from seam_study import load  # noqa: E402

REC_ROOT = os.path.expanduser("~/rover-data/recordings")
BAND_W, CELL_H = 8, 2


def grey_half(rec, i, hp=3.0):
    _, _, off, size, _ = rec.frames[i]
    rec._bin.seek(off)
    img = cv2.imdecode(np.frombuffer(rec._bin.read(size), np.uint8), cv2.IMREAD_COLOR)
    g = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
    g = cv2.resize(g, (g.shape[1] // 2, g.shape[0] // 2), interpolation=cv2.INTER_AREA).astype(np.float32)
    lo = cv2.GaussianBlur(g, (0, 0), 0.8)
    return lo - cv2.GaussianBlur(g, (0, 0), hp)


def cell_mask(shape, cells):
    """cells: list of (row, band) in the follower's grid (bottom aligned, 2 half pixels per row, 8 per band, x0 = 2 at 324 wide)."""
    h, w = shape
    x0 = (w - 40 * BAND_W) // 2
    m = np.zeros(shape, np.uint8)
    for r, b in cells:
        y1 = h - CELL_H * r
        y0 = y1 - CELL_H
        x = x0 + b * BAND_W
        m[max(0, y0):max(0, y1), x:x + BAND_W] = 255
    return m


def main():
    out_dir, name = sys.argv[1], sys.argv[2]
    every = int(sys.argv[sys.argv.index("--every") + 1]) if "--every" in sys.argv else 4
    csv_path = sys.argv[sys.argv.index("--csv") + 1] if "--csv" in sys.argv else None
    rec = Recording(os.path.join(REC_ROOT, name))
    pm.set_image(324, 243)
    frames, rows, bands = read_dump(os.path.join(out_dir, name, "dump.bin"))
    by_ms = {f["t_ms"]: k for k, f in enumerate(frames)}
    idx_of = {int(rec.frames[i][0] // 1000000): i for i in range(len(rec))}
    seam = load(os.path.join(out_dir, name, "seam.csv"))
    res = []
    n_done = 0
    for sf in seam:
        cands = [c for c in sf["cands"] if c["seam"]]
        if not cands or sf["ms"] not in by_ms:
            continue
        n_done += 1
        if n_done % every:
            continue
        k = by_ms[sf["ms"]]
        fb = frames[k]
        if abs(fb["pan"]) > 0.05 or fb["turn"] > 6:
            continue
        ka = None
        for j in range(k - 1, max(0, k - 60), -1):
            fa = frames[j]
            dx, dy = fb["x"] - fa["x"], fb["y"] - fa["y"]
            along = dx * np.cos(fb["heading"]) + dy * np.sin(fb["heading"])
            lat = -dx * np.sin(fb["heading"]) + dy * np.cos(fb["heading"])
            dh = np.degrees(np.arctan2(np.sin(fb["heading"] - fa["heading"]), np.cos(fb["heading"] - fa["heading"])))
            if along >= 0.10:
                if along <= 0.20 and abs(lat) < 0.04 and abs(dh) < 4.0 and abs(fa["pan"]) < 0.05:
                    ka = j
                break
        if ka is None:
            continue
        fa = frames[ka]
        if fa["t_ms"] not in idx_of or fb["t_ms"] not in idx_of:
            continue
        c = cands[0]
        ga = grey_half(rec, idx_of[fa["t_ms"]])
        gb = grey_half(rec, idx_of[fb["t_ms"]])
        # A's frame has its own feet: the cells that are the far side of B's line are not A's; use B's geometry shifted back by the travel: the region is
        # taken in A at the place B's far cells were seen from A (the floor points move by 'along' toward the camera), by warping B's cell polygon into A
        # with the plane model: simpler and equivalent for the test, the regions are taken in B and the pair is (B, A) with the motion reversed.
        # So: 'A' for the fit is the LATER frame B and 'B' the earlier A, travelling backwards by 'along'.
        near_cells, far_cells = [], []
        for b in range(c["b0"] + 1, c["b1"]):
            foot = int(fb["foot"][b])
            if foot < 1 or fb["state"][b] != 2:
                continue
            for r in range(0, 6):
                near_cells.append((r, b))
            for r in range(foot + 2, min(rows, foot + 8)):
                far_cells.append((r, b))
        if len(near_cells) < 20 or len(far_cells) < 20:
            continue
        mn = cell_mask(ga.shape, near_cells)
        mf = cell_mask(ga.shape, far_cells)
        along = (fb["x"] - fa["x"]) * np.cos(fb["heading"]) + (fb["y"] - fa["y"]) * np.sin(fb["heading"])
        near = pm.Region(gb, mn, 1)
        far = pm.Region(gb, mf, 1)
        p0 = [4.7, 0.0, -float(np.degrees(np.arctan2(np.sin(fb["heading"] - fa["heading"]), np.cos(fb["heading"] - fa["heading"])))), -float(along), 0.0]
        sd = [1.5, 1.0, 2.0, 0.04, 0.03]
        if "--nofit" in sys.argv:  # the pose's travel and a fixed pitch: nothing fitted
            p0[0] = float(sys.argv[sys.argv.index("--nofit") + 1])
            p, zn = np.array(p0), pm.score(near, ga, p0)
        else:
            p, zn = pm.fit(near, ga, p0, sd, [0.5, 0.5, 0.8, 0.02, 0.01])
        fs = pm.scan_s(far, ga, p)
        ns = pm.scan_s(near, ga, p)
        d_foot = float(np.median([c["xmin"], c["xmax"]]))
        r = dict(rec=name, t=(sf["ms"] - int(rec.frames[0][0] // 1000000)) / 1000.0, b0=c["b0"], b1=c["b1"], d_foot=d_foot, along=float(along), z_near=zn,
                 phi=p[0], fwd=-p[3], s_far=fs["s_best"], z_far=fs["z_best"], z_far_s1=fs["z_s1"], z_far_s0=fs["z_s0"], s_lo=fs["s_lo"], s_hi=fs["s_hi"],
                 s_near=ns["s_best"], n_far=len(far.u))
        res.append(r)
        print("%s t=%.1f b%d-%d foot %.2f along %.2f  near z %.2f phi %.1f fwd %.3f | far s %.2f [%.2f..%.2f] z %.2f (s1 %.2f s0 %.2f) n %d" % (
            name, r["t"], r["b0"], r["b1"], d_foot, along, zn, p[0], -p[3], fs["s_best"], fs["s_lo"], fs["s_hi"], fs["z_best"], fs["z_s1"], fs["z_s0"], len(far.u)))
    if csv_path and res:
        with open(csv_path, "a", newline="") as f:
            w = csv.DictWriter(f, fieldnames=list(res[0].keys()))
            if f.tell() == 0:
                w.writeheader()
            w.writerows(res)


if __name__ == "__main__":
    main()
