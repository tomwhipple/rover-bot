#!/usr/bin/env python3
"""The floor follower's cell features up one image band of a recorded frame (rover-bot#123, docs/2026-12-09-camera-stops-real.md).

usage: python3 -I tools/floor_cells.py REC_DIR FRAME_MS BAND [BAND...]      (needs numpy and PIL: robo-control's venv python)

FRAME_MS is the frame's sensor time in milliseconds on the boot clock (the "F" lines of `slam-replay --range-csv`). For each band prints, from the
nearest cell row up, the cell's y (4 x luma), cu, cv, t as floor_follower.hpp makes them (from a 2 x 2 box of the full frame, not the DCT's half
scale: close, not bit for bit), and its distance from the prototype taken as the mean of the nearest 8 rows, so that which of the follower's
tests (in the model, a step from the reference, the drift from where the band began) a cell fails can be read.
"""
import io
import struct
import sys

import numpy as np
from PIL import Image

BAND_W, CELL_H = 8, 2


def frame_jpeg(rec, ms):
    idx = open(rec + "/frames.idx", "rb").read()
    n = len(idx) // 32
    best = None
    for k in range(n):
        boot, arr, off, size = struct.unpack_from("<qqQQ", idx, 32 * k)
        d = abs(boot // 1000000 - ms)
        if best is None or d < best[0]:
            best = (d, off, size, k)
    if best is None or best[0] > 40:
        raise SystemExit("no frame near %d ms" % ms)
    with open(rec + "/frames.bin", "rb") as f:
        f.seek(best[1])
        return f.read(best[2]), best[3]


def features(im):
    rgb = np.asarray(im.convert("RGB"), dtype=np.float64)
    h2, w2 = rgb.shape[0] // 2, rgb.shape[1] // 2
    half = rgb[: h2 * 2, : w2 * 2].reshape(h2, 2, w2, 2, 3).mean(axis=(1, 3))
    return half


def cells(half):
    h, w, _ = half.shape
    bands = min(48, w // BAND_W)
    x0 = (w - bands * BAND_W) // 2
    rows = h // CELL_H
    out = np.zeros((rows, bands, 4))
    for r in range(rows):
        y1 = h - CELL_H * r
        y0 = y1 - CELL_H
        if y0 < 0:
            out = out[:r]
            break
        for b in range(bands):
            c = half[y0:y1, x0 + b * BAND_W: x0 + (b + 1) * BAND_W]
            R, G, B = c[..., 0].mean(), c[..., 1].mean(), c[..., 2].mean()
            Y = (77 * R + 150 * G + 29 * B) / 256.0
            cu = 256.0 * (B - Y) / (Y + 24.0)
            cv = 256.0 * (R - Y) / (Y + 24.0)
            t = 4.0 * np.abs(np.diff(c[..., 1], axis=1)).mean()
            out[r, b] = (4.0 * Y, cu, cv, t)
    return out


def main():
    rec, ms = sys.argv[1], int(sys.argv[2])
    jpeg, k = frame_jpeg(rec, ms)
    im = Image.open(io.BytesIO(jpeg))
    c = cells(features(im))
    print("frame %d of %s, %dx%d, %d rows x %d bands" % (k, rec.rstrip("/").split("/")[-1], im.size[0], im.size[1], c.shape[0], c.shape[1]))
    for b in [int(x) for x in sys.argv[3:]]:
        q = c[:8, b].mean(axis=0)
        print("band %d  prototype (mean of rows 0..7): y %.0f cu %.0f cv %.0f t %.0f   (drift limits: y 100, c 24, t 80)" % (b, *q))
        print("  row   y   dy   cu  dcu   cv  dcv    t   dt")
        for r in range(0, min(c.shape[0], 48), 2):
            y, cu, cv, t = c[r, b]
            print("  %3d %4.0f %4.0f %4.0f %4.0f %4.0f %4.0f %4.0f %4.0f" % (r, y, y - q[0], cu, cu - q[1], cv, cv - q[2], t, t - q[3]))


if __name__ == "__main__":
    main()
