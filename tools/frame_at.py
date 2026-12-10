#!/usr/bin/env python3
"""Writes the frame of a recording nearest a time as a PNG (2x), optionally with a seam candidate drawn: for looking, with the Read tool.

usage: frame_at.py REC_DIR T_S OUT.png [--abs]      T_S: seconds from the first frame (the replay's clock); --abs: boot seconds
       frame_at.py REC_DIR T0 T1 STEP OUT_PREFIX     a series: OUT_PREFIX_<ms>.png every STEP seconds from T0 to T1
"""
import os
import sys

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from board_truth import Recording  # noqa: E402


def jpeg_at(rec, i):
    _, _, off, size, _ = rec.frames[i]
    rec._bin.seek(off)
    return cv2.imdecode(np.frombuffer(rec._bin.read(size), np.uint8), cv2.IMREAD_COLOR)


def nearest(rec, t):
    best = min(range(len(rec)), key=lambda i: abs(rec.t(i) - rec.t0 - t))
    return best


def write(rec, t, path, label=True):
    i = nearest(rec, t)
    img = jpeg_at(rec, i)
    img = cv2.resize(img, (img.shape[1] * 2 // 2 * 1, img.shape[0]), interpolation=cv2.INTER_AREA) if img.shape[1] > 700 else img
    if label:
        cv2.putText(img, "%s t=%.2f" % (rec.name, rec.t(i) - rec.t0), (4, 14), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 255, 255), 1)
    cv2.imwrite(path, img)
    return i


def main():
    a = sys.argv[1:]
    rec = Recording(a[0])
    if len(a) >= 5 and a[3].replace(".", "", 1).isdigit():
        t0, t1, step = float(a[1]), float(a[2]), float(a[3])
        t = t0
        while t <= t1 + 1e-9:
            write(rec, t, "%s_%06d.png" % (a[4], int(t * 1000)))
            t += step
        return
    t = float(a[1])
    if "--abs" in a:
        t -= rec.t0
    write(rec, t, a[2])


if __name__ == "__main__":
    main()
