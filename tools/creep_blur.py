#!/usr/bin/env python3
"""Frame sharpness against the rover's speed, for the creeping probe (docs/2026-12-10-seam-probe.md).

usage: creep_blur.py REC [REC...]
Per recording: the variance of the Laplacian of the frame's lower half (the floor), grouped by the measured speed (odom.csv meas_v_mps, |v|) and
turn rate at the frame, as median and 10th percentile per group. A higher number is a sharper frame. Frames while |w| > 30 deg/s are the camera layer's
'blur (turning)' ones and are listed apart.
"""
import csv
import os
import sys

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from board_truth import Recording  # noqa: E402

BINS = [(0.0, 0.01), (0.01, 0.04), (0.04, 0.07), (0.07, 0.11), (0.11, 0.16), (0.16, 1.0)]


def main():
    for path in sys.argv[1:]:
        rec = Recording(path)
        t, v, w = [], [], []
        with open(os.path.join(path, "odom.csv")) as f:
            for r in csv.DictReader(f):
                t.append(int(r["t_ns"]) / 1e9)
                v.append(abs(float(r["meas_v_mps"])))
                w.append(abs(float(r["w_dps"])))
        t = np.array(t)
        v = np.array(v)
        w = np.array(w)
        groups = {b: [] for b in BINS}
        turning = []
        for i in range(0, len(rec), 2):
            k = int(np.searchsorted(t, rec.t(i)))
            if k <= 0 or k >= len(t):
                continue
            # speed averaged over the half second before the frame (the exposure's neighbourhood)
            lo = int(np.searchsorted(t, rec.t(i) - 0.5))
            sp = float(np.mean(v[lo:k + 1]))
            wr = float(np.mean(w[lo:k + 1]))
            try:
                g = rec.gray(i)
            except cv2.error:
                continue
            sharp = float(cv2.Laplacian(g[g.shape[0] // 2:, :], cv2.CV_64F).var())
            if wr > 30:
                turning.append(sharp)
                continue
            for b in BINS:
                if b[0] <= sp < b[1]:
                    groups[b].append(sharp)
        print(os.path.basename(path.rstrip("/")))
        for b in BINS:
            a = groups[b]
            if len(a) >= 5:
                print("  speed %.2f-%.2f m/s: %4d frames, sharpness median %6.1f  p10 %6.1f" % (b[0], b[1], len(a), np.median(a), np.percentile(a, 10)))
        if turning:
            print("  turning over 30 deg/s: %4d frames, median %6.1f" % (len(turning), np.median(turning)))


if __name__ == "__main__":
    main()
