#!/usr/bin/env python3
"""Drive level against measured speed on the carpet, from explore-trace.csv (docs/2026-12-10-seam-probe.md).

usage: level_speed.py TRACE.csv [TRACE.csv...]
Rows while driving forward (cmd_lin > 0, |cmd_ang| < 0.05): per cmd_lin bin the number of rows, the share of them with |v| above 2 cm/s (moving) and the
median speed of the moving ones. cmd_lin is the level the breakaway controller applied (0..1 magnitude of the full wheel drive; breakaway cap forward 0.80).
"""
import csv
import sys

import numpy as np


def main():
    lv, vv = [], []
    for p in sys.argv[1:]:
        with open(p) as f:
            for r in csv.DictReader(f):
                try:
                    c, a, v = float(r["cmd_lin"]), float(r["cmd_ang"]), abs(float(r["v"]))
                except (ValueError, KeyError):
                    continue
                if c > 0 and abs(a) < 0.05:
                    lv.append(c)
                    vv.append(v)
    lv = np.array(lv)
    vv = np.array(vv)
    print("%d rows driving forward" % len(lv))
    edges = [0.0, 0.05, 0.1, 0.15, 0.2, 0.25, 0.3, 0.4, 0.5, 0.6, 0.8, 1.01]
    for lo, hi in zip(edges[:-1], edges[1:]):
        m = (lv >= lo) & (lv < hi)
        if m.sum() < 20:
            continue
        mov = m & (vv > 0.02)
        print("  level %.2f-%.2f: %6d rows, moving %5.1f %%, median speed of the moving %.3f m/s" % (
            lo, hi, m.sum(), 100.0 * mov.sum() / m.sum(), float(np.median(vv[mov])) if mov.any() else 0.0))


if __name__ == "__main__":
    main()
