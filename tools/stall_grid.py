#!/usr/bin/env python3
"""The stall rule's two numbers over the whole set: a drive leg that has made no `mark` metres of new ground for `wait` seconds
while the command level is at least `level`. For each pair, how many drive legs of the set would have been stopped (the
incident's leg and the 12-10 desk-leg leg named apart), and how long before the surge the incident would have been stopped.

usage: python3 -I tools/stall_grid.py [--mark 0.02]
"""
import argparse
import glob
import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import stall_survey as S  # noqa: E402

SURGE_T = 614.45  # 20261211-163525: the roll goes 4 to 13 degrees between 614.45 and 614.65


def trigger_time(d, i, j, wait, level, mark_m):
    t, x, y, c = d["t_s"], d["x"], d["y"], d["cmd_lin"]
    mx, my, mt = x[i], y[i], t[i]
    for k in range(i, j + 1):
        if not c[k] > 0:
            mx, my, mt = x[k], y[k], t[k]
            continue
        if math.hypot(x[k] - mx, y[k] - my) >= mark_m:
            mx, my, mt = x[k], y[k], t[k]
        if t[k] - mt >= wait and c[k] >= level:
            return t[k]
    return None


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--root", default=os.path.expanduser("~/rover-data/recordings"))
    ap.add_argument("--days", nargs="*", default=["20261209", "20261210", "20261211"])
    ap.add_argument("--mark", type=float, default=0.02)
    a = ap.parse_args()
    legs = []
    for day in a.days:
        for rec in sorted(glob.glob(os.path.join(a.root, day + "-*"))):
            r = S.legs_of(rec)
            if not r:
                continue
            d, ls = r
            for (i, j) in ls:
                legs.append((os.path.basename(rec), d, i, j))
    print("drive legs: %d" % len(legs))
    print("wait_s level | normal legs stopped (not the incident's) | incident: fires at, s before the surge (%.2f) | which normal legs" % SURGE_T)
    for wait in (0.4, 0.6, 0.8, 1.0, 1.2):
        for level in (0.0, 0.5, 0.55, 0.6, 0.65):
            normal = []
            inc = None
            for (name, d, i, j) in legs:
                tt = trigger_time(d, i, j, wait, level, a.mark)
                if tt is None:
                    continue
                if name == "20261211-163525" and d["t_s"][i] > 600:
                    inc = tt
                else:
                    normal.append("%s@%.0f" % (name[-13:], tt))
            print("%4.1f  %4.2f | %3d | %s | %s" % (wait, level, len(normal), "%.2f (%.2f s before)" % (inc, SURGE_T - inc) if inc is not None else "never",
                                                    " ".join(normal[:6]) + (" ..." if len(normal) > 6 else "")))


if __name__ == "__main__":
    main()
