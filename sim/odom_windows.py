#!/usr/bin/env python3
"""The pose's travel against the twin's truth in windows of time (rover-bot#226, docs/2026-12-14-new-head-benchmarks.md, 2026-12-15 section 6).

    odom_windows.py TRUTH_CSV ODOM_CSV [SECONDS]

TRUTH_CSV is explore_run.py's truth.csv (boot_ns, sim_t, x, y in metres), ODOM_CSV a recording's odom.csv (t_ns, index, dt_ms, x_mm, y_mm). Both are cut to the
same time span, resampled every 0.2 s, and the path of each is summed per window (default 5 s): a window where the truth moves and the pose does not shows where
the filter lost the motion (sim/odom_vs_truth.py gives the whole run's ratio). Read-only.
"""
import csv
import math
import sys

STEP_S = 0.2


def load(path, xcol, ycol, xy_scale):
    rows = []
    with open(path) as f:
        r = csv.reader(f)
        next(r)
        for row in r:
            rows.append((float(row[0]) * 1e-9, float(row[xcol]) * xy_scale, float(row[ycol]) * xy_scale))
    return rows


def resample(rows, t0, t1):
    out, i, t = [], 0, t0
    while t <= t1:
        while i + 1 < len(rows) and rows[i + 1][0] <= t:
            i += 1
        out.append((t, rows[i][1], rows[i][2]))
        t += STEP_S
    return out


def main():
    if len(sys.argv) < 3:
        print(__doc__)
        return 2
    truth = load(sys.argv[1], 2, 3, 1.0)
    odom = load(sys.argv[2], 3, 4, 1e-3)
    win = float(sys.argv[3]) if len(sys.argv) > 3 else 5.0
    t0, t1 = max(truth[0][0], odom[0][0]), min(truth[-1][0], odom[-1][0])
    a, b = resample(truth, t0, t1), resample(odom, t0, t1)
    n = int(win / STEP_S)
    for k in range(0, len(a) - n, n):
        pt = sum(math.hypot(a[j + 1][1] - a[j][1], a[j + 1][2] - a[j][2]) for j in range(k, k + n))
        po = sum(math.hypot(b[j + 1][1] - b[j][1], b[j + 1][2] - b[j][2]) for j in range(k, k + n))
        ratio = "%.2f" % (po / pt) if pt > 0.05 else "-"
        print("t %5.1f-%5.1f s  truth %.2f m  pose %.2f m  ratio %s" % (a[k][0] - t0, a[k + n][0] - t0, pt, po, ratio))
    return 0


if __name__ == "__main__":
    sys.exit(main())
