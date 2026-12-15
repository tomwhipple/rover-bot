#!/usr/bin/env python3
"""The pose's travel against the twin's truth for a run or a replay (rover-bot#226, docs/2026-12-14-new-head-benchmarks.md).

    odom_vs_truth.py TRUTH_CSV ODOM_CSV [ODOM_CSV ...]

TRUTH_CSV is explore_run.py's truth.csv (boot_ns, x, y in metres), ODOM_CSV a recording's odom.csv or slam-replay's --odom file (t_ns, x_mm, y_mm).
Both are cut to the same time span (the odometry's), the path is the sum of the steps taken between samples 0.2 s apart (so the pose's noise at rest and the
truth's rounding do not count), and the ratio odometry / truth is what the filter reads of the travel: 1.0 is right, under 1 reads short. Read-only.
"""
import csv
import math
import sys

STEP_S = 0.2


def path(points):
    """points: [(t_s, x_m, y_m)] -> path length over samples at least STEP_S apart."""
    total, last = 0.0, None
    for t, x, y in points:
        if last is None:
            last = (t, x, y)
        elif t - last[0] >= STEP_S:
            total += math.hypot(x - last[1], y - last[2])
            last = (t, x, y)
    return total


def main():
    if len(sys.argv) < 3:
        print(__doc__)
        return 2
    truth = [(int(r["boot_ns"]) / 1e9, float(r["x"]), float(r["y"])) for r in csv.DictReader(open(sys.argv[1]))]
    for f in sys.argv[2:]:
        od = [(int(r["t_ns"]) / 1e9, float(r["x_mm"]) / 1000.0, float(r["y_mm"]) / 1000.0) for r in csv.DictReader(open(f))]
        t0, t1 = od[0][0], od[-1][0]
        tr = [p for p in truth if t0 <= p[0] <= t1]
        pt, po = path(tr), path(od)
        print("%s: truth path %.2f m, odometry path %.2f m, ratio %.2f" % (f, pt, po, po / pt if pt > 0 else float("nan")))
    return 0


if __name__ == "__main__":
    sys.exit(main())
