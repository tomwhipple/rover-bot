#!/usr/bin/env python3
"""The range at which the home triangle was first seen, from the recordings of sim/home_runs.py --record (rover-bot#226, docs/2026-12-14-new-head-benchmarks.md).

    home_first_seen.py HOME_RUNS_OUT [HOME_RUNS_OUT ...]      each holds rec-seedN/<one directory per roverslam start>/home.csv

For every run: per recording (the exploring run's, then Go home's) the rows of home.csv (a row per detection: the detector's range from the lens, in metres), the first
row's range, the nearest and the farthest. A detection is a row whatever its note ("blurred" rows are detections the fix did not use). Read-only.
"""
import csv
import glob
import os
import re
import sys


def runs(out):
    for rec in sorted(glob.glob(os.path.join(out, "rec-seed*"))):
        m = re.search(r"rec-seed(\d+)", rec)
        seed = m.group(1) if m else "?"
        for d in sorted(glob.glob(os.path.join(rec, "*", "home.csv"))):
            rows = list(csv.DictReader(open(d)))
            rng = [float(r["range_m"]) for r in rows if r.get("range_m")]
            used = [float(r["range_m"]) for r in rows if r.get("range_m") and r.get("applied") == "1"]
            yield seed, os.path.basename(os.path.dirname(d)), rng, used


def main():
    print("run\tseed\trecording\trows\tfirst_m\tnearest_m\tfarthest_m\tfix_rows\tfix_nearest_m\tfix_farthest_m")
    for out in sys.argv[1:]:
        for seed, rec, rng, used in runs(out):
            f = lambda v, fn: "%.2f" % fn(v) if v else "-"  # noqa: E731
            print("\t".join([os.path.basename(out.rstrip("/")), seed, rec, str(len(rng)), "%.2f" % rng[0] if rng else "-", f(rng, min), f(rng, max), str(len(used)),
                             f(used, min), f(used, max)]))
    return 0


if __name__ == "__main__":
    sys.exit(main())
