#!/usr/bin/env python3
"""One line per twin run: heading error at the end against the twin's truth, position error,
whether the pose was declared LOST (flags bit 3, at the end and at any time), coverage.

python3 -I tools/nogyro_twin_rows.py DIR [DIR ...]   (DIR is an explore-run output directory
holding trace.csv, truth.csv and result.json)
"""
import csv
import json
import math
import os
import sys


def wrap(a):
    while a > math.pi:
        a -= 2 * math.pi
    while a < -math.pi:
        a += 2 * math.pi
    return a


def last_row(path):
    last = None
    with open(path, newline="") as f:
        rd = csv.reader(f)
        next(rd)
        for r in rd:
            last = r
    return last


def first_row(path):
    with open(path, newline="") as f:
        rd = csv.reader(f)
        next(rd)
        return next(rd)


def row(d):
    tr = list(csv.reader(open(os.path.join(d, "trace.csv"), newline="")))[1:]
    tr = [r for r in tr if len(r) > 7]
    truth = last_row(os.path.join(d, "truth.csv"))
    res = json.load(open(os.path.join(d, "result.json")))
    fin = tr[-1]
    x, y, th = float(fin[2]), float(fin[3]), float(fin[4])
    t0row = first_row(os.path.join(d, "truth.csv"))
    # the filter's map starts at its own origin; the twin's truth starts at --start
    tx, ty = float(truth[2]) - float(t0row[2]), float(truth[3]) - float(t0row[3])
    tyaw = float(truth[4]) - float(t0row[4])
    herr = math.degrees(wrap(th - tyaw))
    perr = math.hypot(x - tx, y - ty)
    lost_end = int(fin[7]) & 8 != 0
    first_lost = None
    t0 = float(tr[0][0])
    for r in tr:
        if int(r[7]) & 8:
            first_lost = float(r[0]) - t0
            break
    cov = (res.get("final") or {}).get("coverage", res.get("coverage"))
    return "%s | heading err %+.1f deg | position err %.2f m | LOST at end %s, first at %s | coverage %s | sim %.0f s" % (
        os.path.basename(d.rstrip("/")), herr, perr, "yes" if lost_end else "no",
        "-" if first_lost is None else "%.0f s" % first_lost,
        "-" if cov is None else "%.1f %%" % (100 * cov), res.get("sim_end", 0))


for d in sys.argv[1:]:
    try:
        print(row(d))
    except (OSError, ValueError, KeyError, IndexError) as e:
        print("%s: %s" % (d, e))
