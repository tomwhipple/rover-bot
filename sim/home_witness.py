#!/usr/bin/env python3
"""The home marker's sightings as a witness of a filter setting (docs/2026-12-12-drive-scale.md section 5). Numbers only; no pictures.

    home_witness.py REC_ROOT OUT_DIR TAG [TAG ...]

Each real recording's home.csv has the marker's sightings: the marker's offset from the rover (fwd_m, left_m) and the pose the live filter had (pose_x_m,
pose_y_m, pose_h_deg), and the point the sighting puts the map's origin at is `tri = pose + R(heading) (fwd, left)`; its distance from (0, 0) is the fix's
size (implied_err_m). Here the pose is replaced by the replay's: the recording's first pose (the live map frame at its start) composed with the replay's
displacement from its start (OUT_DIR/<recording>-<TAG>-odom.csv, tools/home_witness.sh), and the size is |tri| again. The replay applies no home fix, so the
size is what the sighting would have shown with no fix applied in that recording since its start; the TAGs are compared with each other on the same sightings.
Prints, per TAG: the number of sightings, the median size, the share over 0.2 m, and the mean. Sightings whose recorded size is over 3 m are left out (a
bad detection). Standard library only."""
import csv
import math
import pathlib
import statistics
import sys


def load_odom(path):
    rows = list(csv.DictReader(open(path)))
    return [(int(r["t_ns"]), float(r["x_mm"]) / 1000.0, float(r["y_mm"]) / 1000.0, math.radians(float(r["heading_deg"]))) for r in rows]


def at(rows, t):
    """The row nearest in time (the rows are in time order)."""
    lo, hi = 0, len(rows) - 1
    while lo < hi:
        mid = (lo + hi) // 2
        if rows[mid][0] < t:
            lo = mid + 1
        else:
            hi = mid
    if lo > 0 and abs(rows[lo - 1][0] - t) < abs(rows[lo][0] - t):
        lo -= 1
    return rows[lo]


def sizes(root, out, tag):
    res, per_rec = [], {}
    for d in sorted(pathlib.Path(root).glob("2026121*")):
        f = pathlib.Path(out) / ("%s-%s-odom.csv" % (d.name, tag))
        if not f.exists() or not (d / "home.csv").exists() or not (d / "odom.csv").exists():
            continue
        rec, rep = load_odom(d / "odom.csv"), load_odom(f)
        if not rec or not rep:
            continue
        _, x0, y0, h0 = rec[0]
        _, rx0, ry0, rh0 = rep[0]
        mine = []
        for r in csv.DictReader(open(d / "home.csv")):
            if not r["implied_err_m"] or float(r["implied_err_m"]) > 3.0:
                continue
            _, rx, ry, rh = at(rep, int(r["t_ns"]))
            # the replay's displacement from its start, in the start's frame, then onto the live map's pose at the recording's start
            dx, dy = rx - rx0, ry - ry0
            c, s = math.cos(-rh0), math.sin(-rh0)
            lx, ly = c * dx - s * dy, s * dx + c * dy
            c, s = math.cos(h0), math.sin(h0)
            px, py, ph = x0 + c * lx - s * ly, y0 + s * lx + c * ly, h0 + (rh - rh0)
            fwd, left = float(r["fwd_m"]), float(r["left_m"])
            tx, ty = px + math.cos(ph) * fwd - math.sin(ph) * left, py + math.sin(ph) * fwd + math.cos(ph) * left
            mine.append(math.hypot(tx, ty))
        res += mine
        per_rec[d.name] = mine
    return res, per_rec


def main():
    root, out, tags = sys.argv[1], sys.argv[2], sys.argv[3:]
    for tag in tags:
        res, _ = sizes(root, out, tag)
        if not res:
            print("%-10s no sightings" % tag)
            continue
        print("%-10s sightings %4d  median %.3f m  over 0.2 m %4.1f %%  over 0.5 m %4.1f %%  mean %.3f m" %
              (tag, len(res), statistics.median(res), 100.0 * sum(1 for v in res if v > 0.2) / len(res), 100.0 * sum(1 for v in res if v > 0.5) / len(res),
               statistics.fmean(res)))


if __name__ == "__main__":
    main()
