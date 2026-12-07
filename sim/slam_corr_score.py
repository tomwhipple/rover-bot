#!/usr/bin/env python3
"""The stations of a run's newest saved revision against the twin's truth: the pose the odometry gave each station, and the
pose the corrected graph gives it (docs/2026-12-06-live-corrections.md).

    slam_corr_score.py MAPS_DIR_OF_THE_RUN TRUTH_CSV

MAPS_DIR_OF_THE_RUN is `<maps-dir>/<map_id>` (the one directory in the run's --maps-dir). The map frame is the first truth row's pose
(the filter starts there). Prints one line per station and the mean and last errors, in metres and degrees. Standard library only.
"""
import csv
import math
import pathlib
import sys


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def main():
    mdir = pathlib.Path(sys.argv[1])
    revs = sorted(p for p in mdir.glob("rev-*") if not p.name.endswith(".tmp"))
    manifest = (revs[-1] / "manifest").read_text().splitlines()
    rows = [(int(r["boot_ns"]), float(r["x"]), float(r["y"]), float(r["yaw"])) for r in csv.DictReader(open(sys.argv[2]))]
    t0, x0, y0, h0 = rows[0]
    c, s = math.cos(-h0), math.sin(-h0)

    def truth_at(t):
        r = min(rows, key=lambda q: abs(q[0] - t))
        dx, dy = r[1] - x0, r[2] - y0
        return c * dx - s * dy, s * dx + c * dy, wrap(r[3] - h0)

    st, od = {}, {}
    matches = 0
    for ln in manifest:
        f = ln.split()
        if not f:
            continue
        if f[0] == "station":
            st[int(f[1])] = (float(f[2]), float(f[3]), float(f[4]), int(f[14]))
        elif f[0] == "odom":
            od[int(f[1])] = (float(f[2]), float(f[3]), float(f[4]))
        elif f[0] == "match" and f[9] == "0":
            matches += 1
    print("revision %s: %d stations, %d match edges kept" % (revs[-1].name, len(st), matches))
    sums = {"odom": [0.0, 0.0, 0], "map": [0.0, 0.0, 0]}
    last = {}
    for i in sorted(st):
        x, y, h, t = st[i]
        tx, ty, th = truth_at(t)
        e_map = (math.hypot(x - tx, y - ty), math.degrees(abs(wrap(h - th))))
        e_odo = None
        if i in od:
            ox, oy, oh = od[i]
            e_odo = (math.hypot(ox - tx, oy - ty), math.degrees(abs(wrap(oh - th))))
        print("  station %d: odometry %s, map %.3f m %.1f deg (true %.2f %.2f %.0f)" % (
            i, "%.3f m %.1f deg" % e_odo if e_odo else "-", e_map[0], e_map[1], tx, ty, math.degrees(th)))
        for k, e in (("odom", e_odo), ("map", e_map)):
            if e:
                sums[k][0] += e[0]
                sums[k][1] += e[1]
                sums[k][2] += 1
                last[k] = e
    for k in ("odom", "map"):
        n = sums[k][2]
        if n:
            print("%s: mean %.3f m %.1f deg over %d, last %.3f m %.1f deg" % (k, sums[k][0] / n, sums[k][1] / n, n, last[k][0], last[k][1]))


if __name__ == "__main__":
    main()
