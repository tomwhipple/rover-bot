#!/usr/bin/env python3
"""How much of the range the home marker's finds close per metre driven toward it (docs/2026-12-27-find-scale.md). Numbers only; no pictures, no simulator.

    find_scale.py --tables DIR [--bin build/roverslam/slam-home-marker] [--odom DIR] [--truth X Y] [--floor-start M] [-v] REC_DIR [REC_DIR ...]

DIR/<recording>.csv is slam-home-marker's --table of the recording (every frame, not only those the run looked at); a missing one is made with --bin.
A leg is a stretch of finds with the rover driving straight (over 0.05 m/s, under 12 deg/s) and the head within 5 degrees of ahead, no gap over 0.7 s, at
least 4 finds and 0.10 m nearer or farther. Its ratio is the slope of the find's distance (from the odometry's reference point) on the pose's distance from
the marker, the marker standing at the median of the places the leg's own finds give it: what the final leg's servo learns as its scale. The pose is the
recording's odom.csv, or --odom's DIR/<recording>.csv (slam-replay --odom). Finds over 0.25 m from the leg's marker are dropped.
--truth X Y (a twin's recording, its truth.csv two directories up as the go-home tests leave it, the marker's centre at X Y): the ratio is split into range closed per true
metre and pose travel per true metre.
"cut": how far the triangle's near side is below the picture's bottom edge, from the point direction the finds read; the floor begins --floor-start metres ahead
of the pan axis (0.613 on the old mast, 0.336 on the new head). Medians are over legs; the interval is a 95 % bootstrap over recordings, since the legs of one
recording are not independent.
"""
import argparse
import csv
import math
import pathlib
import subprocess
import sys

import numpy as np

PIVOT_M = 0.08      # the pan axis ahead of the reference point (HomeMarkerParams::pivot_ahead_m)
CORNER_M = 0.1732   # a corner of the 0.30 m triangle from its centre


def load_odom(path):
    with open(path) as f:
        g = list(csv.DictReader(f))
    t = np.array([int(r["t_ns"]) for r in g]) * 1e-9
    return t, np.array([float(r["x_mm"]) for r in g]) / 1e3, np.array([float(r["y_mm"]) for r in g]) / 1e3, np.unwrap(np.radians([float(r["heading_deg"]) for r in g]))


def load_finds(table, odom):
    t, x, y, h = odom
    out = []
    with open(table) as f:
        for r in csv.DictReader(f):
            if r["found"] != "1":
                continue
            at = float(r["t_s"])
            if not t[0] - 0.01 <= at <= t[-1] + 0.01:
                continue

            def d(z, at=at):
                return float(np.interp(at + 0.14, t, z) - np.interp(at - 0.14, t, z)) / 0.28

            fwd, left = float(r["det_fwd_m"]), float(r["det_left_m"])
            out.append({"t": at, "x": float(np.interp(at, t, x)), "y": float(np.interp(at, t, y)), "h": float(np.interp(at, t, h)), "v": math.hypot(d(x), d(y)),
                        "w": math.degrees(d(h)), "fwd": fwd, "left": left, "r": math.hypot(fwd, left), "size": float(r["scale"]), "pan": float(r["pan_deg"]),
                        "point": math.radians(float(r["point_dir_deg"])) if r["point_known"] == "1" else None})
    return out


def point_in_map(finds):
    """The point's direction in the pose's frame, from the finds that read it; None when fewer than 5 did."""
    a = [q["point"] + q["h"] for q in finds if q["point"] is not None]
    return math.atan2(np.mean(np.sin(a)), np.mean(np.cos(a))) if len(a) >= 5 else None


def cut_m(q, point, floor_start):
    pan = math.radians(q["pan"])

    def ahead(dx, dy):
        return (q["fwd"] - PIVOT_M + dx) * math.cos(pan) + (q["left"] + dy) * math.sin(pan)

    if point is None:
        return floor_start - (ahead(0, 0) - 0.13)  # the mean of a corner's and a side's
    a = [point - q["h"] + k * 2 * math.pi / 3 for k in range(3)]
    return floor_start - min(ahead(CORNER_M * math.cos(b), CORNER_M * math.sin(b)) for b in a)


def place(q):
    c, s = math.cos(q["h"]), math.sin(q["h"])
    return q["x"] + q["fwd"] * c - q["left"] * s, q["y"] + q["fwd"] * s + q["left"] * c


def legs(finds, floor_start, min_finds=4, min_travel=0.10):
    point = point_in_map(finds)
    groups: list[list[dict]] = []
    cur: list[dict] = []
    for q in finds:
        ok = q["v"] > 0.05 and abs(q["w"]) < 12 and abs(q["pan"]) < 5
        if cur and (not ok or q["t"] - cur[-1]["t"] > 0.7):
            groups.append(cur)
            cur = []
        if ok:
            cur.append(q)
    out = []
    for g in groups + [cur]:
        if not g:
            continue
        p = [place(q) for q in g]
        mx, my = float(np.median([a[0] for a in p])), float(np.median([a[1] for a in p]))
        g = [dict(q, pr=math.hypot(mx - q["x"], my - q["y"]), cut=cut_m(q, point, floor_start)) for q, a in zip(g, p) if math.hypot(a[0] - mx, a[1] - my) < 0.25]
        if usable(g, min_finds, min_travel):
            out.append(g)
    return out


def usable(g, min_finds=4, min_travel=0.08):
    return len(g) >= min_finds and max(q["pr"] for q in g) - min(q["pr"] for q in g) >= min_travel


def slope(g, on="pr"):
    return float(np.polyfit([q[on] for q in g], [q["r"] for q in g], 1)[0])


def summary(values, recs, n_boot=3000):
    v, r = np.array(values), np.array(recs)
    names, rng = np.unique(r), np.random.default_rng(0)
    b = [np.median(np.concatenate([v[r == u] for u in rng.choice(names, len(names))])) for _ in range(n_boot)]
    return {"legs": len(v), "recs": len(names), "median": float(np.median(v)), "lo": float(np.percentile(b, 2.5)), "hi": float(np.percentile(b, 97.5)),
            "p10": float(np.percentile(v, 10)), "p90": float(np.percentile(v, 90))}


def line(name, rows):
    if len(rows) < 3:
        return "  %-34s %d legs" % (name, len(rows))
    s = summary([a[1] for a in rows], [a[0] for a in rows])
    return "  %-34s %3d legs of %2d recordings: median %.2f (95 %% %.2f to %.2f), 10 to 90 %% of legs %.2f to %.2f" % (
        name, s["legs"], s["recs"], s["median"], s["lo"], s["hi"], s["p10"], s["p90"])


def add_truth(g, rec, centre):
    with open(rec / ".." / ".." / "truth.csv") as f:
        r = list(csv.DictReader(f))
    b, x, y = np.array([int(a["boot_ns"]) for a in r]) * 1e-9, [float(a["x"]) for a in r], [float(a["y"]) for a in r]
    for q in g:
        q["tx"], q["ty"] = float(np.interp(q["t"], b, x)), float(np.interp(q["t"], b, y))
        q["true"] = math.hypot(centre[0] - q["tx"], centre[1] - q["ty"])


def main():
    ap = argparse.ArgumentParser(description=(__doc__ or "").split("\n\n")[0])
    ap.add_argument("recs", nargs="+", type=pathlib.Path)
    ap.add_argument("--tables", type=pathlib.Path, required=True)
    ap.add_argument("--bin", help="slam-home-marker, to make a table that is missing")
    ap.add_argument("--odom", type=pathlib.Path, help="slam-replay's --odom files, in place of the recordings' own")
    ap.add_argument("--truth", nargs=2, type=float, metavar=("X", "Y"))
    ap.add_argument("--floor-start", type=float, default=0.613)
    ap.add_argument("-v", action="store_true", help="a line per leg")
    a = ap.parse_args()
    found = []
    for rec in a.recs:
        table = a.tables / (rec.name + ".csv")
        if not table.exists():
            if not a.bin:
                sys.exit("%s is missing and there is no --bin to make it" % table)
            subprocess.run([a.bin, str(rec), "--table", str(table)], check=True, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        odom = a.odom / (rec.name + ".csv") if a.odom else rec / "odom.csv"
        if not odom.exists():
            print("%s: no %s, left out" % (rec.name, odom))
            continue
        for g in legs(load_finds(table, load_odom(odom)), a.floor_start):
            if a.truth:
                add_truth(g, rec, a.truth)
            found.append((rec.name, g))
            if a.v:
                print("  %s %3d finds, %.2f to %.2f m, cut %+.2f to %+.2f, %.2f m/s, size x%.2f to x%.2f: %.2f" % (
                    rec.name, len(g), g[0]["pr"], g[-1]["pr"], g[0]["cut"], g[-1]["cut"], np.mean([q["v"] for q in g]), np.median([q["size"] for q in g[:3]]),
                    np.median([q["size"] for q in g[-3:]]), slope(g)))
    print("range closed per metre of the pose's travel")
    for name, keep in (("all finds", lambda q: True), ("the whole triangle in view", lambda q: q["cut"] < 0), ("3 cm or more cut off", lambda q: q["cut"] > 0.03)):
        part = [(n, [q for q in g if keep(q)]) for n, g in found]
        print(line(name, [(n, slope(g)) for n, g in part if usable(g)]))
    print(line("legs that get under 0.95 m", [(n, slope(g)) for n, g in found if min(q["pr"] for q in g) < 0.95]))
    if a.truth:
        t = [(n, g) for n, g in found if max(q["true"] for q in g) - min(q["true"] for q in g) >= 0.08]
        print("against the truth")
        print(line("range closed per true metre", [(n, slope(g, "true")) for n, g in t]))
        print(line("pose travel per true metre", [(n, math.hypot(g[0]["x"] - g[-1]["x"], g[0]["y"] - g[-1]["y"]) / math.hypot(g[0]["tx"] - g[-1]["tx"], g[0]["ty"] - g[-1]["ty"]))
                                                  for n, g in t]))


if __name__ == "__main__":
    main()
