#!/usr/bin/env python3
"""The home marker's finds and fixes against the twin's ground truth (rover-bot#149, the parking error).

    home_truth_join.py RUN_OUTDIR RECORD_DIR [--start X Y H]

RUN_OUTDIR holds the twin's truth.csv (console_run.Chain's out/chain); RECORD_DIR the run's recording with roverslam's home.csv (a row per find) and
home-fixes.csv (a row per fix). For every find: the pose the rover believed (map frame), the true pose then (the twin's, in the map frame: the start
pose is the map's origin frame, the triangle's centroid at (0, 0)), the believed minus the true, and the marker measurement's error in the rover frame:
where the triangle truly is against what the find read (forward, left, range, bearing). Per fix: the move it made and the believed-minus-true pose before
and after it. Read-only.
"""
import argparse
import csv
import math
import pathlib
import sys

import numpy as np


def load_truth(path):
    rows = list(csv.DictReader(open(path)))
    boot = np.array([int(r["boot_ns"]) for r in rows], dtype=np.float64)
    arr = {k: np.array([float(r[k]) for r in rows]) for k in ("sim_t", "x", "y", "yaw")}
    arr["boot"] = boot
    return arr


def true_at(tr, t_ns, start):
    x = float(np.interp(t_ns, tr["boot"], tr["x"]))
    y = float(np.interp(t_ns, tr["boot"], tr["y"]))
    yaw = float(np.interp(t_ns, tr["boot"], tr["yaw"]))
    sx, sy, sh = start
    c, s = math.cos(-math.radians(sh)), math.sin(-math.radians(sh))
    dx, dy = x - sx, y - sy
    return c * dx - s * dy, s * dx + c * dy, math.degrees(yaw) - sh


def wrap(d):
    return (d + 180.0) % 360.0 - 180.0


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("outdir")
    ap.add_argument("record")
    ap.add_argument("--start", nargs=3, type=float, default=[-1.1, 0.0, 0.0])
    ap.add_argument("--from-t", type=float, default=0.0, help="only finds after this sim time, s")
    a = ap.parse_args()
    tr = load_truth(pathlib.Path(a.outdir) / "truth.csv")
    rec = pathlib.Path(a.record)
    print("finds: t_s  est(x y h)  true(x y h)  est-true(dx dy dh)  | read(fwd left rng)  true(fwd left rng)  err(fwd left rng bearing_deg) | sharp fix applied note")
    for r in csv.reader(open(rec / "home.csv")):
        if not r or not r[0].lstrip("-").isdigit():
            continue
        t_ns = int(r[0])
        fwd, left, rng = float(r[1]), float(r[2]), float(r[3])
        ex, ey, eh = float(r[6]), float(r[7]), float(r[8])
        sharp, fix_id, applied, note = r[14], r[15], r[16], r[17] if len(r) > 17 else ""
        tx, ty, th = true_at(tr, t_ns, a.start)
        t_s = float(np.interp(t_ns, tr["boot"], tr["sim_t"]))
        if t_s < a.from_t:
            continue
        # where the triangle truly is in the rover's frame (the true pose, the triangle at the map origin)
        c, s = math.cos(math.radians(-th)), math.sin(math.radians(-th))
        tf, tl = c * (0 - tx) - s * (0 - ty), s * (0 - tx) + c * (0 - ty)
        trng = math.hypot(tf, tl)
        bearing_err = wrap(math.degrees(math.atan2(left, fwd) - math.atan2(tl, tf)))
        print("%7.1f  est %6.3f %6.3f %6.1f  true %6.3f %6.3f %6.1f  d %6.3f %6.3f %5.1f | read %5.3f %6.3f %5.3f  true %5.3f %6.3f %5.3f  err %6.3f %6.3f %6.3f %5.1f | %s %s %s %s"
              % (t_s, ex, ey, eh, tx, ty, th, ex - tx, ey - ty, wrap(eh - th), fwd, left, rng, tf, tl, trng, fwd - tf, left - tl, rng - trng, bearing_err,
                 sharp, fix_id, applied, note))
    print("fixes: id t_s applied_s  err gate  move(dx dy dturn)  n_finds heading applied")
    for r in csv.reader(open(rec / "home-fixes.csv")):
        if not r or not r[0].isdigit():
            continue
        t_s = float(np.interp(int(r[1]), tr["boot"], tr["sim_t"]))
        ta = float(np.interp(int(r[2]), tr["boot"], tr["sim_t"])) if int(r[2]) else 0.0
        print("  %s %7.1f %7.1f  err %s gate %s  move %s %s %s  n %s heading %s applied %s" % (r[0], t_s, ta, r[3], r[4], r[5], r[6], r[7], r[12], r[14], r[15]))
    # the explorer's own trace: believed against true at each change of the explorer's phase or the home phase, and every second of the last ones
    print("trace: t_s  home_phase / explorer phase | est(x y h)  true(x y h)  est-true(dx dy dh, along the heading, across it)  v")
    last = None
    last_print = -9.0
    rows: list[dict[str, str]] = list(csv.DictReader(open(rec / "explore-trace.csv")))
    for row in rows:
        t_ns = int(float(row["t_s"]) * 1e9)
        key = (row["home"], row["phase"])
        t_s = float(np.interp(t_ns, tr["boot"], tr["sim_t"]))
        if t_s < a.from_t:
            continue
        if key == last and not (row["home"] in ("final", "blindpark", "parked") and t_s - last_print >= 1.0):
            continue
        last = key
        last_print = t_s
        ex, ey, eh = float(row["x"]), float(row["y"]), math.degrees(float(row["heading"]))
        tx, ty, th = true_at(tr, t_ns, a.start)
        dx, dy, dh = ex - tx, ey - ty, wrap(eh - th)
        ch, sh = math.cos(math.radians(th)), math.sin(math.radians(th))
        print("%7.1f  %-9s %-10s | est %6.3f %6.3f %6.1f  true %6.3f %6.3f %6.1f  d %6.3f %6.3f %5.1f  along %6.3f across %6.3f  v %.2f"
              % (t_s, row["home"], row["phase"], ex, ey, eh, tx, ty, th, dx, dy, dh, dx * ch + dy * sh, -dx * sh + dy * ch, float(row["v"])))
    # the distance the pose says it drove against the distance the twin says it drove, by the home phase (the pose's scale on this floor)
    print("path: home_phase  est_m  true_m  true/est   (rows of the explorer's trace, the pose filter's against the twin's truth)")
    acc: dict[str, list[float]] = {}
    prev = None
    for row in rows:
        t_ns = int(float(row["t_s"]) * 1e9)
        tx, ty, _ = true_at(tr, t_ns, a.start)
        ex, ey = float(row["x"]), float(row["y"])
        if prev is not None:
            k = row["home"] or "-"
            pair = acc.setdefault(k, [0.0, 0.0])
            pair[0] += math.hypot(ex - prev[0], ey - prev[1])
            pair[1] += math.hypot(tx - prev[2], ty - prev[3])
        prev = (ex, ey, tx, ty)
    for k, (est_m, true_m) in acc.items():
        print("  %-10s %6.2f %6.2f  %5.2f" % (k, est_m, true_m, true_m / est_m if est_m > 0.05 else float("nan")))
    return 0


if __name__ == "__main__":
    sys.exit(main())
