#!/usr/bin/env python3
"""Tabulates the runs of batch.py: per run and per arm, from result.json, truth.csv and roverslam.log.

    analyze.py RUNSDIR
Stall = the rover was driven (a wheel PWM not zero) and its true body did not move (0.25 s window: under 6 mm, under 1.5 deg), for 0.6 s or more.
"""
import csv
import json
import math
import pathlib
import re
import sys

import numpy as np


def stalls(truth_path):
    rows = list(csv.DictReader(open(truth_path)))
    t = np.array([float(r["sim_t"]) for r in rows])
    x = np.array([float(r["x"]) for r in rows])
    y = np.array([float(r["y"]) for r in rows])
    yaw = np.unwrap(np.radians([float(r["yaw"]) for r in rows]))
    driven = np.array([(int(r["left_pwm"]) != 0 or int(r["right_pwm"]) != 0) for r in rows])
    n = len(t)
    bad = np.zeros(n, bool)
    j = 0
    for i in range(n):
        while j < n - 1 and t[j] < t[i] + 0.25:
            j += 1
        if t[j] - t[i] < 0.2:
            continue
        d = math.hypot(x[j] - x[i], y[j] - y[i])
        a = abs(math.degrees(yaw[j] - yaw[i]))
        bad[i] = driven[i] and driven[j] and d < 0.006 and a < 1.5
    eps = []
    i = 0
    while i < n:
        if not bad[i]:
            i += 1
            continue
        k = i
        while k + 1 < n and (bad[k + 1] or (t[k + 1] - t[k] < 0.3 and bad[min(k + 2, n - 1)])):
            k += 1
        if t[k] - t[i] >= 0.6:
            eps.append((float(t[i]), float(t[k] - t[i]), float(x[i]), float(y[i])))
        i = k + 1
    return eps


def clusters(eps, radius=0.35, min_s=1.0):
    cl: list[list] = []
    for t0, d, x, y in eps:
        if d < min_s:
            continue
        for c in cl:
            if math.hypot(c[0] - x, c[1] - y) < radius:
                c[2].append(t0)
                break
        else:
            cl.append([x, y, [t0]])
    return cl


def main():
    root = pathlib.Path(sys.argv[1])
    print("%-18s %5s %7s %7s %5s %7s %7s %5s %5s %6s %s" % ("run", "simT", "cov%", "floor%", "cont", "stalls", "stall_s", "maxs", "cl>1", "legs", "explorer"))
    arms: dict[str, list[dict]] = {}
    for rj in sorted(root.glob("*/*/result.json")):
        d = rj.parent
        arm = d.parent.name
        r = json.load(open(rj))
        eps = stalls(d / "truth.csv")
        cl = clusters(eps)
        rep = sum(len(c[2]) - 1 for c in cl)
        log = (d / "roverslam.log").read_text()
        m = re.search(r"breakaways (\d+), blocked legs (\d+), floors fwd ([\d.]+) rev ([\d.]+) left ([\d.]+) right ([\d.]+)", log)
        ex = r.get("explorer", {})
        extra = "stucks %s pivstall %s" % (ex.get("stucks"), ex.get("pivot_stalls"))
        if m:
            extra += " brk %s blk %s floors %s/%s/%s/%s" % m.groups()
        row = dict(simT=r["sim_total"], cov=100 * r["final"]["coverage"], fcov=100 * r["final"]["floor_cov"], cont=len(r["contacts"]), n=len(eps),
                   tot=sum(e[1] for e in eps), mx=max([e[1] for e in eps], default=0.0), rep=rep, legs=r["legs"])
        arms.setdefault(arm, []).append(row)
        print("%-18s %5.0f %7.1f %7.1f %5d %7d %7.1f %5.1f %5d %6d %s" % (d.name, row["simT"], row["cov"], row["fcov"], row["cont"], row["n"], row["tot"],
                                                                     row["mx"], rep, row["legs"], extra))
    print()
    for arm, rows in arms.items():
        a = lambda k: float(np.mean([x[k] for x in rows]))  # noqa: E731
        print("%-6s runs %d  coverage %.1f %%  floor %.1f %%  contacts %.2f  stalls %.2f  stall time %.1f s  longest %.1f s  repeat-stalls-at-same-spot %.2f  legs %.1f" % (
            arm, len(rows), a("cov"), a("fcov"), a("cont"), a("n"), a("tot"), max(x["mx"] for x in rows), a("rep"), a("legs")))


main()
