#!/usr/bin/env python3
"""Drive legs that push without progress (docs/2026-12-11-tilt-stop.md, "the stall before the climb").

For every drive leg of every explore-trace.csv (phase "drive" with cmd_lin > 0): from the first command, how long until the
rover has moved `move_m` (0.03 m) from where it started and what command level that took; and the longest time the leg went
without making `mark_m` (0.02 m) of new ground since the last mark (a mark is re-set each time it moves that far), with the
command level at the end of that wait. Positions are the odometry's x, y in the trace.

usage: python3 -I tools/stall_survey.py [--days 20261209 20261210 20261211] [--list 1.0]
"""
import argparse
import glob
import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import tilt_lib as T  # noqa: E402


def legs_of(rec):
    p = os.path.join(rec, "explore-trace.csv")
    if not os.path.exists(p):
        return []
    d = T.read_csv_cols(p, ["t_s", "x", "y", "cmd_lin", "v", "legs", "stucks"])
    with open(p) as f:
        f.readline()
        ph = [ln.split(",")[1] for ln in f if ln.strip()]
    out = []
    n = len(ph)
    i = 0
    while i < n:
        if ph[i] == "drive":
            j = i
            while j + 1 < n and ph[j + 1] == "drive":
                j += 1
            out.append((i, j))
            i = j + 1
        else:
            i += 1
    return d, out


def analyse(d, i, j, move_m, mark_m):
    t, x, y, c = d["t_s"], d["x"], d["y"], d["cmd_lin"]
    k0 = i
    while k0 <= j and not c[k0] > 0:
        k0 += 1
    if k0 > j:
        return None
    t0 = t[k0]
    x0, y0 = x[k0], y[k0]
    first_t = None
    first_c = None
    maxc = 0.0
    mx, my, mt = x0, y0, t0
    worst = 0.0
    worst_c = 0.0
    for k in range(k0, j + 1):
        if not c[k] > 0:
            mt = t[k]
            mx, my = x[k], y[k]
            continue
        maxc = max(maxc, c[k])
        if first_t is None and math.hypot(x[k] - x0, y[k] - y0) >= move_m:
            first_t = t[k] - t0
            first_c = c[k]
        if math.hypot(x[k] - mx, y[k] - my) >= mark_m:
            mx, my, mt = x[k], y[k], t[k]
        wait = t[k] - mt
        if wait > worst:
            worst = wait
            worst_c = c[k]
    return {"t0": t0, "len_s": t[j] - t0, "first_t": first_t, "first_c": first_c, "maxc": maxc, "worst": worst, "worst_c": worst_c,
            "end_t": t[j]}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--root", default=os.path.expanduser("~/rover-data/recordings"))
    ap.add_argument("--days", nargs="*", default=["20261209", "20261210", "20261211"])
    ap.add_argument("--move", type=float, default=0.03)
    ap.add_argument("--mark", type=float, default=0.02)
    ap.add_argument("--list", type=float, default=0.8, help="list legs whose longest wait is over this many s")
    a = ap.parse_args()
    firsts, firstcs, worsts = [], [], []
    never = []
    rows = []
    nlegs = 0
    for day in a.days:
        for rec in sorted(glob.glob(os.path.join(a.root, day + "-*"))):
            r = legs_of(rec)
            if not r:
                continue
            d, legs = r
            for (i, j) in legs:
                s = analyse(d, i, j, a.move, a.mark)
                if s is None:
                    continue
                nlegs += 1
                name = os.path.basename(rec)
                if s["first_t"] is None:
                    never.append((name, s))
                else:
                    firsts.append(s["first_t"])
                    firstcs.append(s["first_c"])
                worsts.append(s["worst"])
                if s["worst"] >= a.list:
                    rows.append((name, s))
    def pct(v, q):
        v = sorted(v)
        return v[min(len(v) - 1, int(q * len(v)))] if v else float("nan")
    print("drive legs with a command: %d; never moved %.0f mm in the leg: %d" % (nlegs, a.move * 1000, len(never)))
    print("time from first command to %.0f mm moved (s): p50 %.2f p90 %.2f p95 %.2f p99 %.2f max %.2f" % (
        a.move * 1000, pct(firsts, .5), pct(firsts, .9), pct(firsts, .95), pct(firsts, .99), max(firsts)))
    print("command level when it moved %.0f mm: p50 %.2f p90 %.2f p95 %.2f p99 %.2f max %.2f" % (
        a.move * 1000, pct(firstcs, .5), pct(firstcs, .9), pct(firstcs, .95), pct(firstcs, .99), max(firstcs)))
    print("longest wait without %.0f mm of new ground in a leg (s): p50 %.2f p90 %.2f p95 %.2f p99 %.2f max %.2f" % (
        a.mark * 1000, pct(worsts, .5), pct(worsts, .9), pct(worsts, .95), pct(worsts, .99), max(worsts)))
    print("legs with a wait over %.1f s:" % a.list)
    for name, s in sorted(rows, key=lambda r: -r[1]["worst"]):
        print("  %s leg at %.1f (%.1f s long): first %.0f mm after %s s at cmd %s; longest wait %.2f s ending at cmd %.2f; max cmd %.2f" % (
            name, s["t0"], s["len_s"], a.move * 1000, "%.2f" % s["first_t"] if s["first_t"] is not None else "never",
            "%.2f" % s["first_c"] if s["first_c"] is not None else "-", s["worst"], s["worst_c"], s["maxc"]))
    print("legs that never moved %.0f mm:" % (a.move * 1000))
    for name, s in never:
        print("  %s leg at %.1f (%.1f s long): max cmd %.2f, longest wait %.2f" % (name, s["t0"], s["len_s"], s["maxc"], s["worst"]))


if __name__ == "__main__":
    main()
