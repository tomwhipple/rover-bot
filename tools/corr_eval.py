#!/usr/bin/env python3
"""Judge the station matcher and the pose-fix gate of a twin run against the twin's truth (rover-bot#45, docs/2026-12-08-pose-corrections.md).

    corr_eval.py [--start X Y YAW_DEG] [--gate-sweep] RUNDIR...

RUNDIR holds `corr.csv` (roverslam --corrections-trace: a row for every station, S, and every candidate pair the matcher was asked about, P) and
`truth.csv` (the twin's true pose on the boot clock, one row a camera frame). For each pair the true relative pose of the two stations is looked up at
their times and set against what the matcher said and what the fix gate made of it. A pair is
  offered     the matcher was asked (a candidate by nearness and looks)
  accepted    the matcher's `ok`
  WRONG       accepted and its heading is more than 3 degrees from the truth's, or (a heading-only match, which says "the same place") the true
              baseline between the two cameras is over 0.30 m
  fix         the gate passed it (1: used, 2: only watched)
and the table says, per run and in all, how many of each, the worst errors, and (with --gate-sweep) how the pass / wrong counts move when each of the
gate's thresholds moves, so that a threshold is chosen from the data and not from a guess.
Needs nothing but the standard library.
"""
import csv
import math
import os
import sys

HEAD_AHEAD_M = 0.08          # the pan axis ahead of the axle (pi/slam/sweep_check.hpp); the camera is a little further, which does not matter here
WRONG_HEADING_DEG = 3.0
WRONG_BASELINE_M = 0.30


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


class Truth:
    def __init__(self, path, start):
        sx, sy, yaw = start
        c, s = math.cos(-yaw), math.sin(-yaw)
        self.t, self.x, self.y, self.h = [], [], [], []
        for r in csv.DictReader(open(path)):
            dx, dy = float(r["x"]) - sx, float(r["y"]) - sy
            self.t.append(int(r["boot_ns"]))
            self.x.append(c * dx - s * dy)
            self.y.append(s * dx + c * dy)
            self.h.append(wrap(float(r["yaw"]) - yaw))

    def at(self, t_ns):
        lo, hi = 0, len(self.t) - 1
        while hi - lo > 1:
            m = (lo + hi) // 2
            if self.t[m] <= t_ns:
                lo = m
            else:
                hi = m
        a = 0.0 if self.t[hi] == self.t[lo] else min(max((t_ns - self.t[lo]) / (self.t[hi] - self.t[lo]), 0.0), 1.0)
        dh = wrap(self.h[hi] - self.h[lo])
        return (self.x[lo] + a * (self.x[hi] - self.x[lo]), self.y[lo] + a * (self.y[hi] - self.y[lo]), wrap(self.h[lo] + a * dh))


def cam(p):
    return p[0] + math.cos(p[2]) * HEAD_AHEAD_M, p[1] + math.sin(p[2]) * HEAD_AHEAD_M


def load(rundir, start):
    tr = Truth(rundir + "/truth.csv", start)
    stations, pairs = {}, []
    corr = rundir + "/corr.csv"
    if not os.path.exists(corr):  # the batch writes it beside the run's directory
        corr = rundir.rstrip("/") + "/../corr.csv"
    for r in csv.reader(open(corr)):
        if not r or r[0] == "kind":
            continue
        r = r + [""] * (36 - len(r))
        if r[0] == "S":
            t = int(r[3])
            tp = tr.at(t)
            ox, oy, oh = float(r[5]), float(r[6]), float(r[7])
            mx, my, mh = float(r[11]), float(r[12]), float(r[13])
            stations[int(r[1])] = dict(t=t, true=tp, odom=(ox, oy, oh), map=(mx, my, mh), cov=(float(r[8]), float(r[9]), float(r[10])),
                                       err_odom=math.hypot(ox - tp[0], oy - tp[1]), err_map=math.hypot(mx - tp[0], my - tp[1]),
                                       herr_odom=abs(wrap(oh - tp[2])), herr_map=abs(wrap(mh - tp[2])))
        elif r[0] == "P":
            j, i = int(r[1]), int(r[2])
            tj, ti = tr.at(int(r[3])), tr.at(int(r[4]))
            cj, ci = cam(tj), cam(ti)
            c, s = math.cos(ti[2]), math.sin(ti[2])
            dx, dy = cj[0] - ci[0], cj[1] - ci[1]
            f = lambda k: float(r[k]) if r[k] != "" else float("nan")  # noqa: E731
            pairs.append(dict(j=j, i=i, rel=(f(11), f(12), f(13)), ok=r[14] == "1", why=r[15], delta=f(16), sd_delta=f(17), alpha=f(18), sd_alpha=f(19),
                              translation=r[20] == "1", heading_only=r[21] == "1", rotation_only=r[22] == "1", inliers=int(f(23)), matches=int(f(24)),
                              cells=int(f(25)), second=int(f(26)), kf_pairs=int(f(27)), az=f(28), rotfrac=f(29), sweep_conclusive=r[30] == "1",
                              fix=int(f(32)) if r[32] != "" else 0, fix_why=r[33], head_dev=f(34), nis=f(35),
                              true_dh=wrap(tj[2] - ti[2]), true_base=math.hypot(dx, dy), true_dir=math.atan2(-s * dx + c * dy, c * dx + s * dy)))
    return stations, pairs


def wrong(p):
    if not p["ok"]:
        return False
    if abs(wrap(p["delta"] - p["true_dh"])) > math.radians(WRONG_HEADING_DEG):
        return True
    if (p["heading_only"] or p["rotation_only"]) and p["true_base"] > WRONG_BASELINE_M:
        return True
    return False


def summary(name, pairs):
    off = len(pairs)
    acc = [p for p in pairs if p["ok"]]
    ho = [p for p in acc if p["heading_only"] or p["rotation_only"]]
    full = [p for p in acc if p not in ho]
    w = [p for p in acc if wrong(p)]
    fx = [p for p in acc if p["fix"] in (1, 2)]
    fw = [p for p in fx if wrong(p)]
    print("%-24s offered %4d  accepted %3d (heading-only %3d, with direction %3d)  WRONG %3d  | gate passed %3d, of them wrong %d" % (
        name, off, len(acc), len(ho), len(full), len(w), len(fx), len(fw)))
    return acc, w, fx, fw


def detail(pairs):
    for p in pairs:
        if not p["ok"]:
            continue
        print("   st %3d<-%3d %-12s true base %.2f m turn %6.1f | est d %6.1f sd %.1f err %5.1f | inl %3d cells %3d kfp %d az %5.0f head_dev %4.1f nis %5.1f fix %d %s%s" % (
            p["j"], p["i"], "heading-only" if p["heading_only"] or p["rotation_only"] else "direction", p["true_base"], math.degrees(p["true_dh"]),
            math.degrees(p["delta"]), math.degrees(p["sd_delta"]), math.degrees(wrap(p["delta"] - p["true_dh"])), p["inliers"], p["cells"], p["kf_pairs"], p["az"],
            math.degrees(p["head_dev"]) if p["head_dev"] == p["head_dev"] else float("nan"), p["nis"], p["fix"], p["fix_why"], "  <-- WRONG" if wrong(p) else ""))


def sweep(pairs):
    acc = [p for p in pairs if p["ok"] and (p["heading_only"] or p["rotation_only"])]
    print("gate sweep over %d accepted heading-only pairs (pass / wrong among those passing):" % len(acc))
    for name, key, vals, op in (("min inliers", "inliers", (0, 60, 100, 120, 160, 200, 250), ">="), ("min cells", "cells", (0, 20, 30, 40, 50, 60), ">="),
                                ("min keyframe pairs", "kf_pairs", (0, 1, 2, 3), ">="), ("min azimuth span", "az", (0, 60, 90, 120, 150), ">="),
                                ("max heading dev vs gyro (deg)", "head_dev", (1, 2, 3, 4, 6, 10, 90), "<=")):
        out = []
        for v in vals:
            x = v if key != "head_dev" else math.radians(v)
            sel = [p for p in acc if (p[key] >= x if op == ">=" else p[key] <= x)]
            out.append("%s%g: %d/%d" % (op, v, len(sel), sum(1 for p in sel if wrong(p))))
        print("  %-30s %s" % (name, "  ".join(out)))


def main():
    args = sys.argv[1:]
    start = (-2.2, 0.0, 0.0)
    do_sweep = False
    dirs = []
    while args:
        a = args.pop(0)
        if a == "--start":
            start = (float(args.pop(0)), float(args.pop(0)), math.radians(float(args.pop(0))))
        elif a == "--gate-sweep":
            do_sweep = True
        else:
            dirs.append(a)
    allp = []
    for d in dirs:
        try:
            stations, pairs = load(d, start)
        except (OSError, ValueError, KeyError) as e:
            print(d, "unreadable:", e)
            continue
        label = "/".join(d.rstrip("/").split("/")[-3:-1])
        summary(label, pairs)
        detail(pairs)
        ds = [s for _, s in sorted(stations.items())]
        if ds:
            print("   stations %d: pose error at stations (odom frame) mean %.2f max %.2f m, heading mean %.1f max %.1f deg; map frame mean %.2f max %.2f m" % (
                len(ds), sum(s["err_odom"] for s in ds) / len(ds), max(s["err_odom"] for s in ds), math.degrees(sum(s["herr_odom"] for s in ds) / len(ds)),
                math.degrees(max(s["herr_odom"] for s in ds)), sum(s["err_map"] for s in ds) / len(ds), max(s["err_map"] for s in ds)))
        allp += pairs
    if len(dirs) > 1:
        summary("ALL", allp)
    if do_sweep:
        sweep(allp)


if __name__ == "__main__":
    main()
