#!/usr/bin/env python3
"""What carries the heading over a gyro gap, and how well the filter knows it (rover-bot#226, docs/2026-12-23-gyro-gaps.md): holes cut into the
IMU of recordings whose gyro was there, replayed (slam-replay --gyro-cut), against the truth. Numbers only: nothing here looks at a picture.

  python3 -I tools/gyro_gap_study.py base  OUT REPLAY [-j N] RUN ...                the replays without cuts, and the cuts chosen from them
  python3 -I tools/gyro_gap_study.py run   OUT REPLAY TAG [-j N] [-a "ARGS"] RUN ...  the replays with the cuts in, with these slam-replay arguments
  python3 -I tools/gyro_gap_study.py table OUT TAG[,TAG...] RUN ...                    the gaps' heading error, by class, and against the filter's sd

RUN is a recording's directory, or a twin run's (rec/, slam.conf and truth.csv in it). A twin's truth is truth.csv's yaw; a real recording's is
its own gyro (less the filter's bias) in the replay without the cuts."""
import argparse
import csv
import math
import os
import random
import shlex
import subprocess
import sys
from concurrent.futures import ThreadPoolExecutor

import numpy as np

CLASSES = ("sweep", "after", "pivot", "straight", "rest", "other")
LENGTHS_NS = (300_000_000, 300_000_000, 1_000_000_000)
PER_CLASS = 6
APART_NS = 2_500_000_000
CLEAR_NS = 1_000_000_000
START_NS = 5_000_000_000


def load(path):
    with open(path, newline="") as f:
        r = csv.reader(f)
        names = next(r)
        rows = [x for x in r if len(x) == len(names)]
    a = np.array(rows, dtype=float) if rows else np.zeros((0, len(names)))
    d = {n: a[:, i] for i, n in enumerate(names)}
    d["t"] = np.array([int(x[0]) for x in rows], dtype=np.int64)
    return d


def is_twin(run):
    return os.path.isfile(os.path.join(run, "truth.csv"))


def name(run):
    p = os.path.abspath(run).split(os.sep)
    return "-".join(p[-4:-1]) if is_twin(run) and p[-1] == "run" else p[-1]


def replay(out, exe, run, tag, extra):
    base = os.path.join(out, name(run) + "." + tag)
    rec = os.path.join(run, "rec") if is_twin(run) else run
    here = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    conf = os.path.join(run, "slam.conf") if is_twin(run) else os.path.join(here, "pi", "rover.conf")
    cmd = ["nice", exe, rec, "--conf", conf, "--threads", "1", "--odom", base + ".odom", "--csv", base + ".csv", "--summary", base + ".sum"] + extra
    with open(base + ".log", "w") as log:
        rc = subprocess.run(cmd, stdout=log, stderr=log, check=False).returncode
    if rc != 0:
        print("%s %s: slam-replay said %d (%s.log)" % (name(run), tag, rc, base), file=sys.stderr)
    return rc


def rates(c):
    dt = np.maximum(c["dt_ms"], 1.0) * 1e-3
    return np.where(c["gyro_valid"] > 0, c["gyro_turn_deg"], 0.0) / dt


def classify(c, o, w, t0, t1):
    """The class of the hole [t0, t1) from the replay without it, or None where the gyro was away or the frames are too few."""
    t = c["t"]
    i = np.flatnonzero((t >= t0) & (t <= t1 + 100_000_000))
    j = np.flatnonzero((t >= t0 - CLEAR_NS) & (t <= t1 + CLEAR_NS))
    if len(i) < 3 or np.any(c["gyro_valid"][j] == 0) or np.any(c["dt_ms"][j] > 200):
        return None
    k = np.flatnonzero((t >= t0 - 300_000_000) & (t <= t1 + 100_000_000))
    a = np.abs(w)
    if np.count_nonzero(np.abs(c["pan_change_deg"][i]) > 0.5) >= 2:
        return "sweep"
    if np.any(a[k] > 20) and a[i[-1]] < 5:
        return "after"
    if np.count_nonzero(a[i] > 20) * 2 >= len(i):
        return "pivot"
    if np.all(o["driven"][i] > 0) and np.all(a[i] < 10):
        return "straight"
    if np.all(o["driven"][i] == 0) and np.all(a[i] < 3):
        return "rest"
    return "other"


def choose(run, c, o):
    rng = random.Random(name(run))
    w = rates(c)
    t = c["t"]
    cand = {k: [] for k in CLASSES}
    if len(t) == 0:
        return []
    for i in range(len(t) - 1):
        if t[i] < t[0] + START_NS:
            continue
        t0 = int(t[i]) + rng.randrange(60_000_000)
        t1 = t0 + rng.choice(LENGTHS_NS)
        if t1 + CLEAR_NS > t[-1]:
            break
        k = classify(c, o, w, t0, t1)
        if k is not None:
            cand[k].append((t0, t1, k))
    for v in cand.values():
        rng.shuffle(v)
    took, count = [], {k: 0 for k in CLASSES}
    order = sorted(CLASSES, key=lambda k: len(cand[k]))  # the rare ones first
    for _ in range(PER_CLASS):
        for k in order:
            while cand[k]:
                x = cand[k].pop()
                if all(x[0] > y[1] + APART_NS or x[1] + APART_NS < y[0] for y in took):
                    took.append(x)
                    count[k] += 1
                    break
    return sorted(took)


def do_base(a, run):
    if replay(a.out, a.exe, run, "uncut", []) != 0:
        return
    b = os.path.join(a.out, name(run))
    cuts = choose(run, load(b + ".uncut.csv"), load(b + ".uncut.odom"))
    with open(b + ".cuts", "w") as f:
        f.writelines("%d %d\n" % x[:2] for x in cuts)
    with open(b + ".classes", "w") as f:
        f.writelines("%d %d %s\n" % x for x in cuts)


def do_run(a, run):
    b = os.path.join(a.out, name(run))
    if os.path.isfile(b + ".cuts") and os.path.getsize(b + ".cuts") > 0:
        replay(a.out, a.exe, run, a.tag, ["--gyro-cut", b + ".cuts"] + shlex.split(a.args))


def wrap(d):
    return (d + 180.0) % 360.0 - 180.0


def truth_track(run):
    t, x, y, yaw = [], [], [], []
    with open(os.path.join(run, "truth.csv"), newline="") as f:
        for r in csv.DictReader(f):
            t.append(int(r["boot_ns"]))
            x.append(float(r["x"]))
            y.append(float(r["y"]))
            yaw.append(float(r["yaw"]))
    return np.array(t, dtype=np.int64), np.array(x), np.array(y), np.unwrap(np.array(yaw))


def gaps(out, run, tag):
    """One dict a gap: class, length, the truth's turn, the filter's, its error, the sd it added, and the frames by what carried them."""
    b = os.path.join(out, name(run))
    if not os.path.isfile(b + "." + tag + ".odom"):
        return []
    u, uo = load(b + ".uncut.csv"), load(b + ".uncut.odom")
    c, o = load(b + "." + tag + ".csv"), load(b + "." + tag + ".odom")
    n = min(len(u["t"]), len(c["t"]), len(o["t"]), len(uo["t"]))
    if not np.array_equal(u["t"][:n], c["t"][:n]):
        raise SystemExit("%s: the replays' frames differ" % b)
    truth = truth_track(run) if is_twin(run) else None
    res = []
    with open(b + ".classes", encoding="ascii") as f:
        holes = [x.split() for x in f]
    for s0, s1, k in holes:
        t0, t1 = int(s0), int(s1)
        i = np.flatnonzero((c["t"][:n] >= t0) & (c["t"][:n] <= t1 + 200_000_000) & (c["gyro_valid"][:n] == 0))
        if len(i) == 0 or i[0] == 0:
            continue
        p, q = i[0] - 1, i[-1]
        if q - p != len(i):
            continue  # (a frame with a gyro inside: not one gap)
        if truth is not None:
            tt, _, _, yaw = truth
            true = math.degrees(np.interp(float(c["t"][q] - tt[0]), (tt - tt[0]).astype(float), yaw) - np.interp(float(c["t"][p] - tt[0]), (tt - tt[0]).astype(float), yaw))
        else:
            true = float(np.sum(u["gyro_turn_deg"][i] - uo["bias_dps"][i] * u["dt_ms"][i] * 1e-3))
        turn = wrap(float(o["heading_deg"][q] - o["heading_deg"][p]))
        var = float(o["sd_heading_deg"][q] ** 2 - o["sd_heading_deg"][p] ** 2)
        res.append(dict(run=name(run), k=k, long=t1 - t0 > 500_000_000, t0=t0, true=true, turn=turn, err=turn - true, sd=math.sqrt(max(var, 0.0)),
                        src=[int(np.count_nonzero(o["gap_src"][i] == s)) for s in range(8)], n=len(i), i=i))
    return res


def end_error(out, run, tag):
    f = os.path.join(out, name(run) + "." + tag + ".odom")
    if not is_twin(run) or not os.path.isfile(f):
        return None
    o = load(f)
    tt, x, y, yaw = truth_track(run)
    rel = (tt - tt[0]).astype(float)
    at = lambda v, t: float(np.interp(float(t - tt[0]), rel, v))
    ta, tb = o["t"][0], o["t"][-1]
    h0 = at(yaw, ta) - math.radians(o["heading_deg"][0])
    dx, dy = at(x, tb) - at(x, ta), at(y, tb) - at(y, ta)
    ex = math.cos(h0) * dx + math.sin(h0) * dy + o["x_mm"][0] / 1000 - o["x_mm"][-1] / 1000
    ey = -math.sin(h0) * dx + math.cos(h0) * dy + o["y_mm"][0] / 1000 - o["y_mm"][-1] / 1000
    eh = wrap(o["heading_deg"][-1] - o["heading_deg"][0] - math.degrees(at(yaw, tb) - at(yaw, ta)))
    return math.hypot(ex, ey) * 1000, abs(eh)


def line(label, g):
    e = np.array([x["err"] for x in g])
    if len(e) == 0:
        return "%-22s   0" % label
    m = [x for x in g if x["sd"] > 1e-3 or abs(x["turn"]) > 1e-3]
    z = np.array([abs(x["err"]) / max(x["sd"], 1e-4) for x in m])
    src = np.sum([x["src"] for x in g], axis=0)
    share = "%3.0f /%3.0f %% (%d)" % (100 * np.mean(z <= 1), 100 * np.mean(z <= 2), len(z)) if len(z) else "-"
    return "%-22s %4d  med %6.3f  rms %6.3f  p90 %6.2f  mean %+6.3f  in 1/2 sd %-18s frames by %s" % (
        label, len(e), np.median(np.abs(e)), math.sqrt(np.mean(e * e)), np.percentile(np.abs(e), 90), np.mean(e), share,
        " ".join("%d:%d" % (s, v) for s, v in enumerate(src) if v))


def table(a):
    for kind, runs in (("real", [r for r in a.runs if not is_twin(r)]), ("twin", [r for r in a.runs if is_twin(r)])):
        if not runs:
            continue
        for tag in a.tag.split(","):
            g = [x for r in runs for x in gaps(a.out, r, tag)]
            print("== %s, %s: %d runs, %d gaps" % (kind, tag, len(runs), len(g)))
            print(line("all but rest", [x for x in g if x["k"] != "rest"]))
            print(line("  0.3 s", [x for x in g if x["k"] != "rest" and not x["long"]]))
            print(line("  1.0 s", [x for x in g if x["k"] != "rest" and x["long"]]))
            for k in CLASSES:
                print(line("  " + k, [x for x in g if x["k"] == k]))
            for t in ("uncut", tag):
                ends = [e for e in (end_error(a.out, r, t) for r in runs) if e is not None]
                if ends:
                    print("  end of run (%s): median %.0f mm, %.2f deg; mean %.0f mm, %.2f deg (%d runs)" % (
                        t, *np.median(ends, axis=0), *np.mean(ends, axis=0), len(ends)))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="what", required=True)
    for what in ("base", "run", "table"):
        p = sub.add_parser(what)
        p.add_argument("out")
        if what != "table":
            p.add_argument("exe")
            p.add_argument("-j", type=int, default=4)
        if what != "base":
            p.add_argument("tag")
        if what == "run":
            p.add_argument("-a", dest="args", default="")
        p.add_argument("runs", nargs="+")
    a = ap.parse_args()
    if a.what == "table":
        table(a)
        return
    os.makedirs(a.out, exist_ok=True)
    with ThreadPoolExecutor(a.j) as ex:
        list(ex.map(lambda r: (do_base if a.what == "base" else do_run)(a, r), a.runs))


if __name__ == "__main__":
    main()
