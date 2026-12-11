#!/usr/bin/env python3
"""Step 2 of docs/2026-12-11-tilt-stop.md: the tilt excursions of every recording, measured two ways.

  start: the body's tilt against the level it had at the start of the run (the first 2 s).
  rule : the tilt against the reference a pi/slam/tilt_watch.hpp would hold: re-taken while the gyro says the body is
         at rest (time constant tau_rest), slowly always (tau_slow), frozen while tripped. This file mirrors that
         unit's arithmetic so that the numbers here can be checked against the C++ replay.

usage: python3 -I tools/tilt_survey.py [--rec DIR ...] [--root ~/rover-data/recordings] [--glob 2026121] [--events 4]
"""
import argparse
import glob
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import tilt_lib as T  # noqa: E402


def gyro_norm_at(tg, g, t):
    gn = np.linalg.norm(g, axis=1)
    k = np.clip(np.searchsorted(tg, t), 0, len(tg) - 1)
    return gn[k]


REBASE = []  # times (boot s) at which a drive leg starts: the explorer's rebase() call


def _rebase_due(t0, t1):
    k = np.searchsorted(REBASE, t0, side="right")
    return k < len(REBASE) and REBASE[k] <= t1


def rule_series(t, u, gn, tau_rest=1.0, tau_slow=30.0, g_rest=0.04, rest_hold=0.3, trip_deg=None, clear_deg=None):
    """-> dev_deg (np.array), the rule's deviation of u from its reference, per sample; and the trip flags if trip_deg."""
    n = len(t)
    dev = np.zeros(n)
    dvec = np.zeros((n, 3))
    ref = u[0].copy()
    rest_acc = 0.0
    tripped = False
    trip_t0 = None
    for i in range(1, n):
        dt = t[i] - t[i - 1]
        if dt <= 0 or dt > 0.5:
            dt = 0.01
        rest_acc = rest_acc + dt if gn[i] < g_rest else 0.0
        if REBASE and not tripped and _rebase_due(t[i - 1], t[i]):
            ref = u[i].copy()
        d = u[i] - ref
        dvec[i] = d
        dev[i] = math.degrees(2 * math.asin(min(1.0, 0.5 * math.sqrt(d @ d))))
        if trip_deg is not None:
            if not tripped and dev[i] > trip_deg:
                tripped = True
            elif tripped and clear_deg is not None and dev[i] < clear_deg:
                tripped = False
        if tripped:
            continue
        tau = tau_rest if rest_acc >= rest_hold else tau_slow
        a = min(1.0, dt / tau)
        ref = ref + a * d
        ref /= math.sqrt(ref @ ref)
    return dev, dvec


def accel_series(ta, a, tg, gn_all, tau_a=0.15, tau_rest=1.0, tau_slow=30.0, g_rest=0.04, rest_hold=0.3, gate=1.2):
    """The accelerometer's version: the gravity direction is an exponential average of the accepted samples (|a| within
    gate of g), the reference is taken as in rule_series. -> deviation in degrees at each accel time."""
    n = len(ta)
    dev = np.zeros(n)
    dvec = np.zeros((n, 3))
    kg = np.clip(np.searchsorted(tg, ta), 0, len(tg) - 1)
    gn = gn_all[kg]
    ema = a[0].copy()
    ref = a[0] / np.linalg.norm(a[0])
    rest_acc = 0.0
    for i in range(1, n):
        dt = ta[i] - ta[i - 1]
        if dt <= 0 or dt > 0.5:
            dt = 0.01
        rest_acc = rest_acc + dt if gn[i] < g_rest else 0.0
        nrm = math.sqrt(a[i] @ a[i])
        if abs(nrm - 9.80665) <= gate:
            ema = ema + (a[i] - ema) * min(1.0, dt / tau_a)
        e = ema / math.sqrt(ema @ ema)
        if REBASE and _rebase_due(ta[i - 1], ta[i]):
            ref = e.copy()
        d = e - ref
        dvec[i] = d
        dev[i] = math.degrees(2 * math.asin(min(1.0, 0.5 * math.sqrt(d @ d))))
        tau = tau_rest if rest_acc >= rest_hold else tau_slow
        ref = ref + min(1.0, dt / tau) * (e - ref)
        ref /= math.sqrt(ref @ ref)
    return dev, dvec


def runs_over(t, x, thr):
    """(t_start, duration_s, peak) for each stretch of x > thr; duration counts the sample period."""
    out = []
    above = x > thr
    i = 0
    n = len(x)
    while i < n:
        if above[i]:
            j = i
            while j + 1 < n and above[j + 1]:
                j += 1
            dt = (t[j] - t[i]) + 0.01
            out.append((t[i], dt, float(x[i:j + 1].max())))
            i = j + 1
        else:
            i += 1
    return out


def phase_of(rec, trace, odom, tt):
    if trace is not None:
        k = min(np.searchsorted(trace["t_s"], tt), len(trace["t_s"]) - 1)
        return "%s cmd %.2f/%+.2f v %.3f w %+.2f" % (trace["phase"][k], trace["cmd_lin"][k], trace["cmd_ang"][k], trace["v"][k], trace["w"][k])
    if odom is not None:
        k = min(np.searchsorted(odom["t"], tt), len(odom["t"]) - 1)
        return "hand v %.3f w %+.1f dps" % (odom["v"][k], odom["w"][k])
    return "?"


def load_trace(rec):
    p = os.path.join(rec, "explore-trace.csv")
    if not os.path.exists(p):
        return None
    with open(p) as f:
        head = f.readline().strip().split(",")
        ph = []
        rows = []
        for line in f:
            c = line.rstrip("\n").split(",")
            ph.append(c[1])
            rows.append(c)
    d = T.read_csv_cols(p, ["t_s", "v", "w", "cmd_lin", "cmd_ang"])
    d["phase"] = ph
    return d


def load_odom(rec):
    p = os.path.join(rec, "odom.csv")
    if not os.path.exists(p):
        return None
    d = T.read_csv_cols(p, ["t_ns", "v_mps", "w_dps"])
    return {"t": d["t_ns"] / 1e9, "v": d["v_mps"], "w": d["w_dps"]}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--root", default=os.path.expanduser("~/rover-data/recordings"))
    ap.add_argument("--rec", nargs="*")
    ap.add_argument("--days", nargs="*", default=["20261209", "20261210", "20261211"])
    ap.add_argument("--tau-rest", type=float, default=1.0)
    ap.add_argument("--tau-slow", type=float, default=30.0)
    ap.add_argument("--g-rest", type=float, default=0.04)
    ap.add_argument("--events", type=float, default=3.0, help="list the stretches over this many degrees (rule)")
    ap.add_argument("--rebase", action="store_true", help="re-take the reference at the start of every drive leg")
    ap.add_argument("--metric", default="both", choices=["grv", "accel", "both"])
    ap.add_argument("--tau-a", type=float, default=0.15)
    ap.add_argument("--end-s", type=float, default=0.0, help="ignore the last N s of every run (the lifts and Stop)")
    a = ap.parse_args()
    recs = a.rec
    if not recs:
        recs = []
        for d in a.days:
            recs += sorted(glob.glob(os.path.join(a.root, d + "-*")))
    thr = [3, 4, 6, 8]
    holds = [0.1, 0.2, 0.5]
    tot_over = {(h, th): 0 for h in holds for th in thr}
    print("%-16s %6s | start: max tot  |p|   |r| | rule: max tot  |p|  |r| | stretches>thr for >=hold (rule dev): 3deg 0.1/0.2/0.5  4deg  6deg  8deg" % ("recording", "dur_s"))
    listing = []
    for rec in recs:
        name = os.path.basename(rec)
        try:
            ts = T.tilt_series(rec)
            d = T.load_events(rec)
        except Exception as e:  # pragma: no cover
            print(name, "unreadable:", e)
            continue
        if ts is None:
            print(name, "no GRV")
            continue
        t, p, r, tot = ts
        trace = load_trace(rec)
        odom = load_odom(rec)
        REBASE.clear()
        if a.rebase and trace is not None:
            prev = ""
            for tt, ph in zip(trace["t_s"], trace["phase"]):
                if ph == "drive" and prev != "drive":
                    REBASE.append(tt)
                prev = ph
        u = T.up_vectors(d[T.GRV][1])
        gn = gyro_norm_at(d[T.GYRO][0], d[T.GYRO][1], t)
        devg, dvg = rule_series(t, u, gn, a.tau_rest, a.tau_slow, a.g_rest)
        if a.metric == "grv":
            dev = devg
        else:
            ta, acc = d[T.ACCEL]
            deva, dva = accel_series(ta, acc, d[T.GYRO][0], np.linalg.norm(d[T.GYRO][1], axis=1), a.tau_a, a.tau_rest, a.tau_slow, a.g_rest)
            if a.metric == "accel":
                dev = deva
            else:
                kk = np.clip(np.searchsorted(t, ta, side="right") - 1, 0, len(t) - 1)
                dg = dvg[kk]
                ng = np.linalg.norm(dg, axis=1)
                along = np.einsum("ij,ij->i", dva, dg) / np.maximum(ng, 1e-9)  # the accelerometer's deviation along the GRV's
                alongdeg = np.degrees(2 * np.arcsin(np.clip(0.5 * np.maximum(along, 0.0), 0, 1)))
                dev = np.minimum(alongdeg, devg[kk])
            t_all = t
            t = ta
            p = np.interp(ta, t_all, p)
            r = np.interp(ta, t_all, r)
            tot = np.interp(ta, t_all, tot)
            u = np.stack([np.interp(ta, t_all, u[:, k]) for k in range(3)], axis=1)
        keep = t <= t[-1] - a.end_s
        cells = []
        for th in thr:
            rs = runs_over(t[keep], dev[keep], th)
            for h in holds:
                c = sum(1 for (_t0, du, _pk) in rs if du >= h)
                tot_over[(h, th)] += c
                if th in (3,):
                    cells.append(c)
                elif h == 0.2:
                    cells.append(c)
        for (t0, du, pk) in runs_over(t[keep], dev[keep], a.events):
            if du >= 0.1:
                listing.append((name, t0, du, pk, phase_of(rec, trace, odom, t0)))
        print("%-16s %6.1f | %12.2f %5.2f %5.2f | %12.2f %5.2f %5.2f | %s" % (
            name, t[-1] - t[0], tot[keep].max(), np.abs(p[keep]).max(), np.abs(r[keep]).max(), dev[keep].max(),
            np.abs(np.degrees(np.arcsin(np.clip(u[keep][:, 0], -1, 1)))).max(), np.abs(np.degrees(np.arcsin(np.clip(u[keep][:, 1], -1, 1)))).max(),
            " ".join(str(c) for c in cells)))
    print()
    print("totals over the set (stretches of the rule's deviation above threshold lasting at least hold):")
    print("thr\\hold  " + "  ".join("%5.1fs" % h for h in holds))
    for th in thr:
        print("%4d deg  " % th + "  ".join("%6d" % tot_over[(h, th)] for h in holds))
    print()
    print("stretches over %.1f deg for >= 0.1 s (rule deviation):" % a.events)
    for (name, t0, du, pk, ph) in listing:
        print("  %s t=%.1f dur %.2f s peak %.2f deg | %s" % (name, t0, du, pk, ph))


if __name__ == "__main__":
    main()
