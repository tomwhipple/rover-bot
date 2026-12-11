#!/usr/bin/env python3
"""The breakaway level against the pack voltage (docs/2026-12-11-tilt-stop.md, "the push stop and the battery").

For every drive leg that moved 30 mm (stall_survey.analyse): the command level at which it broke away, and the pack voltage of the State events during
the first second of the leg. Then the fit, level = a + b * (V_ref / V), the highest level seen at the lowest packs, and what the fit predicts at 11.25 V.

usage: python3 -I tools/stall_pack.py PACK_TXT   (PACK_TXT: the output of `slam-tilt --pack DIR...`: "recording t_s volts" lines)
"""
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import stall_survey as S  # noqa: E402

ROOT = os.path.expanduser("~/rover-data/recordings")


def main():
    pack = {}
    with open(sys.argv[1]) as f:
        for ln in f:
            p = ln.split()
            if len(p) == 3 and p[0][:2] == "20":
                pack.setdefault(p[0], []).append((float(p[1]), float(p[2])))
    rows = []
    for rec in sorted(pack):
        got = S.legs_of(os.path.join(ROOT, rec))
        if not got:
            continue
        d, legs = got
        pt = np.array([a for a, _ in pack[rec]])
        pv = np.array([b for _, b in pack[rec]])
        for i, j in legs:
            r = S.analyse(d, i, j, 0.03, 0.02)
            if r is None or r["first_t"] is None:
                continue
            sel = (pt >= r["t0"]) & (pt <= r["t0"] + r["first_t"] + 0.5)
            if not sel.any():
                k = int(np.argmin(np.abs(pt - r["t0"])))
                if abs(pt[k] - r["t0"]) > 2.0:
                    continue
                v = pv[k]
            else:
                v = float(np.median(pv[sel]))
            rows.append((rec, r["t0"], v, r["first_c"], r["first_t"]))
    a = np.array([(r[2], r[3]) for r in rows])
    print("legs that moved 30 mm with a pack reading: %d in %d recordings" % (len(rows), len({r[0] for r in rows})))
    print("pack V over the legs: min %.2f p5 %.2f p50 %.2f p95 %.2f max %.2f" % (a[:, 0].min(), *np.percentile(a[:, 0], [5, 50, 95]), a[:, 0].max()))
    print("breakaway level: p50 %.2f p90 %.2f p99 %.2f max %.2f" % (*np.percentile(a[:, 1], [50, 90, 99]), a[:, 1].max()))
    print("\nby pack voltage:  V range | legs | p50 | p90 | max level at breakaway")
    edges = [0, 11.5, 11.8, 12.1, 12.4, 12.7, 99]
    for lo, hi in zip(edges, edges[1:]):
        m = (a[:, 0] >= lo) & (a[:, 0] < hi)
        if m.sum():
            print("  %5.1f-%5.1f | %4d | %.2f | %.2f | %.2f" % (lo, hi, m.sum(), np.percentile(a[m, 1], 50), np.percentile(a[m, 1], 90), a[m, 1].max()))
    vref = 12.0
    x = vref / a[:, 0]
    b, c = np.polyfit(x, a[:, 1], 1)
    res = a[:, 1] - (b * x + c)
    print("\nfit  level = %.3f * (%.1f / V) + %.3f   (slope of level per unit V_ref/V: %.3f), residual sd %.3f, r = %.2f" % (b, vref, c, b, res.std(), np.corrcoef(x, a[:, 1])[0, 1]))
    lo_v = np.percentile(a[:, 0], 5)
    low = a[:, 0] <= lo_v
    print("lowest-pack 5%% (V <= %.2f): %d legs, highest breakaway level %.2f" % (lo_v, low.sum(), a[low, 1].max()))
    for v in (12.0, 11.7, 11.25):
        print("fit at %.2f V: mean %.2f, +2 sd %.2f; scaled 0.55 * (12.5 / %.2f) = %.2f" % (v, b * vref / v + c, b * vref / v + c + 2 * res.std(), v, 0.55 * 12.5 / v))
    # the line fitted to the highest of each voltage bin (the envelope), which is what a threshold has to clear
    print("\nspread of V: sd %.2f V (a fit over a spread this narrow says little outside it)" % a[:, 0].std())
    worst = sorted(rows, key=lambda r: -r[3])[:8]
    print("the 8 highest breakaway levels:")
    for r in worst:
        print("  %s t=%.1f  V %.2f  level %.2f  after %.2f s" % r)
    scaled_rule(pack)


def level_at(v, ref_v=12.4, level=0.60, lo=11.0, hi=12.6):
    """The push stop's level at pack voltage v: level * ref_v / clamp(v) (explorer.hpp stall_level_at)."""
    return level * ref_v / min(max(v, lo), hi)


def scaled_rule(pack, wait=0.8, mark_m=0.02):
    """Every drive leg of the set against the rule `no mark_m of new ground for wait while the command is at least level_at(pack V)`."""
    import math
    normal, inc, n = [], None, 0
    for rec in sorted(pack):
        got = S.legs_of(os.path.join(ROOT, rec))
        if not got:
            continue
        d, legs = got
        pt = np.array([a for a, _ in pack[rec]])
        pv = np.array([b for _, b in pack[rec]])
        t, x, y, c = d["t_s"], d["x"], d["y"], d["cmd_lin"]
        for i, j in legs:
            n += 1
            mx, my, mt = x[i], y[i], t[i]
            for k in range(i, j + 1):
                if not c[k] > 0:
                    mx, my, mt = x[k], y[k], t[k]
                    continue
                if math.hypot(x[k] - mx, y[k] - my) >= mark_m:
                    mx, my, mt = x[k], y[k], t[k]
                if t[k] - mt >= wait:
                    v = float(pv[int(np.argmin(np.abs(pt - t[k])))])
                    if c[k] >= level_at(v) - 1e-9:
                        if rec == "20261211-163525" and t[i] > 600:
                            inc = (t[k], v, c[k])
                        else:
                            normal.append((rec, t[k], v, c[k]))
                        break
    print("\nthe scaled rule (level %.2f at 12.4 V, times 12.4 / V, V clamped 11.0 to 12.6; wait %.1f s, mark %.0f cm) over %d drive legs:" % (0.60, wait, mark_m * 100, n))
    print("  levels: 12.5 V %.3f, 12.0 V %.3f, 11.7 V %.3f, 11.25 V %.3f, 11.0 V %.3f" % tuple(level_at(v) for v in (12.5, 12.0, 11.7, 11.25, 11.0)))
    print("  margin at 11.25 V over the breakaway the 0.55 at 12.5 V would need there (x 12.5/11.25 = %.2f): %.3f" % (0.55 * 12.5 / 11.25, level_at(11.25) - 0.55 * 12.5 / 11.25))
    print("  normal legs stopped: %d %s" % (len(normal), normal))
    if inc:
        print("  incident: fires at %.2f (pack %.2f V, level %.2f): %.2f s before the surge at 614.45" % (inc[0], inc[1], inc[2], 614.45 - inc[0]))


main()
