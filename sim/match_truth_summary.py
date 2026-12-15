#!/usr/bin/env python3
"""The summary of the station matcher's truth table (docs/2026-12-07-match-truth.md).

    match_truth_summary.py TSV [TSV ...] [--by-run] [--worst N] [--odo-gate HEAD_DEG,PLACE_M,K[,HEAD_K,LEG_GAIN]]

Each TSV is slam-match's `--tsv` output for one recording (a row per station pair, with the twin's truth columns). Prints, over all
the rows given: how many pairs, how many the matcher refused (and by which gate), how many it accepted (full: heading and direction
claimed; heading: heading only), and for the accepted ones the error of the heading change (and of the direction for the full ones)
in degrees and in units of the claimed sd: the share within 2 sd and within 3 sd, the worst error, and how many are WRONG (a heading
error over WRONG_DELTA_DEG, or a direction error over WRONG_ALPHA_DEG). The wrong direction of a full match is counted as a wrong
accept even when the heading is right: the graph uses it. --odo-gate re-judges the accepted rows of a table made before the matcher had its
odometry gate (pi/slam/station_match.hpp odometry_disagrees, docs/2026-12-14-wrong-accepts.md) with that gate: a row it refuses becomes a refusal.
HEAD_K and LEG_GAIN are the heading's own (odo_head_k, odo_head_leg_gain, docs/2026-12-15-remaining-accepts.md); without them the heading uses K
and a gain of 1, the gate's first form. Tables without the odo_sd_h_leg / odo_sd_p_leg columns get no leg sd (the strictest form). Standard library only.
"""
import argparse
import collections
import csv
import math
import sys
from typing import Any

WRONG_DELTA_DEG = 5.0
WRONG_ALPHA_DEG = 20.0
GOOD_DELTA_DEG = 3.0


def fnum(s):
    try:
        v = float(s)
    except (TypeError, ValueError):
        return math.nan
    return v


def read(paths):
    rows = []
    for p in paths:
        with open(p) as f:
            for r in csv.DictReader(f, delimiter="\t"):
                r["_file"] = p
                rows.append(r)
    return rows


def wrong(r):
    ed = abs(fnum(r["err_delta"]))
    if ed > WRONG_DELTA_DEG:
        return True
    if r["verdict"] == "full" and abs(fnum(r["err_alpha"])) > WRONG_ALPHA_DEG:
        return True
    return False


def good(r):
    return abs(fnum(r["err_delta"])) <= GOOD_DELTA_DEG and (r["verdict"] != "full" or abs(fnum(r["err_alpha"])) <= WRONG_ALPHA_DEG)


HEAD_AHEAD_M = 0.08  # the matcher's sweep.head_ahead_m


def odo_gate_refuses(r, head_floor_deg, place_floor_m, k, head_k=None, leg_gain=1.0):
    """The reason pi/slam/station_match.hpp odometry_disagrees would refuse this accepted row for, or "" (the same arithmetic)."""
    od = math.radians(fnum(r["odo_delta"]))
    tx = fnum(r["odo_dx"]) + (math.cos(od) - 1.0) * HEAD_AHEAD_M
    ty = fnum(r["odo_dy"]) + math.sin(od) * HEAD_AHEAD_M
    sdh = fnum(r.get("odo_sd_h_leg", "0"))
    sdp = fnum(r.get("odo_sd_p_leg", "0"))
    sdh = 0.0 if math.isnan(sdh) else math.radians(sdh)
    sdp = 0.0 if math.isnan(sdp) else sdp
    sd = math.radians(fnum(r["sd_delta"]))
    dev = abs(math.remainder(math.radians(fnum(r["est_delta"])) - od, 2 * math.pi))
    hk = k if head_k is None else head_k
    if dev > max(math.radians(head_floor_deg), hk * math.sqrt(sd * sd + (leg_gain * sdh) ** 2)):
        return "heading disagrees with the estimate's"
    if r["verdict"] == "full":
        a = math.radians(fnum(r["est_alpha"]))
        ux, uy = math.cos(a), math.sin(a)
        off = abs(tx * uy - ty * ux) if tx * ux + ty * uy >= 0 else math.hypot(tx, ty)
        if off > max(place_floor_m, k * sdp):
            return "direction misses the estimate's place"
    return ""


def share(vals, k):
    vals = [v for v in vals if not math.isnan(v)]
    if not vals:
        return "n/a"
    n = sum(1 for v in vals if abs(v) <= k)
    return "%d of %d (%.0f %%)" % (n, len(vals), 100.0 * n / len(vals))


def summarise(rows, title, worst):
    print("== %s ==" % title)
    n = len(rows)
    if n == 0:
        print("  no rows")
        return
    acc = [r for r in rows if r["verdict"] in ("full", "heading")]
    full = [r for r in rows if r["verdict"] == "full"]
    hd = [r for r in rows if r["verdict"] == "heading"]
    print("  pairs %d: accepted %d (%.0f %%): full %d, heading only %d; refused %d" % (n, len(acc), 100.0 * len(acc) / n, len(full), len(hd), n - len(acc)))
    gates = collections.Counter(r["why"] for r in rows if r["verdict"] == "refused")
    for g, c in gates.most_common():
        print("    refused by %-62s %d" % (g, c))
    if acc:
        ed = [fnum(r["err_delta_sd"]) for r in acc]
        print("  accepted, heading: within 2 claimed sd %s, within 3 sd %s; worst %.1f deg" % (
            share(ed, 2), share(ed, 3), max(abs(fnum(r["err_delta"])) for r in acc)))
        print("    mean claimed sd %.2f deg, median |error| %.2f deg, rms error %.2f deg" % (
            sum(fnum(r["sd_delta"]) for r in acc) / len(acc),
            sorted(abs(fnum(r["err_delta"])) for r in acc)[len(acc) // 2],
            math.sqrt(sum(fnum(r["err_delta"]) ** 2 for r in acc) / len(acc))))
    if full:
        ea = [fnum(r["err_alpha_sd"]) for r in full]
        print("  accepted full, direction: within 2 claimed sd %s, within 3 sd %s; worst %.1f deg" % (
            share(ea, 2), share(ea, 3), max(abs(fnum(r["err_alpha"])) for r in full)))
    w = [r for r in acc if wrong(r)]
    g = [r for r in acc if good(r)]
    print("  accepted and WRONG (heading over %.0f deg, or direction over %.0f deg): %d of %d; accepted and good (heading within %.0f deg): %d" % (
        WRONG_DELTA_DEG, WRONG_ALPHA_DEG, len(w), len(acc), GOOD_DELTA_DEG, len(g)))
    if worst > 0:
        for r in sorted(w, key=lambda q: -abs(fnum(q["err_delta"])))[:worst]:
            print("    %-28s %s-%s %s: true %+.0f deg claimed %+.1f (sd %.1f) err %+.1f deg; direction true %+.0f est %s err %s" % (
                r["run"], r["A"].split("#")[-1], r["B"].split("#")[-1], r["verdict"], fnum(r["true_delta"]), fnum(r["est_delta"]), fnum(r["sd_delta"]),
                fnum(r["err_delta"]), fnum(r["true_alpha"]), r["est_alpha"], r["err_alpha"]))


def keyframe_pans(paths):
    """The keyframes' stamped pan against the true pan (the `.kf` file beside each table), when there is one."""
    errs = []
    for p in paths:
        try:
            with open(p + ".kf") as f:
                errs += [fnum(r["err_pan"]) for r in csv.DictReader(f, delimiter="\t")]
        except OSError:
            pass
    errs = [e for e in errs if not math.isnan(e)]
    if errs:
        print("== keyframes' stamped pan against the true pan: %d keyframes, mean error %+.2f deg, rms %.2f deg, worst %.1f deg, over 3 deg: %d ==" % (
            len(errs), sum(errs) / len(errs), math.sqrt(sum(e * e for e in errs) / len(errs)), max(abs(e) for e in errs), sum(1 for e in errs if abs(e) > 3.0)))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("tsv", nargs="+")
    ap.add_argument("--by-run", action="store_true", help="also one summary per run label")
    ap.add_argument("--accepted", action="store_true", help="also list every accepted pair with its numbers")
    ap.add_argument("--worst", type=int, default=6, help="list this many of the worst wrong accepts (default 6)")
    ap.add_argument("--odo-gate", metavar="HEAD_DEG,PLACE_M,K[,HEAD_K,LEG_GAIN]",
                    help="re-judge the accepted rows with the matcher's odometry gate (its defaults: 4.5,0.4,3,2,2.5; the first form: 8,0.4,3)")
    args = ap.parse_args()
    rows = read(args.tsv)
    if args.odo_gate:
        gv = [float(v) for v in args.odo_gate.split(",")]
        if len(gv) not in (3, 5):
            ap.error("--odo-gate takes HEAD_DEG,PLACE_M,K or HEAD_DEG,PLACE_M,K,HEAD_K,LEG_GAIN")
        for r in rows:
            if r["verdict"] in ("full", "heading"):
                why = odo_gate_refuses(r, *gv)
                if why:
                    r["verdict"], r["why"] = "refused", why + " (re-judged)"
    keyframe_pans(args.tsv)
    summarise(rows, "all %d tables" % len(args.tsv), args.worst)
    groups: Any = collections.OrderedDict()
    for r in rows:
        key = r["run"].rsplit("-", 1)[0]
        groups.setdefault(key, []).append(r)
    for k, v in groups.items():
        summarise(v, k, 0)
    if args.accepted:
        print("== every accepted pair ==")
        print("  %-16s %-5s %-7s %8s %9s %5s %8s %8s %5s %5s %5s %5s %5s %6s %6s %5s %s" % (
            "run", "pair", "verdict", "true_d", "est_d", "sd", "err_d", "err_a", "inl", "uniq", "span", "rot", "2nd", "truth", "sonar", "cells", "wrong"))
        for r in rows:
            if r["verdict"] in ("full", "heading"):
                print("  %-16s %-5s %-7s %8.1f %9.1f %5.1f %8.1f %8s %5s %5s %5s %5s %5s %6s %6s %5s %s" % (
                    r["run"], r["A"].split("#")[-1] + ">" + r["B"].split("#")[-1], r["verdict"], fnum(r["true_delta"]), fnum(r["est_delta"]), fnum(r["sd_delta"]),
                    fnum(r["err_delta"]), r["err_alpha"], r["inliers"], r["unique"], r["az_span"], r["rot_fraction"], r["second_inl"], r["truth_inl"],
                    r["sonar_viol"] if r["sonar_conclusive"] == "1" else "-", r.get("cells", "-"), "WRONG" if wrong(r) else ""))
    if args.by_run:
        runs: Any = collections.OrderedDict()
        for r in rows:
            runs.setdefault(r["run"], []).append(r)
        for k, v in runs.items():
            summarise(v, k, 0)
    return 0


if __name__ == "__main__":
    sys.exit(main())
