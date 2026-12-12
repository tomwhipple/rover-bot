#!/usr/bin/env python3
"""A per-drive length from the camera alone, tried on recordings before it is built into the filter (docs/2026-12-12-drive-scale.md section 4). Numbers only.

    drive_scale_est.py [--truth TRUTH_CSV] LEG:TAPE_MM:FRONT_END_CSV:ODOM_CSV [...]

For each drive (the frames from two before the first driven frame to eight after the last): every frame whose floor fit passes a weak gate (inliers,
quality, residual) gives a speed; a frame that fails (or reads far from the others) is given the median of the last `ring` accepted speeds; the length is the sum.
Prints the length over the tape's distance for a few gates and rings, with the quality figure the filter would see (accepted frames, and the
spread of the accepted speeds over their median). The fit's readings are the camera model's own metres (the replay's floor scale must be 1000).
"""
import csv
import math
import sys


def est(fe, od, lo, hi, gate, ring, hampel):
    acc: list[float] = []
    total, n_acc, spread = 0.0, 0, []
    for i in range(lo, hi + 1):
        f = fe[i]
        ok = f["floor_valid"] == "1" and int(f["floor_inliers"]) >= gate[0] and float(f["floor_quality"]) >= gate[1] and float(f["floor_rms_px"]) <= gate[2]
        v = float(f["floor_fwd_mm"]) if ok else None
        med = sorted(acc[-ring:])[len(acc[-ring:]) // 2] if acc else None
        if v is not None and hampel > 0 and med is not None and len(acc) >= 4:
            win = sorted(acc[-ring:])
            mad = sorted(abs(a - med) for a in win)[len(win) // 2] * 1.4826
            if abs(v - med) > hampel * max(mad, 0.25 * abs(med), 1.0):
                v = None
        if v is not None:
            acc.append(v)
            total += v
            n_acc += 1
            if med:
                spread.append(abs(v - med) / max(abs(med), 1.0))
        else:
            total += med if med is not None else 0.0
    return total, n_acc, (sorted(spread)[len(spread) // 2] if spread else float("nan"))


def main():
    legs = []
    for a in sys.argv[1:]:
        leg, tape_s, fe_path, od_path = a.split(":")
        legs.append((leg, float(tape_s), list(csv.DictReader(open(fe_path))), list(csv.DictReader(open(od_path)))))
    variants = [("gate 12/0.3/0.7 ring 12", (12, 0.3, 0.7), 12, 0), ("gate 12/0.3/0.7 ring 12 hampel 3", (12, 0.3, 0.7), 12, 3.0),
                ("gate 20/0.5/0.45 ring 12 hampel 3", (20, 0.5, 0.45), 12, 3.0), ("gate 8/0.2/0.8 ring 16 hampel 3", (8, 0.2, 0.8), 16, 3.0),
                ("gate 12/0.3/0.7 ring 6 hampel 3", (12, 0.3, 0.7), 6, 3.0)]
    for name, gate, ring, hampel in variants:
        row: list[str] = []
        tot, tape_tot = 0.0, 0.0
        for leg, tape, fe, od in legs:
            dr = [i for i, r in enumerate(od) if r["driven"] == "1"]
            lo, hi = max(dr[0] - 2, 0), min(dr[-1] + 8, len(od) - 1)
            total, n_acc, med_spread = est(fe, od, lo, hi, gate, ring, hampel)
            row.append("%s %.2f (n %d/%d, spread %.2f)" % (leg, total / tape, n_acc, hi - lo + 1, med_spread))
            tot += total
            tape_tot += tape
        print("%-36s all %.2f   %s" % (name, tot / tape_tot, "   ".join(row)))
    return 0


if __name__ == "__main__":
    sys.exit(main())
