#!/usr/bin/env python3
"""The survey's per-sample deviations (GRV, accelerometer, combined) for a window of one recording, to see why a stretch
fired. usage: python3 -I tools/tilt_dev_window.py REC FROM_S TO_S [--rebase] [--step 0.1]"""
import argparse
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import tilt_lib as T  # noqa: E402
import tilt_survey as S  # noqa: E402


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("rec")
    ap.add_argument("t0", type=float)
    ap.add_argument("t1", type=float)
    ap.add_argument("--rebase", action="store_true")
    ap.add_argument("--step", type=float, default=0.1)
    a = ap.parse_args()
    d = T.load_events(a.rec)
    t, q = d[T.GRV]
    u = T.up_vectors(q)
    gn_g = np.linalg.norm(d[T.GYRO][1], axis=1)
    gn = S.gyro_norm_at(d[T.GYRO][0], d[T.GYRO][1], t)
    S.REBASE.clear()
    if a.rebase:
        tr = S.load_trace(a.rec)
        prev = ""
        for tt, ph in zip(tr["t_s"], tr["phase"]):
            if ph == "drive" and prev != "drive":
                S.REBASE.append(tt)
            prev = ph
    devg, dvg = S.rule_series(t, u, gn)
    ta, acc = d[T.ACCEL]
    deva, dva = S.accel_series(ta, acc, d[T.GYRO][0], gn_g)
    x = a.t0
    print("rebase times in window:", [round(r, 2) for r in S.REBASE if a.t0 <= r <= a.t1])
    while x <= a.t1:
        kg = min(np.searchsorted(t, x), len(t) - 1)
        ka = min(np.searchsorted(ta, x), len(ta) - 1)
        print("%8.2f grv dev %5.2f  accel dev %5.2f" % (x, devg[kg], deva[ka]))
        x += a.step


if __name__ == "__main__":
    main()
