#!/usr/bin/env python3
"""When a threshold (deg) held for a time would have fired on one recording, with the survey's combined metric
(accelerometer along the game rotation vector's deviation, the smaller of the two), and how long before the run's end.
usage: python3 -I tools/tilt_fire_times.py REC [--rebase] [--thr 4 6 8] [--hold 0 0.1 0.2 0.5]"""
import argparse
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import tilt_lib as T  # noqa: E402
import tilt_survey as S  # noqa: E402


def combined(rec, rebase):
    d = T.load_events(rec)
    t, q = d[T.GRV]
    u = T.up_vectors(q)
    gn_g = np.linalg.norm(d[T.GYRO][1], axis=1)
    S.REBASE.clear()
    if rebase:
        tr = S.load_trace(rec)
        if tr is not None:
            prev = ""
            for tt, ph in zip(tr["t_s"], tr["phase"]):
                if ph == "drive" and prev != "drive":
                    S.REBASE.append(tt)
                prev = ph
    devg, dvg = S.rule_series(t, u, S.gyro_norm_at(d[T.GYRO][0], d[T.GYRO][1], t))
    ta, acc = d[T.ACCEL]
    deva, dva = S.accel_series(ta, acc, d[T.GYRO][0], gn_g)
    kk = np.clip(np.searchsorted(t, ta, side="right") - 1, 0, len(t) - 1)
    dg = dvg[kk]
    ng = np.linalg.norm(dg, axis=1)
    along = np.einsum("ij,ij->i", dva, dg) / np.maximum(ng, 1e-9)
    alongdeg = np.degrees(2 * np.arcsin(np.clip(0.5 * np.maximum(along, 0.0), 0, 1)))
    return ta, np.minimum(alongdeg, devg[kk])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("rec")
    ap.add_argument("--rebase", action="store_true")
    ap.add_argument("--thr", nargs="*", type=float, default=[4, 6, 8])
    ap.add_argument("--hold", nargs="*", type=float, default=[0.0, 0.1, 0.2, 0.5])
    ap.add_argument("--end", type=float, default=None, help="the run's end (boot s); default the last trace time")
    a = ap.parse_args()
    t, dev = combined(a.rec, a.rebase)
    end = a.end
    if end is None:
        tr = S.load_trace(a.rec)
        end = tr["t_s"][-1] if tr is not None else t[-1]
    print("run end %.3f (only the last 60 s are searched)" % end)
    keep = t > end - 60.0
    t, dev = t[keep], dev[keep]
    for th in a.thr:
        for h in a.hold:
            above = dev > th
            t_fire = None
            i = 0
            n = len(t)
            while i < n:
                if above[i]:
                    j = i
                    while j + 1 < n and above[j + 1]:
                        j += 1
                    if t[j] - t[i] >= h:
                        t_fire = t[i] + h
                        break
                    i = j + 1
                else:
                    i += 1
            if t_fire is None:
                print("thr %.0f hold %.1f: never" % (th, h))
            else:
                print("thr %.0f hold %.1f: fires at %.3f s, %.2f s before the end" % (th, h, t_fire, end - t_fire))


if __name__ == "__main__":
    main()
