#!/usr/bin/env python3
"""A window of one recording: the GRV tilt (pitch, roll, total against the start level), the accelerometer's tilt, and
what the explorer or the odometry was doing. usage: python3 -I tools/tilt_window.py REC FROM_S TO_S [--step 0.1]"""
import argparse
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import tilt_lib as T  # noqa: E402


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("rec")
    ap.add_argument("t0", type=float)
    ap.add_argument("t1", type=float)
    ap.add_argument("--step", type=float, default=0.1)
    a = ap.parse_args()
    d = T.load_events(a.rec)
    t, p, r, tot = T.tilt_series(a.rec)
    ta, ac = d[T.ACCEL]
    tg, g = d[T.GYRO]
    ap_, ar_ = T.pitch_roll_of(ac / np.linalg.norm(ac, axis=1)[:, None])
    p0 = np.median(np.degrees(ap_[ta < ta[0] + 2]))
    r0 = np.median(np.degrees(ar_[ta < ta[0] + 2]))
    tp = os.path.join(a.rec, "explore-trace.csv")
    ex = T.read_csv_cols(tp, ["t_s", "v", "w", "cmd_lin", "cmd_ang", "stop_n", "stucks", "flags"]) if os.path.exists(tp) else None
    ph = []
    if ex is not None:
        with open(tp) as f:
            f.readline()
            ph = [ln.split(",")[1] for ln in f if ln.strip()]
    x = a.t0
    while x <= a.t1:
        k = min(np.searchsorted(t, x), len(t) - 1)
        ka = min(np.searchsorted(ta, x), len(ta) - 1)
        kg = min(np.searchsorted(tg, x), len(tg) - 1)
        s = "%8.2f grv p %+6.2f r %+6.2f tot %5.2f | acc p %+6.2f r %+6.2f |g| %.2f | gyro %+.2f %+.2f %+.2f" % (
            x, p[k], r[k], tot[k], np.degrees(ap_[ka]) - p0, np.degrees(ar_[ka]) - r0, np.linalg.norm(ac[ka]) / 9.80665 * 9.80665 / 9.80665 if False else np.linalg.norm(ac[ka]),
            g[kg, 0], g[kg, 1], g[kg, 2])
        if ex is not None:
            e = min(np.searchsorted(ex["t_s"], x), len(ex["t_s"]) - 1)
            s += " | %s cmd %.2f/%+.2f v %.3f w %+.2f stuck %d flags %d" % (ph[e], ex["cmd_lin"][e], ex["cmd_ang"][e], ex["v"][e], ex["w"][e], ex["stucks"][e], ex["flags"][e])
        print(s)
        x += a.step


if __name__ == "__main__":
    main()
