#!/usr/bin/env python3
"""Step 1 of docs/2026-12-11-tilt-stop.md: the tilt of one recording against time, with what the explorer was doing.

usage: python3 -I tools/tilt_event.py REC [--last 60] [--step 1.0]
"""
import argparse
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import tilt_lib as T  # noqa: E402


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("rec")
    ap.add_argument("--last", type=float, default=60.0)
    ap.add_argument("--step", type=float, default=1.0)
    ap.add_argument("--fine", nargs=2, type=float, metavar=("FROM", "TO"), help="seconds before the end, 0.1 s rows")
    a = ap.parse_args()
    t, p, r, tot = T.tilt_series(a.rec)
    ex = T.read_csv_cols(os.path.join(a.rec, "explore-trace.csv"),
                         ["t_s", "v", "w", "cmd_lin", "cmd_ang", "legs", "stations", "stop_n"])
    et = ex["t_s"]
    tend = et[-1]
    print("imu %.3f .. %.3f s boot (n=%d, %.1f Hz); trace %.3f .. %.3f" % (t[0], t[-1], len(t), len(t) / (t[-1] - t[0]), et[0], tend))
    print("whole run: max total %.2f deg, max |pitch| %.2f, max |roll| %.2f" % (tot.max(), np.abs(p).max(), np.abs(r).max()))

    def row(tt, label=""):
        k = np.searchsorted(t, tt)
        k = min(k, len(t) - 1)
        e = min(np.searchsorted(et, tt), len(et) - 1)
        print("%7.1f (end-%5.1f) pitch %+6.2f roll %+6.2f tot %5.2f | cmd %.3f/%+.2f v %.3f w %+.2f leg %d st %d stop %d %s" % (
            tt, tend - tt, p[k], r[k], tot[k], ex["cmd_lin"][e], ex["cmd_ang"][e], ex["v"][e], ex["w"][e],
            ex["legs"][e], ex["stations"][e], ex["stop_n"][e], label))

    if a.fine:
        x = tend - a.fine[0]
        while x <= tend - a.fine[1] + 1e-9:
            row(x)
            x += 0.1
        return
    x = tend - a.last
    while x <= max(t[-1], tend) + 1e-9:
        row(x)
        x += a.step


if __name__ == "__main__":
    main()
