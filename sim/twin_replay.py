#!/usr/bin/env python3
"""Replays the real rover's applied PWMs (recordings of 2026-12-07) through the MuJoCo twin and tables its turn against the gyro's.

The twin's own drive (rover_twin.Drive, the code the twin runs) is stepped with the PWM that the recording's State showed, 1 ms at a time,
from rest at the start of each window: no firmware, no camera, no clock, so the numbers are the same each time. The table is the one in
docs/2026-12-07-unequal-wheels.md: per window the gyro's turn and the twin's, the rms of their difference in 50 ms bins, and the twin's
distance.

  python3 -I sim/twin_replay.py [--wheels carpet-2026-12-07|equal] [--recordings DIR] [--only NAME]
"""
import argparse
import math
import os
import sys
from typing import Any

import mujoco
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import fit_wheels as fw  # noqa: E402
import rover_twin as rt  # noqa: E402


def replay(win, model, wheels, pack_v):
    """-> yaw rate and forward speed of the twin on each 1 ms step of the window."""
    data = mujoco.MjData(model)
    drive = rt.Drive(model, wheels)
    mujoco.mj_forward(model, data)
    v_motor = max(pack_v - rt.L293D_DROP_V, 0.0)
    n = int((win.t1 - win.t0) / rt.STEP_S)
    om = np.zeros(n)
    sp = np.zeros(n)
    root = model.joint("root").dofadr[0]
    for i in range(n):
        j = min(int(i * rt.STEP_S / fw.DT), len(win.l) - 1)
        drive.apply(data, int(win.l[j]), int(win.r[j]), v_motor)
        mujoco.mj_step(model, data)
        om[i] = data.qvel[root + 5]
        sp[i] = math.hypot(data.qvel[root], data.qvel[root + 1])
    return om, sp


def pivot_rate(model, wheels, sign, pwm=90):
    """The twin's steady yaw rate (deg/s, positive in the direction of the pivot) of a pivot at +-pwm, for 2 s."""
    data = mujoco.MjData(model)
    drive = rt.Drive(model, wheels)
    mujoco.mj_forward(model, data)
    root = model.joint("root").dofadr[0]
    for _ in range(int(2.0 / rt.STEP_S)):
        drive.apply(data, -sign * pwm, sign * pwm, 12.0 - rt.L293D_DROP_V)
        mujoco.mj_step(model, data)
    return math.degrees(data.qvel[root + 5]) * sign


def residuals(p, wins, model):
    """As sim/fit_wheels.py's, on the twin's own physics."""
    wheels = fw.pack_to_wheels(p)
    res = []
    for win in wins:
        om, sp = replay(win, model, wheels, win.pack)
        per = int(round(fw.BIN / rt.STEP_S))
        mo = om[:len(win.bin_t) * per].reshape(len(win.bin_t), -1).mean(axis=1)
        ok = np.isfinite(win.bin_rate)
        res.extend((np.degrees(mo[ok] - win.bin_rate[ok]) / 4.0).tolist())
        if win.dist is not None and not math.isnan(win.dist):
            res.append((float(sp.sum() * rt.STEP_S) - win.dist) / win.dist_sigma)
    res.append((pivot_rate(model, wheels, 1) - 140.0) / 15.0)
    res.append((pivot_rate(model, wheels, -1) - 140.0) / 15.0)
    return np.array(res)


def fit(wins, model, p0):
    lo = np.array([0.05, 0.05, 0.05, 0.05, 0.0, 0.0, 0.0])
    hi = np.array([0.40, 3.0, 0.40, 3.0, 4.0, 0.30, 0.20])
    best: Any = None
    for fr in (0.8, 1.6):
        q0 = np.asarray(p0, float).copy()
        q0[3] = fr
        r = fw.least_squares(lambda q: residuals(q, wins, model), q0, lo, hi, [0.05, 0.3, 0.05, 0.3, 0.3, 0.02, 0.03], step=0.2)
        if best is None or r.cost < best.cost:
            best = r
    return best.x, best


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--wheels", default="carpet-2026-12-07")
    ap.add_argument("--recordings", default=fw.RECORDINGS)
    ap.add_argument("--only", default=None)
    ap.add_argument("--fit", action="store_true", help="fit the setting's seven numbers to the recordings on the twin's own physics")
    args = ap.parse_args()
    wins = fw.windows(args.recordings, fw.FIT_SERIES + ("floor-03",))
    if args.fit:
        model = mujoco.MjModel.from_xml_path(os.path.join(HERE, "rover.xml"))
        p, r = fit([w for w in wins if w.name != "floor-03"], model, [0.1355, 0.77, 0.1384, 1.67, 1.6, 0.045, 0.08])
        print("fit cost %.1f (%d residuals)" % (r.cost, len(r.fun)))
        print("  Wheels(Side(%.4f, %.3f), Side(%.4f, %.3f), %.3f, %.4f, %.3f)" % tuple(p))
        args.wheels = fw.pack_to_wheels(p)
    print("%-18s %7s  %5s %9s %9s %7s %8s" % ("window", "t0", "pwm", "gyro deg", "twin deg", "rms dps", "twin m"))
    for win in wins:
        if args.only and win.name != args.only:
            continue
        model = mujoco.MjModel.from_xml_path(os.path.join(HERE, "rover.xml"))
        om, sp = replay(win, model, args.wheels, win.pack)
        per = int(round(fw.BIN / rt.STEP_S))
        nb = len(win.bin_t)
        mo = om[:nb * per].reshape(nb, -1).mean(axis=1)
        ok = np.isfinite(win.bin_rate)
        tg = math.degrees(win.bin_rate[ok].sum() * fw.BIN)
        tm = math.degrees(mo[ok].sum() * fw.BIN)
        rms = float(np.sqrt(np.mean(np.degrees(mo[ok] - win.bin_rate[ok]) ** 2))) if ok.any() else math.nan
        k = int(np.argmax(np.abs(win.l)))
        print("%-18s %7.1f  %2d/%2d %9.1f %9.1f %7.1f %8.3f" % (win.name, win.t0, win.l[k], win.r[k], tg, tm, rms, float(sp.sum() * rt.STEP_S)))


if __name__ == "__main__":
    main()
