#!/usr/bin/env python3
"""Fits the per-side wheel model (sim/wheel_model.py) to the real rover's recordings of 2026-12-07 (carpet) and prints how well it
reproduces them (docs/2026-12-07-unequal-wheels.md).

What it is fitted to (roverslam recordings: State's applied PWM, 20 per second, and the hub's gyro, 100 per second):
  * starts-fwd-rev-01: open-loop 1 s pulses, forward and then reverse, at PWM 38 to 105: the yaw rate of each, and for the forward pulses at
    75 and 83 the owner's reading that the rover moved about 2 cm while it turned right 14 to 17 degrees (one wheel stalled);
  * tape-leg1 (open loop, PWM 90 both, 2 s) and tape-leg2..7 (the heading held on the gyro: the applied PWMs carry the correction);
  * the owner's "a pivot at level 0.6 (PWM +-90) turns at about 140 deg/s";
  * the tape distance of legs 2, 3, 5, 6, 7 (read by eye, sigma 5 cm), which pins the sum of the two wheels' speeds, the gyro having
    only their difference;
  * floor-03's pivots at +-67 (12-06, the only pivots with an unbroken gyro) are in the table, not in the fit (another day's battery).
The model's yaw rate is compared with the gyro's in 50 ms bins that have a gyro sample in each 10 ms.

  python3 -I sim/fit_wheels.py [--fit] [--preset NAME]      (without --fit: only the table, for the numbers in sim/wheel_model.py)
"""
import argparse
import math
import os
import sys
from typing import Any

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import wheel_data as wd  # noqa: E402
import wheel_model as wm  # noqa: E402

RECORDINGS = os.path.expanduser("~/rover-data/recordings")
DT = 0.002
BIN = 0.05
TAPE_M = {"tape-leg2": 0.368, "tape-leg3": 0.356, "tape-leg5": 0.432, "tape-leg6": 0.800, "tape-leg7": 0.343}
PULSE_M = {75: 0.02, 83: 0.02}  # starts-fwd-rev-01, forward pulses: where the rover went in the second (the owner's reading)
FIT_SERIES = ("starts-fwd-rev-01", "tape-leg1", "tape-leg2", "tape-leg3", "tape-leg4", "tape-leg5", "tape-leg6", "tape-leg7")
NAMES = ["gain_l", "friction_l", "gain_r", "friction_r", "drag", "scrub", "delay"]


def pack_to_wheels(p):
    return wm.Wheels(wm.Side(p[0], p[1]), wm.Side(p[2], p[3]), p[4], p[5], p[6])


def wheels_to_pack(w):
    return [w.left.gain, w.left.friction_n, w.right.gain, w.right.friction_n, w.drag_n, w.scrub_nm, w.delay_s]


class Window:
    """One stretch of a recording: the PWM schedule on a DT grid, the gyro's binned rate, the distance the tape (or the owner) gave."""

    def __init__(self, rec, name, t0, t1, dist=None):
        self.name, self.t0, self.t1 = name, t0, t1
        self.t = np.arange(t0, t1, DT)
        idx = np.clip(np.searchsorted(rec.st_t, self.t, side="right") - 1, 0, len(rec.st_t) - 1)
        self.l, self.r = rec.left[idx], rec.right[idx]
        self.pack = float(np.nanmedian(rec.pack_v)) if np.isfinite(rec.pack_v).any() else 12.0
        nb = int((t1 - t0) / BIN)
        self.bin_t = t0 + (np.arange(nb) + 0.5) * BIN
        self.bin_rate = np.full(nb, np.nan)
        m = (rec.gyro_t >= t0) & (rec.gyro_t < t0 + nb * BIN)
        k = ((rec.gyro_t[m] - t0) // BIN).astype(int)
        z = rec.gyro_z[m]
        for b in range(nb):
            zz = z[k == b]
            if len(zz) >= 4:  # 5 are expected in 50 ms; fewer: the hub was away
                self.bin_rate[b] = zz.mean()
        self.dist = TAPE_M.get(name) if dist is None else dist
        self.dist_sigma = 0.03 if name in TAPE_M else 0.02
        self.pwm = int(abs(self.l[np.argmax(np.abs(self.l))])) if len(self.l) else 0

    def run(self, w):
        p = wm.Plant(w, self.pack)
        n = len(self.t)
        om, v = np.zeros(n), np.zeros(n)
        ds = int(round(max(w.delay_s, 0.0) / DT))
        for i in range(n):
            j = max(i - ds, 0)
            p.step(self.l[j], self.r[j], DT)
            om[i], v[i] = p.omega, p.speed
        return om, v

    def binned(self, om):
        nb = len(self.bin_t)
        return om[:nb * int(round(BIN / DT))].reshape(nb, -1).mean(axis=1)


def windows(rec_dir, series=FIT_SERIES):
    out = []
    for name in series:
        rec = wd.load(os.path.join(rec_dir, name))
        driven = np.nonzero((rec.left != 0) | (rec.right != 0))[0]
        if not len(driven):
            continue
        if name == "floor-03":
            k, n = 0, len(rec.st_t)
            while k < n:
                if rec.left[k] * rec.right[k] < 0:
                    j = k
                    while j < n and (rec.left[j], rec.right[j]) == (rec.left[k], rec.right[k]):
                        j += 1
                    t0, t1 = rec.st_t[k] - 0.3, rec.st_t[j - 1] + 0.6
                    m = (rec.gyro_t >= t0) & (rec.gyro_t < t1)
                    if m.sum() > 0.9 * (t1 - t0) / 0.01 and np.max(np.diff(rec.gyro_t[m])) < 0.03:
                        out.append(Window(rec, name, t0, t1, dist=math.nan))
                    k = j
                else:
                    k += 1
        elif name == "starts-fwd-rev-01":
            k, n = driven[0], len(rec.st_t)
            while k < n:
                if rec.left[k] != 0:
                    j = k
                    while j < n and rec.left[j] != 0:
                        j += 1
                    d = PULSE_M.get(int(rec.left[k]))
                    out.append(Window(rec, name, rec.st_t[k] - 0.3, rec.st_t[j - 1] + 1.2, dist=d if d is not None else math.nan))
                    k = j
                else:
                    k += 1
        else:
            out.append(Window(rec, name, rec.st_t[driven[0]] - 0.3, rec.st_t[driven[-1]] + 1.2))
    return out


def pivot_rate(w, sign, pwm=90):
    q = wm.Plant(w, 12.0)
    for _ in range(int(2.0 / DT)):
        q.step(-sign * pwm, sign * pwm, DT)
    return math.degrees(q.omega) * sign


def residuals(p, wins):
    w = pack_to_wheels(p)
    res = []
    for win in wins:
        om, v = win.run(w)
        mo = win.binned(om)
        ok = np.isfinite(win.bin_rate)
        res.extend((np.degrees(mo[ok] - win.bin_rate[ok]) / 4.0).tolist())  # 4 deg/s: about the hub's noise and the model's slack
        if win.dist is not None and not math.isnan(win.dist):
            res.append((float(v.sum() * DT) - win.dist) / win.dist_sigma)
    res.append((pivot_rate(w, 1) - 140.0) / 15.0)   # left pivot
    res.append((pivot_rate(w, -1) - 140.0) / 15.0)  # right pivot
    return np.array(res)


class Fitted:
    def __init__(self, x, cost, fun):
        self.x, self.cost, self.fun = x, cost, fun


def least_squares(fun, x0, lo, hi, scale, step=0.05, iters=25):
    """Levenberg-Marquardt on a numerical Jacobian (forward differences of `step` scales), x kept inside [lo, hi]. No scipy: the twin's
    Python (robo-control's venv) has none."""
    x = np.clip(np.asarray(x0, float), lo, hi)
    scale = np.asarray(scale, float)
    r = fun(x)
    cost, lam = 0.5 * float(r @ r), 1e-2
    for _ in range(iters):
        jac = np.empty((len(r), len(x)))
        for i in range(len(x)):
            h = step * scale[i]
            xp = x.copy()
            xp[i] = min(x[i] + h, hi[i]) if x[i] + h <= hi[i] else x[i] - h
            jac[:, i] = (fun(xp) - r) / (xp[i] - x[i])
        g, a = jac.T @ r, jac.T @ jac
        improved = False
        for _try in range(12):
            dx = np.linalg.solve(a + lam * np.diag(np.diag(a) + 1e-9), -g)
            xn = np.clip(x + dx, lo, hi)
            rn = fun(xn)
            cn = 0.5 * float(rn @ rn)
            if cn < cost:
                improved = cost - cn > 1e-4 * cost
                x, r, cost, lam = xn, rn, cn, max(lam * 0.3, 1e-6)
                break
            lam *= 4.0
        if not improved:
            break
    return Fitted(x, cost, r)


def fit(wins, p0):
    lo = np.array([0.05, 0.05, 0.05, 0.05, 0.0, 0.0, 0.0])
    hi = np.array([0.40, 3.0, 0.40, 3.0, 4.0, 0.30, 0.20])
    best: Any = None
    # the stall and the start threshold make the cost bumpy: several starts (the right wheel's friction), the best kept
    for fr in (0.8, 1.6):
        q0 = np.asarray(p0, float).copy()
        q0[3] = fr
        r = least_squares(lambda q: residuals(q, wins), q0, lo, hi, [0.05, 0.3, 0.05, 0.3, 0.3, 0.02, 0.03])
        if best is None or r.cost < best.cost:
            best = r
    return best.x, best


def table(wins, p):
    w = pack_to_wheels(p)
    rows = []
    for win in wins:
        om, v = win.run(w)
        mo = win.binned(om)
        ok = np.isfinite(win.bin_rate)
        rows.append((win, math.degrees(win.bin_rate[ok].sum() * BIN), math.degrees(mo[ok].sum() * BIN), float(v.sum() * DT),
                     float(np.sqrt(np.mean(np.degrees(mo[ok] - win.bin_rate[ok]) ** 2))) if ok.any() else math.nan))
    return rows


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--fit", action="store_true")
    ap.add_argument("--recordings", default=RECORDINGS)
    ap.add_argument("--preset", default="carpet-2026-12-07")
    ap.add_argument("--params", help="gain_l,friction_l,gain_r,friction_r,drag,scrub,delay: the table for these, no fit")
    args = ap.parse_args()
    wins = windows(args.recordings, FIT_SERIES + ("floor-03",))
    fit_wins = [w for w in wins if w.name != "floor-03"]
    p = wheels_to_pack(wm.REDUCED.get(args.preset, wm.WHEELS["equal"]))
    if args.params:
        p = [float(x) for x in args.params.split(",")]
    if args.fit:
        p0 = [0.12, 0.6, 0.12, 0.8, 0.3, 0.02, 0.08]
        p, r = fit(fit_wins, p0)
        print("fit cost %.1f (%d residuals)" % (r.cost, len(r.fun)))
        for n, v in zip(NAMES, p):
            print("  %-10s %.4f" % (n, v))
        print("WHEELS entry:\n  Wheels(Side(%.4f, %.3f), Side(%.4f, %.3f), %.3f, %.4f, %.3f)" % tuple(p))
        w_ = pack_to_wheels(p)
        print("deadbands (V): left %.2f, right %.2f" % (w_.deadband_v(w_.left), w_.deadband_v(w_.right)))
    w = pack_to_wheels(p)
    print("pivot at PWM +-90: left %.0f deg/s, right %.0f deg/s (the owner: about 140)" % (pivot_rate(w, 1), pivot_rate(w, -1)))
    print("%-18s %7s  %5s %9s %9s %7s %7s" % ("window", "t0", "pwm", "gyro deg", "model deg", "rms dps", "m (ref)"))
    for win, tg, tm, dist, rms in table(wins, p):
        ref = "" if win.dist is None or math.isnan(win.dist) else " (%.3f)" % win.dist
        print("%-18s %7.1f  %2d/%2d %9.1f %9.1f %7.1f %7.3f%s" % (win.name, win.t0, win.l[np.argmax(np.abs(win.l))], win.r[np.argmax(np.abs(win.l))], tg,
                                                                tm, rms, dist, ref))


if __name__ == "__main__":
    main()
