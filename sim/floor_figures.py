#!/usr/bin/env python3
"""The real rover's speed and turning on the carpet, 2026-12-06, against the MuJoCo twin's (robo-control#10; record:
docs/2026-12-09-twin-fit.md).

FIGURES are what the five floor recordings of that day show (`floor-02` to `floor-06-wander50` in ~/rover-data/recordings, on battery at
12.6 V; the figures of robo-control#110), each with the tolerance its measurement allows. `twin_figures(wheels)` drives the twin's own drive
(rover_twin.Drive on sim/rover.xml, the code the twin runs; no firmware, no camera, no clock, so it is deterministic) from rest at the
same PWMs for 2 s and measures the same things over 0.5 to 2.0 s. `--fit` fits the wheel setting's six running numbers (each side's gain
and friction, the body's drag and the turn's scrub) to the figures by least squares on the twin's own physics (with --with-2026-12-07 also to the
day after's pulses and taped legs, sim/fit_wheels.py's windows, at a quarter of the figures' weight), then sets the left
breakaway (wheel_model.Wheels.breakaway_left_nm) between the torque that holds the 0.35 left pivot and the one that frees the 0.45 one.

  python3 -I sim/floor_figures.py [--wheels NAME ...]   # the table: each figure, the twin's, in tolerance or not
  python3 -I sim/floor_figures.py --fit --with-2026-12-07   # the fit of carpet-2026-12-06 (about 8 minutes); prints the WHEELS entry
"""
from __future__ import annotations

import argparse
import dataclasses
import math
import os
import sys

import mujoco
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import fit_wheels  # noqa: E402
import rover_twin  # noqa: E402
import twin_replay  # noqa: E402
import wheel_model  # noqa: E402

PACK_V = 12.6       # the State's pack, median of every drive of the day: 12.58 to 12.69 V
RUN_S = 2.0         # each run from rest
STEADY_S = 0.5      # measured from here to the end of the run (the recordings: the gyro's median from 0.3 to 0.5 s in)
PWM = {0.35: 52, 0.45: 67, 0.55: 83, 0.70: 105}  # the level's PWM as the State showed it (of the firmware's 150)
SETTING = "carpet-2026-12-06"


@dataclasses.dataclass(frozen=True)
class Figure:
    key: str
    mode: str       # fwd, rev, pivot_l, pivot_r: the wheels at (pwm, pwm), (-pwm, -pwm), (-pwm, pwm), (pwm, -pwm)
    level: float
    what: str       # speed (m/s) or turn (deg/s, counter-clockwise positive)
    value: float
    tol: float      # the twin is in tolerance within value +- tol
    source: str


# Gyro: the hub's yaw rate, median over the drive from 0.3 s in (the IMU dropped out often that day; n is the samples kept). Camera:
# roverslam's odometry replayed (`slam-replay --odom`, ~/rover-data/maps/2026-12-06/board-truth/scratch/odom-*.csv), with the
# default camera settings and with the measured tilt (docs/2026-12-06-board-ground-truth.md); its distance scale on the carpet is
# between 0.65 (the tape, 2026-12-07) and about 1.0 (the board, floor-06) of the truth, which is most of the speeds' tolerance.
FIGURES = [
    Figure("fwd_speed_045", "fwd", 0.45, "speed", 0.12, 0.045,
           "floor-05-straight 10.5-12.5 s: camera 0.076 (tilt) to 0.109 m/s (default); / 0.65 for the tape's scale: 0.12 to 0.17"),
    Figure("fwd_speed_055", "fwd", 0.55, "speed", 0.17, 0.05,
           "floor-05-straight 19.5-21.5 s: camera 0.087 to 0.120 m/s, / 0.65: 0.13 to 0.18; floor-06's 0.5 cruise 0.14 to 0.24; #110: "
           "'about 21 cm/s'; the tape (2026-12-07): 0.20 at 0.6"),
    Figure("fwd_turn_045", "fwd", 0.45, "turn", -13.2, 4.0, "floor-05-straight: gyro -13.2 deg/s (n 98, p10..p90 -19.9..-10.8)"),
    Figure("fwd_turn_055", "fwd", 0.55, "turn", -21.0, 5.0, "floor-05-straight: gyro -21.1 (n 23); camera -20 to -25"),
    Figure("rev_turn_045", "rev", 0.45, "turn", 11.2, 4.0, "floor-05-straight 15-17 s: gyro +11.2 (n 102, p10..p90 9.3..13.9)"),
    Figure("rev_turn_055", "rev", 0.55, "turn", 19.8, 5.0, "floor-05-straight 24-26 s: gyro +19.8 (n 24, p10..p90 14.6..23.5)"),
    Figure("pivot_r_045", "pivot_r", 0.45, "turn", -68.5, 10.0,
           "floor-04-pivots 16.3-17.8 s: gyro -68.5 (n 62, p10..p90 -73.2..-59.0); camera -66.5; 93 deg in the 1.5 s pivot"),
    Figure("pivot_l_045", "pivot_l", 0.45, "turn", 48.0, 20.0,
           "floor-04-pivots 12.3-13.8 s: 61 to 70 for 0.5 s, then 9 to 17 to the end (median 13, mean 28 over 1.5 s; #110's 'about 32'); "
           "floor-03's left pulses turned 9 to 15 deg in 0.35 s: the range is 28 to 68"),
    Figure("pivot_r_055", "pivot_r", 0.55, "turn", -122.0, 20.0,
           "floor-04-pivots 24.3-25.8 s: no gyro (dropout); camera -117 (default) and -128 (tilt), 167 to 194 deg in the pivot"),
    Figure("pivot_l_055", "pivot_l", 0.55, "turn", 125.0, 20.0,
           "floor-04-pivots 20.3-21.8 s: gyro 136 (n 15, p10..p90 126..148); camera 114 (tilt; the default one lost track)"),
    # The carpet's stall: a left pivot at 0.35 did not move, a right one did; a straight 0.35 creeps (and once did not start in 10 s).
    Figure("pivot_l_035", "pivot_l", 0.35, "turn", 0.0, 3.0, "floor-04-pivots 4.3-5.8 s: gyro 0.0 (n 121, p90 1.1): did not move"),
    Figure("pivot_r_035", "pivot_r", 0.35, "turn", -18.0, 6.0, "floor-04-pivots 8.3-9.8 s: gyro -18.0 (n 120, p10..p90 -22.9..-14.8)"),
    Figure("fwd_speed_035", "fwd", 0.35, "speed", 0.04, 0.03,
           "floor-02/03/05 at 0.35: camera 0.024 to 0.066 m/s; floor-03 98-108 s: 10 s at 0.35 and no motion"),
    # 0.70, above the levels the explorer pivots at: held so that the fit does not extrapolate (a gain mismatch alone would curve a
    # straight line at 0.7 nearly twice as hard as the rover did)
    Figure("fwd_turn_070", "fwd", 0.70, "turn", -20.7, 6.0, "floor-05-straight 28.5-30.5 s: gyro -19.7 (n 53) to -21.8; camera -14 to -30"),
    Figure("rev_turn_070", "rev", 0.70, "turn", 18.6, 6.0, "floor-05-straight 33-35 s: gyro +18.6 (n 19, p10..p90 16.5..22.6)"),
    Figure("fwd_speed_070", "fwd", 0.70, "speed", 0.30, 0.09, "floor-05-straight: camera 0.21 to 0.26 m/s, / 0.65: 0.32 to 0.39"),
    Figure("pivot_r_070", "pivot_r", 0.70, "turn", -190.0, 30.0, "floor-04-pivots 32.3-33.8 s: gyro -190 (n 19); camera -169 to -266"),
    Figure("pivot_l_070", "pivot_l", 0.70, "turn", 215.0, 35.0, "floor-04-pivots 28.3-29.8 s: gyro 220 (n 10); camera 214"),
]


def drive_run(wheels, mode: str, pwm: int, model_path: str | None = None) -> tuple[float, float]:
    """-> (speed m/s along the path, yaw rate deg/s), means over STEADY_S..RUN_S of a run from rest at the mode's wheels."""
    pl, pr = {"fwd": (pwm, pwm), "rev": (-pwm, -pwm), "pivot_l": (-pwm, pwm), "pivot_r": (pwm, -pwm)}[mode]
    model = mujoco.MjModel.from_xml_path(model_path or os.path.join(HERE, "rover.xml"))
    data = mujoco.MjData(model)
    drive = rover_twin.Drive(model, wheels)
    mujoco.mj_forward(model, data)
    root = model.joint("root").dofadr[0]
    path = turn = 0.0
    n = int(round(RUN_S / rover_twin.STEP_S))
    k0 = int(round(STEADY_S / rover_twin.STEP_S))
    for i in range(n):
        drive.apply(data, pl, pr, PACK_V - rover_twin.L293D_DROP_V)
        mujoco.mj_step(model, data)
        if i >= k0:
            path += math.hypot(data.qvel[root], data.qvel[root + 1])
            turn += data.qvel[root + 5]
    m = n - k0
    return path / m, math.degrees(turn / m)


def twin_figures(wheels, figures=FIGURES) -> dict[str, float]:
    """The twin's value of each figure (one run per mode and level, shared by its speed and its turn)."""
    runs: dict[tuple[str, float], tuple[float, float]] = {}
    out = {}
    for f in figures:
        key = (f.mode, f.level)
        if key not in runs:
            runs[key] = drive_run(wheels, f.mode, PWM[f.level])
        out[f.key] = runs[key][0] if f.what == "speed" else runs[key][1]
    return out


NAMES = ["gain_l", "friction_l", "gain_r", "friction_r", "drag", "scrub"]
DELAY_S = 0.033  # the drive's delay of carpet-2026-12-07's fit (the State to the gyro); steady figures do not see it
# The left breakaway is not fitted by least squares (it is a step: a pivot starts or it does not); it is set between the smallest torque
# that holds the left pivot at 0.35 and the largest that lets the one at 0.45 go, by bisection on the twin (breakaway()).
HELD_BY_BREAKAWAY = ("pivot_l_035",)


def pack_to_wheels(p, breakaway_nm: float = 0.0) -> wheel_model.Wheels:
    return wheel_model.Wheels(wheel_model.Side(p[0], p[1]), wheel_model.Side(p[2], p[3]), p[4], p[5], DELAY_S, breakaway_nm)


def residuals(p, wins=(), weight: float = 1.0) -> np.ndarray:
    """The figures' misses in half-tolerances, then (with wins) the 2026-12-07 windows' as sim/twin_replay.py has them, times weight."""
    figs = [f for f in FIGURES if f.key not in HELD_BY_BREAKAWAY]
    wheels = pack_to_wheels(p)
    tw = twin_figures(wheels, figs)
    # sigma half the tolerance: a figure at the edge of its tolerance costs as much as two sigma
    res = [(tw[f.key] - f.value) / (0.5 * f.tol) for f in figs]
    if wins:
        model = mujoco.MjModel.from_xml_path(os.path.join(HERE, "rover.xml"))
        per = int(round(fit_wheels.BIN / rover_twin.STEP_S))
        for win in wins:
            om, sp = twin_replay.replay(win, model, wheels, win.pack)
            mo = om[:len(win.bin_t) * per].reshape(len(win.bin_t), -1).mean(axis=1)
            ok = np.isfinite(win.bin_rate)
            res.extend((weight * np.degrees(mo[ok] - win.bin_rate[ok]) / 4.0).tolist())
            if win.dist is not None and not math.isnan(win.dist):
                res.append(weight * (float(sp.sum() * rover_twin.STEP_S) - win.dist) / win.dist_sigma)
    return np.array(res)


def fit(p0, wins=(), weight: float = 1.0):
    lo = np.array([0.05, 0.05, 0.05, 0.05, 0.0, 0.0])
    hi = np.array([0.40, 3.0, 0.40, 3.0, 4.0, 0.30])
    best = None
    # the second start is the steady-state algebra of docs/2026-12-09-twin-fit.md (mean gain 0.135, the right's 0.04 under the left's)
    for start in (p0, [0.155, 1.4, 0.115, 1.4, 0.26, 0.038], [0.1487, 0.591, 0.1376, 0.955, 1.0, 0.02]):
        r = fit_wheels.least_squares(lambda q: residuals(q, wins, weight), start, lo, hi, [0.02, 0.2, 0.02, 0.2, 0.3, 0.02],
                                     step=0.2, iters=40)
        print("  start %s -> cost %.2f" % (np.round(start, 4).tolist(), r.cost), flush=True)
        if best is None or r.cost < best.cost:
            best = r
    return best


def breakaway(p) -> tuple[float, float]:
    """-> (the smallest left breakaway, N m, that holds the 0.35 left pivot within its tolerance; the largest that lets the 0.45 one
    turn at least as fast as its figure's lower edge), by bisection on the twin."""
    lo_f = next(f for f in FIGURES if f.key == "pivot_l_035")
    hi_f = next(f for f in FIGURES if f.key == "pivot_l_045")

    def bisect(ok_at, a, b):  # ok_at(a) is False, ok_at(b) True: the boundary
        for _ in range(14):
            m = 0.5 * (a + b)
            a, b = (a, m) if ok_at(m) else (m, b)
        return b

    hold = bisect(lambda x: abs(drive_run(pack_to_wheels(p, x), "pivot_l", PWM[0.35])[1] - lo_f.value) <= lo_f.tol, 0.0, 0.5)
    let_go = bisect(lambda x: drive_run(pack_to_wheels(p, x), "pivot_l", PWM[0.45])[1] < hi_f.value - hi_f.tol, 0.0, 0.5)
    return hold, let_go


def table(wheels, label) -> int:
    tw = twin_figures(wheels)
    bad = 0
    print("%s\n  %-14s %9s %9s %7s  %s" % (label, "figure", "recorded", "twin", "tol", "in"))
    for f in FIGURES:
        ok = abs(tw[f.key] - f.value) <= f.tol
        bad += not ok
        fmt = "%9.3f" if f.what == "speed" else "%9.1f"
        print(("  %-14s " + fmt + " " + fmt + " %7.3g  %s") % (f.key, f.value, tw[f.key], f.tol, "yes" if ok else "NO"))
    return bad


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--wheels", nargs="*", default=[SETTING], help="settings of sim/wheel_model.py to table (default %s)" % SETTING)
    ap.add_argument("--fit", action="store_true", help="fit the six running numbers to the figures and set the left breakaway, then table the fit")
    ap.add_argument("--with-2026-12-07", action="store_true",
                    help="--fit: also fit the day after's pulses and taped legs (sim/fit_wheels.py's windows), weighted against the figures (--weight-2026-12-07)")
    ap.add_argument("--recordings", default=fit_wheels.RECORDINGS)
    ap.add_argument("--weight-2026-12-07", type=float, default=0.25, metavar="F",
                    help="with --with-2026-12-07: the day after's windows count F times as much as the figures (default %(default)s)")
    args = ap.parse_args()
    if args.fit:
        wins = []
        weight = 1.0
        if args.with_2026_12_07:
            wins = fit_wheels.windows(args.recordings)
            nf = len(FIGURES) - len(HELD_BY_BREAKAWAY)
            n = len(residuals([0.15, 0.6, 0.14, 0.9, 1.0, 0.02], wins)) - nf
            # the day after's windows give hundreds of 50 ms bins: weighted so that together they count F times as much as the figures
            weight = args.weight_2026_12_07 * math.sqrt(nf / n)
            print("with 2026-12-07: %d windows, %d residuals, weight %.3f" % (len(wins), n, weight))
        w0 = wheel_model.WHEELS.get(SETTING, wheel_model.WHEELS["carpet-2026-12-07"])
        r = fit([w0.left.gain, w0.left.friction_n, w0.right.gain, w0.right.friction_n, w0.drag_n, w0.scrub_nm], wins, weight)
        print("fit cost %.2f (%d residuals): %s" % (r.cost, len(r.fun), dict(zip(NAMES, np.round(r.x, 4).tolist()))))
        hold, let_go = breakaway(r.x)
        b = 0.5 * (hold + let_go)
        print("left breakaway: holds the 0.35 pivot from %.4f N m, lets the 0.45 one go up to %.4f: %.4f" % (hold, let_go, b))
        print("WHEELS entry:\n  Wheels(Side(%.4f, %.3f), Side(%.4f, %.3f), %.3f, %.4f, %.3f, %.4f)" % (*r.x, DELAY_S, b))
        table(pack_to_wheels(r.x, b), "the fit")
        return
    for name in args.wheels:
        table(name, name)


if __name__ == "__main__":
    main()
