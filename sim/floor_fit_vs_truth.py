#!/usr/bin/env python3
"""The floor fit's forward reading per frame against the truth's travel between the same two frames, from a twin run:
    floor_fit_vs_truth.py REPLAY_CSV TRUTH_CSV
REPLAY_CSV is slam-replay's --csv (floor_fwd_mm per frame), TRUTH_CSV the run's truth.csv (boot_ns,x,y,yaw per frame). Prints the sum
ratio over the frames the truth moved in, and the median ratio split by what could differ: speed, the number of floor pairs, the gyro's
pitch, the pan angle, and the turn rate. Simulator data only."""
import csv
import math
import sys

import numpy as np


def load(path):
    with open(path) as f:
        r = csv.DictReader(f)
        rows = list(r)
        return {k: np.array([float(row[k]) if row[k] != "" else float("nan") for row in rows]) for k in (r.fieldnames or [])}


def main():
    rep, tr = load(sys.argv[1]), load(sys.argv[2])
    t_rep = rep["t_ns"]
    # the truth at each frame stamp (nearest row)
    idx = np.searchsorted(tr["boot_ns"], t_rep)
    idx = np.clip(idx, 1, len(tr["boot_ns"]) - 1)
    pick = np.where(np.abs(tr["boot_ns"][idx - 1] - t_rep) < np.abs(tr["boot_ns"][idx] - t_rep), idx - 1, idx)
    x, y, yaw = tr["x"][pick], tr["y"][pick], tr["yaw"][pick]
    yaw_r = np.radians(yaw) if np.nanmax(np.abs(yaw)) > 6.5 else yaw
    n = len(t_rep)
    fwd_true = np.zeros(n)
    turn_true = np.zeros(n)
    for i in range(1, n):
        dx, dy = x[i] - x[i - 1], y[i] - y[i - 1]
        fwd_true[i] = dx * math.cos(yaw_r[i - 1]) + dy * math.sin(yaw_r[i - 1])
        d = yaw_r[i] - yaw_r[i - 1]
        turn_true[i] = math.degrees((d + math.pi) % (2 * math.pi) - math.pi)
    dt = rep["dt_ms"] / 1000.0
    fit = rep["floor_fwd_mm"] / 1000.0
    ok = (rep["floor_valid"] > 0) & (rep["have_prev"] > 0) & (fwd_true > 0.003) & (np.abs(turn_true) < 0.5)
    print("frames %d; moving straight (truth > 3 mm, turn < 0.5 deg): %d; with a floor fit: %d" % (n, int(((fwd_true > 0.003) & (np.abs(turn_true) < 0.5)).sum()), int(ok.sum())))
    print("truth travel over them %.2f m, fit %.2f m, sum ratio %.3f; median per-frame ratio %.3f" %
          (fwd_true[ok].sum(), fit[ok].sum(), fit[ok].sum() / fwd_true[ok].sum(), np.median(fit[ok] / fwd_true[ok])))

    def split(name, key, edges):
        print(name)
        for lo, hi in zip(edges[:-1], edges[1:]):
            m = ok & (key >= lo) & (key < hi)
            if m.sum() < 8:
                continue
            print("   [%7.2f, %7.2f) frames %4d  sum ratio %.3f  median %.3f  (q25 %.2f q75 %.2f)" % (
                lo, hi, m.sum(), fit[m].sum() / fwd_true[m].sum(), np.median(fit[m] / fwd_true[m]),
                np.percentile(fit[m] / fwd_true[m], 25), np.percentile(fit[m] / fwd_true[m], 75)))

    speed = fwd_true / np.where(dt > 0, dt, np.nan)
    split("speed m/s", speed, [0, 0.05, 0.1, 0.15, 0.2, 0.3, 1.0])
    split("floor pairs", rep["floor_pairs"], [0, 20, 40, 60, 80, 100, 400])
    split("gyro pitch deg (a frame)", np.abs(rep["rot_pitch_deg"]), [0, 0.02, 0.05, 0.1, 0.2, 5])
    split("pan deg", np.abs(rep["pan_deg"]), [0, 5, 15, 30, 60, 200])
    split("truth fwd mm per frame", fwd_true * 1000, [3, 6, 9, 12, 15, 20, 40])
    print("floor_rms_px median %.2f; inliers/pairs median %.2f" % (np.median(rep["floor_rms_px"][ok]), np.median(rep["floor_inliers"][ok] / np.maximum(rep["floor_pairs"][ok], 1))))


main()
