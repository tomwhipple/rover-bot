#!/usr/bin/env python3
"""Scores the odometry filter's pose track (slam-replay --odom FILE) against the twin's true pose
(sim/slam_drive.py's truth.csv): the pose in the frame of the first row, then

  path_m      distance the true body centre travelled
  turn_deg    sum of the true heading's absolute changes
  end_mm      distance between the filter's end position and the true one
  end_deg     heading error at the end
  max_mm      the largest position error at any frame
  drift_pct   max_mm over path_m, in percent
  deg_per_turn  heading error (end) over the turned angle, in percent

Usage: slam_score.py ODOM_CSV TRUTH_CSV [--gain-log]
Standard library only. The truth rows are matched to the filter's by boot-clock ns.
"""
import csv
import math
import sys


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def load(odom_path, truth_path):
    truth = {}
    for r in csv.DictReader(open(truth_path)):
        truth[int(r["boot_ns"])] = r
    rows = []
    for r in csv.DictReader(open(odom_path)):
        t = int(r["t_ns"])
        if t in truth:
            rows.append((r, truth[t]))
    return rows


def score(rows):
    r0, t0 = rows[0]
    x0, y0, h0 = float(t0["x"]), float(t0["y"]), float(t0["yaw"])
    c, s = math.cos(-h0), math.sin(-h0)
    path = turn = 0.0
    prev = None
    max_mm = 0.0
    last = None
    for r, t in rows:
        tx, ty, th = float(t["x"]) - x0, float(t["y"]) - y0, float(t["yaw"]) - h0
        bx, by = c * tx - s * ty, s * tx + c * ty  # truth in the start frame
        if prev is not None:
            path += math.hypot(bx - prev[0], by - prev[1])
            turn += abs(th - prev[2])
        prev = (bx, by, th)
        ex, ey = float(r["x_mm"]) / 1000 - bx, float(r["y_mm"]) / 1000 - by
        eh = wrap(math.radians(float(r["heading_deg"])) - th)
        max_mm = max(max_mm, 1000 * math.hypot(ex, ey))
        last = (ex, ey, eh)
    assert last is not None, "no rows to score"
    end_mm = 1000 * math.hypot(last[0], last[1])
    end_deg = math.degrees(last[2])
    return {
        "frames": len(rows),
        "path_m": path,
        "turn_deg": math.degrees(turn),
        "end_mm": end_mm,
        "end_deg": end_deg,
        "max_mm": max_mm,
        "drift_pct": 100 * max_mm / 1000 / path if path > 0.05 else 0.0,
        "end_pct": 100 * end_mm / 1000 / path if path > 0.05 else 0.0,
        "deg_per_turn_pct": 100 * abs(end_deg) / math.degrees(turn) if turn > 0.1 else 0.0,
    }


def main():
    rows = load(sys.argv[1], sys.argv[2])
    if not rows:
        print("no matching rows")
        return 1
    for k, v in score(rows).items():
        print(f"{k} {v:.3f}" if isinstance(v, float) else f"{k} {v}")
    if "--gain-log" in sys.argv:
        t0 = int(rows[0][0]["t_ns"])
        for r, t in rows[::5]:
            print("g %.2f %s %s %s %s %s" % ((int(r["t_ns"]) - t0) / 1e9, r["gain_l"], r["gain_r"], r["model_v_mps"],
                                              r["meas_v_mps"], r["flags"]))
    return 0


if __name__ == "__main__":
    sys.exit(main())
