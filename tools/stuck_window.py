#!/usr/bin/env python3
"""Per-frame floor fit and filter state in a time window (rover-bot#42, docs/2026-12-09-false-stuck.md).

  stuck_window.py FE_CSV ODOM_CSV T0 T1     (T in the boot clock, seconds)

FE_CSV is `slam-replay --csv`, ODOM_CSV is `slam-replay --odom`. Prints one line a frame.
"""
import csv
import sys


def main():
    fe = {int(r["t_ns"]): r for r in csv.DictReader(open(sys.argv[1]))}
    od = list(csv.DictReader(open(sys.argv[2])))
    t0, t1 = float(sys.argv[3]), float(sys.argv[4])
    print("   t_s   dt  fvalid fwd_mm inl  qual  rms  pts trk gyro  v_est  pred meas  gl    gr   used gated drv  stuck_s flg shift")
    for r in od:
        t = int(r["t_ns"]) / 1e9
        if t < t0 or t > t1:
            continue
        f = fe[int(r["t_ns"])]
        print("%8.3f %4.0f  %s  %7.1f %3s %5s %5s %3s %3s %6s  %6.3f %6.3f %6.3f %.3f %.3f %4s %5s %s %6.2f  %s  %s" % (
            t, float(r["dt_ms"]), f["floor_valid"], float(f["floor_fwd_mm"]), f["floor_inliers"], f["floor_quality"],
            f["floor_rms_px"], f["floor_pts"], f["floor_tracked"], f["gyro_turn_deg"], float(r["v_mps"]),
            float(r["pred_v_mps"]), float(r["meas_v_mps"]), float(r["gain_l"]), float(r["gain_r"]), r["used"],
            r["gated"], r["driven"], float(r["stuck_s"]), r["flags"], f["median_shift_px"]))


main()
