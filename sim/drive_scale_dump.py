#!/usr/bin/env python3
"""One leg's frames, one line each: driven flag, the fit's forward mm, inliers, quality, rms, pairs, the filter's speed. Numbers only.

    drive_scale_dump.py FRONT_END_CSV ODOM_CSV [FIRST LAST]
"""
import csv
import sys


def main():
    fe = list(csv.DictReader(open(sys.argv[1])))
    od = list(csv.DictReader(open(sys.argv[2])))
    a = int(sys.argv[3]) if len(sys.argv) > 3 else 0
    b = int(sys.argv[4]) if len(sys.argv) > 4 else len(fe)
    print("i  drv  fwd_mm  inl  pairs  qual  rms  shift_px  used gated  model_v  v  x_mm")
    for i in range(a, min(b, len(fe))):
        f, o = fe[i], od[i]
        print("%3d  %s  %7.1f  %3s  %3s  %5s  %5s  %6s  %3s %3s  %.3f %.3f %.1f" % (
            i, o["driven"], float(f["floor_fwd_mm"]) if f["floor_valid"] == "1" else float("nan"), f["floor_inliers"], f["floor_pairs"],
            f["floor_quality"], f["floor_rms_px"], f["median_shift_px"], o["used"], o["gated"], float(o["model_v_mps"]), float(o["v_mps"]),
            float(o["x_mm"])))
    return 0


if __name__ == "__main__":
    sys.exit(main())
