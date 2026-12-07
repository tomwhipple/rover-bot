#!/usr/bin/env python3
"""Which way the IMU's axes point in the body (rover-bot#45): correlate the accelerometer's x and y with the
odometry's acceleration and the gyro's z with the odometry's turn rate.

usage: imu_axes.py RECORDING_DIR ODOM_CSV      (ODOM_CSV from slam-replay --odom)
"""
import sys

import numpy as np

sys.path.insert(0, __file__.rsplit("/", 1)[0])
from imu_attitude import load_imu  # noqa: E402


def main():
    rec, odom = sys.argv[1], sys.argv[2]
    d = load_imu(rec)
    ta, a = d[1]
    tg, g = d[2]
    rows = np.genfromtxt(odom, delimiter=",", names=True)
    t = rows["t_ns"] / 1e9
    v = rows["v_mps"]
    w = np.radians(rows["w_dps"])
    # smooth both over 0.4 s and compare on the frame times
    k = 6
    acc_x = np.interp(t, ta, a[:, 0])
    acc_y = np.interp(t, ta, a[:, 1])
    gz = np.interp(t, tg, g[:, 2])
    dv = np.gradient(v, t)
    ker = np.ones(k) / k
    sm = lambda x: np.convolve(x, ker, mode="same")  # noqa: E731
    dv, acc_x, acc_y, gz, w = sm(dv), sm(acc_x), sm(acc_y), sm(gz), sm(w)
    acc_x = acc_x - np.median(acc_x)
    acc_y = acc_y - np.median(acc_y)
    c = lambda p, q: float(np.corrcoef(p, q)[0, 1])  # noqa: E731
    print("%s" % rec)
    print("  corr(accel x, dv/dt) %+.2f   corr(accel y, dv/dt) %+.2f" % (c(acc_x, dv), c(acc_y, dv)))
    print("  corr(accel y, v*w) %+.2f  (centripetal: +y is left when it is positive)   corr(accel x, v*w) %+.2f" % (c(acc_y, v * w), c(acc_x, v * w)))
    print("  corr(gyro z, odometry w) %+.2f" % c(gz, w))


if __name__ == "__main__":
    main()
