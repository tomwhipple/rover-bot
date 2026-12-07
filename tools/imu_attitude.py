#!/usr/bin/env python3
"""The body's pitch and roll from a roverslam recording's IMU (rover-bot#45, #39).

Reads events.bin (pi/slam/messages.hpp: kEvImu = 16, 20-byte payload: u8 report, u8 accuracy, u8 seq,
u8 count, i16 raw[4], i64 packet_ns) and prints, per recording, the accelerometer's and the game rotation
vector's pitch and roll: over the whole run, at rest, while moving, and at each station time given as
`--station NAME START_S END_S` (boot seconds, as `slam-match` prints them).

Pitch is positive nose down in the camera's sense (the same sign as the mount's `tilt`); the IMU's own axes are
not known to be the body's, so the report also gives the raw mean vector. Read-only; no dependencies beyond numpy.
"""
import argparse
import math
import struct
import sys

import numpy as np


def load_imu(path):
    """-> dict report_id -> (t_s, values) as numpy arrays; implausible samples dropped."""
    data = open(path + "/events.bin", "rb").read()
    i = 0
    out = {1: ([], []), 2: ([], []), 8: ([], [])}
    while i + 16 <= len(data):
        t, kind, _res, ln = struct.unpack_from("<qHHI", data, i)
        i += 16
        pl = data[i:i + ln]
        i += ln
        if kind != 16 or ln != 20:
            continue
        rid, acc, seq, cnt = struct.unpack_from("<BBBB", pl, 0)
        raw = struct.unpack_from("<4h", pl, 4)
        if rid not in out:
            continue
        q = {1: 256.0, 2: 512.0, 8: 16384.0}[rid]
        v = [x / q for x in raw[: (4 if rid == 8 else 3)]]
        if rid == 1 and (max(abs(x) for x in v) > 20.0):
            continue
        if rid == 8 and abs(math.sqrt(sum(x * x for x in v)) - 1.0) > 0.01:
            continue
        out[rid][0].append(t / 1e9)
        out[rid][1].append(v)
    return {k: (np.array(a), np.array(b)) for k, (a, b) in out.items()}


def accel_pitch_roll(a):
    """Degrees from the gravity vector: pitch about the sensor's y (x tipped up/down), roll about x."""
    ax, ay, az = a[:, 0], a[:, 1], a[:, 2]
    pitch = np.degrees(np.arctan2(ax, np.sqrt(ay * ay + az * az)))
    roll = np.degrees(np.arctan2(ay, az))
    return pitch, roll


def grv_pitch_roll(q):
    """q = (i, j, k, real) -> (pitch about y, roll about x) in degrees, ZYX convention."""
    x, y, z, w = q[:, 0], q[:, 1], q[:, 2], q[:, 3]
    roll = np.degrees(np.arctan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y)))
    pitch = np.degrees(np.arcsin(np.clip(2 * (w * y - z * x), -1, 1)))
    return pitch, roll


def summarize(name, t, p, r, mask):
    if mask.sum() < 3:
        return "%-26s n=%d (too few)" % (name, int(mask.sum()))
    return "%-26s n=%5d pitch %+6.2f (sd %.2f, p5..p95 %+.2f..%+.2f) roll %+6.2f (sd %.2f)" % (
        name, int(mask.sum()), np.median(p[mask]), p[mask].std(), np.percentile(p[mask], 5), np.percentile(p[mask], 95),
        np.median(r[mask]), r[mask].std())


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("rec")
    ap.add_argument("--station", nargs=3, action="append", metavar=("NAME", "START", "END"), default=[])
    ap.add_argument("--csv", help="write per-sample t, accel pitch, roll, grv pitch, roll, rest flag")
    args = ap.parse_args()
    d = load_imu(args.rec)
    ta, a = d[1]
    tg, g = d[2]
    tq, q = d[8]
    print("%s: accel %d samples, gyro %d, game rv %d, span %.1f..%.1f s" % (args.rec, len(ta), len(tg), len(tq), ta[0], ta[-1]))
    print("  mean accel vector %s |a| %.3f" % (np.round(a.mean(axis=0), 3), np.linalg.norm(a, axis=1).mean()))
    pa, ra = accel_pitch_roll(a)
    pq, rq = grv_pitch_roll(q)
    # at rest: a 1 s window where the accelerometer's vector std is small and the gyro is quiet
    rest = np.zeros(len(ta), bool)
    win = 100
    gm = np.interp(ta, tg, np.linalg.norm(g, axis=1)) if len(tg) else np.zeros(len(ta))
    for s in range(0, len(ta) - win, win // 2):
        seg = a[s:s + win]
        if seg.std(axis=0).max() < 0.08 and gm[s:s + win].max() < 0.03:
            rest[s:s + win] = True
    print("  at rest %.0f%% of the samples" % (100.0 * rest.mean()))
    allm = np.ones(len(ta), bool)
    print("  " + summarize("accel, all", ta, pa, ra, allm))
    print("  " + summarize("accel, at rest", ta, pa, ra, rest))
    print("  " + summarize("accel, moving", ta, pa, ra, ~rest))
    pqi = np.interp(ta, tq, pq)
    rqi = np.interp(ta, tq, rq)
    print("  " + summarize("game rv, at rest", ta, pqi, rqi, rest))
    print("  " + summarize("game rv, moving", ta, pqi, rqi, ~rest))
    # rest segments: contiguous runs
    runs = []
    s = None
    for i, f in enumerate(rest):
        if f and s is None:
            s = i
        if (not f or i == len(rest) - 1) and s is not None:
            e = i if not f else i + 1
            if e - s >= 200:
                runs.append((s, e))
            s = None
    print("  rest runs of 2 s or more: %d" % len(runs))
    for s, e in runs[:40]:
        m = np.zeros(len(ta), bool)
        m[s:e] = True
        print("    %8.1f..%8.1f s  %s" % (ta[s], ta[e - 1], summarize("accel", ta, pa, ra, m)[26:]))
    for name, s0, s1 in args.station:
        m = (ta >= float(s0)) & (ta <= float(s1))
        print("  station " + summarize(name, ta, pa, ra, m))
        mq = np.zeros(len(ta), bool)
        print("  station " + summarize(name + " grv", ta, pqi, rqi, m))
    if args.csv:
        with open(args.csv, "w") as f:
            f.write("t,pitch_acc,roll_acc,pitch_grv,roll_grv,rest\n")
            for i in range(len(ta)):
                f.write("%.4f,%.3f,%.3f,%.3f,%.3f,%d\n" % (ta[i], pa[i], ra[i], pqi[i], rqi[i], int(rest[i])))


if __name__ == "__main__":
    sys.exit(main())
