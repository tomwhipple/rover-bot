#!/usr/bin/env python3
"""Is the floor fit's turn a witness for the heading where the far field has none? (rover-bot#240; numbers only.)

  python3 -I tools/nogyro_floor_witness.py RUNDIR TAG REC [REC ...]

Over the frames in which the gyro run's heading turns faster than 10 deg/s and the no-gyro run's far field had no turn, by the fit's
quality and inlier count: the number of frames, the fit's turn (less 0.87 of the head's pan change) summed against the gyro's, the slope
of the one on the other, and the rms of the difference a frame.
"""
import csv
import math
import sys


def wrap(a):
    return (a + 180.0) % 360.0 - 180.0


def load(path):
    with open(path, newline="") as f:
        return list(csv.DictReader(f))


def main(argv):
    rundir, tag, recs = argv[0], argv[1], argv[2:]
    bins = {}
    far_ok = [0, 0.0, 0.0, 0.0]
    for rec in recs:
        try:
            og = load("%s/%s.g.odom" % (rundir, rec))
            cn = load("%s/%s.%s.n.csv" % (rundir, rec, tag))
        except OSError:
            continue
        n = min(len(og), len(cn))
        for i in range(1, n):
            dt = (int(og[i]["t_ns"]) - int(og[i - 1]["t_ns"])) / 1e9
            if dt <= 0:
                continue
            ref = wrap(float(og[i]["heading_deg"]) - float(og[i - 1]["heading_deg"]))
            if abs(ref) / dt < 10.0:
                continue
            c = cn[i]
            pan = float(c["pan_change_deg"])
            if c["far_valid"] == "1":
                d = float(c["far_turn_deg"]) - pan - ref
                far_ok[0] += 1
                far_ok[1] += ref * ref
                far_ok[2] += (float(c["far_turn_deg"]) - pan) * ref
                far_ok[3] += d * d
                continue
            if c["floor_valid"] != "1":
                continue
            inl = int(c["floor_inliers"])
            q = float(c["floor_quality"])
            ft = float(c["floor_turn_deg"]) - 0.87 * pan
            key = ("q>=0.9 inl>=30" if q >= 0.9 and inl >= 30 else "q>=0.6 inl>=20" if q >= 0.6 and inl >= 20 else
                   "q>=0.3 inl>=12" if q >= 0.3 and inl >= 12 else "worse")
            b = bins.setdefault(key, [0, 0.0, 0.0, 0.0, 0.0])
            b[0] += 1
            b[1] += ref * ref
            b[2] += ft * ref
            b[3] += (ft - ref) ** 2
            b[4] += ref
    print("far field valid (for scale): frames %d, slope on the gyro %.3f, rms difference %.3f deg a frame" %
          (far_ok[0], far_ok[2] / max(far_ok[1], 1e-12), math.sqrt(far_ok[3] / max(far_ok[0], 1))))
    for k in ("q>=0.9 inl>=30", "q>=0.6 inl>=20", "q>=0.3 inl>=12", "worse"):
        b = bins.get(k)
        if not b:
            continue
        print("no far turn, floor %-15s frames %5d  gyro turn %8.1f deg  slope %.3f  rms difference %.3f deg a frame (gyro rms %.3f)" %
              (k, b[0], b[4], b[2] / max(b[1], 1e-12), math.sqrt(b[3] / b[0]), math.sqrt(b[1] / b[0])))


if __name__ == "__main__":
    main(sys.argv[1:])
