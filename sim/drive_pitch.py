#!/usr/bin/env python3
"""The body's pitch before, during and after each taped drive (docs/2026-12-12-drive-scale.md section 2). Numbers only.

    drive_pitch.py LEG:ODOM_CSV:PITCH_TXT [...]

ODOM_CSV is slam-replay --odom (the `driven` column), PITCH_TXT is slam-pitch's output. Prints per leg the pitch down (degrees, nose down positive) of the
accelerometer and of the game rotation vector: at rest in the second before the first driven frame, over the driven frames (first to last), and at rest
in the second from half a second after the last. The accelerometer's mean while driven includes the motors' vibration and the speed's change.
"""
import csv
import sys


def mean(v):
    return sum(v) / len(v) if v else float("nan")


def main():
    print("leg   before (acc grv)   driven (acc grv)   after (acc grv)    driven minus before (acc grv)   driven bins")
    for a in sys.argv[1:]:
        leg, odom, pit = a.split(":")
        od = list(csv.DictReader(open(odom)))
        t = [int(r["t_ns"]) / 1e9 for r in od]
        dr = [i for i, r in enumerate(od) if r["driven"] == "1"]
        t0, t1 = t[dr[0]], t[dr[-1]]
        p = [tuple(float(x) for x in ln.split()[1:]) for ln in open(pit)]  # t, acc, grv, roll, n
        sel = lambda lo, hi: [r for r in p if lo <= r[0] < hi]  # noqa: E731
        b, d, af = sel(t0 - 1.0, t0), sel(t0, t1), sel(t1 + 0.5, t1 + 1.5)
        row = [mean([r[1] for r in b]), mean([r[2] for r in b]), mean([r[1] for r in d]), mean([r[2] for r in d]), mean([r[1] for r in af]), mean([r[2] for r in af])]
        print("%-3s   %6.2f %6.2f      %6.2f %6.2f      %6.2f %6.2f         %6.2f %6.2f            %d" % (leg, *row, row[2] - row[0], row[3] - row[1], len(d)))
    return 0


if __name__ == "__main__":
    sys.exit(main())
