#!/usr/bin/env python3
"""The twin body's true pitch (nose down positive, degrees) at rest before a drive, while driven and at rest after, from rover_twin.py --pitch-log and the
run's truth.csv (docs/2026-12-12-drive-scale.md section 2). Numbers only.

    twin_pitch.py PITCH_CSV TRUTH_CSV [LABEL]
"""
import csv
import sys


def main():
    pit = {int(r["boot_ns"]): float(r["pitch_down_deg"]) for r in csv.DictReader(open(sys.argv[1]))}
    tr = list(csv.DictReader(open(sys.argv[2])))
    label = sys.argv[3] if len(sys.argv) > 3 else sys.argv[1]
    rows = []
    for i in range(1, len(tr)):
        t = int(tr[i]["boot_ns"])
        if t not in pit:
            continue
        d = (((float(tr[i]["x"]) - float(tr[i - 1]["x"])) ** 2 + (float(tr[i]["y"]) - float(tr[i - 1]["y"])) ** 2) ** 0.5) * 1000.0
        rows.append((d, pit[t], abs(int(tr[i]["left_pwm"])) + abs(int(tr[i]["right_pwm"]))))
    still = [p for d, p, w in rows if d < 0.3 and w == 0]
    moving = [p for d, p, w in rows if d >= 3.0]
    if not still or not moving:
        print("%s: no still or no moving frames" % label)
        return 1
    m = lambda v: sum(v) / len(v)  # noqa: E731
    print("%s: pitch down at rest %.2f deg (n %d), while moving at 3 mm a frame or more %.2f (n %d, range %.2f to %.2f)" % (
        label, m(still), len(still), m(moving), len(moving), min(moving), max(moving)))
    return 0


if __name__ == "__main__":
    sys.exit(main())
