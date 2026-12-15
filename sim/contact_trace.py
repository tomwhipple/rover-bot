#!/usr/bin/env python3
"""What the camera's stop rule saw in the seconds before each contact of an exploring run (rover-bot#226, docs/2026-12-14-new-head-benchmarks.md).

    contact_trace.py RUN_DIR [SECONDS_BEFORE]      RUN_DIR holds result.json, truth.csv and trace.csv (explore_run.py's OUTDIR/NAME)

For every entry of result.json's "contacts": the contact's place, speed and clearance, then the explorer's trace rows (one a second at most) from SECONDS_BEFORE
(default 4) before it: the phase, the true speed and distance to the contact, the camera's nearest foot (cm from the lens), whether the camera vouched, the stop
distance, the stop rule that fired ("stop_by") and the commanded speed. Read-only.
"""
import csv
import json
import math
import pathlib
import sys


def main():
    if len(sys.argv) < 2:
        print(__doc__)
        return 2
    d = pathlib.Path(sys.argv[1])
    before = float(sys.argv[2]) if len(sys.argv) > 2 else 4.0
    res = json.loads((d / "result.json").read_text())
    truth = [(int(r["boot_ns"]) / 1e9, float(r["sim_t"]), float(r["x"]), float(r["y"])) for r in csv.DictReader(open(d / "truth.csv"))]
    trace = list(csv.DictReader(open(d / "trace.csv")))
    for c in res.get("contacts", []):
        # the boot time of the contact: the truth row nearest in simulated time
        row = min(truth, key=lambda r: abs(r[1] - c["sim_t"]))
        print("contact at sim %.1f s: (%.3f, %.3f), %.2f m/s, clearance %.1f mm" % (c["sim_t"], c["x"], c["y"], c["speed"], 1000 * c["clearance"]))
        last = None
        for r in trace:
            t = float(r["t_s"])
            if row[0] - before <= t <= row[0] + 0.3 and (last is None or t - last >= 0.5):
                last = t
                tr = min(truth, key=lambda q: abs(q[0] - t))
                print("  %+5.1f s  %-9s v %.2f  cmd %.2f  foot %5s cm  vouch %s  stop %5s cm  by %-12s  to contact %.2f m" % (
                    t - row[0], r["phase"], float(r["v"]), float(r["cmd_lin"]), r["cam_foot_cm"], r["cam_vouch"], r["cam_stop_cm"], r["stop_by"],
                    math.hypot(tr[2] - c["x"], tr[3] - c["y"])))
    return 0


if __name__ == "__main__":
    sys.exit(main())
