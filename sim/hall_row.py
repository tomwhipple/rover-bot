#!/usr/bin/env python3
"""One row per doorway run of the mount benchmarks (rover-bot#226, docs/2026-12-14-new-head-benchmarks.md, batch (c)): did the rover reach the hallway, did the probe begin.

    hall_row.py RUN_DIR [RUN_DIR ...]      RUN_DIR holds result.json, truth.csv and roverslam.log (explore_run.py's OUTDIR/NAME)

"Hallway reached" is the twin's truth: the axle went south of y = -1.75 m (the doorway's seam, sim/worlds/lab_hall_home.xml). The probe's lines come from roverslam's log:
probes begun, crossed ("moved freely"), ended by contact, refused by the sensor ("probe not begun, the time-of-flight sensor"). Read-only.
"""
import csv
import json
import pathlib
import re
import sys

SEAM_Y = -1.75


def row(d):
    d = pathlib.Path(d)
    res = json.loads((d / "result.json").read_text())
    log = (d / "roverslam.log").read_text()
    ys = [float(r["y"]) for r in csv.DictReader(open(d / "truth.csv"))]
    conf = (d / "slam.conf").read_text() if (d / "slam.conf").exists() else ""
    ex = res.get("explorer", {})
    return dict(run=d.parent.name, mount="old" if re.search(r"slam_cam_height_mm = 165\b", conf) else "new", seed=res.get("seed"), sim_s=round(res.get("sim_total", 0)),
                lowest_y=round(min(ys), 2), hallway="yes" if min(ys) < SEAM_Y else "no", probes=len(re.findall(r"explore: probe \d+:", log)),
                crossed=log.count("explore: probe: moved freely"), contact_probes=len(re.findall(r"explore: probe: it moved .* contact", log)),
                refused=log.count("explore: probe not begun"), no_floor=log.count("explore: camera stop: no floor in the picture"),
                vision_lost=log.count("explore: VISION_LOST: stop and sweep"), contacts=len(res.get("contacts", [])), end=ex.get("reason", "?")[:60])


def main():
    rows = [row(d) for d in sys.argv[1:] if (pathlib.Path(d) / "result.json").exists()]
    if not rows:
        return 1
    print("\t".join(rows[0]))
    for r in rows:
        print("\t".join(str(v) for v in r.values()))
    return 0


if __name__ == "__main__":
    sys.exit(main())
