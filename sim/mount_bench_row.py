#!/usr/bin/env python3
"""One row per exploring run of the mount benchmarks (rover-bot#226, docs/2026-12-14-new-head-benchmarks.md): coverage, path, stops by kind, contacts.

    mount_bench_row.py RUN_DIR [RUN_DIR ...]      RUN_DIR holds result.json and roverslam.log (explore_run.py's OUTDIR/NAME)

The stop kinds are counted from roverslam's log: the camera's "nearest floor end" (a floor end near), "no floor in the picture", "something at or inside the
blind strip" (the bottom row rule), and the sensor's stops (lines with "time-of-flight" and "stop"). Read-only.
"""
import json
import pathlib
import re
import sys


def row(d):
    d = pathlib.Path(d)
    res = json.loads((d / "result.json").read_text())
    log = (d / "roverslam.log").read_text()
    stops = log.count("explore: camera stop: nearest floor end")
    nofloor = log.count("explore: camera stop: no floor in the picture")
    bottom = log.count("explore: camera stop: something at or inside the blind strip")
    tof = len(re.findall(r"explore: .*time-of-flight.*(?:stop|halt)", log))
    vision = log.count("explore: VISION_LOST: stop and sweep")  # the front end lost the floor's texture: the leg ends, the rover sweeps and plans again
    ex = res.get("explorer", {})
    fin = res.get("final", {})
    legs, done = ex.get("legs") or 0, ex.get("legs_done") or 0
    other = legs - done - stops - nofloor - bottom - tof - vision  # legs ended by something else: a push, a stuck, the map changing under the leg, a carried-on leg
    conf = (d / "slam.conf").read_text() if (d / "slam.conf").exists() else ""
    mount = "old" if re.search(r"slam_cam_height_mm = 165\b", conf) else "new"
    return dict(run=str(d.parent.name), mount=mount, seed=res.get("seed"), sim_s=round(res.get("sim_total", 0)), cov=round(100 * fin.get("coverage", 0), 1), floor_cov=round(100 * fin.get("floor_cov", 0), 1),
                false_free=round(100 * res.get("false_free", {}).get("share", 0), 1), path_m=round(res.get("true_path_m", 0), 1), legs=ex.get("legs"), done=ex.get("legs_done"),
                floor_end=stops, no_floor=nofloor, bottom_row=bottom, tof_stops=tof, vision_lost=vision, other=other, probes=len(re.findall(r"explore: probe \d+:", log)), contacts=len(res.get("contacts", [])), end=ex.get("reason"))


def main():
    rows = [row(d) for d in sys.argv[1:] if (pathlib.Path(d) / "result.json").exists()]  # a run not finished is left out
    if not rows:
        return 1
    keys = list(rows[0])
    print("\t".join(keys))
    for r in rows:
        print("\t".join(str(r[k]) for k in keys))
    return 0


if __name__ == "__main__":
    sys.exit(main())
