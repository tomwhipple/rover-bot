#!/usr/bin/env python3
"""Regenerates the twin recordings the gate replays (pi/slam/testdata/twin/*) : `make slam-twin-data`.

Each is a short cut of a scenario of sim/slam_drive.py (the real chain: the twin, roverd, roverslam's
recorder), driven in real time with grey JPEGs of quality 10, cut with slam-cut, with the scenario's
whole truth track beside it (truth.csv: the rows are keyed by the frame's boot-clock ns, so a longer
truth than the cut is harmless). The cuts are chosen from what the scenarios do (docs/2026-12-06-slam-odometry-twin.md):
the committed set is under 6 MB with the older test data.

A run is a real-time drive: the timing of a scenario varies by a few tenths of a second between runs, so
a regenerated set must be checked with `make slam-cv-test` and the bounds in pi/slam/test_odometry_twin.cpp
changed only with the measured values in the record.

Usage: slam_twin_data.py OUT_DIR [--work DIR] [--only NAME ...]
"""
import argparse
import os
import shutil
import subprocess
import sys
from pathlib import Path

REPO = Path(__file__).resolve().parent.parent
# name: (scenario of slam_drive.py, cut start s, cut end s: seconds from the recording's first item)
CUTS = {
    "line_bare": ("line_bare", 2.0, 5.0),
    "line_hard": ("line_hard", 2.0, 5.0),
    "line_carpet": ("line_carpet", 2.0, 5.5),
    "mismatch_line": ("mismatch_line", 2.0, 5.0),
    # the same lines with the head sweeping all through the drive
    "line_bare_sweep": ("line_bare_sweep", 2.0, 5.0),
    "line_carpet_sweep": ("line_carpet_sweep", 2.0, 5.5),
    "line_hard_sweep": ("line_hard_sweep", 2.0, 5.0),
    "kerb": ("kerb", 4.5, 8.0),
    "edge_cross": ("edge_cross", 3.5, 8.8),
    "corner_bare": ("square_bare", 2.2, 7.8),
    "corner_carpet": ("square_carpet", 2.2, 8.2),
    "corner_hard": ("square_hard", 2.2, 7.8),
    # two stations of a mapping tour each (a head sweep, a leg, a head sweep): pi/slam/test_mapper_twin.cpp
    "map_a": ("tour_a", 0.5, 21.0),
    "map_b": ("tour_b", 0.5, 22.5),
}


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("out")
    ap.add_argument("--work", default="/tmp/slam-twin-data")
    ap.add_argument("--only", nargs="*", default=None)
    ap.add_argument("--reuse", action="store_true", help="cut again from the runs already in --work, without rendering")
    ap.add_argument("--slam-cut", default=str(REPO / "build/roverslam/slam-cut"))
    ap.add_argument("--python", default=sys.executable)
    a = ap.parse_args()
    out, work = Path(a.out), Path(a.work)
    work.mkdir(parents=True, exist_ok=True)
    env = dict(os.environ)
    env.setdefault("MUJOCO_GL", "egl")
    env.setdefault("PYOPENGL_PLATFORM", "egl")
    env["PYTHONDONTWRITEBYTECODE"] = "1"
    ran = {}
    for name, (scenario, t0, t1) in CUTS.items():
        if a.only and name not in a.only:
            continue
        run = work / scenario
        if scenario not in ran and not (a.reuse and (run / "rec").exists()):  # one render at a time: the machine is shared
            subprocess.run([a.python, str(REPO / "sim/slam_drive.py"), scenario, str(work), "--jpeg-quality", "10", "--jpeg-gray"],
                           check=True, env=env)
            ran[scenario] = True
        dest = out / name
        dest.mkdir(parents=True, exist_ok=True)
        for f in ("events.bin", "frames.bin", "frames.idx", "meta.txt"):  # a cut writes into an empty directory
            if (dest / f).exists():
                (dest / f).unlink()
        subprocess.run([a.slam_cut, str(run / "rec"), str(t0), str(t1), str(dest), "--preroll", "0.3"], check=True)
        # the truth rows of the cut and a second either side (the cut's seconds count from the first item, which is
        # within a fraction of a second of the first truth row)
        rows = (run / "truth.csv").read_text().splitlines()
        b0 = int(rows[1].split(",")[0])
        keep = [rows[0]] + [r for r in rows[1:]
                            if b0 + (t0 - 1.0) * 1e9 <= int(r.split(",")[0]) <= b0 + (t1 + 1.0) * 1e9]
        (dest / "truth.csv").write_text("\n".join(keep) + "\n")
        size = sum(p.stat().st_size for p in dest.iterdir())
        print(f"{name}: {size / 1e6:.2f} MB")
    return 0


if __name__ == "__main__":
    sys.exit(main())
