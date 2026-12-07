#!/usr/bin/env python3
"""The surfaces_lived explorer runs (rover-bot#44, #46; docs/2026-12-07-surfaces-and-breakaway.md), two at a time: 8 runs per roverslam binary, four starts
twice each (gyro on, true poses scored). Each run is sim/explore_run.py as its own process.

    surfaces_batch.py OUTDIR SIM_LIMIT NAME=ROVERSLAM [NAME=ROVERSLAM ...]

e.g. NAME base = a roverslam built from origin/main before the breakaway change, NAME new = this tree's. Then sim/surfaces_analyze.py OUTDIR (the table) and
sim/surfaces_pictures.py (the layers over the true patches). Opt-in: `make explore-surfaces`.
"""
import os
import pathlib
import subprocess
import sys
import time

HERE = pathlib.Path(__file__).resolve().parent
REPO = HERE.parent
STARTS = {"east": (-2.5, 0.0, 0.0), "stiff": (-1.0, -1.0, 90.0), "deep": (-0.9, 0.9, 180.0), "stiffw": (-2.5, -1.0, 0.0)}


def main():
    out = pathlib.Path(sys.argv[1])
    limit = sys.argv[2]
    arms = [a.split("=", 1) for a in sys.argv[3:]]
    jobs = []
    for rep in (1, 2):
        for arm, exe in arms:
            for sname, st in STARTS.items():
                jobs.append((arm, "%s_%s_%d" % (arm, sname, rep), st, exe))
    running: list[subprocess.Popen] = []
    t0 = time.time()
    while jobs or running:
        running = [p for p in running if p.poll() is None]
        while jobs and len(running) < 2:
            arm, name, st, exe = jobs.pop(0)
            d = out / arm
            d.mkdir(parents=True, exist_ok=True)
            cmd = [sys.executable, str(HERE / "explore_run.py"), name, str(d), "--world", "surfaces_lived", "--start", *[str(v) for v in st],
                   "--sensors", "gyro", "--sim-limit", limit, "--roverslam", exe]
            running.append(subprocess.Popen(cmd, stdout=open(d / (name + ".out"), "w"), stderr=subprocess.STDOUT, cwd=HERE, env=dict(os.environ)))
            print("%5.0fs started %s" % (time.time() - t0, name), flush=True)
        time.sleep(2)
    print("done in %.0f s" % (time.time() - t0))


main()
