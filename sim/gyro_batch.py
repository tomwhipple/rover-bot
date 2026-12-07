#!/usr/bin/env python3
"""The explorer under the real hub's gyro gaps (rover-bot#46, #43; docs/2026-12-07-explorer-gyro-dropouts.md): eight runs of one condition,
two at a time (the twin runs in real time), each run sim/explore_run.py as its own process.

    gyro_batch.py OUTDIR SIM_LIMIT CONDITION=ROVERSLAM [CONDITION=ROVERSLAM ...] [--only NAME,NAME]

CONDITION is the twin's gyro: `continuous` (no gaps), `real` or `worst` (rover_twin.py --gyro-gaps), optionally followed by `+TAG`
(`real+new`: the same gaps, a tag to tell the roverslam binaries apart in OUTDIR). The runs of a condition: the doorway_lived and
surfaces_lived worlds from three starts each, then east of each once more with other noise (8). The seed of a run is the same in every
condition, so what differs between conditions is the gaps. Output: OUTDIR/CONDITION/NAME/ (result.json, truth.csv, trace.csv, path.png).
Opt-in, by hand; analysis: sim/gyro_analyze.py. Do not run it beside the gate (rover-bot#77).
"""
import os
import pathlib
import subprocess
import sys
import time

HERE = pathlib.Path(__file__).resolve().parent
STARTS = {"east": (-2.5, 0.0, 0.0), "se": (-1.0, -1.2, 90.0), "nw": (-0.9, 0.9, 180.0)}
RUNS = [("doorway_lived", "east", 0), ("doorway_lived", "se", 0), ("doorway_lived", "nw", 0),
        ("surfaces_lived", "east", 0), ("surfaces_lived", "se", 0), ("surfaces_lived", "nw", 0),
        ("doorway_lived", "east", 1), ("surfaces_lived", "east", 1)]


def main():
    argv = sys.argv[1:]
    only = None
    if "--only" in argv:
        k = argv.index("--only")
        only = set(argv[k + 1].split(","))
        del argv[k:k + 2]
    out = pathlib.Path(argv[0])
    limit = argv[1]
    arms = [a.split("=", 1) for a in argv[2:]]
    jobs = []
    for cond, exe in arms:
        gaps = cond.split("+")[0]
        for i, (world, sname, rep) in enumerate(RUNS):
            name = "%s_%s_%d" % ("d" if world.startswith("doorway") else "s", sname, rep)
            if only and name not in only:
                continue
            jobs.append((cond, name, world, STARTS[sname], exe, gaps, 1000 + 10 * i + rep))
    running: list[subprocess.Popen] = []
    t0 = time.time()
    while jobs or running:
        running = [p for p in running if p.poll() is None]
        while jobs and len(running) < 2:
            cond, name, world, st, exe, gaps, seed = jobs.pop(0)
            d = out / cond
            d.mkdir(parents=True, exist_ok=True)
            cmd = [sys.executable, str(HERE / "explore_run.py"), name, str(d), "--world", world, "--start", *[str(v) for v in st],
                   "--sensors", "gyro", "--sim-limit", limit, "--roverslam", exe, "--twin-arg=--seed", "--twin-arg=%d" % seed]
            if gaps != "continuous":
                cmd += ["--twin-arg=--gyro-gaps", "--twin-arg=" + gaps]
            if cond.endswith("+off"):  # the explorer as it was: no hold, no limit (the "before" arm, from the same binary)
                cmd += ["--", "--explore-gyro-hold", "0", "--explore-gyro-max-away", "0"]
            running.append(subprocess.Popen(cmd, stdout=open(d / (name + ".out"), "w"), stderr=subprocess.STDOUT, cwd=HERE, env=dict(os.environ)))
            print("%5.0fs started %s/%s" % (time.time() - t0, cond, name), flush=True)
        time.sleep(2)
    print("done in %.0f s" % (time.time() - t0))


main()
