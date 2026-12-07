#!/usr/bin/env python3
"""The truth table of the station matcher on the simulated twin (docs/2026-12-07-match-truth.md, rover-bot#45). Opt-in
(`make match-truth`), real time, not part of the gate.

    match_truth.py OUTDIR [--scenarios tour_a,tour_a_lived,...] [--runs N] [--jobs J] [--twin-arg=ARG ...] [--slam-arg=ARG ...]
                          [--conf-set KEY=VALUE ...] [--match-arg=ARG ...] [--rematch] [--no-drive]

For every scenario and run it drives the twin (sim/slam_drive.py, with the twin's simulated gyro) into OUTDIR/SCENARIO-K/,
unless the recording is already there (a corpus is driven once and matched many times: the matcher, the keyframe rule and the
pan lag are replay-time things). Then it runs `slam-match --truth --tsv` on each recording, one row per station pair
(OUTDIR/SCENARIO-K.tsv, and .tsv.kf for the keyframes' pans against the true pan), and prints the summary
(sim/match_truth_summary.py) and writes it to OUTDIR/summary.txt.

  --conf-set KEY=VALUE   a roverslam setting for the replay (not the drive): a copy of the run's slam.conf with it set
  --match-arg=ARG        an argument for slam-match (repeat)
  --twin-arg=ARG         an argument for the twin of the DRIVE (repeat), e.g. --twin-arg=--pan-kp --twin-arg=5
  --no-drive             match what is in OUTDIR only
Standard library; needs the repo's Python for the drive (make match-truth sets it up).
"""
import argparse
import os
import pathlib
import subprocess
import sys
from typing import Any
import time

HERE = pathlib.Path(__file__).resolve().parent
REPO = HERE.parent
DEFAULT_SCENARIOS = "tour_a_lived,tour_a,tour_b_lived,tour_b"


def drive(scen, k, out, twin_args, slam_args, python):
    run = out / ("%s-%d" % (scen, k))
    if (run / scen / "rec").is_dir() and (run / scen / "truth.csv").is_file():
        return None
    run.mkdir(parents=True, exist_ok=True)
    cmd = [python, str(HERE / "slam_drive.py"), "--sensors", scen, str(run), "--twin-arg=--seed", "--twin-arg=%d" % (k + 1)]
    cmd += ["--twin-arg=%s" % a for a in twin_args] + ["--slam-arg=%s" % a for a in slam_args]
    log = open(run / "drive.log", "wb")
    return subprocess.Popen(cmd, stdout=log, stderr=log)


def match(scen, k, out, conf_set, match_args, binary, tag=""):
    run = out / ("%s-%d" % (scen, k))
    d = run / scen
    if not (d / "rec").is_dir():
        print("no recording for %s-%d (the drive failed? see %s)" % (scen, k, run / "drive.log"), file=sys.stderr)
        return None
    conf = d / "slam.conf"
    if conf_set:
        text = conf.read_text() if conf.is_file() else ""
        lines = [ln for ln in text.splitlines() if ln.split("=")[0].strip() not in {kv.split("=")[0] for kv in conf_set}]
        lines += ["%s = %s" % tuple(kv.split("=", 1)) for kv in conf_set]
        conf = d / "slam.replay.conf"
        conf.write_text("\n".join(lines) + "\n")
    tdir = out / tag if tag else out
    tdir.mkdir(parents=True, exist_ok=True)
    tsv = tdir / ("%s-%d.tsv" % (scen, k))
    cmd = [binary, "--conf", str(conf), "--all", "--truth", str(d / "truth.csv"), "--tsv", str(tsv), "--label", "%s-%d" % (scen, k), *match_args, str(d / "rec")]
    r = subprocess.run(cmd, stdout=open(tdir / ("%s-%d.match.txt" % (scen, k)), "w"), stderr=subprocess.STDOUT)
    if r.returncode != 0:
        print("slam-match failed on %s-%d (see %s)" % (scen, k, tdir / ("%s-%d.match.txt" % (scen, k))), file=sys.stderr)
        return None
    return tsv


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("outdir")
    ap.add_argument("--scenarios", default=DEFAULT_SCENARIOS)
    ap.add_argument("--runs", type=int, default=2)
    ap.add_argument("--jobs", type=int, default=4)
    ap.add_argument("--twin-arg", action="append", default=[])
    ap.add_argument("--slam-arg", action="append", default=[])
    ap.add_argument("--conf-set", action="append", default=[])
    ap.add_argument("--match-arg", action="append", default=[])
    ap.add_argument("--no-drive", action="store_true")
    ap.add_argument("--tag", default="", help="the tables go to OUTDIR/TAG/ and the summary to summary-TAG.txt (a variant of the matcher on the same corpus)")
    ap.add_argument("--slam-match", default=str(REPO / "build/roverslam/slam-match"))
    ap.add_argument("--python", default=sys.executable)
    ap.add_argument("--worst", type=int, default=8)
    args = ap.parse_args()
    out = pathlib.Path(args.outdir)
    out.mkdir(parents=True, exist_ok=True)
    scens = [s for s in args.scenarios.split(",") if s]
    todo = [(s, k) for k in range(args.runs) for s in scens]
    if not args.no_drive:
        running: list[Any] = []
        queue = list(todo)
        t0 = time.monotonic()
        while queue or running:
            running = [(p, sk) for p, sk in running if p.poll() is None]
            while queue and len(running) < max(1, args.jobs):
                s, k = queue.pop(0)
                p = drive(s, k, out, args.twin_arg, args.slam_arg, args.python)
                if p is not None:
                    running.append((p, (s, k)))
            time.sleep(1.0)
        print("driven in %.0f s" % (time.monotonic() - t0), file=sys.stderr)
    tsvs = []
    for s, k in todo:
        t = match(s, k, out, args.conf_set, args.match_arg, args.slam_match, args.tag)
        if t is not None:
            tsvs.append(str(t))
    if not tsvs:
        print("no tables", file=sys.stderr)
        return 1
    r = subprocess.run([sys.executable, str(HERE / "match_truth_summary.py"), "--worst", str(args.worst), *tsvs], stdout=subprocess.PIPE, text=True)
    (out / (("summary-%s.txt" % args.tag) if args.tag else "summary.txt")).write_text(r.stdout)
    sys.stdout.write(r.stdout)
    return 0


if __name__ == "__main__":
    sys.exit(main())
