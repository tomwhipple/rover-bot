#!/usr/bin/env python3
"""The stand-still check of the home detector on the twin: the rover stands at each given distance from the triangle's centroid, facing it,
for S seconds of sim time with the home service on, recorded. Then `build/roverslam/slam-home-marker REC` says what the detector makes of the frames.

    home_standstill.py OUTDIR 0.85 1.1 [--seconds 20] [--world lab_2026_12_07_home_mid] [--camera real|model]

One short twin run per distance, one after the other (the gate's own twin tests are the same kind of run)."""
import argparse
import os
import pathlib
import sys

HERE = pathlib.Path(__file__).resolve().parent
REPO = HERE.parent
sys.path.insert(0, str(HERE))
import console_run  # noqa: E402
import slam_drive  # noqa: E402
import home_runs  # noqa: E402


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("outdir")
    ap.add_argument("distances", nargs="+", type=float, help="axle to the triangle's centroid, m")
    ap.add_argument("--seconds", type=float, default=20.0)
    ap.add_argument("--world", default="lab_2026_12_07_home_mid")
    ap.add_argument("--camera", choices=("real", "model"), default="real")
    ap.add_argument("--mount", choices=("new", "old"), default="new", help="the real rover's mount for --camera real (slam_drive.mount_profile)")
    args = ap.parse_args()
    cx = home_runs.WORLD_STARTS[args.world][0]       # the centroid's x in the world: the world's start is on it
    roverd = os.environ.get("ROVERD_BIN", str(REPO / "build/roverd/roverd"))
    roverslam = os.environ.get("ROVERSLAM_BIN", str(REPO / "build/roverslam/roverslam"))
    lib = os.environ.get("ROVER_CORE_LIB", str(REPO / "build/librover_core.so"))
    for d in args.distances:
        out = pathlib.Path(args.outdir) / ("d%03d" % round(d * 100))
        rec = pathlib.Path(args.outdir) / ("rec-d%03d" % round(d * 100))
        rec.mkdir(parents=True, exist_ok=True)
        conf = dict(console_run.HOME_TWIN_CONF)
        twin_extra = []
        if args.camera == "real":
            mount_twin, mount_slam = slam_drive.mount_profile(args.mount)
            twin_extra += list(mount_twin)
            conf.update(mount_slam)
        ch = console_run.Chain(out, world=args.world, start=(cx - d, 0.0, 0.0), roverd=roverd, roverslam=roverslam, lib=lib, jpeg=(80, False),
                               conf_extra=conf, twin_extra=tuple(twin_extra), record_dir=rec / "runs",
                               slam_extra=("--record", str(rec / "whole")))
        try:
            c = ch.client
            ch.wait(lambda: c.control.present() and c.holder() is not None and c.last_pose() is not None and ch.sim_t() > 0.5, 180, "the mapper's status")
            t0 = ch.sim_t()
            ch.wait(lambda: ch.sim_t() > t0 + args.seconds, args.seconds * 8 + 60, "%.0f s of sim time" % args.seconds)
            print("distance %.2f m done, recording in %s" % (d, rec), flush=True)
        finally:
            ch.close()


if __name__ == "__main__":
    main()
