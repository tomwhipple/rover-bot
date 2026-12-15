#!/usr/bin/env python3
"""Go home on the simulated twin, in numbers (rover-bot#149, docs/2026-12-10-go-home.md): for each seed, the lab world with the home triangle on its floor
(sim/worlds/lab_2026_12_07_home.xml), exploring for a number of minutes, then GO_HOME; a table of the TRUE park error (the twin's ground truth against the
start pose, the triangle's centroid and the point's heading), whether the marker was seen, the error the rover itself reported, and the time it took.

    python sim/home_runs.py OUTDIR [--seeds 1,2,3] [--explore-min 4] [--time-limit 300] [--speed 0.2] [--return-home]

NOT part of any gate: each run is real time on the CPU (the exploring minutes, plus a minute or three of going home, a few minutes of start-up), and the twin renders
colour frames. It is for the GPU-free hours (the night rule: none from 21:45 to 07:00). One run at a time.

    PYTHONPATH=<robo-control>/build/gen/py:<robo-control> ROVERD_BIN=build/roverd/roverd ROVERSLAM_BIN=build/roverslam/roverslam \
        <python with mujoco, zenoh, PIL> sim/home_runs.py build/home-runs --seeds 1,2,3,4 --explore-min 5

--return-home: the exploring run itself goes home when it ends on its time limit (slam_explore_return_home = 1) instead of a separate GO_HOME command: the
table then measures a run's own drift as the real rover will report it.
Writes OUTDIR/table.txt and OUTDIR/table.json, and prints the table.
"""
import argparse
import json
import math
import os
import pathlib
import re
import sys
import time

HERE = pathlib.Path(__file__).resolve().parent
REPO = HERE.parent
sys.path.insert(0, str(HERE))

import console_run  # noqa: E402
import slam_drive  # noqa: E402
import explore_run  # noqa: E402


# where the rover starts, on the triangle's centroid, heading along its point (the world's own twin_start for the first)
WORLD_STARTS = {"lab_2026_12_07_home": (-2.2, 0.0, 0.0), "lab_2026_12_07_home_mid": (-1.1, 0.0, 0.0),
                "lab_2026_12_07_home_wall": (-2.7, 0.0, 0.0)}


def one_seed(seed, out, args):
    """One seed: returns a dict of the table's columns."""
    import robo_v1_pb2 as pb
    start = WORLD_STARTS.get(args.world, explore_run.LAB_START)
    roverd = os.environ.get("ROVERD_BIN", str(REPO / "build/roverd/roverd"))
    roverslam = os.environ.get("ROVERSLAM_BIN", str(REPO / "build/roverslam/roverslam"))
    lib = os.environ.get("ROVER_CORE_LIB", str(REPO / "build/librover_core.so"))
    conf = dict(console_run.HOME_TWIN_CONF, slam_explore_return_home="1" if args.return_home else "0")
    twin_extra = ["--seed", str(seed)]
    if args.camera == "real":  # the real rover's mount: --mount new (the pan head: 0.114 m up, level) or old (0.165 m up, 4.7 degrees up): slam_drive.mount_profile
        mount_twin, mount_slam = slam_drive.mount_profile(args.mount)
        twin_extra += list(mount_twin)
        conf.update(mount_slam)
    if args.sonar:  # as sim/tests/test_go_home_twin.py runs it (the real rover has none)
        conf["slam_range_sensor"] = "sonar"
    if args.floor_preset:
        twin_extra += ["--floor-preset", args.floor_preset]
    if args.camera == "real":  # the floor look and its scale together per mount (slam_drive.mount_floor)
        twin_tuple, conf = slam_drive.mount_floor(args.mount, twin_extra, conf)
        twin_extra = list(twin_tuple)
    if args.twin_floor_scale:
        conf["slam_twin_floor_scale_permille"] = str(args.twin_floor_scale)
    if args.stage_mm:
        conf["slam_home_stage_mm"] = str(args.stage_mm)
    for kv in args.conf:  # slam conf overrides: KEY=VALUE (slam_home_retrace=0, slam_twin_nofloor_beyond_mm=1500)
        k, _, v = kv.partition("=")
        conf[k] = v
    rec = pathlib.Path(out).parent / ("rec-seed%d" % seed)
    if args.record:
        rec.mkdir(parents=True, exist_ok=True)
    slam_extra = ("--explore-first-leg", args.first_leg) if args.first_leg else ()
    ch = console_run.Chain(out, world=args.world, start=start, roverd=roverd, roverslam=roverslam, lib=lib, jpeg=(80, False),
                           slam_extra=slam_extra, conf_extra=conf, twin_extra=tuple(twin_extra), record_dir=rec if args.record else None)
    row = dict(seed=seed, ok=False)
    try:
        c = ch.client
        ch.wait(lambda: c.control.present() and c.holder() is not None and c.last_pose() is not None and ch.sim_t() > 0.5, 180, "the mapper's status and a pose")
        if args.explore_min > 0:
            lim = console_run.limits_for(pb, start, time_limit_s=args.explore_min * 60.0, speed_cap=args.speed)
            cmd = c.control.explore(lim)
            ch.wait(lambda: c.reply(cmd) is not None, 30, "the answer to the start")
            ch.wait(lambda: c.status.explore_state == pb.EXPLORE_EXPLORING, 60, "exploring")
            ch.wait(lambda: c.status.explore_state == pb.EXPLORE_ENDED, args.explore_min * 60.0 * 6 + 600, "the exploring run's end")
            row["explore_end"] = pb.ExploreEnd.Name(c.status.end_reason)
        else:  # no exploring: GO_HOME at once, from the marker itself
            row["explore_end"] = "none"
        if not args.return_home:
            ch.wait(lambda: c.holder() is not None and not c.holder()[1], 30, "control released")
            p0 = explore_run.read_pose(ch.pose_file)  # where exploring left it, by the twin's truth
            row["start_dist_m"] = round(math.hypot(p0["x"] - start[0], p0["y"] - start[1]), 2)
            t0 = ch.sim_t()
            gh = c.control.go_home(pb.ExploreLimits(time_limit_s=args.time_limit, speed_cap_mps=args.speed))
            ch.wait(lambda: c.reply(gh) is not None, 30, "the answer to GO_HOME")
            ch.wait(lambda: c.status.explore_state == pb.EXPLORE_EXPLORING, 60, "going home")
            ch.wait(lambda: c.status.explore_state == pb.EXPLORE_ENDED, args.time_limit * 6 + 300, "the end of going home")
            row["home_s"] = round(ch.sim_t() - t0, 1)
        else:
            row["home_s"] = None
        ch.wait(lambda: c.holder() is not None and not c.holder()[1], 30, "control released")
        st = c.status
        pose = explore_run.read_pose(ch.pose_file)
        sx, sy, sh = start
        row.update(ok=True, end=pb.ExploreEnd.Name(st.end_reason), text=st.end_text, phase=st.home_phase, seen=bool(st.home_seen),
                   reported_err_m=round(st.home_park_error_m, 3),
                   true_err_m=round(math.hypot(pose["x"] - sx, pose["y"] - sy), 3),
                   true_heading_err_deg=round(abs((pose["yaw_deg"] - sh + 180.0) % 360.0 - 180.0), 1))
    except BaseException as e:  # a failed seed is a row, not the end of the batch
        row["error"] = str(e)[:300]
    finally:
        ch.close()
    # which staging bearings the run used (degrees round the marker, from the side opposite its point), in the order they were chosen
    try:
        text = (pathlib.Path(out) / "roverslam.log").read_text(errors="replace")
        row["stage_bearings"] = [int(float(m)) for m in re.findall(r"staging pose chosen: bearing (-?\d+) deg", text)]
        # the retrace (docs/2026-12-12-go-home-retrace.md): where the staging pose came from, how many legs followed the driven path, the stops by no-floor frames,
        # and whether the planner took over
        row["stage_on_path"] = "staging pose on the driven path" in text
        row["retrace_legs"] = len(re.findall(r"explore: home: retrace leg ", text))
        row["nofloor_stops"] = len(re.findall(r"camera stop: no floor in the picture", text))
        row["fell_back"] = "the planner over the map takes over" in text
    except OSError:
        row["stage_bearings"] = []
    return row


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("outdir")
    ap.add_argument("--seeds", default="1,2,3")
    ap.add_argument("--record", action="store_true", help="record each run (OUTDIR/rec-seedN: slam-replay, slam-home-marker and tools/run_report.py read it)")
    ap.add_argument("--world", default="lab_2026_12_07_home", help="the twin's world (lab_2026_12_07: the same lab without the triangle)")
    ap.add_argument("--explore-min", type=float, default=4.0, help="minutes of exploring (the twin's seconds) before going home")
    ap.add_argument("--camera", choices=("real", "model"), default="real",
                    help="the twin's camera: the real rover's mount (see --mount) or the model's own (0.267 m, level)")
    ap.add_argument("--mount", choices=("new", "old", "old-plain"), default="new",
                    help="the real rover's mount for --camera real: new (the pan head, rover-bot#226: 0.114 m up, level) or old (the mast to 2026-12-12: 0.165 m up, 4.7 degrees up)")
    ap.add_argument("--floor-preset", default="", help="rover_twin.py --floor-preset (plain-carpet-2026-12-07: a floor the camera can track, about as badly as the lab's)")
    ap.add_argument("--twin-floor-scale", type=int, default=0, help="slam_twin_floor_scale_permille (the twin's floor fit factor; 0: the default, 1000)")
    ap.add_argument("--stage-mm", type=int, default=0, help="slam_home_stage_mm (0: the shipped default)")
    ap.add_argument("--first-leg", default="", metavar="DEG,M",
                    help="roverslam --explore-first-leg (twin tests): the exploring run's first leg is M metres at DEG degrees in the map's frame, so that the rover has driven "
                         "away from the marker before it goes home (the twin's own exploring stays within a metre of the marker)")
    ap.add_argument("--conf", action="append", default=[], metavar="KEY=VALUE",
                    help="a slam conf setting for the run, repeatable: slam_home_retrace=0 (main's Go home), slam_twin_nofloor_beyond_mm=1500 (the twin's stand-in for a floor "
                         "the model cannot describe: in a go-home run frames farther than that from the origin are answered as the model's rejection)")
    ap.add_argument("--time-limit", type=float, default=300.0, help="GO_HOME's time limit, s")
    ap.add_argument("--speed", type=float, default=0.2, help="speed cap, m/s")
    ap.add_argument("--sonar", action="store_true", help="the twin's simulated sonar on (slam_range_sensor = sonar: sim/tests/test_go_home_twin.py's setting; the real rover has none)")
    ap.add_argument("--return-home", action="store_true", help="the exploring run goes home itself (slam_explore_return_home = 1)")
    args = ap.parse_args()
    out = pathlib.Path(args.outdir)
    out.mkdir(parents=True, exist_ok=True)
    rows = []
    for s in [int(x) for x in args.seeds.split(",") if x]:
        t0 = time.monotonic()
        row = one_seed(s, out / ("seed%d" % s), args)
        row["wall_s"] = round(time.monotonic() - t0)
        rows.append(row)
        print(json.dumps(row), flush=True)
    lines = ["seed  true_err_m  heading_err_deg  marker_seen  reported_err_m  home_s  end  staging_bearings_deg  start_dist_m  stage  retrace_legs  nofloor_stops  fell_back"]
    for r in rows:
        if r.get("ok"):
            lines.append("%4d  %10.3f  %15.1f  %11s  %14.3f  %6s  %s  %s  %s  %s  %s  %s  %s" % (
                r["seed"], r["true_err_m"], r["true_heading_err_deg"], "yes" if r["seen"] else "no", r["reported_err_m"],
                "" if r["home_s"] is None else r["home_s"], r["end"], ",".join(str(b) for b in r.get("stage_bearings", [])),
                r.get("start_dist_m", ""), "path" if r.get("stage_on_path") else "ring", r.get("retrace_legs", 0), r.get("nofloor_stops", 0),
                "yes" if r.get("fell_back") else "no"))
        else:
            lines.append("%4d  FAILED: %s" % (r["seed"], r.get("error", "")))
    table = "\n".join(lines) + "\n"
    (out / "table.txt").write_text(table)
    (out / "table.json").write_text(json.dumps(rows, indent=1))
    print(table)
    return 0 if all(r.get("ok") for r in rows) else 1


if __name__ == "__main__":
    sys.exit(main())
