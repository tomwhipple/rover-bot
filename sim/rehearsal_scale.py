#!/usr/bin/env python3
"""The rehearsal's floor scale for a mount, fitted and confirmed on shaken rehearsals (rover-bot#226, docs/2027-01-02-rehearsal-camera-shake.md).

    rehearsal_scale.py fit DIR       DIR/MOUNT-sSEED/lab_norange: explore_run.py's runs, each with fe.csv (slam-replay at floor scale 1000)
    rehearsal_scale.py check DIR NEW OLD     the same layout, fresh seeds, each mount's scale under test live; no fe.csv

tools/rehearsal_scales.sh makes both (make rehearsal-scales). Read-only; runs no simulator.

fit    a run's reading is the floor fit's sum over the truth's sum on the driven-straight frames that pass the gate (floor_truth.py "usable"). A mount's
       scale is 1000 / the same over all its runs' frames together, to the nearest 10.
check  a run's reading is the live pose's travel over the truth's: the steps along the body, while both wheels drive the same way and the body moves.

The rules (the constants below) were stated before any run. A run counts only if its result.json says the camera shook and the run came to its own end, and
it drove MIN_PATH_M. Of the runs that count, the lowest seeds are judged, as many as the stage asks for: a spare seed stands in for a run that does not count
and never joins a full set. The exit status is 0 only when every mount passes.
"""
import csv
import json
import pathlib
import statistics
import sys

import numpy as np

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import floor_truth  # noqa: E402
import pose_error_split  # noqa: E402

MOUNTS = ("new", "old-plain")
MIN_PATH_M = 1.5           # the true straight travel a run needs to count
FIT_RUNS = 5
FIT_MIN_RUNS = 4           # of FIT_RUNS
FIT_MAX_SD = 0.05          # the spread of the runs' readings: 5 runs then give the mean to about 2 %
CHECK_RUNS = 4             # all of them
CHECK_MEAN = (0.95, 1.05)  # the mean live reading
CHECK_RUN = (0.88, 1.12)   # every run's
GOOD_ENDS = ("sim limit", "roverslam exited (0)")   # explore_run's "ended"; the others are a crash, or a simulator that stood still
HELD_SPEED = 0.02          # m/s, as explore_run.HELD_SPEED: wheels driven and slower than this is held, and the pose runs on by itself (rover-bot#324)


def read_fit(run):
    """(reading, true m, sums) of a run's replay at scale 1000."""
    with open(run / "fe.csv") as fe, open(run / "truth.csv") as tr:
        rows = floor_truth.straight_frames(list(csv.DictReader(fe)), list(csv.DictReader(tr)))
    used = floor_truth.usable(rows)
    return floor_truth.ratio(used), sum(r["d"] for r in used) / 1000.0, used


def live_reading(tr, od):
    """(reading, true m) from a truth (pose_error_split.load_truth's dict) and the live poses (load_odom's)."""
    tf = (tr["t"] - tr["t"][0]) / 1e9
    q = (od["t"] - tr["t"][0]) / 1e9
    x, y, h = (np.interp(q, tf, tr[k]) for k in ("x", "y", "h"))
    path = np.concatenate([[0.0], np.cumsum(np.hypot(np.diff(tr["x"]), np.diff(tr["y"])))])
    speed = np.interp(q + 0.5, tf, path) - np.interp(q - 0.5, tf, path)
    i = np.clip(np.searchsorted(tf, q), 0, len(tf) - 1)
    use = ((tr["lp"][i] * tr["rp"][i] > 0) & (speed >= HELD_SPEED))[1:]
    along_true, _ = pose_error_split.rot(-0.5 * (h[1:] + h[:-1]), np.diff(x), np.diff(y))
    along_pose, _ = pose_error_split.rot(-0.5 * (od["h"][1:] + od["h"][:-1]), np.diff(od["x"]), np.diff(od["y"]))
    travel = float(np.abs(along_true[use]).sum())
    # a back-off's steps count with their sign turned, so that it adds to the travel like a drive
    sign = np.sign(tr["lp"][i])[1:][use]
    return (float((along_pose[use] * sign).sum() / (along_true[use] * sign).sum()) if travel > 0 else float("nan")), travel


def read_live(run):
    reading, true_m = live_reading(pose_error_split.load_truth(run / "truth.csv", pose_error_split.LAB_START), pose_error_split.load_odom(run / "rec" / "odom.csv"))
    return reading, true_m, []


def refusal(result, true_m):
    """Why a run does not count, or None."""
    if not result.get("camera_shake"):
        return "the camera did not shake"
    if result.get("ended") not in GOOD_ENDS:
        return "it did not come to its own end"
    if true_m < MIN_PATH_M:
        return "drove %.1f m, under %.1f" % (true_m, MIN_PATH_M)
    return None


def fit_verdict(readings, pooled):
    """(passed, text) of one mount's fit."""
    if len(readings) < FIT_MIN_RUNS:
        return False, "%d runs count, %d needed: run the spare seeds" % (len(readings), FIT_MIN_RUNS)
    sd = statistics.stdev(readings)
    text = "reads %.3f (run sd %.3f): scale %d" % (pooled, sd, round(100.0 / pooled) * 10)
    return sd <= FIT_MAX_SD, text + ("" if sd <= FIT_MAX_SD else ", NOT settled: the spread is over %.2f" % FIT_MAX_SD)


def check_verdict(readings, scales, asked):
    """(passed, text) of one mount's confirming runs. asked: the scale they are to confirm."""
    if scales - {asked}:
        return False, "asked about %s, but the runs were made at %s: use a new OUT" % (asked, sorted(scales, key=str))
    if len(readings) < CHECK_RUNS:
        return False, "%d runs count, %d needed: run the spare seeds" % (len(readings), CHECK_RUNS)
    mean = statistics.fmean(readings)
    ok = CHECK_MEAN[0] <= mean <= CHECK_MEAN[1] and all(CHECK_RUN[0] <= r <= CHECK_RUN[1] for r in readings)
    return ok, "at %s the pose reads %.3f (%.2f to %.2f): %s" % (asked, mean, min(readings), max(readings), "CONFIRMED" if ok else "NOT confirmed")


def seed_of(run):
    return int(run.parent.name.rsplit("-s", 1)[1])


def main():
    if len(sys.argv) != {"fit": 3, "check": 5}.get(sys.argv[1] if len(sys.argv) > 1 else ""):
        print(__doc__)
        return 2
    stage, root = sys.argv[1], pathlib.Path(sys.argv[2])
    asked = dict(zip(MOUNTS, map(int, sys.argv[3:]))) if stage == "check" else {}
    needs = ("result.json", "fe.csv") if stage == "fit" else ("result.json",)
    most = FIT_RUNS if stage == "fit" else CHECK_RUNS
    good = True
    for mount in MOUNTS:
        readings: list[float] = []
        frames: list[dict] = []
        scales = set()
        for run in sorted(root.glob("%s-s*/lab_norange" % mount), key=seed_of):
            missing = [n for n in needs if not (run / n).exists()]
            if missing:
                print("%s: LEFT OUT, no %s" % (run.parent.name, missing[0]))
                continue
            result = json.loads((run / "result.json").read_text())
            reading, true_m, used = read_fit(run) if stage == "fit" else read_live(run)
            why = refusal(result, true_m) or ("a spare that is not needed" if len(readings) == most else None)
            print("%s: reads %.3f over %.2f m, live scale %s, %s%s" % (run.parent.name, reading, true_m, result.get("rehearse_floor_scale_permille"),
                                                                     result.get("ended"), ": LEFT OUT, " + why if why else ""))
            if why is None:
                readings.append(reading)
                frames += used
                scales.add(result.get("rehearse_floor_scale_permille"))
        ok, text = fit_verdict(readings, floor_truth.ratio(frames)) if stage == "fit" else check_verdict(readings, scales, asked[mount])
        print("%s: %s" % (mount, text))
        good = good and ok
    print("%s: %s" % (stage, "PASSED on both mounts" if good else "NOT passed: change nothing in the code"))
    return 0 if good else 1


if __name__ == "__main__":
    sys.exit(main())
