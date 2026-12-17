#!/usr/bin/env python3
"""Where a twin run's pose error comes from: heading against distance, and which stage added the heading (rover-bot#226,
docs/2026-12-14-new-head-benchmarks.md "2026-12-17").

    pose_error_split.py RUNDIR [RUNDIR ...] [--start X Y YAW_DEG] [--csv OUT]

RUNDIR is an exploring run's directory (map_accuracy.py's SEED/run, explore_run.py's): truth.csv and rec/odom.csv. The start pose is the
lab world's (-2.2, 0, 0) unless given. Read-only; standard library and numpy.

The estimate's path is rebuilt step by step (one odometry row to the next) in two ways that each keep one error and drop the other:
  heading only   the TRUE step (its length and its direction in the true body frame) laid along the ESTIMATE's heading
  distance only  the ESTIMATE's step (in the estimate's body frame) laid along the TRUE heading
Their end errors add up to the estimate's to first order (the rest is the cross term, reported). The heading error is then split by what
carried the heading on each row (odom.csv: a gyro gap's witness, the far field's turn or the model's turning rate, with the row after the
gap; the body held still; else the gyro) and by what the wheels did (the truth's PWMs: drive, pivot, rest). Each heading share's position
error is the heading-only path with only that share's heading error in it (linear in small angles, so the shares add up).
"""
import argparse
import csv
import math
import pathlib
import sys

import numpy as np

LAB_START = (-2.2, 0.0, 0.0)
USED_STILL = 64


def load_truth(path, start):
    rows = list(csv.DictReader(open(path)))
    t = np.array([int(r["boot_ns"]) for r in rows], dtype=np.int64)
    x = np.array([float(r["x"]) for r in rows])
    y = np.array([float(r["y"]) for r in rows])
    yaw = np.unwrap(np.array([float(r["yaw"]) for r in rows]))
    sx, sy, syaw = start[0], start[1], math.radians(start[2])
    c, s = math.cos(-syaw), math.sin(-syaw)
    dx, dy = x - sx, y - sy
    return dict(t=t, x=c * dx - s * dy, y=s * dx + c * dy, h=yaw - syaw, lp=np.array([int(r["left_pwm"]) for r in rows]),
                rp=np.array([int(r["right_pwm"]) for r in rows]), pan=np.radians(np.array([float(r["pan_deg"]) for r in rows])))


def load_odom(path):
    rows = list(csv.DictReader(open(path)))
    f = lambda k: np.array([float(r[k]) for r in rows])  # noqa: E731
    return dict(t=np.array([int(r["t_ns"]) for r in rows], dtype=np.int64), x=f("x_mm") / 1000, y=f("y_mm") / 1000,
                h=np.unwrap(np.radians(f("heading_deg"))), used=f("used").astype(int),
                gap=f("gap_src").astype(int), flags=f("flags").astype(int), driven=f("driven").astype(int))


def rot(h, fx, fy):
    c, s = np.cos(h), np.sin(h)
    return c * fx - s * fy, s * fx + c * fy


def walk(x0, y0, h, fx, fy):
    """A path from (x0, y0) by body-frame steps (fx, fy) laid along headings h (one a step)."""
    dx, dy = rot(h, fx, fy)
    return x0 + np.concatenate([[0.0], np.cumsum(dx)]), y0 + np.concatenate([[0.0], np.cumsum(dy)])


def split_run(rundir, start=LAB_START):
    rundir = pathlib.Path(rundir)
    tr = load_truth(rundir / "truth.csv", start)
    od = load_odom(rundir / "rec" / "odom.csv")
    t = od["t"]
    tf = tr["t"].astype(np.float64)
    q = t.astype(np.float64)
    tx, ty, th = np.interp(q, tf, tr["x"]), np.interp(q, tf, tr["y"]), np.interp(q, tf, tr["h"])
    pan = np.interp(q, tf, tr["pan"])
    hx, hy, hh = od["x"], od["y"], od["h"]
    # the odometry starts at its own origin; the truth's first row may have moved a millimetre: both start frames are the run's start
    n = len(t)
    # the steps in each one's body frame, at the middle of the step's heading
    hm_e = 0.5 * (hh[1:] + hh[:-1])
    hm_t = 0.5 * (th[1:] + th[:-1])
    fe, le = rot(-hm_e, np.diff(hx), np.diff(hy))
    ft, lt = rot(-hm_t, np.diff(tx), np.diff(ty))
    eh = hh - th  # the heading error at each row (unwrapped both: no wrap needed)
    deh = np.diff(eh)
    # the rebuilt paths
    ax, ay = walk(tx[0], ty[0], hm_t + 0.5 * (eh[1:] + eh[:-1]), ft, lt)    # heading only
    bx, by = walk(tx[0], ty[0], hm_t, fe, le)                               # distance only
    end = np.array([hx[-1] - tx[-1], hy[-1] - ty[-1]])
    end_h = np.array([ax[-1] - tx[-1], ay[-1] - ty[-1]])
    end_d = np.array([bx[-1] - tx[-1], by[-1] - ty[-1]])
    e = np.hypot(hx - tx, hy - ty)
    e_h = np.hypot(ax - tx, ay - ty)
    e_d = np.hypot(bx - tx, by - ty)
    path = float(np.sum(np.hypot(np.diff(tx), np.diff(ty))))
    # the row classes: what carried the heading (odom.csv's used bit 16 and gap_src), and the wheels (the truth's PWMs at the row)
    idx = np.clip(np.searchsorted(tr["t"], t), 0, len(tr["t"]) - 1)
    lp, rp = tr["lp"][idx], tr["rp"][idx]
    phase = np.where(lp * rp < 0, 2, np.where((lp != 0) | (rp != 0), 1, 0))[1:]
    used, gap = od["used"][1:], od["gap"][1:]
    # What carried the heading on each row (OdomFilter::integrate_pose): a gyro gap's witness (gap_src > 0: 1 the far field's turn, 3 the
    # model's turning rate, ...), with the row after the gap (where the gyro's first frame meets the witness's), counted by the gap's
    # witness; the filter holding the body still ("no motion" used, 64: the heading does not move, the gyro's turn is dropped); else the
    # gyro's turn less the filter's bias.
    src = np.where(used & USED_STILL, 5, 0)
    i = 0
    while i < len(gap):
        if gap[i] > 0:
            j = i
            while j < len(gap) and gap[j] > 0:
                j += 1
            kinds = set(gap[i:j].tolist())
            k = 3 if 3 in kinds else (1 if 1 in kinds else int(max(kinds)))
            src[i:min(j + 1, len(gap))] = k
            i = j + 1
        else:
            i += 1
    src_names = {0: "gyro", 1: "gap: far field", 2: "gap: last rate", 3: "gap: model", 4: "gap: floor turn", 5: "held still (no motion)"}
    gaps = int(np.sum((gap[1:] > 0) & (gap[:-1] == 0)) + (1 if len(gap) and gap[0] > 0 else 0))

    def heading_share(mask_or_values):
        """The end and the largest position error of the heading-only path with only this share of the heading error."""
        d = mask_or_values if mask_or_values.dtype != bool else np.where(mask_or_values, deh, 0.0)
        ehk = np.concatenate([[0.0], np.cumsum(d)])
        cx, cy = walk(tx[0], ty[0], hm_t + 0.5 * (ehk[1:] + ehk[:-1]), ft, lt)
        ee = np.hypot(cx - tx, cy - ty)
        return dict(dh_deg=float(np.degrees(ehk[-1])), abs_deg=float(np.degrees(np.abs(d).sum())), end_mm=float(ee[-1] * 1000),
                    max_mm=float(ee.max() * 1000), rows=int(np.count_nonzero(d)) if mask_or_values.dtype != bool else int(mask_or_values.sum()))

    by_src = {src_names[k]: heading_share(src == k) for k in src_names if np.any(src == k)}
    by_phase = {name: heading_share(phase == k) for k, name in ((1, "drive"), (2, "pivot"), (0, "rest"))}
    combo = {}
    for k in src_names:
        for p, pn in ((1, "drive"), (2, "pivot"), (0, "rest")):
            m = (src == k) & (phase == p)
            if m.any():
                combo["%s / %s" % (src_names[k], pn)] = heading_share(m)
    pan_moving = np.abs(np.diff(pan)) > 0.005
    by_pan = {"head panning": heading_share(pan_moving), "head still": heading_share(~pan_moving)}
    # the distance's own: along-track per metre in drives, the scale of the estimate's steps against the truth's
    drive = phase == 1
    along = float(np.sum(fe[drive]) - np.sum(ft[drive]))
    return dict(run=str(rundir), path_m=path, rows=n, end_mm=float(np.hypot(*end) * 1000), max_mm=float(e.max() * 1000),
                end_deg=float(np.degrees(eh[-1])),
                heading_only=dict(end_mm=float(np.hypot(*end_h) * 1000), max_mm=float(e_h.max() * 1000)),
                distance_only=dict(end_mm=float(np.hypot(*end_d) * 1000), max_mm=float(e_d.max() * 1000)),
                cross_term_mm=float(np.hypot(*(end - end_h - end_d)) * 1000),
                drive_scale=float(np.sum(fe[drive]) / max(np.sum(ft[drive]), 1e-9)), drive_along_mm=along * 1000,
                drive_side_mm=float((np.sum(le[drive]) - np.sum(lt[drive])) * 1000),
                by_source=by_src, by_phase=by_phase, by_source_phase=combo, by_pan=by_pan, gaps=gaps,
                rows_by_source={src_names[k]: int(np.sum(src == k)) for k in src_names})


def report(r):
    L = ["%s: true path %.2f m, end error %.0f mm (%.1f deg heading), max %.0f mm" % (r["run"], r["path_m"], r["end_mm"], r["end_deg"], r["max_mm"]),
         "  heading only: end %.0f mm, max %.0f mm;  distance only: end %.0f mm, max %.0f mm;  cross term %.0f mm" % (
             r["heading_only"]["end_mm"], r["heading_only"]["max_mm"], r["distance_only"]["end_mm"], r["distance_only"]["max_mm"], r["cross_term_mm"]),
         "  drives: the estimate's steps %.3f of the truth's (along %+.0f mm, sideways %+.0f mm); %d gyro gaps" % (
             r["drive_scale"], r["drive_along_mm"], r["drive_side_mm"], r["gaps"])]
    for title, d in (("by source", r["by_source"]), ("by phase", r["by_phase"]), ("by source and phase", r["by_source_phase"]), ("by the head", r["by_pan"])):
        L.append("  heading %s: share: heading added deg (sum of |steps| deg) -> end / max position error mm [rows]" % title)
        for k, v in d.items():
            L.append("    %-40s %+6.2f (%6.1f) -> %5.0f / %5.0f [%d]" % (k, v["dh_deg"], v["abs_deg"], v["end_mm"], v["max_mm"], v["rows"]))
    return "\n".join(L)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("rundirs", nargs="+")
    ap.add_argument("--start", nargs=3, type=float, default=LAB_START, metavar=("X", "Y", "YAW_DEG"))
    ap.add_argument("--csv", help="one row per run and share: run, kind, share, dh_deg, end_mm, max_mm")
    ap.add_argument("--brief", action="store_true", help="one table row a run (and the means), not the whole report")
    a = ap.parse_args()
    rows = []
    brief = []
    for d in a.rundirs:
        r = split_run(d, tuple(a.start))
        if a.brief:
            ph = r["by_phase"]
            brief.append([r["path_m"], r["end_mm"], r["end_deg"], r["heading_only"]["end_mm"], r["distance_only"]["end_mm"], r["drive_scale"],
                          ph["drive"]["dh_deg"], ph["pivot"]["dh_deg"], ph["rest"]["dh_deg"], ph["drive"]["end_mm"], ph["pivot"]["end_mm"], ph["rest"]["end_mm"]])
        else:
            print(report(r))
        for kind in ("by_source", "by_phase", "by_source_phase", "by_pan"):
            for k, v in r[kind].items():
                rows.append([r["run"], kind, k, "%.3f" % v["dh_deg"], "%.1f" % v["end_mm"], "%.1f" % v["max_mm"]])
        rows.append([r["run"], "total", "all", "%.3f" % r["end_deg"], "%.1f" % r["end_mm"], "%.1f" % r["max_mm"]])
        rows.append([r["run"], "split", "heading only", "", "%.1f" % r["heading_only"]["end_mm"], "%.1f" % r["heading_only"]["max_mm"]])
        rows.append([r["run"], "split", "distance only", "", "%.1f" % r["distance_only"]["end_mm"], "%.1f" % r["distance_only"]["max_mm"]])
    if a.brief:
        print("| run | path m | end mm | end deg | heading only mm | distance only mm | drive scale | heading added deg: drives / pivots / rests | "
              "their position error mm: drives / pivots / rests |")
        print("|---|---|---|---|---|---|---|---|---|")
        fmt = "| %s | %.1f | %.0f | %+.1f | %.0f | %.0f | %.3f | %+.1f / %+.1f / %+.1f | %.0f / %.0f / %.0f |"
        for d, b in zip(a.rundirs, brief):
            print(fmt % ((d,) + tuple(b)))
        m = np.mean(np.array(brief), axis=0)
        ab = np.mean(np.abs(np.array(brief)), axis=0)
        print(fmt % (("mean (heading: of the size)",) + tuple(m[:2]) + (ab[2],) + tuple(m[3:6]) + tuple(ab[6:9]) + tuple(m[9:])))
    if a.csv:
        with open(a.csv, "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["run", "kind", "share", "dh_deg", "end_mm", "max_mm"])
            w.writerows(rows)
    return 0


if __name__ == "__main__":
    sys.exit(main())
