#!/usr/bin/env python3
"""Why a STUCK that the camera raised stays set while the rover truly moves (rover-bot#226, docs/2026-12-14-new-head-benchmarks.md, 2026-12-15 false pin).

    stuck_latch_trace.py FRAMES_CSV ODOM_CSV [MODE] [N]

FRAMES_CSV is `slam-replay --csv`, ODOM_CSV `slam-replay --odom` of the same recording. MODE:
  latch   (default) the longest run of frames with STUCK set while the floor fit or the wheel model reads over 0.1 m/s: N frames of it, per frame
  back    the first N frames with the wheel model reversing at over 0.15 m/s (the stretch to compare with in a run that has no latch)
  stats   residual percentiles of the valid floor fits that read over 0.1 m/s, and how many were over the "head moving" residual (0.35 px)
Per frame: time, STUCK, stuck_s, the fit's validity, inliers, quality, residual (px), the "head moving" judgment as odometry.hpp makes it (the head's turn
over 0.005 rad, or a fit with a residual over stuck_rms_unsure_px when the front end did not say nothing moved), the fit's speed, the wheel model's speed,
the filter's v, the gyro's turn. Read-only.
"""
import csv
import statistics
import sys

RMS_UNSURE = 0.35
PAN_STILL_DEG = 0.005 * 57.29578


def load(frames, odom):
    f = list(csv.DictReader(open(frames)))
    o = list(csv.DictReader(open(odom)))
    n = min(len(f), len(o))
    rows = []
    t0 = float(o[0]["t_ns"])
    for i in range(n):
        a, b = f[i], o[i]
        dt = float(b["dt_ms"]) * 1e-3
        valid = int(a["floor_valid"])
        rms = float(a["floor_rms_px"])
        nomo = int(a["no_motion"])
        pan = abs(float(a["pan_change_deg"])) if int(a["pan_valid"]) else 0.0
        head = pan >= PAN_STILL_DEG or (valid and rms > RMS_UNSURE and not nomo)
        fit_v = float(a["floor_fwd_mm"]) * 1e-3 / dt if dt > 0 and valid else 0.0
        rows.append(dict(t=(float(b["t_ns"]) - t0) * 1e-9, stuck=int(b["flags"]) & 1, stuck_s=float(b["stuck_s"]), valid=valid,
                         inl=int(a["floor_inliers"]), q=float(a["floor_quality"]), rms=rms, head=int(head), pan=pan, fit_v=fit_v,
                         model_v=float(b["model_v_mps"]), v=float(b["v_mps"]), gyro=float(a["gyro_turn_deg"]), driven=int(b["driven"]), nomo=nomo))
    return rows


def show(rows):
    print("   t_s  STK stuck_s valid inl   q    rms  head pan_deg fit_v  model_v   v    gyro_deg drv nomo")
    for r in rows:
        print("%7.2f  %d  %6.2f   %d   %3d %.2f %5.2f   %d   %.3f  %6.3f %6.3f %6.3f  %6.3f   %d   %d" % (
            r["t"], r["stuck"], r["stuck_s"], r["valid"], r["inl"], r["q"], r["rms"], r["head"], r["pan"], r["fit_v"], r["model_v"], r["v"], r["gyro"], r["driven"], r["nomo"]))


def main():
    if len(sys.argv) < 3:
        print(__doc__)
        return 2
    rows = load(sys.argv[1], sys.argv[2])
    mode = sys.argv[3] if len(sys.argv) > 3 else "latch"
    n = int(sys.argv[4]) if len(sys.argv) > 4 else 30
    if mode == "stats":
        mv = [r for r in rows if r["valid"] and abs(r["fit_v"]) > 0.1]
        rm = sorted(r["rms"] for r in mv)
        if not rm:
            print("no fits over 0.1 m/s")
            return 0
        over = sum(1 for r in mv if r["rms"] > RMS_UNSURE)
        print("fits over 0.1 m/s: %d; residual median %.2f p90 %.2f max %.2f; over %.2f px: %d (%.0f %%); inliers median %d; quality median %.2f" % (
            len(mv), statistics.median(rm), rm[int(0.9 * (len(rm) - 1))], rm[-1], RMS_UNSURE, over, 100.0 * over / len(mv),
            statistics.median(r["inl"] for r in mv), statistics.median(r["q"] for r in mv)))
        for lo, hi in ((0.1, 0.2), (0.2, 0.3), (0.3, 9.0)):  # by the fit's speed: the picture's motion per frame grows with it
            b = [r for r in mv if lo <= abs(r["fit_v"]) < hi]
            if b:
                print("  |fit| %.1f-%.1f m/s: %4d fits, residual median %.2f, over %.2f px %3.0f %%, inliers median %d" % (
                    lo, hi, len(b), statistics.median(r["rms"] for r in b), RMS_UNSURE, 100.0 * sum(1 for r in b if r["rms"] > RMS_UNSURE) / len(b),
                    statistics.median(r["inl"] for r in b)))
        return 0
    if mode == "episodes":  # every STUCK episode: how long, what the wheel model and the fit read, and (with a truth.csv as the 5th argument) the true travel
        truth = None
        if len(sys.argv) > 5:
            truth = [(float(r[0]) * 1e-9, float(r[2]), float(r[3])) for r in list(csv.reader(open(sys.argv[5])))[1:]]
            o0 = float(list(csv.DictReader(open(sys.argv[2])))[0]["t_ns"]) * 1e-9
        i = 0
        while i < len(rows):
            if not rows[i]["stuck"]:
                i += 1
                continue
            j = i
            while j < len(rows) and rows[j]["stuck"]:
                j += 1
            seg = rows[i:j]
            tr = ""
            if truth:
                pts = [(x, y) for (t, x, y) in truth if seg[0]["t"] <= t - o0 <= seg[-1]["t"]]
                path = sum(((pts[k + 1][0] - pts[k][0]) ** 2 + (pts[k + 1][1] - pts[k][1]) ** 2) ** 0.5 for k in range(len(pts) - 1)) if len(pts) > 1 else 0.0
                tr = " true path %.2f m" % path
            ok = sum(1 for r in seg if r["valid"] and not r["head"])
            print("t %7.2f s: %3d frames (%.2f s), |model_v| mean %.2f, |fit_v| mean %.2f, fits clean (valid, head quiet) %d of %d%s" % (
                seg[0]["t"], len(seg), seg[-1]["t"] - seg[0]["t"], statistics.mean(abs(r["model_v"]) for r in seg), statistics.mean(abs(r["fit_v"]) for r in seg), ok, len(seg), tr))
            i = j
        return 0
    if mode == "at":  # N frames from the time given as the 5th argument (seconds into the recording)
        t0 = float(sys.argv[5])
        i = next((k for k, r in enumerate(rows) if r["t"] >= t0), 0)
        show(rows[i:i + n])
        return 0
    if mode == "back":
        idx = next((i for i, r in enumerate(rows) if r["model_v"] < -0.15), None)
        if idx is None:
            print("no reversing stretch")
            return 0
        show(rows[idx:idx + n])
        return 0
    best, cur = (0, 0), None
    for i, r in enumerate(rows):
        hit = r["stuck"] and (abs(r["fit_v"]) > 0.1 or abs(r["model_v"]) > 0.1)
        if hit and cur is None:
            cur = i
        if (not hit or i == len(rows) - 1) and cur is not None:
            if i - cur > best[1] - best[0]:
                best = (cur, i)
            cur = None
    first, last = best
    if last <= first:
        print("no latch with motion")
        return 0
    seg = rows[first:last]
    print("latch frames %d..%d (%.2f..%.2f s): %d frames" % (first, last, rows[first]["t"], rows[last - 1]["t"], len(seg)))
    print("  of them: fit valid %d, residual over %.2f px %d, head judged moving %d, inliers>=25 %d, quality>=0.7 %d" % (
        sum(r["valid"] for r in seg), RMS_UNSURE, sum(1 for r in seg if r["valid"] and r["rms"] > RMS_UNSURE), sum(r["head"] for r in seg),
        sum(1 for r in seg if r["inl"] >= 25), sum(1 for r in seg if r["q"] >= 0.7)))
    show(seg[:n])
    return 0


if __name__ == "__main__":
    sys.exit(main())
