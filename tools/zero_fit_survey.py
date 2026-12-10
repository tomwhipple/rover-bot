#!/usr/bin/env python3
"""How often the floor fit reads about zero while the body is moving (rover-bot#42, docs/2026-12-09-false-stuck.md), and the replay table.

  zero_fit_survey.py DIR NAME [NAME ...]        DIR holds NAME.fe.csv (slam-replay --csv) and NAME.odom.csv (slam-replay --odom)

For each run:
  * the table row: frames, seconds, STUCK events and frames, path length (sum of the pose's steps), end pose;
  * the stretches. A stretch is a run of at least 0.4 s of frames in which the wheels were driven (and had been for 1.5 s: the start's
    jolt is not motion), the body was not turning (|w| under 30 deg/s: the rover arcs at 15 on a straight leg), the floor fit's mean forward speed over the run was under
    0.04 m/s, and an INDEPENDENT sign said the body moved: the gyro's 1.5 to 6 Hz band (imu_rms, over 0.016 rad/s on at least 70 % of
    the run's frames: docs/2026-12-07-imu-motion-witness.md reads 0 at rest, 0.002 stalled with the motors on, over 0.008 on every
    moving window held out), or the picture (the front end's median shift over 0.3 px with the head still).
    Per stretch: when, how long, the fit's mean speed, the band, the picture's shift, the estimate's speed, the distance the wheel
    model (pred_v) expected and the distance the estimate moved, STUCK frames inside.
"""
import csv
import math
import os
import sys

MIN_S = 0.4
DRIVE_S = 1.5
FIT_MAX = 0.04  # m/s: the filter's own "slower than this is not moving" (stuck_floor_speed)
BAND_MIN = 0.016
SHIFT_MIN = 0.3
SHIFT_MAX = 4.0
EXPECT_MIN = 0.02


def load(d, name):
    fe = {int(r["t_ns"]): r for r in csv.DictReader(open(os.path.join(d, name + ".fe.csv")))}
    od = list(csv.DictReader(open(os.path.join(d, name + ".odom.csv"))))
    return fe, od


def table_row(name, od):
    stuck_frames = sum(1 for r in od if int(r["flags"]) & 1)
    events = sum(1 for r in od if int(r["events"]) & 1)
    path = 0.0
    px, py = 0.0, 0.0
    for r in od:
        x, y = float(r["x_mm"]), float(r["y_mm"])
        path += math.hypot(x - px, y - py)
        px, py = x, y
    secs = (int(od[-1]["t_ns"]) - int(od[0]["t_ns"])) / 1e9
    last = od[-1]
    return "%-16s %5d %6.1f %3d %5d %8.0f   (%7.0f, %7.0f) mm  %7.1f deg" % (
        name, len(od), secs, events, stuck_frames, path, float(last["x_mm"]), float(last["y_mm"]), float(last["heading_deg"]))


def stretches(fe, od):
    out = []
    n = len(od)
    drive_s = 0.0
    ok = []  # per frame: candidate (driven long enough, not turning)
    for r in od:
        dt = float(r["dt_ms"]) / 1000.0
        drive_s = drive_s + dt if r["driven"] == "1" else 0.0
        ok.append(drive_s >= DRIVE_S and abs(float(r["w_dps"])) < 30.0)
    i = 0
    while i < n:
        if not ok[i]:
            i += 1
            continue
        # grow a run while the trailing fit stays about zero: take the maximal run of candidate frames, then trim it to the sub-runs
        # whose fit mean is under FIT_MAX (a frame is "zero" when its fit, or the mean of the four around it, reads under 2 x FIT_MAX).
        j = i
        while j < n and ok[j]:
            j += 1
        k = i
        while k < j:
            def speed(m):
                f = fe[int(od[m]["t_ns"])]
                return float(f["floor_fwd_mm"]) / max(1e-3, float(od[m]["dt_ms"])) if f["floor_valid"] == "1" else None
            def zeroish(m):
                vals = [speed(q) for q in range(max(i, m - 2), min(j, m + 3))]
                vals = [v for v in vals if v is not None]
                return bool(vals) and abs(sum(vals) / len(vals)) < 2 * FIT_MAX
            if not zeroish(k):
                k += 1
                continue
            e = k
            while e < j and zeroish(e):
                e += 1
            seg = range(k, e)
            secs = sum(float(od[m]["dt_ms"]) for m in seg) / 1000.0
            if secs >= MIN_S:
                valid = [speed(m) for m in seg if speed(m) is not None]
                fitmean = sum(valid) / len(valid) if valid else 0.0
                bands = [float(od[m]["imu_rms"]) for m in seg]
                loud = sum(1 for b in bands if b >= BAND_MIN) / len(bands)
                shifts = [float(fe[int(od[m]["t_ns"])]["median_shift_px"]) for m in seg]
                shiftmean = sum(shifts) / len(shifts)
                est_d = sum(float(od[m]["v_mps"]) * float(od[m]["dt_ms"]) / 1000.0 for m in seg)
                exp_d = sum(float(od[m]["pred_v_mps"]) * float(od[m]["dt_ms"]) / 1000.0 for m in seg)
                # the head quiet (a sweep's shift is 8 px and more and its servo is loud in the band), the wheel model expecting at least
                # 2 cm/s (at the deadband it expects nothing and a still fit is right)
                moving = (abs(fitmean) < FIT_MAX and shiftmean <= SHIFT_MAX and abs(exp_d) / secs >= EXPECT_MIN and
                          (loud >= 0.7 or shiftmean >= SHIFT_MIN))
                if moving:
                    stuck = sum(1 for m in seg if int(od[m]["flags"]) & 1)
                    out.append((int(od[k]["t_ns"]) / 1e9, secs, fitmean, sum(bands) / len(bands), loud, shiftmean,
                                sum(float(od[m]["v_mps"]) for m in seg) / len(seg), exp_d, est_d, stuck))
            k = e
        i = j
    return out


def stuck_events(fe, od):
    """Each STUCK event: when, how long, how long the wheels had been driven when it rose, the gyro band over its first 0.5 s (the share of
    frames at or over BAND_MIN; frames whose window is not whole read 0 and are left out), the wheel model's mean speed and the estimate's."""
    out = []
    n = len(od)
    drive_s = 0.0
    drive_at = []
    for r in od:
        drive_s = drive_s + float(r["dt_ms"]) / 1000.0 if r["driven"] == "1" else 0.0
        drive_at.append(drive_s)
    i = 0
    while i < n:
        if int(od[i]["flags"]) & 1 and (i == 0 or not int(od[i - 1]["flags"]) & 1):
            j = i
            while j < n and int(od[j]["flags"]) & 1:
                j += 1
            first = [m for m in range(i, min(j, i + 8))]
            bands = [float(od[m]["imu_rms"]) for m in first if float(od[m]["imu_rms"]) > 0]
            loud = sum(1 for b in bands if b >= BAND_MIN) / len(bands) if bands else -1.0
            secs = (int(od[j - 1]["t_ns"]) - int(od[i]["t_ns"])) / 1e9
            est = sum(float(od[m]["v_mps"]) for m in range(i, j)) / (j - i)
            exp = sum(float(od[m]["pred_v_mps"]) for m in range(i, j)) / (j - i)
            dx = float(od[j - 1]["x_mm"]) - float(od[i]["x_mm"])
            dy = float(od[j - 1]["y_mm"]) - float(od[i]["y_mm"])
            # the picture's own shift (median over the tracked points, px) over the 8 frames to the rise whose head was still: its median
            quiet = sorted(float(fe[int(od[m]["t_ns"])]["median_shift_px"]) for m in range(max(0, i - 7), i + 1)
                           if abs(float(fe[int(od[m]["t_ns"])]["pan_change_deg"])) < 0.3)
            shift = quiet[len(quiet) // 2] if quiet else -1.0
            out.append((int(od[i]["t_ns"]) / 1e9, secs + 0.067, drive_at[i], sum(bands) / len(bands) if bands else 0.0, loud, shift, exp, est,
                        math.hypot(dx, dy), "imu" if int(od[i]["imu_stuck"]) else "camera"))
            i = j
        else:
            i += 1
    return out


def main():
    d = sys.argv[1]
    names = sys.argv[2:]
    print("%-16s %5s %6s %3s %5s %8s   %s" % ("run", "frames", "s", "STK", "STKfr", "path mm", "end pose"))
    loaded = {}
    for name in names:
        loaded[name] = load(d, name)
        print(table_row(name, loaded[name][1]))
    print()
    print("stretches (fit about zero >= %.1f s, wheels driven, not turning, independent sign of motion):" % MIN_S)
    print("%-16s %9s %5s %7s %7s %5s %6s %7s %8s %8s %4s" % ("run", "t_s", "len", "fit m/s", "band", "loud", "shift", "v_est", "model mm", "est mm", "STK"))
    for name in names:
        fe, od = loaded[name]
        st = stretches(fe, od)
        lost = 0.0
        for s in st:
            print("%-16s %9.3f %5.2f %7.3f %7.3f %5.2f %6.2f %7.3f %8.0f %8.0f %4d" % (name, s[0], s[1], s[2], s[3], s[4], s[5], s[6], s[7] * 1000, s[8] * 1000, s[9]))
            lost += max(0.0, s[7] - s[8]) * 1000
        print("%-16s %d stretches, %.0f s, wheel model minus estimate over them %.0f mm" % (name, len(st), sum(s[1] for s in st), lost))
    print()
    print("STUCK events (loud = share of the first 0.5 s whose gyro band is at or over %.3f rad/s; -1 = no whole window):" % BAND_MIN)
    print("%-16s %9s %5s %7s %6s %5s %6s %7s %7s %7s %s" % ("run", "t_s", "len", "driven", "band", "loud", "shift", "model", "v_est", "moved", "raised by"))
    for name in names:
        for e in stuck_events(loaded[name][0], loaded[name][1]):
            print("%-16s %9.3f %5.2f %7.2f %6.3f %5.2f %6.2f %7.3f %7.3f %6.0fmm %s" % ((name,) + e))


main()
