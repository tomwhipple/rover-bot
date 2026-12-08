#!/usr/bin/env python3
"""How well the camera's floor fit tracks while the rover drives straight: the statistics that the lab rehearsal's floor is tuned to
(docs/2026-12-07-lab-rehearsal.md). Reads what `slam-replay REC --csv FE.csv` writes (the front end's per-frame numbers), for a real
recording or for a recording of the twin, so that the two are measured by the same code.

    floor_stats.py [--scale=S] [--json] NAME=FE.csv[:TAPE_MM] ...      one row each, and the pooled row

A "moving frame" is a frame with the wheels driven (State's PWM, the command's turn small), from 1.0 s after the drive began (the breakaway's
ramp is not the leg) to its end. Per row:
  n        moving frames          valid   the share of them with a floor fit at all
  inl      median inliers of the valid fits, and the 10th and 90th percentile
  rms, q   median residual (px) and quality of the fits
  usable   the share of moving frames whose fit passes the filter's own rules for a forward measurement (OdomConfig: inliers >= 20,
           quality >= 0.5, residual <= 0.45 px)
  nomo     the share where the front end says "nothing moved" (the wheels driven and the body moving: a miss)
  neg      the share of valid fits that read backwards       fwd   mean and standard deviation of the fits' forward reading, mm a frame
  ratio    with a tape (or true) distance: the sum of the fits' forward readings over the moving frames, per the distance. The readings are
           divided by --scale (the floor scale the replay applied, default 1.35, the real rover's) first, so they are the camera model's own
           metres: the five taped legs read about 0.65 of the tape that way (docs/2026-12-07-tape-drive.md).
"""
import csv
import json
import math
import sys

MIN_INLIERS, MIN_QUALITY, MAX_RMS = 20, 0.5, 0.45


def pct(v, p):
    if not v:
        return float("nan")
    v = sorted(v)
    k = (len(v) - 1) * p / 100.0
    lo, hi = int(math.floor(k)), int(math.ceil(k))
    return v[lo] + (v[hi] - v[lo]) * (k - lo)


def moving_frames(fe_path):
    out, drive_t0 = [], None
    for r in csv.DictReader(open(fe_path)):
        t = int(r["t_ns"]) / 1e9
        pwm = abs(float(r["drive_pwm"])) if r["state_valid"] == "1" else 0.0
        if pwm == 0:
            drive_t0 = None
        elif drive_t0 is None:
            drive_t0 = t
        if pwm > 0 and abs(float(r["cmd_angular"])) < 0.5 and drive_t0 is not None and t - drive_t0 >= 1.0 and r["have_prev"] == "1":
            out.append(r)
    return out


def stats(name, fe_path, tape_mm=None, scale=1.35):
    fr = moving_frames(fe_path)
    valid = [r for r in fr if r["floor_valid"] == "1"]
    inl = [float(r["floor_inliers"]) for r in valid]
    usable = [r for r in valid if float(r["floor_inliers"]) >= MIN_INLIERS and float(r["floor_quality"]) >= MIN_QUALITY
              and float(r["floor_rms_px"]) <= MAX_RMS]
    fwd = [float(r["floor_fwd_mm"]) / scale for r in valid]  # the metres the camera model gives, without the floor scale
    n = len(fr)
    nan = float("nan")
    mean = sum(fwd) / len(fwd) if fwd else nan
    row = dict(name=name, n=n, valid=len(valid) / n if n else nan, inl_med=pct(inl, 50), inl_p10=pct(inl, 10), inl_p90=pct(inl, 90),
               rms_med=pct([float(r["floor_rms_px"]) for r in valid], 50), q_med=pct([float(r["floor_quality"]) for r in valid], 50),
               usable=len(usable) / n if n else nan, nomo=sum(1 for r in fr if r["no_motion"] == "1") / n if n else nan,
               neg=sum(1 for v in fwd if v < 0) / len(fwd) if fwd else nan, fwd_mean=mean,
               fwd_sd=math.sqrt(sum((v - mean) ** 2 for v in fwd) / len(fwd)) if fwd else nan, fwd_sum_mm=sum(fwd))
    if tape_mm:
        row["ratio"] = sum(fwd) / tape_mm
        row["tape_mm"] = tape_mm
    row["_fwd"], row["_inl"], row["_usable"], row["_n"] = fwd, inl, len(usable), n
    return row


def pooled(rows):
    fwd = [v for r in rows for v in r["_fwd"]]
    inl = [v for r in rows for v in r["_inl"]]
    n = sum(r["_n"] for r in rows)
    m = sum(fwd) / len(fwd)
    return dict(name="pooled", n=n, valid=len(fwd) / n, inl_med=pct(inl, 50), inl_p10=pct(inl, 10), inl_p90=pct(inl, 90),
                usable=sum(r["_usable"] for r in rows) / n, neg=sum(1 for v in fwd if v < 0) / len(fwd),
                fwd_mean=m, fwd_sd=math.sqrt(sum((v - m) ** 2 for v in fwd) / len(fwd)))


def line(r):
    def f(k, fmt):
        return (fmt % r[k]) if k in r and r[k] == r[k] else "-"
    return "%-14s n %4d  valid %s  inl %s [%s..%s]  rms %s  q %s  usable %s  nomo %s  neg %s  fwd %s +- %s mm  ratio %s" % (
        r["name"], r["n"], f("valid", "%.2f"), f("inl_med", "%4.1f"), f("inl_p10", "%3.0f"), f("inl_p90", "%3.0f"), f("rms_med", "%.2f"),
        f("q_med", "%.2f"), f("usable", "%.2f"), f("nomo", "%.2f"), f("neg", "%.2f"), f("fwd_mean", "%+6.1f"), f("fwd_sd", "%5.1f"),
        f("ratio", "%.2f"))


def main():
    scale = 1.35
    rows = []
    as_json = False
    for a in sys.argv[1:]:
        if a == "--json":
            as_json = True
        elif a.startswith("--scale="):
            scale = float(a.split("=")[1])
        else:
            name, rest = a.split("=", 1)
            tape = None
            if ":" in rest:
                rest, tape_s = rest.rsplit(":", 1)
                tape = float(tape_s)
            rows.append(stats(name, rest, tape, scale))
    if not rows:
        print(__doc__)
        return 2
    if as_json:
        print(json.dumps([{k: v for k, v in r.items() if not k.startswith("_")} for r in rows + [pooled(rows)]], indent=1))
    else:
        for r in rows + [pooled(rows)]:
            print(line(r))
    return 0


if __name__ == "__main__":
    sys.exit(main())
