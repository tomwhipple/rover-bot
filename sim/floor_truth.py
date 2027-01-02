#!/usr/bin/env python3
"""The floor fit's forward metres against the twin's truth, frame by frame (docs/2026-12-12-drive-scale.md section 2). Numbers only.

    floor_truth.py [--scale S] FRONT_END_CSV TRUTH_CSV [LABEL]

FRONT_END_CSV is `slam-replay --csv` of a twin recording, TRUTH_CSV the run's truth.csv (the true body pose at every camera frame, same boot
clock). A frame is "driven straight" when the truth moved at least 3 mm along its heading and turned less than 1 degree since the frame before.
The fit's readings are divided by --scale (the floor scale the replay applied: 1.15 by default of the shipped rover.conf; give the value used) so
they are the camera model's own metres. Prints, over the driven-straight frames:
  all       the fit's sum over the truth's sum (frames with no fit count as zero)  and the share of frames with a fit
  valid     the same over the frames that have a fit, and the median of the per-frame ratios
  usable    the same over the frames that pass the filter's gate (inliers >= 12, quality >= 0.3)
  by inliers   the sum ratio in bins of inliers; by image shift: the sum ratio in bins of the median image shift (px a frame)
  slope     the through-the-origin regression of the fit on the truth over the valid frames (attenuation toward zero shows as < 1)
"""
import bisect
import csv
import math
import sys


def straight_frames(fe, tr, scale=1.0):
    """The driven-straight frames of a front end's rows against the truth's rows: dicts of d (the truth, mm), fit (mm, 0 with no fit), valid, inl, q, shift."""
    tt = [int(r["boot_ns"]) for r in tr]
    pose = [(float(r["x"]), float(r["y"]), float(r["yaw"])) for r in tr]
    rows = []
    for i, f in enumerate(fe):
        if f["have_prev"] != "1" or i == 0:
            continue
        t1, t0 = int(f["t_ns"]), int(fe[i - 1]["t_ns"])
        j1, j0 = bisect.bisect_left(tt, t1), bisect.bisect_left(tt, t0)
        if j1 >= len(tt) or j0 >= len(tt) or abs(tt[j1] - t1) > 5_000_000 or abs(tt[j0] - t0) > 5_000_000:
            continue
        (x1, y1, h1), (x0, y0, h0) = pose[j1], pose[j0]
        dh = math.atan2(math.sin(h1 - h0), math.cos(h1 - h0))
        hm = h0 + 0.5 * dh
        d = (x1 - x0) * math.cos(hm) + (y1 - y0) * math.sin(hm)
        if d < 0.003 or abs(math.degrees(dh)) >= 1.0:
            continue
        valid = f["floor_valid"] == "1"
        rows.append(dict(d=d * 1000.0, fit=float(f["floor_fwd_mm"]) / scale if valid else 0.0, valid=valid, inl=int(f["floor_inliers"]) if valid else 0,
                         q=float(f["floor_quality"]) if valid else 0.0, shift=float(f["median_shift_px"])))
    return rows


def ratio(rs):
    """The fit's sum over the truth's sum."""
    s = sum(r["d"] for r in rs)
    return (sum(r["fit"] for r in rs) / s) if s > 0 else float("nan")


def usable(rows):
    return [r for r in rows if r["valid"] and r["inl"] >= 12 and r["q"] >= 0.3]


def main():
    a = sys.argv[1:]
    scale = 1.0
    if a and a[0] == "--scale":
        scale = float(a[1])
        a = a[2:]
    fe = list(csv.DictReader(open(a[0])))
    tr = list(csv.DictReader(open(a[1])))
    label = a[2] if len(a) > 2 else a[0]
    rows = straight_frames(fe, tr, scale)
    if not rows:
        print("%s: no driven-straight frames" % label)
        return 1
    td = sum(r["d"] for r in rows)
    v = [r for r in rows if r["valid"]]
    u = usable(rows)
    rr = sorted(r["fit"] / r["d"] for r in v)
    slope = sum(r["fit"] * r["d"] for r in v) / max(sum(r["d"] * r["d"] for r in v), 1e-9)
    print("%s: %d driven-straight frames, true %.0f mm (mean %.1f mm a frame)" % (label, len(rows), td, td / len(rows)))
    print("  all    %.2f (fit on %.0f %% of frames)   valid %.2f (median per-frame ratio %.2f, q1 %.2f q3 %.2f)   usable %.2f (%.0f %% of frames)   slope %.2f" % (
        ratio(rows), 100.0 * len(v) / len(rows), ratio(v), rr[len(rr) // 2] if rr else float("nan"), rr[len(rr) // 4] if rr else float("nan"),
        rr[3 * len(rr) // 4] if rr else float("nan"), ratio(u), 100.0 * len(u) / len(rows), slope))
    # the line fit = a + b d over the valid frames (an offset that does not follow the speed shows as a, and as a ratio that falls with speed)
    n = len(v)
    md, mf = sum(r["d"] for r in v) / n, sum(r["fit"] for r in v) / n
    sdd = sum((r["d"] - md) ** 2 for r in v)
    b = sum((r["d"] - md) * (r["fit"] - mf) for r in v) / sdd if sdd > 1e-9 else float("nan")
    print("  line   fit = %.1f mm + %.2f x true (per frame; true spans %.1f to %.1f mm)" % (mf - b * md, b, min(r["d"] for r in v), max(r["d"] for r in v)))
    bins = [(0, 12), (12, 20), (20, 30), (30, 40), (40, 100)]
    print("  by inliers   " + "   ".join("%d-%d: %.2f (n %d)" % (lo, hi, ratio([r for r in v if lo <= r["inl"] < hi]), len([r for r in v if lo <= r["inl"] < hi])) for lo, hi in bins))
    sb = [(0, 2), (2, 4), (4, 6), (6, 9), (9, 100)]
    print("  by shift px  " + "   ".join("%d-%d: %.2f (n %d)" % (lo, hi, ratio([r for r in v if lo <= r["shift"] < hi]), len([r for r in v if lo <= r["shift"] < hi])) for lo, hi in sb))
    return 0


if __name__ == "__main__":
    sys.exit(main())
