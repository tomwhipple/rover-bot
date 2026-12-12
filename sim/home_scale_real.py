#!/usr/bin/env python3
"""The home fixes as a witness of the drive scale (docs/2026-12-12-drive-scale.md section 1). Numbers only; no pictures.

    home_scale_real.py [--min-d M] REC_DIR [REC_DIR ...]

Each recording's home-fixes.csv (the live fixer's rows) and home.csv (the finds, with the pose the filter had at each) give, per applied fix, the pose before
it (map frame) and the move it made (dx, dy). Between two applied fixes of one recording the filter drifted from where fix k-1 left it,
`after_{k-1} = before_{k-1} + move_{k-1}`, to `before_k`; the stretch is D = before_k - after_{k-1}, its path d_since_k, and the fix k moved the pose by c_k to
where the marker says it was. The along-track part of c_k, on the stretch's direction, over |D|, is a scale error of the stretch: 1 + along / |D|
(the truth's displacement is D + c_k if the marker is right and fix k-1 was). Only stretches of at least --min-d metres (default 1.0) whose straight line is
at least 0.6 of the path (so a stretch is a drive and not a wander) are used. A fix is a witness of the scale and of the heading and of the marker's
reading together: take the scale as the median over stretches and its spread, not as one number. Prints the stretches and the summary; also the sizes
of ALL applied fixes (median, share over 0.2 m) and the size per metre of path since the last fix.
"""
import csv
import math
import pathlib
import statistics
import sys


def main():
    a = sys.argv[1:]
    min_d = 1.0
    if a and a[0] == "--min-d":
        min_d = float(a[1])
        a = a[2:]
    stretches, sizes, per_m = [], [], []
    prev_after = None
    for d in a:
        p = pathlib.Path(d)
        if not (p / "home-fixes.csv").exists() or not (p / "home.csv").exists():
            continue
        fixes = [r for r in csv.DictReader(open(p / "home-fixes.csv")) if r["applied"] == "1"]
        finds = list(csv.DictReader(open(p / "home.csv")))
        # (the previous fix may be in an earlier recording of the same map: one roverslam process, one map frame; a restart or a declaration at home
        # breaks the chain and shows as a stretch that is not straight against the path, which the straightness rule drops)
        for f in fixes:
            mine = [r for r in finds if r["fix_id"] == f["fix_id"]]
            if not mine:
                prev_after = None
                continue
            bx = statistics.mean(float(r["pose_x_m"]) for r in mine)
            by = statistics.mean(float(r["pose_y_m"]) for r in mine)
            cx, cy = float(f["dx_m"]), float(f["dy_m"])
            size, path = float(f["err_m"]), float(f["d_since_m"])
            sizes.append(size)
            if path > 0.1:
                per_m.append(size / path)
            if prev_after is not None:
                dx, dy = bx - prev_after[0], by - prev_after[1]
                dn = math.hypot(dx, dy)
                if dn >= min_d and path > 0 and dn / path >= 0.6:
                    along = (cx * dx + cy * dy) / dn
                    perp = (-cx * dy + cy * dx) / dn
                    stretches.append((p.name, f["fix_id"], dn, path, along, perp, 1.0 + along / dn))
            prev_after = (bx + cx, by + cy)
    print("applied fixes: %d, size median %.3f m, over 0.2 m: %.0f %%, size per metre of path since the last fix: median %.3f" % (
        len(sizes), statistics.median(sizes) if sizes else float("nan"), 100.0 * sum(1 for s in sizes if s > 0.2) / max(len(sizes), 1),
        statistics.median(per_m) if per_m else float("nan")))
    print("stretches of at least %.1f m between two applied fixes of a run, nearly straight: %d" % (min_d, len(stretches)))
    for s in stretches:
        print("  %s fix %-3s |D| %.2f m path %.2f m  along %+.3f  across %+.3f  scale %.3f" % s)
    if stretches:
        sc = sorted(s[6] for s in stretches)
        w = sum(s[2] for s in stretches)
        print("scale: median %.3f, q1 %.3f, q3 %.3f, min %.3f, max %.3f; weighted by |D| %.3f; along-track error per metre: median %+.3f m" % (
            statistics.median(sc), sc[len(sc) // 4], sc[3 * len(sc) // 4], sc[0], sc[-1], sum(s[6] * s[2] for s in stretches) / w,
            statistics.median(s[4] / s[2] for s in stretches)))
    return 0


if __name__ == "__main__":
    sys.exit(main())
