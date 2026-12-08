#!/usr/bin/env python3
"""The camera as a range sensor: reads what `slam-replay --floor --range-csv` wrote (tools/range_study_run.sh) and measures it
(rover-bot#123, docs/2026-12-07-camera-range.md). Standard library, numpy and PIL only.

    range_study.py legs   OUTDIR [VARIANT]   the taped legs: the range ahead against the tape, by distance, level and measured camera
    range_study.py sonar  OUTDIR [VARIANT]   the other recordings against the sonar: agreement, dangerous and safe errors, no answer
    range_study.py reach  OUTDIR [VARIANT]   the nearest floor the picture shows and how far the columns are followed, pan centred
    range_study.py ends   OUTDIR [VARIANT]   the last second of x-leg1 (chair) and x-a (box): what the camera said, what the sonar said
    range_study.py points OUTDIR [VARIANT]   the tracked floor points that do not move as floor, against the tape and in the lab
    range_study.py plot   OUTDIR PNG        the taped legs' range against distance, drawn
    range_study.py frames OUTDIR [VARIANT]   every frame's answer as CSV on stdout

VARIANT is the study run's: `sonar` (the layer learns the floor from the sonar's clear readings, as shipped), `none` (no sonar certificate: the
model is declared from the first frames, then learned by driving over floor), `exp` (none, with the exposure compensation). Default `exp`.
RECORDINGS (env) is the directory of the recordings (default ~/rover-data/recordings).

The range is the nearest foot (where the follower said the floor ended) in a corridor along the rover's heading: the body's half width
(0.10 m) and a margin (0.06 m), from the lens. With no foot in it the answer is the shortest followed distance of the clear columns in it
("clear to"), and with nothing in it: no answer.
"""
from __future__ import annotations

import csv
import math
import os
import sys

import numpy as np

HALF = 0.16          # corridor half width, m
GAIN = 1.016         # camera degrees per State degree of pan (slam_mount_gain_permille)
IN = 0.0254
WALL_IN = 116.0      # the wall, from the tape's start line, inches (docs/2026-12-07-tape-drive.md)
# The bin's face, from the line, inches: the board on it was 1.27 m from the lens by its markers with the camera at 59.5 in (leg 6), so 109.5 in
# (the tape's note says "roughly 9 to 10 in in front of the wall", 106.5; the two are 3 in apart, and 3 in is the tape's own error).
BIN_IN = 109.5
BIN_BEHIND = (WALL_IN - BIN_IN) * IN   # the wall is this much behind the bin's face
# camera before / after, inches from the line (truth.md): leg: (before, after)
LEGS = {2: (8.5, 23.0), 3: (23.0, 37.0), 5: (11.0, 28.0), 6: (28.0, 59.5), 7: (59.5, 73.0)}
TAPE_LEGS = ["tape-leg%d" % n for n in (1, 2, 3, 4, 5, 6, 7)]
LAB = ["x-leg1", "x-a", "floor-02", "floor-03", "floor-04-pivots", "floor-05-straight", "floor-06-wander50", "starts-fwd-rev-01"]
NO_ECHO_CM = 990.0


def load(path):
    """frames: list of dicts {ms, status, used, pan, x, y, h, sonar, sonar_n, pose, bands: [(state, foot, reach, xl, yl, xm, ym)]}"""
    frames = []
    cur = None
    with open(path) as f:
        for line in f:
            p = line.split()
            if p[0] == "F":
                tail = p[-8:]   # the status is words, the eight after it are numbers
                cur = dict(ms=int(p[1]), status=" ".join(p[2:-8]), used=tail[0] == "1", pan=float(tail[1]), x=float(tail[2]), y=float(tail[3]),
                           h=float(tail[4]), sonar=float(tail[5]), sonar_n=int(tail[6]), pose=tail[7] == "1", bands=[])
                frames.append(cur)
            elif p[0] == "B" and cur is not None:
                cur["bands"].append((int(p[3]), int(p[4]), int(p[5]), float(p[6]), float(p[7]), float(p[8]), float(p[9])))
    return frames


def corridor(fr, geom, half=HALF, agg="min"):
    """(kind, range_m, n_foot_bands, n_bands): kind 'foot' | 'clear' | 'none'; geom 'm' (measured camera) or 'l' (level)."""
    if not fr["used"] or not fr["bands"]:
        return "none", math.nan, 0, 0
    rel = GAIN * fr["pan"] if geom == "m" else fr["pan"]
    c, s = math.cos(rel), math.sin(rel)
    feet, clears = [], []
    for st, foot, reach, xl, yl, xm, ym in fr["bands"]:
        if st == 0:
            continue
        x, y = (xm, ym) if geom == "m" else (xl, yl)
        ax, ay = c * x - s * y, s * x + c * y
        if abs(ay) > half:
            continue
        (feet if st == 2 else clears).append(ax)
    if feet:
        return "foot", (float(np.median(feet)) if agg == "median" else min(feet)), len(feet), len(feet) + len(clears)
    if clears:
        return "clear", min(clears), 0, len(clears)
    return "none", math.nan, 0, 0


def odom(rec_dir):
    """frame time (ms) -> odometry x (m), from odom.csv"""
    out = {}
    with open(os.path.join(rec_dir, "odom.csv")) as f:
        for r in csv.DictReader(f):
            out[int(r["t_ns"]) // 1000000] = float(r["x_mm"]) * 1e-3
    return out


def leg_truth(frames, od, leg):
    """per frame: the camera's place on the tape in inches, from the tape's before and after and the odometry's shape between them."""
    a, b = LEGS[leg]
    xs = np.array([od.get(fr["ms"], math.nan) for fr in frames])
    ok = ~np.isnan(xs)
    x0 = float(np.nanmin(xs[ok][:5])) if ok.any() else 0.0
    x1 = float(np.nanmax(xs[ok])) if ok.any() else 0.0
    return [a + (b - a) * min(1.0, max(0.0, (x - x0) / (x1 - x0))) if not math.isnan(x) and x1 > x0 else math.nan for x in xs]


def pct(v, q):
    return float(np.percentile(v, q)) if len(v) else math.nan


def leg_rows(out, recs, variant):
    rows = []
    for leg in sorted(LEGS):
        name = "tape-leg%d" % leg
        fr = load(os.path.join(out, "%s.%s.csv" % (name, variant)))
        pos = leg_truth(fr, odom(os.path.join(recs, name)), leg)
        for f, p in zip(fr, pos):
            row = {"leg": leg, "ms": f["ms"], "pos": p, "sonar": f["sonar"], "pan": f["pan"], "status": f["status"]}
            for g in "lm":
                for agg in ("min", "median"):
                    row[g + agg] = corridor(f, g, agg=agg)
            rows.append(row)
    return rows


def cmd_legs(out, recs, variant):
    rows = leg_rows(out, recs, variant)
    print("Taped legs, variant `%s`: what the camera answered, per leg (every frame of the recording, the standing frames included)" % variant)
    print()
    print("| leg | frames | a foot in the corridor | clear only | no answer | no answer: why |")
    print("|---|---|---|---|---|---|")
    for leg in sorted(LEGS):
        rr = [r for r in rows if r["leg"] == leg]
        n = {"foot": 0, "clear": 0, "none": 0}
        why = {}
        for r in rr:
            n[r["mmin"][0]] += 1
            if r["mmin"][0] == "none":
                why[r["status"][:14]] = why.get(r["status"][:14], 0) + 1
        print("| %d | %d | %d | %d | %d | %s |" % (leg, len(rr), n["foot"], n["clear"], n["none"], ", ".join("%s %d" % kv for kv in sorted(why.items()))))
    print()
    print("Error against the tape, by the distance from the lens to the bin's face (%.1f in on the tape; the wall is %.2f m behind it). `ok` = within "
          "15 %% or 0.10 m of the bin's face or of the wall; `early` = nearer than the bin by more (safe); `late` = farther than the wall by more "
          "(dangerous)." % (BIN_IN, BIN_BEHIND))
    print()
    edges = [0.7, 1.0, 1.25, 1.5, 1.75, 2.0, 2.25, 2.5, 3.0]
    for agg, label in (("min", "nearest foot in the corridor (what a stop would use)"), ("median", "median foot in the corridor (the geometry alone)")):
        print("**%s**" % label)
        print()
        print("| truth to the bin m | n | measured camera: median error m | p10 to p90 | ok / early / late | level camera: median error m | p10 to p90 | ok / early / late |")
        print("|---|---|---|---|---|---|---|---|")
        for lo, hi in zip(edges[:-1], edges[1:]):
            cells = []
            for g in "ml":
                es, ok, early, late = [], 0, 0, 0
                for r in rows:
                    if math.isnan(r["pos"]):
                        continue
                    d_b = (BIN_IN - r["pos"]) * IN
                    k, v = r[g + agg][0], r[g + agg][1]
                    if not (lo <= d_b < hi) or k != "foot":
                        continue
                    es.append(v - d_b)
                    d_w = d_b + BIN_BEHIND
                    if abs(v - d_b) <= max(0.10, 0.15 * d_b) or abs(v - d_w) <= max(0.10, 0.15 * d_w):
                        ok += 1
                    elif v < d_b:
                        early += 1
                    else:
                        late += 1
                cells.append((es, ok, early, late))
            a, b = cells
            if not a[0]:
                continue
            print("| %.2f to %.2f | %d | %+.2f | %+.2f to %+.2f | %d / %d / %d | %+.2f | %+.2f to %+.2f | %d / %d / %d |" %
                  (lo, hi, len(a[0]), np.median(a[0]), pct(a[0], 10), pct(a[0], 90), a[1], a[2], a[3], np.median(b[0]), pct(b[0], 10), pct(b[0], 90), b[1], b[2], b[3]))
        print()


def sound_sonar(f):
    """The sonar reading of a frame when it is a sound one: an echo (not 999), 20 cm to 2.5 m."""
    s = f["sonar"]
    return s if 20.0 <= s <= 250.0 and f["sonar_n"] >= 2 else math.nan


def cmd_sonar(out, recs, variant):
    print("Other recordings against the sonar, variant `%s`. The sonar's beam is 60 degrees wide and it is not the truth: it reads a thin leg" % variant)
    print("late or not at all and flips to a far wall; here it is the only reference. A frame counts when the sonar had an echo (20 cm to 2.5 m).")
    print()
    print("| recording | frames | answered | sonar echo | camera foot in corridor | dangerous: sonar < 0.5 m, camera no foot or > 0.8 m | safe: sonar > 1.2 m, camera foot < 0.7 m |")
    print("|---|---|---|---|---|---|---|")
    tot = [0, 0, 0, 0, 0, 0]
    names = LAB + TAPE_LEGS
    for name in names:
        p = os.path.join(out, "%s.%s.csv" % (name, variant))
        if not os.path.exists(p):
            continue
        fr = load(p)
        n_ans = n_echo = n_foot = dang = safe = near = far = 0
        for f in fr:
            k, r, _, _ = corridor(f, "m")
            s = sound_sonar(f)
            if k != "none":
                n_ans += 1
            if k == "foot":
                n_foot += 1
            if math.isnan(s):
                continue
            n_echo += 1
            if s < 50:
                near += 1
                if k != "foot" or r > 0.8:
                    dang += 1
            if s > 120:
                far += 1
                if k == "foot" and r < 0.7:
                    safe += 1
        print("| %s | %d | %d | %d | %d | %d of %d | %d of %d |" % (name, len(fr), n_ans, n_echo, n_foot, dang, near, safe, far))
        for i, v in enumerate((len(fr), n_ans, n_echo, n_foot, dang + 1000000 * near, safe + 1000000 * far)):
            tot[i] += v
    print("| all | %d | %d | %d | %d | %d of %d | %d of %d |" % (tot[0], tot[1], tot[2], tot[3], tot[4] % 1000000, tot[4] // 1000000, tot[5] % 1000000, tot[5] // 1000000))
    print()
    # agreement where both exist, by sonar range
    print("Camera nearest foot against the sonar, by the sonar's range (frames where both answered; ratio = camera / sonar):")
    print()
    print("| sonar range m | n | median ratio | p10 to p90 | camera within 25 % of the sonar |")
    print("|---|---|---|---|---|")
    edges = [0.2, 0.4, 0.6, 0.8, 1.0, 1.25, 1.5, 2.0, 2.5]
    pairs = []
    for name in LAB + TAPE_LEGS:
        p = os.path.join(out, "%s.%s.csv" % (name, variant))
        if not os.path.exists(p):
            continue
        for f in load(p):
            k, r, _, _ = corridor(f, "m")
            s = sound_sonar(f)
            if k == "foot" and not math.isnan(s):
                pairs.append((s * 0.01, r))
    for lo, hi in zip(edges[:-1], edges[1:]):
        sel = [(s, r) for s, r in pairs if lo <= s < hi]
        if not sel:
            continue
        ratio = [r / s for s, r in sel]
        within = sum(1 for s, r in sel if abs(r - s) <= 0.25 * s)
        print("| %.2f to %.2f | %d | %.2f | %.2f to %.2f | %d %% |" % (lo, hi, len(sel), np.median(ratio), pct(ratio, 10), pct(ratio, 90), 100 * within // len(sel)))


def cmd_reach(out, recs, variant):
    print("Reach, pan centred (|pan| < 5 degrees), measured camera, variant `%s`: the foot distance of every band that has one, and how far the clear" % variant)
    print("bands were followed. Distances from the lens along the floor.")
    print()
    print("| recording | frames | nearest floor the picture shows (bottom row) m | feet: p10 / median / p90 m | bands foot / clear / unknown | clear bands followed to (median) m | bands with a foot at the bottom row |")
    print("|---|---|---|---|---|---|---|")
    for name in LAB + TAPE_LEGS:
        p = os.path.join(out, "%s.%s.csv" % (name, variant))
        if not os.path.exists(p):
            continue
        fr = [f for f in load(p) if f["used"] and abs(f["pan"]) < math.radians(5)]
        feet, clear, bottom, nf, nc, nu, nb = [], [], [], 0, 0, 0, 0
        for f in fr:
            for st, foot, reach, xl, yl, xm, ym in f["bands"]:
                if st == 2:
                    nf += 1
                    feet.append(xm)
                    if foot == 0:
                        nb += 1
                        bottom.append(xm)
                elif st == 1:
                    nc += 1
                    if xm < 100:
                        clear.append(xm)
                else:
                    nu += 1
        if not fr:
            continue
        print("| %s | %d | %.2f | %.2f / %.2f / %.2f | %d / %d / %d | %.2f | %d |" % (name, len(fr), float(np.median(bottom)) if bottom else math.nan,
              pct(feet, 10), pct(feet, 50), pct(feet, 90), nf, nc, nu, pct(clear, 50), nb))


def cmd_ends(out, recs, variant):
    for name, what in (("x-leg1", "the armchair's thin wooden frame (the rover ended 26 cm from it; the sonar mostly looked through it)"),
                       ("x-a", "the cardboard box (the rover ended 19 cm from it; it pivots and the head sweeps)")):
        fr = load(os.path.join(out, "%s.%s.csv" % (name, variant)))
        t_end = fr[-1]["ms"]
        print("**%s**: %s. The last 4 s, every 4th frame:" % (name, what))
        print()
        print("| s before the end | status | sonar cm | measured: nearest foot m (bands) | level: nearest foot m | pan deg |")
        print("|---|---|---|---|---|---|")
        for f in fr:
            if f["ms"] < t_end - 4000 or (fr.index(f) % 4):
                continue
            km, rm, nfm, nbm = corridor(f, "m")
            kl, rl, _, _ = corridor(f, "l")
            print("| %.1f | %s | %.0f | %s | %s | %.0f |" % ((t_end - f["ms"]) / 1e3, f["status"][:18], f["sonar"],
                  ("%.2f %s (%d)" % (rm, km, nfm)) if km != "none" else "none", ("%.2f" % rl) if kl != "none" else "none", math.degrees(f["pan"])))
        print()


def cmd_points(out, recs, variant):
    """The tracked floor points that do not move as the floor does (the RANSAC's outliers of the front end's floor fit), per frame: the share of
    pairs that are not inliers, on the frames the rover was moving. A frame-level cue: it says something stands in the floor band, not where."""
    print("Tracked points in the floor band that do not move as floor (front end's floor fit; moving frames with at least 8 pairs):")
    print()
    print("| recording | moving frames | outlier share: median | p90 | frames with share >= 0.3 |")
    print("|---|---|---|---|---|")
    for name in LAB + TAPE_LEGS:
        p = os.path.join(out, "%s.fe.csv" % name)
        if not os.path.exists(p):
            continue
        sh = []
        for r in csv.DictReader(open(p)):
            if r["no_motion"] == "0" and int(r["floor_pairs"]) >= 8:
                sh.append(1.0 - int(r["floor_inliers"]) / int(r["floor_pairs"]))
        if sh:
            print("| %s | %d | %.2f | %.2f | %d (%d %%) |" % (name, len(sh), np.median(sh), pct(sh, 90), sum(1 for v in sh if v >= 0.3), 100 * sum(1 for v in sh if v >= 0.3) // len(sh)))
    print()
    print("Against the tape (taped legs 2, 3, 5, 6, 7, moving frames), by the distance from the lens to the bin's face:")
    print()
    print("| truth to the bin m | moving frames | outlier share: median | frames with share >= 0.3 |")
    print("|---|---|---|---|")
    rows = []
    for leg in sorted(LEGS):
        name = "tape-leg%d" % leg
        fr = load(os.path.join(out, "%s.%s.csv" % (name, variant)))
        pm = {f["ms"]: p for f, p in zip(fr, leg_truth(fr, odom(os.path.join(recs, name)), leg))}
        for r in csv.DictReader(open(os.path.join(out, "%s.fe.csv" % name))):
            ms = int(r["t_ns"]) // 1000000
            if ms in pm and not math.isnan(pm[ms]) and r["no_motion"] == "0" and int(r["floor_pairs"]) >= 8:
                rows.append(((BIN_IN - pm[ms]) * IN, 1.0 - int(r["floor_inliers"]) / int(r["floor_pairs"])))
    for lo, hi in ((0.7, 1.0), (1.0, 1.25), (1.25, 1.5), (1.5, 2.0), (2.0, 3.0)):
        s = [v for d, v in rows if lo <= d < hi]
        if s:
            print("| %.2f to %.2f | %d | %.2f | %d (%d %%) |" % (lo, hi, len(s), np.median(s), sum(1 for v in s if v >= 0.3), 100 * sum(1 for v in s if v >= 0.3) // len(s)))


def cmd_frames(out, recs, variant):
    w = csv.writer(sys.stdout)
    w.writerow(["recording", "ms", "status", "pan_deg", "sonar_cm", "measured_kind", "measured_nearest_m", "measured_median_m", "level_nearest_m"])
    for name in LAB + TAPE_LEGS:
        p = os.path.join(out, "%s.%s.csv" % (name, variant))
        if not os.path.exists(p):
            continue
        for f in load(p):
            km, rm, _, _ = corridor(f, "m")
            _, rmed, _, _ = corridor(f, "m", agg="median")
            _, rl, _, _ = corridor(f, "l")
            w.writerow([name, f["ms"], f["status"], "%.1f" % math.degrees(f["pan"]), "%.0f" % f["sonar"], km, "%.3f" % rm, "%.3f" % rmed, "%.3f" % rl])


def cmd_plot(out, recs, variant, png):
    from PIL import Image, ImageDraw
    rows = leg_rows(out, recs, variant)
    W, H, M = 520, 420, 44
    img = Image.new("RGB", (W, H), "white")
    d = ImageDraw.Draw(img)

    def X(v):
        return M + (W - 2 * M) * v / 3.0

    def Y(v):
        return H - M - (H - 2 * M) * v / 3.0

    for v in (0.5, 1, 1.5, 2, 2.5, 3):
        d.line([(X(v), Y(0)), (X(v), Y(3))], fill=(225, 225, 225))
        d.line([(X(0), Y(v)), (X(3), Y(v))], fill=(225, 225, 225))
        d.text((X(v) - 8, H - M + 4), "%.1f" % v, fill="black")
        d.text((6, Y(v) - 5), "%.1f" % v, fill="black")
    d.line([(X(0), Y(0)), (X(3), Y(3))], fill=(0, 0, 0))
    d.line([(X(0), Y(BIN_BEHIND)), (X(3), Y(3 + BIN_BEHIND))], fill=(120, 120, 120))
    for r in rows:
        if math.isnan(r["pos"]):
            continue
        t = (BIN_IN - r["pos"]) * IN
        for g, col in (("l", (220, 120, 40)), ("m", (30, 110, 200))):
            k, v = r[g + "min"][0], r[g + "min"][1]
            if k == "foot" and v < 3.0 and t < 3.0:
                d.ellipse([X(t) - 2, Y(v) - 2, X(t) + 2, Y(v) + 2], fill=col)
    d.text((M, 6), "nearest foot ahead (y, m) against the tape's distance to the bin (x, m): blue measured camera, orange level", fill="black")
    d.text((M, 20), "black: the bin's face; grey: the wall behind it", fill="black")
    img.save(png)


def main():
    if len(sys.argv) < 3:
        print(__doc__)
        return 2
    cmd, out = sys.argv[1], sys.argv[2]
    recs = os.environ.get("RECORDINGS", os.path.expanduser("~/rover-data/recordings"))
    arg = sys.argv[3] if len(sys.argv) > 3 else "exp"
    if cmd == "plot":
        cmd_plot(out, recs, "exp", arg)
        return 0
    fn = {"legs": cmd_legs, "sonar": cmd_sonar, "reach": cmd_reach, "ends": cmd_ends, "points": cmd_points, "frames": cmd_frames}.get(cmd)
    if fn is None:
        print(__doc__)
        return 2
    fn(out, recs, arg)
    return 0


if __name__ == "__main__":
    sys.exit(main())
