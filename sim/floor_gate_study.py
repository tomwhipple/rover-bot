#!/usr/bin/env python3
"""What the filter's gate on the floor fit's forward motion refuses, against each frame's true motion (rover-bot#46,
docs/2026-12-14-floor-fit-gate.md). Numbers only: it reads slam-replay's CSVs, never a frame.

    floor_gate_study.py study OUT TAG [NAME=RUN_DIR ...]
    floor_gate_study.py score OUT TAG [NAME=RUN_DIR ...]

OUT and TAG are those of tools/floor_gate_sweep.sh, which replays the five taped legs of 2026-12-07 (OUT/leg<N>-TAG-1000.csv and -odom.csv, -1150 too)
and each twin run RUN_DIR (a `make map-accuracy` run: RUN_DIR/truth.csv; OUT/NAME-TAG.csv and -odom.csv). The fit's readings are taken as the filter saw
them: the legs at floor scale 1000, the twin runs at their own (760 on the resolvable carpet).

The truth of a frame:
  leg   the tape's length spread over the drive's window (two frames before the wheels are first driven to eight after the last, as
        sim/drive_scale_real.py) in proportion to the wheel model's speed. Only the leg's total is measured; per frame it carries the model's shape.
  twin  truth.csv: the body's motion along its heading since the frame before; only frames driven straight (3 mm or more, under 1 degree).

study: every frame with truth is put in the first stage of the gate it fails, in the filter's own order (pi/slam/odometry.hpp, floor_update):
  nofit   no floor fit                         weak  under floor_min_inliers 12 or floor_min_quality 0.3 (not offered at all)
  left    the sideways check refused the fit   inl   under fwd_min_inliers 20     qual  under fwd_min_quality 0.5     rms  over fwd_max_rms_px 0.45
  turn    the gyro turned over fwd_max_turn_rad 0.012     sign  against the wheel model's sign and not strong     chi2  refused by the chi-square gate
  used    the filter used it
then the frames refused by one criterion alone; |fit - truth| in bins of the gate's own numbers (inliers, quality, residual); the fit's sum over the
truth's in bins of the true speed; and per twin run the fused distance over the true against the fit's own over the used, every and the clean frames
(clean: residual 0.3 px or less and 35 inliers or more).
score: the fused distance over the tape per leg (scale 1000 and 1150) and the share of the legs' frames the filter used; per group of twin runs (NAME up
to its last "-") the fused distance over the true on driven-straight frames (mean, min to max, sd), the used share, the end and the largest position
error (sim/slam_score.py).
"""
import bisect
import csv
import math
import os
import statistics
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import slam_score  # noqa: E402

TAPE = ((2, 368.0), (3, 356.0), (5, 432.0), (6, 800.0), (7, 343.0))  # docs/2026-12-07-tape-drive.md
STAGES = ("nofit", "weak", "left", "inl", "qual", "rms", "turn", "sign", "chi2", "used")


def rows(path):
    with open(path) as f:
        return list(csv.DictReader(f))


def frame(fe, od, i, truth):
    f, o = fe[i], od[i]
    valid = f["floor_valid"] == "1"
    return dict(truth=truth, valid=valid, fit=float(f["floor_fwd_mm"]) if valid else 0.0, inl=int(f["floor_inliers"]) if valid else 0,
                q=float(f["floor_quality"]) if valid else 0.0, rms=float(f["floor_rms_px"]) if valid else 9.0,
                gturn=abs(float(f["gyro_turn_deg"])) if f["gyro_valid"] == "1" else 0.0, model=float(o["model_v_mps"]),
                used=int(o["used"]), gated=int(o["gated"]))


def window(od):
    driven = [i for i in range(len(od)) if od[i]["driven"] == "1"]
    return max(driven[0] - 2, 0), min(driven[-1] + 8, len(od) - 1)


def leg_frames(fe_p, od_p, tape):
    fe, od = rows(fe_p), rows(od_p)
    lo, hi = window(od)
    w = [abs(float(od[i]["model_v_mps"])) * float(od[i]["dt_ms"]) for i in range(lo, hi + 1)]
    return [frame(fe, od, i, tape * w[i - lo] / sum(w)) for i in range(lo, hi + 1)]


def straight(tt, pose, t1, t0):
    """The body's true forward motion between two frame times (mm), or None when it did not drive straight."""
    j1, j0 = bisect.bisect_left(tt, t1), bisect.bisect_left(tt, t0)
    if j1 >= len(tt) or j0 >= len(tt) or abs(tt[j1] - t1) > 5_000_000 or abs(tt[j0] - t0) > 5_000_000:
        return None
    (x1, y1, h1), (x0, y0, h0) = pose[j1], pose[j0]
    dh = math.atan2(math.sin(h1 - h0), math.cos(h1 - h0))
    d = (x1 - x0) * math.cos(h0 + 0.5 * dh) + (y1 - y0) * math.sin(h0 + 0.5 * dh)
    return d * 1000.0 if d >= 0.003 and abs(math.degrees(dh)) < 1.0 else None


def truth_track(run):
    tr = rows(os.path.join(run, "truth.csv"))
    return [int(r["boot_ns"]) for r in tr], [(float(r["x"]), float(r["y"]), float(r["yaw"])) for r in tr]


def twin_frames(fe_p, od_p, run):
    fe, od = rows(fe_p), rows(od_p)
    tt, pose = truth_track(run)
    out = []
    for i in range(1, min(len(fe), len(od))):
        if fe[i]["have_prev"] != "1":
            continue
        d = straight(tt, pose, int(fe[i]["t_ns"]), int(fe[i - 1]["t_ns"]))
        if d is not None:
            out.append(frame(fe, od, i, d))
    return out


def fails(r):
    """The gate stages a frame fails, in the filter's terms (its default settings)."""
    if not r["valid"]:
        return {"nofit"}
    s = set()
    if r["inl"] < 12 or r["q"] < 0.3:
        s.add("weak")
    if r["gated"] & 2:
        s.add("left")
    if r["inl"] < 20:
        s.add("inl")
    if r["q"] < 0.5:
        s.add("qual")
    if r["rms"] > 0.45:
        s.add("rms")
    if math.radians(r["gturn"]) > 0.012:
        s.add("turn")
    strong = r["inl"] >= 35 and r["rms"] <= 0.3 and r["q"] >= 0.8
    if abs(r["model"]) > 0.03 and r["fit"] * r["model"] < 0 and not strong:
        s.add("sign")
    return s


def stage(r):
    if r["used"] & 1:
        return "used"
    f = fails(r)
    return next((k for k in STAGES[:-2] if k in f), "chi2")


def ratio(rs):
    t = sum(r["truth"] for r in rs)
    return sum(r["fit"] for r in rs) / t if t > 0 else float("nan")


def stats(rs):
    if not rs:
        return "%5d" % 0
    e = sorted(abs(r["fit"] - r["truth"]) for r in rs)
    s = sorted(r["fit"] - r["truth"] for r in rs)
    return "%5d  fit/true %5.2f  |err| median %5.1f p90 %5.1f mm  err median %+5.1f  true %4.1f mm a frame" % (
        len(rs), ratio(rs), e[len(e) // 2], e[min(len(e) - 1, int(0.9 * len(e)))], s[len(s) // 2], sum(r["truth"] for r in rs) / len(rs))


def report(name, fr):
    print("== %s: %d frames with truth, true %.0f mm" % (name, len(fr), sum(r["truth"] for r in fr)))
    print("  first stage failed (the filter's order)")
    for k in STAGES:
        print("    %-6s %s" % (k, stats([r for r in fr if stage(r) == k])))
    print("  refused by one criterion alone")
    for k in ("inl", "qual", "rms", "left", "turn", "sign"):
        print("    %-6s %s" % (k, stats([r for r in fr if r["valid"] and not (r["used"] & 1) and fails(r) == {k}])))
    v = [r for r in fr if r["valid"] and "weak" not in fails(r)]
    print("  |error| by the gate's own numbers (fits past the weak gate)")
    for key, bins in (("inl", ((12, 20), (20, 25), (25, 35), (35, 999))), ("q", ((0.3, 0.5), (0.5, 0.7), (0.7, 0.9), (0.9, 1.01))),
                      ("rms", ((0, 0.3), (0.3, 0.45), (0.45, 0.6), (0.6, 99)))):
        for lo, hi in bins:
            print("    %-3s %4g to %-4g %s" % (key, lo, hi, stats([r for r in v if lo <= r[key] < hi])))
    print("  fit/true by the true speed (mm a frame): every fit, the used ones, the clean ones")
    for lo, hi in ((0, 4), (4, 8), (8, 11), (11, 14), (14, 99)):
        b = [r for r in fr if lo <= r["truth"] < hi]
        u, c = [r for r in b if r["used"] & 1], [r for r in b if r["valid"] and r["rms"] <= 0.3 and r["inl"] >= 35]
        print("    %2d to %-2d  n %5d  every %5.2f  used %5.2f (share %.2f)  clean %5.2f (n %d)" % (
            lo, hi, len(b), ratio([r for r in b if r["valid"]]), ratio(u), len(u) / max(len(b), 1), ratio(c), len(c)))


def twin_fused(od_p, run):
    """The fused distance over the true on the driven-straight frames, and the share of them whose forward fit was used."""
    od = rows(od_p)
    tt, pose = truth_track(run)
    st = sf = 0.0
    used = n = 0
    for i in range(1, len(od)):
        d = straight(tt, pose, int(od[i]["t_ns"]), int(od[i - 1]["t_ns"]))
        if d is None:
            continue
        st += d
        sf += math.hypot(float(od[i]["x_mm"]) - float(od[i - 1]["x_mm"]), float(od[i]["y_mm"]) - float(od[i - 1]["y_mm"]))
        n += 1
        used += int(od[i]["used"]) & 1
    return sf / st, used / max(n, 1)


def main():
    if len(sys.argv) < 4 or sys.argv[1] not in ("study", "score"):
        print(__doc__)
        return 2
    cmd, out, tag = sys.argv[1:4]
    twins = [(a.split("=", 1)[0], a.split("=", 1)[1]) for a in sys.argv[4:]]
    legs = [(leg, tape, os.path.join(out, "leg%d-%s-1000" % (leg, tag))) for leg, tape in TAPE]
    if cmd == "study":
        report("taped legs, floor scale 1000", [r for leg, tape, p in legs for r in leg_frames(p + ".csv", p + "-odom.csv", tape)])
        if twins:
            per = []
            for name, run in twins:
                p = os.path.join(out, "%s-%s" % (name, tag))
                fr = twin_frames(p + ".csv", p + "-odom.csv", run)
                fused, _ = twin_fused(p + "-odom.csv", run)
                per.append((name, fr, fused))
            report("twin, %d runs" % len(twins), [r for _, fr, _ in per for r in fr])
            print("  per run: fused/true against the fit's own over the used, every and the clean frames")
            for name, fr, fused in per:
                print("    %-24s fused %.3f   used %.3f  every %.3f  clean %.3f" % (
                    name, fused, ratio([r for r in fr if r["used"] & 1]), ratio([r for r in fr if r["valid"]]),
                    ratio([r for r in fr if r["valid"] and r["rms"] <= 0.3 and r["inl"] >= 35])))
        return 0
    tot, line, used, frames = {1000: 0.0, 1150: 0.0}, [], 0, 0
    for leg, tape, _ in legs:
        r = []
        for s in (1000, 1150):
            od = rows(os.path.join(out, "leg%d-%s-%d-odom.csv" % (leg, tag, s)))
            d = math.hypot(float(od[-1]["x_mm"]), float(od[-1]["y_mm"]))
            tot[s] += d
            r.append(d / tape)
            if s == 1000:
                lo, hi = window(od)
                used += sum(int(od[i]["used"]) & 1 for i in range(lo, hi + 1))
                frames += hi - lo + 1
        line.append("%d %.2f/%.2f" % (leg, r[0], r[1]))
    tape_all = sum(t for _, t in TAPE)
    print("%-12s legs: fused/tape at 1000 %.3f, at 1150 %.3f; used %.2f of the frames   per leg (1000/1150) %s" % (
        tag, tot[1000] / tape_all, tot[1150] / tape_all, used / frames, "  ".join(line)))
    groups: dict[str, list[tuple[str, str]]] = {}
    for name, run in twins:
        groups.setdefault(name.rsplit("-", 1)[0], []).append((name, run))
    for g, runs in groups.items():
        res = []
        for name, run in runs:
            od_p = os.path.join(out, "%s-%s-odom.csv" % (name, tag))
            fused, u = twin_fused(od_p, run)
            sc = slam_score.score(slam_score.load(od_p, os.path.join(run, "truth.csv")))
            res.append((fused, u, sc["end_mm"], sc["max_mm"]))
        ds = [x[0] for x in res]
        print("%-12s twin %-14s fused/true %.3f (%.3f to %.3f, sd %.3f)  used %.2f  end %4.0f mm  max %4.0f mm  (%d runs)" % (
            tag, g, statistics.mean(ds), min(ds), max(ds), statistics.pstdev(ds), statistics.mean(x[1] for x in res),
            statistics.mean(x[2] for x in res), statistics.mean(x[3] for x in res), len(res)))
    return 0


if __name__ == "__main__":
    sys.exit(main())
