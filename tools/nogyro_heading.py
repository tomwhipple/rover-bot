#!/usr/bin/env python3
"""Heading with the gyro withheld, against the heading with it (rover-bot#240). Reads the numeric outputs of tools/nogyro_batch.sh
(slam-replay --odom and --csv files); never a picture.

  python3 -I tools/nogyro_heading.py RUNDIR TAG REC [REC ...] [--pivots] [--rate 15]

Per recording: frames, seconds, heading error at the end and its worst value (no-gyro heading less the gyro run's), the pivots (turns of
the reference run of at least 20 degrees at over --rate deg/s) with the turn's error in degrees and in % of the turn, the share of frames
in the pivots in which the far turn was valid and used, whether the pose was declared lost (flag bit 3), and VISION_LOST (bit 2).
"""
import csv
import math
import os
import sys

GYRO_DIRS = [d for d in os.environ.get("NOGYRO_GYRO_DIRS", "").split(":") if d]


def wrap(a):
    return (a + 180.0) % 360.0 - 180.0


def load(path):
    with open(path, newline="") as f:
        rd = csv.DictReader(f)
        rows = list(rd)
    return rows


def col(rows, name, conv=float):
    return [conv(r[name]) for r in rows]


def pivots(t, th, rate_min, min_turn=20.0):
    """Segments (i0, i1) of the reference heading th (deg, wrapped) that turn faster than rate_min deg/s, gaps under 0.4 s joined."""
    n = len(th)
    rate = [0.0] * n
    for i in range(2, n - 2):
        dt = (t[i + 2] - t[i - 2]) / 1e9
        if dt > 0:
            rate[i] = wrap(th[i + 2] - th[i - 2]) / dt
    on = [abs(r) > rate_min for r in rate]
    segs = []
    i = 0
    while i < n:
        if on[i]:
            j = i
            while j + 1 < n and on[j + 1]:
                j += 1
            if segs and (t[i] - t[segs[-1][1]]) / 1e9 < 0.4 and rate[i] * rate[segs[-1][1]] > 0:
                segs[-1] = (segs[-1][0], j)
            else:
                segs.append((i, j))
            i = j + 1
        else:
            i += 1
    out = []
    for a, b in segs:
        a0, b0 = max(a - 2, 0), min(b + 2, n - 1)
        tot = 0.0
        for k in range(a0, b0):
            tot += wrap(th[k + 1] - th[k])
        if abs(tot) >= min_turn:
            out.append((a0, b0, tot))
    return out


def analyse(rundir, tag, rec, rate_min, detail):
    base_g = "%s/%s.g" % (rundir, rec)
    for d in GYRO_DIRS:  # a with-gyro run made later with the final build (NOGYRO_GYRO_DIRS=dir:dir) takes the place of the one in rundir
        if os.path.exists("%s/%s.g.odom" % (d, rec)):
            base_g = "%s/%s.g" % (d, rec)
    base_n = "%s/%s.%s.n" % (rundir, rec, tag)
    og, on_ = load(base_g + ".odom"), load(base_n + ".odom")
    cn = load(base_n + ".csv")
    n = min(len(og), len(on_), len(cn))
    if n < 10:
        return None
    og, on_, cn = og[:n], on_[:n], cn[:n]
    t = col(og, "t_ns", int)
    thg = col(og, "heading_deg")
    thn = col(on_, "heading_deg")
    used = col(on_, "used", int)
    flags = col(on_, "flags", int)
    fv = col(cn, "far_valid", int)
    far = col(cn, "far_turn_deg")
    pan = col(cn, "pan_change_deg")
    err = [wrap(thn[i] - thg[i]) for i in range(n)]
    secs = (t[-1] - t[0]) / 1e9
    lost = any(f & 8 for f in flags)
    vlost = sum(1 for f in flags if f & 4)
    # the gyro run's own flags too (a reference that was itself lost is no reference)
    lost_g = any(f & 8 for f in col(og, "flags", int))
    pv = pivots(t, thg, rate_min)
    res = {"rec": rec, "frames": n, "s": secs, "end": err[-1], "max": max(abs(e) for e in err), "lost": lost, "lost_g": lost_g,
           "vlost": vlost, "pivots": [], "turn_frames": 0, "valid": 0, "used": 0}
    for a, b, tot in pv:
        ng = wrap(thn[b] - thn[a])
        # the sum of the wrapped steps for the no-gyro run too
        ngs = sum(wrap(thn[k + 1] - thn[k]) for k in range(a, b))
        nfr = b - a
        v = sum(fv[a + 1:b + 1])
        u = sum(1 for k in range(a + 1, b + 1) if used[k] & 8)
        res["pivots"].append(((t[a] - t[0]) / 1e9, tot, ngs, ngs - tot, 100.0 * (ngs - tot) / tot, nfr, v, u,
                                 abs(tot) / max((t[b] - t[a]) / 1e9, 1e-3)))
        res["turn_frames"] += nfr
        res["valid"] += v
        res["used"] += u
    if detail:
        res["_far_minus_pan"] = [far[i] - pan[i] for i in range(n)]
    return res


def trace(rundir, tag, rec, t0, t1):
    """Frame by frame between t0 and t1 seconds: the reference turn a frame, the no-gyro run's, and what the far field said."""
    og, on_ = load("%s/%s.g.odom" % (rundir, rec)), load("%s/%s.%s.n.odom" % (rundir, rec, tag))
    cn = load("%s/%s.%s.n.csv" % (rundir, rec, tag))
    n = min(len(og), len(on_), len(cn))
    tt = int(og[0]["t_ns"])
    print("   t_s  ref_dth  ng_dth  far-pan  fv kept pts  pan  used gated  cmd_w  nomo  err_cum  | floor: v turn inl qual")
    for i in range(1, n):
        ts = (int(og[i]["t_ns"]) - tt) / 1e9
        if ts < t0 or ts > t1:
            continue
        rd = wrap(float(og[i]["heading_deg"]) - float(og[i - 1]["heading_deg"]))
        nd = wrap(float(on_[i]["heading_deg"]) - float(on_[i - 1]["heading_deg"]))
        c = cn[i]
        print("%6.2f %8.2f %7.2f %8.2f %3s %4s %3s %5.1f %4s %5s %6.2f %4s %8.2f  | %s %6.2f %3s %5.2f" %
              (ts, rd, nd, float(c["far_turn_deg"]) - float(c["pan_change_deg"]), c["far_valid"], c["far_kept"], c["far_pts"],
               float(c["pan_change_deg"]), on_[i]["used"], on_[i]["gated"], float(c["cmd_angular"]), c["no_motion"],
               wrap(float(on_[i]["heading_deg"]) - float(og[i]["heading_deg"])), c["floor_valid"], float(c["floor_turn_deg"]),
               c["floor_inliers"], float(c["floor_quality"])))


def first_lost(rundir, tag, rec):
    """When the pose was first declared lost (flag bit 3) and what the filter's sds were then, and the error against the gyro run."""
    og, on_ = load("%s/%s.g.odom" % (rundir, rec)), load("%s/%s.%s.n.odom" % (rundir, rec, tag))
    n = min(len(og), len(on_))
    t0 = int(og[0]["t_ns"])
    for i in range(n):
        if int(on_[i]["flags"]) & 8:
            print("%-18s first LOST at %6.1f s of %.0f: sd heading %.1f deg, sd x %.0f mm, sd y %.0f mm; heading error then %.1f deg" %
                  (rec, (int(on_[i]["t_ns"]) - t0) / 1e9, (int(og[n - 1]["t_ns"]) - t0) / 1e9, float(on_[i]["sd_heading_deg"]),
                   float(on_[i]["sd_x_mm"]), float(on_[i]["sd_y_mm"]), wrap(float(on_[i]["heading_deg"]) - float(og[i]["heading_deg"]))))
            return
    print("%-18s never lost; sd heading at the end %.1f deg, sd x %.0f mm" % (rec, float(on_[n - 1]["sd_heading_deg"]), float(on_[n - 1]["sd_x_mm"])))


def compare(rundir, tag_a, tag_b, recs, rate_min=15.0):
    """Markdown rows, a recording to a row: the run with the first tag's build, then the second's."""
    print("| recording | s | pivots | turned deg | end err before | worst before | lost before | end err after | worst after | lost after | "
          "pivot err before | pivot err after | far valid in pivots |")
    print("|---|---|---|---|---|---|---|---|---|---|---|---|---|")
    for r in recs:
        try:
            a = analyse(rundir, tag_a, r, rate_min, False)
            b = analyse(rundir, tag_b, r, rate_min, False)
        except (OSError, KeyError, ValueError, TypeError):
            continue
        if a is None or b is None:
            continue
        ta = sum(abs(p[1]) for p in a["pivots"])
        ea = sum(abs(p[3]) for p in a["pivots"])
        eb = sum(abs(p[3]) for p in b["pivots"])
        v = ("%.0f %%" % (100.0 * b["valid"] / b["turn_frames"])) if b["turn_frames"] else "-"
        print("| %s | %.0f | %d | %.0f | %.1f | %.1f | %s | %.1f | %.1f | %s | %.0f (%.1f %%) | %.0f (%.1f %%) | %s |" %
              (r, a["s"], len(a["pivots"]), ta, a["end"], a["max"], "lost" if a["lost"] else "no", b["end"], b["max"],
               "lost" if b["lost"] else "no", ea, 100.0 * ea / ta if ta else 0.0, eb, 100.0 * eb / ta if ta else 0.0, v))


def main(argv):
    if argv and argv[0] == "--compare":
        compare(argv[1], argv[2], argv[3], argv[4:])
        return
    if argv and argv[0] == "--lost":
        for r in argv[3:]:
            first_lost(argv[1], argv[2], r)
        return
    if argv and argv[0] == "--trace":
        trace(argv[1], argv[2], argv[3], float(argv[4]), float(argv[5]))
        return
    rate = 15.0
    detail = False
    args = []
    i = 0
    while i < len(argv):
        if argv[i] == "--rate":
            rate = float(argv[i + 1])
            i += 2
        elif argv[i] == "--pivots":
            detail = True
            i += 1
        else:
            args.append(argv[i])
            i += 1
    rundir, tag, recs = args[0], args[1], args[2:]
    print("%-18s %6s %5s | %8s %8s %5s | %3s %9s %9s %6s %7s %7s | %5s %5s" %
          ("recording", "frames", "s", "end_deg", "max_deg", "lost", "piv", "sum|turn|", "sum|err|", "worst%", "net", "toofar", "valid", "used"))
    allp = []
    tot = {"piv": 0, "turn": 0.0, "err": 0.0, "tf": 0, "v": 0, "u": 0, "n": 0, "lost": 0}
    for r in recs:
        try:
            a = analyse(rundir, tag, r, rate, detail)
        except (OSError, KeyError, ValueError, TypeError):
            a = None
        if a is None:
            print("%-18s (no data)" % r)
            continue
        pv = a["pivots"]
        st = sum(abs(p[1]) for p in pv)
        se = sum(abs(p[3]) for p in pv)
        worst = max((abs(p[4]) for p in pv), default=0.0)
        vs = ("%4.0f%%" % (100.0 * a["valid"] / a["turn_frames"])) if a["turn_frames"] else "   - "
        us = ("%4.0f%%" % (100.0 * a["used"] / a["turn_frames"])) if a["turn_frames"] else "   - "
        net = sum(p[3] for p in pv)  # the pivots' errors added with their signs: what the pivots alone did to the heading
        mag = sum(p[3] * (1.0 if p[1] > 0 else -1.0) for p in pv)  # the same along each turn: > 0 turned too far, < 0 too little
        print("%-18s %6d %5.0f | %8.1f %8.1f %5s | %3d %9.0f %9.0f %6.0f %7.0f %7.0f | %5s %5s%s" %
              (r, a["frames"], a["s"], a["end"], a["max"], "LOST" if a["lost"] else "no", len(pv), st, se, worst, net, mag, vs, us,
               " (ref lost)" if a["lost_g"] else ""))
        if detail:
            for p in pv:
                print("      t=%6.1fs  turn %7.1f  nogyro %7.1f  err %6.1f deg (%5.0f%%)  frames %3d valid %3d used %3d  rate %5.0f deg/s" % p)
        tot["n"] += 1
        tot["piv"] += len(pv)
        tot["turn"] += st
        tot["err"] += se
        tot["tf"] += a["turn_frames"]
        tot["v"] += a["valid"]
        tot["u"] += a["used"]
        tot["lost"] += 1 if a["lost"] else 0
        allp.extend(pv)
    if allp:
        print("by pivot rate (deg/s):    pivots  far valid  far used  turn err (too far +)   heading err (signed, deg)")
        edges = [0, 30, 60, 100, 150, 1e9]
        for lo, hi in zip(edges[:-1], edges[1:]):
            sel = [p for p in allp if lo <= p[8] < hi]
            if not sel:
                continue
            nf = sum(p[5] for p in sel)
            along = sum(p[3] * (1.0 if p[1] > 0 else -1.0) for p in sel)
            print("  %4.0f to %4.0f %17d %8.0f%% %8.0f%% %12.1f%% %20.1f" %
                  (lo, min(hi, 999), len(sel), 100.0 * sum(p[6] for p in sel) / max(nf, 1), 100.0 * sum(p[7] for p in sel) / max(nf, 1),
                   100.0 * along / max(sum(abs(p[1]) for p in sel), 1e-9), sum(p[3] for p in sel) / len(sel)))
    if allp:
        along = sum(p[3] * (1.0 if p[1] > 0 else -1.0) for p in allp)
        turn = sum(abs(p[1]) for p in allp)
        print("all pivots: the no-gyro turns are %.1f%% of the gyro's: a scale of %.3f on them would square the totals" % (100.0 * (1.0 + along / turn), 1.0 / (1.0 + along / turn)))
    if tot["n"]:
        print("TOTAL %d recordings, %d lost; %d pivots, sum|turn| %.0f deg, sum|err| %.0f deg (%.1f%%); pivot frames %d: far valid %.0f%%, used %.0f%%" %
              (tot["n"], tot["lost"], tot["piv"], tot["turn"], tot["err"], 100.0 * tot["err"] / max(tot["turn"], 1e-9), tot["tf"],
               100.0 * tot["v"] / max(tot["tf"], 1), 100.0 * tot["u"] / max(tot["tf"], 1)))


if __name__ == "__main__":
    main(sys.argv[1:])
