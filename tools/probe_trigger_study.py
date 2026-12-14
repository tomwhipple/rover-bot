#!/usr/bin/env python3
"""The creeping probe's trigger against labelled stops and by recording (rover-bot#123, docs/2026-12-14-probe-trigger.md).

usage: probe_trigger_study.py OUTDIR frames                 per recording and in total: frames with a foot in the body's corridor within 1 m,
                                                            and the share of them each trigger variant qualifies
       probe_trigger_study.py OUTDIR stops CENSUS.csv       the labelled stops (CENSUS: id,run,frame_s,kind,...,cls: the classes of
                                                            ~/rover-data/analysis/2026-12-11-boxed-in/data/census.csv): for each class, how many
                                                            stops the probe would have been offered at under each variant

OUTDIR is what tools/seam_study_run.sh wrote with "--floor-param model=2" (OUTDIR/<recording>/seam.csv). Computed measures only: no frame is opened.

The variants (the F row of seam.csv carries the corridor's bands_foot, bands_clear, up, tex, soft and the two verdicts):
  v1     the v1 rule (wide, nothing upright, textured above)
  v2     the floor model's "unknown, floor-like" on every foot band across the corridor, wide (seam_probe.hpp before 2026-12-14)
  v2up   v2 and at most 20 % of the feet with upright structure above (FloorLayer::foot_up)
  v2k    v2 on each of the last K frames with a foot in the corridor (K = 3), all within 1.5 s
  v2upk  v2up on each of the last K
The probe reads the LAST frame with a foot in the corridor no older than 1.5 s at the stop (explorer.hpp begin_probe), so a stop is offered
when that frame (and for the K variants the K-1 before it) qualifies. A "no floor in the picture" stop is never offered (explorer.hpp: !by_nofloor);
the stops table gives both counts: by the frames, and what the explorer would do.
"""
import csv
import os
import sys

K = 3
AGE_MS = 1500
VARIANTS = ["v1", "v2", "v2up", "v2k", "v2upk"]


def load(path):
    out = []
    with open(path) as f:
        for row in csv.reader(f):
            if row[0] != "F" or len(row) < 23 or row[2] != "used":
                continue
            bf = int(row[16])
            up = int(row[18])
            out.append(dict(ms=int(row[1]), foot_m=float(row[10]), bf=bf, bc=int(row[17]), up=up, v1=int(row[19]), soft=int(row[21]),
                            v2=int(row[22]), v2up=int(row[22]) and up * 100 <= 20 * bf))
    feet = [f for f in out if f["foot_m"] > 0]
    for i, f in enumerate(feet):  # the K variants: this and the K-1 foot frames before it, all within AGE_MS
        last = feet[max(0, i - K + 1):i + 1]
        ok = len(last) == K and f["ms"] - last[0]["ms"] <= AGE_MS
        f["v2k"] = ok and all(g["v2"] for g in last)
        f["v2upk"] = ok and all(g["v2up"] for g in last)
    return feet


def recordings(out):
    for name in sorted(os.listdir(out)):
        p = os.path.join(out, name, "seam.csv")
        if os.path.exists(p):
            yield name, p


def frames_cmd(out):
    tot = {v: 0 for v in VARIANTS}
    n_tot = 0
    print("%-18s %6s  %s" % ("recording", "feet", "  ".join("%13s" % v for v in VARIANTS)))
    for name, p in recordings(out):
        feet = [f for f in load(p) if f["foot_m"] <= 1.0]
        n = len(feet)
        c = {v: sum(1 for f in feet if f[v]) for v in VARIANTS}
        print("%-18s %6d  %s" % (name, n, "  ".join("%5d (%4.1f %%)" % (c[v], 100.0 * c[v] / max(1, n)) for v in VARIANTS)))
        n_tot += n
        for v in VARIANTS:
            tot[v] += c[v]
    print("%-18s %6d  %s" % ("TOTAL", n_tot, "  ".join("%5d (%4.1f %%)" % (tot[v], 100.0 * tot[v] / max(1, n_tot)) for v in VARIANTS)))


def stops_cmd(out, census):
    feet = {name: load(p) for name, p in recordings(out)}
    rows = list(csv.DictReader(open(census)))
    classes = sorted({r["cls"] for r in rows})
    by_frames = {c: {v: 0 for v in VARIANTS} for c in classes}
    offered = {c: {v: 0 for v in VARIANTS} for c in classes}
    n = {c: 0 for c in classes}
    have = {c: 0 for c in classes}
    missing = 0
    for r in rows:
        c = r["cls"]
        n[c] += 1
        t = int(round(float(r["frame_s"]) * 1000))
        fr = feet.get(r["run"])
        if fr is None:  # a replay of several runs joined (one service instance, the model carried): the one whose frames span the stop
            fr = next((g for g in feet.values() if g and g[0]["ms"] <= t <= g[-1]["ms"] + AGE_MS), None)
        if fr is None:
            missing += 1
            continue
        last = [f for f in fr if f["ms"] <= t + 50 and t - f["ms"] <= AGE_MS]
        if not last:
            continue
        have[c] += 1
        f = last[-1]
        for v in VARIANTS:
            if f[v]:
                by_frames[c][v] += 1
                if r["kind"] != "nofloor":
                    offered[c][v] += 1
    print("stops by class: n, with a foot frame in the corridor in the 1.5 s before the stop, then per variant the stops whose last such frame qualifies")
    print("(and, in brackets, of those the stops the explorer would offer a probe at: not a 'no floor in the picture' stop)")
    print("%-5s %4s %5s  %s" % ("class", "n", "foot", "  ".join("%11s" % v for v in VARIANTS)))
    for c in classes:
        print("%-5s %4d %5d  %s" % (c, n[c], have[c], "  ".join("%5d (%3d)" % (by_frames[c][v], offered[c][v]) for v in VARIANTS)))
    if missing:
        print("stops whose recording was not replayed: %d" % missing)


def sweep_cmd(out, census):
    """Is there any share of soft bands that tells the seam from the obstacle? For each threshold: the stops of each class whose last foot frame
    (wide, none clear) has at least that share of its corridor's feet soft, and those where each of the last K frames has."""
    feet = {name: load(p) for name, p in recordings(out)}
    rows = list(csv.DictReader(open(census)))
    classes = sorted({r["cls"] for r in rows})
    wins = []
    for r in rows:
        t = int(round(float(r["frame_s"]) * 1000))
        fr = feet.get(r["run"]) or next((g for g in feet.values() if g and g[0]["ms"] <= t <= g[-1]["ms"] + AGE_MS), None)
        last = [f for f in fr if f["ms"] <= t + 50 and t - f["ms"] <= AGE_MS] if fr else []
        wins.append((r["cls"], last))

    def share(f):
        return f["soft"] / f["bf"] if f["bf"] >= 6 and f["bc"] == 0 else -1.0

    print("soft share >= x (wide, none clear): stops of each class, last frame / each of the last %d frames" % K)
    print("%5s  %s" % ("x", "  ".join("%9s" % ("%s (%d)" % (c, sum(1 for k, _ in wins if k == c))) for c in classes)))
    for x in (0.3, 0.5, 0.6, 0.7, 0.8, 0.9, 1.0):
        cells = []
        for c in classes:
            a = sum(1 for k, w in wins if k == c and w and share(w[-1]) >= x)
            b = sum(1 for k, w in wins if k == c and len(w) >= K and all(share(f) >= x for f in w[-K:]))
            cells.append("%4d/%-4d" % (a, b))
        print("%5.1f  %s" % (x, "  ".join("%9s" % s for s in cells)))


def main():
    out, cmd = sys.argv[1], sys.argv[2]
    if cmd == "frames":
        frames_cmd(out)
    elif cmd == "stops":
        stops_cmd(out, sys.argv[3])
    elif cmd == "sweep":
        sweep_cmd(out, sys.argv[3])
    else:
        sys.exit(__doc__)


if __name__ == "__main__":
    main()
