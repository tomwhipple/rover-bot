#!/usr/bin/env python3
"""How exploring runs end, and what the stops of the runs that end "no leg could be driven" were (rover-bot#159 Next 2, docs/2026-12-14-probe-trigger.md).

usage: blocked_runs.py REC_ROOT DAY... [--replay OUTDIR] [--census CENSUS.csv]
  REC_ROOT   the recordings (~/rover-data/recordings); DAY a prefix such as 20261212
  --replay   what tools/seam_study_run.sh wrote with "--floor-param model=2": each camera stop of a blocked run is looked up at its frame
             (stop_frame_ms in explore-trace.csv): "v2 floor end" (model v2 follows the frame and finds a floor end within 0.75 m of the lens),
             "v2 clear" (follows it with no floor end that near: the stop would not be made by that frame), "no floor" (still not described)
  --census   the labelled stops of 2026-12-11 (~/rover-data/analysis/2026-12-11-boxed-in/data/census.csv): for each blocked run, its stops by class
             (a real obstacle, d the desk foot: an obstacle; b the hallway's carpet, g plain carpet refused, c sun, f the blind strip after a turn: not)
Exploring runs only (not go-home runs, not hand drives); a run a person or a request stopped is counted apart. Computed measures only.
"""
import collections
import csv
import os
import sys


def kv(path):
    d = {}
    for line in open(path):
        if "=" in line:
            k, v = line.rstrip("\n").split("=", 1)
            d.setdefault(k, v)
    return d


def stops(path):
    out, last = [], 0
    for r in csv.DictReader(open(path)):
        n = int(r["stop_n"] or 0)
        if n != last:
            out.append(dict(by=r["stop_by"], cm=float(r["stop_range_cm"] or 0), ms=int(r["stop_frame_ms"] or 0)))
            last = n
    return out


def replay_rows(path):
    rows = []
    for row in csv.reader(open(path)):
        if row[0] == "F" and row[2] == "used":
            rows.append((int(row[1]), float(row[10])))
    return rows


def judge(rows, ms):
    best = min(rows, key=lambda r: abs(r[0] - ms)) if rows else None
    if best is None or abs(best[0] - ms) > 70:
        return "no floor"
    return "v2 floor end" if 0 < best[1] <= 0.75 else "v2 clear"


def main():
    args = sys.argv[1:]
    replay = args[args.index("--replay") + 1] if "--replay" in args else None
    census = args[args.index("--census") + 1] if "--census" in args else None
    flags = {"--replay", "--census"}
    pos = [a for i, a in enumerate(args) if a not in flags and (i == 0 or args[i - 1] not in flags)]
    root, days = pos[0], pos[1:]
    labels = collections.defaultdict(list)
    if census:
        for r in csv.DictReader(open(census)):
            labels[r["run"]].append(r["cls"])
    for day in days:
        ends = collections.Counter()
        blocked = []
        for name in sorted(os.listdir(root)):
            p = os.path.join(root, name)
            if not name.startswith(day) or not os.path.exists(os.path.join(p, "run.txt")):
                continue
            m = kv(os.path.join(p, "run.txt"))
            if m.get("started_by") != "MapCommand" or m.get("home_run_mode") == "home" or "way home" in m.get("end_text", ""):
                continue
            t = m.get("end_text", "")
            k = ("blocked: no leg could be driven" if "no leg could be driven" in t else "uncertified floor" if "could not certify" in t else
                 "time limit" if t.startswith("time limit") else "stopped by a person or request" if t.startswith("stopped") else t[:40])
            ends[k] += 1
            if k.startswith("blocked"):
                blocked.append((name, m))
        n = sum(ends.values())
        decided = n - ends["stopped by a person or request"]
        print("%s: %d exploring runs; %s" % (day, n, ", ".join("%s %d" % (k, v) for k, v in ends.most_common())))
        print("  blocked: no leg could be driven: %d of %d runs not stopped by a person (%.0f %%)" % (
            ends["blocked: no leg could be driven"], decided, 100.0 * ends["blocked: no leg could be driven"] / max(1, decided)))
        for name, m in blocked:
            st = stops(os.path.join(root, name, "explore-trace.csv"))
            line = "    %s  %4.0f s %5.1f m  stops %2d (no floor %s)" % (name, float(m.get("run_seconds", 0)), float(m.get("path_m", 0)), len(st),
                                                                         m.get("camera_nofloor_stops", "?"))
            if "marks_lifted" in m:  # (runs from #159's fix on: the marks frames lifted, the no-floor faces it started with)
                line += "  marks lifted %s, faces carried %s" % (m["marks_lifted"], m.get("faces_carried", "?"))
            if replay and os.path.exists(os.path.join(replay, name, "seam.csv")):
                rows = replay_rows(os.path.join(replay, name, "seam.csv"))
                c = collections.Counter(judge(rows, s["ms"]) for s in st if s["by"] == "camera")
                line += "  replay v2: floor end %d, clear %d, no floor %d" % (c["v2 floor end"], c["v2 clear"], c["no floor"])
            if name in labels:
                c = collections.Counter(labels[name])
                obst = c["a"] + c["d"]
                line += "  labels: obstacle %d, not %d (%s); last 3: %s" % (obst, len(labels[name]) - obst, " ".join("%s %d" % kv_ for kv_ in sorted(c.items())),
                                                                       "".join(labels[name][-3:]))
            print(line)


if __name__ == "__main__":
    main()
