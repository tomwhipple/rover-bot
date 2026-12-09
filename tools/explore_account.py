#!/usr/bin/env python3
"""Where a camera-only exploring run's time goes (rover-bot#123, docs/2026-12-08-camera-explore-rate.md).

usage: python3 -I tools/explore_account.py RUN_DIR [RUN_DIR ...]
RUN_DIR holds trace.csv and roverslam.log (sim/explore_run.py's output: build/x/seed/<run name>/).
Prints, per run: seconds in each explorer phase, legs and what ended them (counted from the log's notes), the lengths of the legs
driven, frontiers given up, and the share of the run spent standing (settle, sweep, post) against driving.
"""
import csv
import os
import re
import sys
from collections import Counter

# (label, regex on a log line). A line is counted under the first label that matches.
NOTES = [
    ("leg planned", r"explore: leg [0-9.]+ m to heading"),
    ("looking at frontier", r"explore: looking at the frontier from here"),
    ("frontier given up (3 looks)", r"could not settle the frontier after three looks"),
    ("camera range stop", r"camera stop: nearest floor end|camera range [0-9]+ cm: stopped"),
    ("camera cannot vouch (leg ended)", r"the camera could not vouch"),
    ("blocked at cap / stuck", r"blocked|STUCK|stuck"),
    ("hit rule", r"hit "),
    ("pivot did not reach", r"turn did not reach"),
    ("broke away", r"broke away"),
    ("UNCERTAIN revisit", r"UNCERTAIN"),
    ("lost", r"LOST|lost"),
]


def find(run_dir):
    for root, _dirs, files in os.walk(run_dir):
        if "trace.csv" in files:
            return root
    return None


def account(run_dir):
    d = find(run_dir)
    if d is None:
        print("%s: no trace.csv" % run_dir)
        return
    rows = list(csv.DictReader(open(os.path.join(d, "trace.csv"))))
    phase_s = Counter()
    legs_m = []
    prev = None
    t_first = float(rows[0]["t_s"]) if rows else 0.0
    t_last = t_first
    path = 0.0
    px = py = None
    leg_start = None
    for r in rows:
        t = float(r["t_s"])
        if prev is not None:
            phase_s[prev["phase"]] += t - float(prev["t_s"])
        if prev is not None and prev["phase"] == "drive" and r["phase"] != "drive" and leg_start is not None:
            legs_m.append(((float(r["x"]) - leg_start[0]) ** 2 + (float(r["y"]) - leg_start[1]) ** 2) ** 0.5)
            leg_start = None
        if r["phase"] == "drive" and (prev is None or prev["phase"] != "drive"):
            leg_start = (float(r["x"]), float(r["y"]))
        x, y = float(r["x"]), float(r["y"])
        if px is not None and ((x - px) ** 2 + (y - py) ** 2) ** 0.5 < 0.5:
            path += ((x - px) ** 2 + (y - py) ** 2) ** 0.5
        px, py = x, y
        prev = r
        t_last = t
    total = t_last - t_first
    print("== %s: %.0f s of trace, path %.2f m" % (d, total, path))
    stand = sum(phase_s[p] for p in ("settle", "sweep", "post"))
    for p in ("taking", "settle", "sweep", "post", "plan", "turn", "drive", "backoff", "finish"):
        if phase_s[p] > 0:
            print("   %-8s %6.1f s %5.1f %%" % (p, phase_s[p], 100 * phase_s[p] / total if total else 0))
    print("   standing at stations (settle+sweep+post): %.1f s = %.0f %%; driving %.1f s = %.0f %%" %
          (stand, 100 * stand / total if total else 0, phase_s["drive"], 100 * phase_s["drive"] / total if total else 0))
    if legs_m:
        legs_m.sort()
        print("   legs driven %d, mean %.2f m, median %.2f m, max %.2f m; under 0.2 m: %d" %
              (len(legs_m), sum(legs_m) / len(legs_m), legs_m[len(legs_m) // 2], legs_m[-1], sum(1 for m in legs_m if m < 0.2)))
    log = os.path.join(d, "roverslam.log")
    cnt = Counter()
    ends = []
    if os.path.exists(log):
        for line in open(log, errors="replace"):
            if "explore:" not in line:
                continue
            for label, rx in NOTES:
                if re.search(rx, line):
                    cnt[label] += 1
                    break
            if "explore: ended" in line or "explore: finishing" in line:
                ends.append(line.strip()[:200])
    for label, _ in NOTES:
        if cnt[label]:
            print("   %-34s %d" % (label, cnt[label]))
    for e in ends:
        print("   " + e)


if __name__ == "__main__":
    for a in sys.argv[1:]:
        account(a)
