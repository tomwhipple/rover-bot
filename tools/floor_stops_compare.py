#!/usr/bin/env python3
"""Before and after, on the real recordings: the stand-in for the explorer's stops that a replay of the camera layer can give (rover-bot#123).

usage: floor_stops_compare.py BEFORE_DIR AFTER_DIR LOGBEFORE LOGAFTER
BEFORE_DIR and AFTER_DIR are tools/camera_stops_run.sh's OUTDIRs (one subdirectory per recording, with range.csv); LOGBEFORE and LOGAFTER are what the script
printed (tools/camera_stops.py's summary line per recording: "== REC: N drive phases; the service stopped S; the replayed rule would stop M (K of the same)").

Per recording: the service's stops, the replayed rule's stops and how many of them are the same stop as the service's (the old rule against the new), and the
no-floor rule's trigger: 3 head-centred (|pan| under 0.1 rad) sharp frames in a row (blur frames neither count nor reset) of which the layer said "model does
not describe the floor", the number of such triggers and the share of the sharp head-centred frames. Totals at the end.
"""
import os
import re
import sys


def summary(log):
    out = {}
    for ln in open(log):
        m = re.match(r"== (\S+): (\d+) drive phases; the service stopped (\d+); the replayed rule would stop (\d+) \((\d+) of the same\)", ln)
        if m:
            out[m.group(1)] = tuple(int(x) for x in m.groups()[1:])
    return out


def nofloor(path):
    streak = trig = sharp = bad = 0
    for ln in open(path):
        if not ln.startswith("F "):
            continue
        p = ln.split()
        status = " ".join(p[2:-8])
        pan = float(p[-7])
        if status.startswith("blur") or status in ("no pose", "LOST"):
            continue
        if abs(pan) >= 0.1:
            continue
        sharp += 1
        if status.startswith("model does not describe"):
            bad += 1
            streak += 1
            if streak == 3:
                trig += 1
        else:
            streak = 0
    return trig, bad, sharp


def main():
    b_dir, a_dir, b_log, a_log = sys.argv[1:5]
    sb, sa = summary(b_log), summary(a_log)
    tot = [0] * 10
    print("%-16s %5s %7s %9s | %-18s | %-18s" % ("recording", "phases", "service", "same b/a", "no-floor triggers", "no-floor share %"))
    for rec in sorted(sb):
        if rec not in sa:
            continue
        tb, bb, nb_ = nofloor(os.path.join(b_dir, rec, "range.csv"))
        ta, ba, na = nofloor(os.path.join(a_dir, rec, "range.csv"))
        print("%-16s %5d %7d %4d/%-4d | %5d -> %-5d      | %5.1f -> %5.1f" % (rec, sb[rec][0], sb[rec][1], sb[rec][3], sa[rec][3], tb, ta,
                                                                              100.0 * bb / max(nb_, 1), 100.0 * ba / max(na, 1)))
        for i, v in enumerate((sb[rec][1], sb[rec][2], sa[rec][2], sb[rec][3], sa[rec][3], tb, ta, bb, ba, nb_)):
            tot[i] += v
    print("total: service stops %d; replayed rule v1 %d (same %d), v2 %d (same %d); no-floor triggers %d -> %d; no-floor frames %d -> %d of %d sharp head-centred" %
          (tot[0], tot[1], tot[3], tot[2], tot[4], tot[5], tot[6], tot[7], tot[8], tot[9]))


if __name__ == "__main__":
    main()
