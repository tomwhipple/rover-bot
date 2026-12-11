#!/usr/bin/env python3
"""The creeping probe's test (pi/slam/seam_probe.hpp) over replayed recordings (rover-bot#123, docs/2026-12-10-floor-seam.md).

usage: probe_study.py OUTDIR summary                  per recording: followed frames, frames with a foot in the body's corridor within 1.0 m,
                                                      of those the frames that qualify (wide, no upright structure)
       probe_study.py OUTDIR list NAME [--near M]     the qualifying frames: time from the recording's first frame, pose, range, bands
OUTDIR is what tools/seam_study_run.sh wrote (the F rows of OUTDIR/<name>/seam.csv carry bands_foot, bands_clear, up, qual as the last 4 fields).
"""
import csv
import os
import struct
import sys


def frames(path):
    out = []
    with open(path) as f:
        for row in csv.reader(f):
            if row[0] != "F" or len(row) < 20:
                continue
            out.append(dict(ms=int(row[1]), status=row[2], x=float(row[3]), y=float(row[4]), h=float(row[5]), foot_m=float(row[10]),
                            bf=int(row[16]), bc=int(row[17]), up=int(row[18]), qual=int(row[19]), tex=int(row[20]) if len(row) > 20 else 0,
                            soft=int(row[21]) if len(row) > 21 else 0, qual2=int(row[22]) if len(row) > 22 else 0))
    return frames_used(out)


def frames_used(fr):
    return [f for f in fr if f["status"] == "used"]


def t0_of(name, fr):
    p = os.path.join(os.path.expanduser("~/rover-data/recordings"), name, "frames.idx")
    if os.path.exists(p):
        with open(p, "rb") as fh:
            return struct.unpack("<q", fh.read(8))[0] // 1000000
    return fr[0]["ms"]


def main():
    out, cmd = sys.argv[1], sys.argv[2]
    if cmd == "summary":
        tot = [0, 0, 0, 0]
        for name in sorted(os.listdir(out)):
            p = os.path.join(out, name, "seam.csv")
            if not os.path.exists(p):
                continue
            fr = frames(p)
            foot = [f for f in fr if 0 < f["foot_m"] <= 1.0]
            q = [f for f in foot if f["qual"]]
            q2 = [f for f in foot if f["qual2"]]
            print("%-16s used %5d  foot in corridor within 1 m %5d  v1 rule %4d (%.1f %%)  v2 soft rule %4d (%.1f %%)" % (
                name, len(fr), len(foot), len(q), 100.0 * len(q) / max(1, len(foot)), len(q2), 100.0 * len(q2) / max(1, len(foot))))
            tot[0] += len(fr)
            tot[1] += len(foot)
            tot[2] += len(q)
            tot[3] += len(q2)
        print("%-16s used %5d  foot in corridor within 1 m %5d  v1 rule %4d (%.1f %%)  v2 soft rule %4d (%.1f %%)" % (
            "TOTAL", tot[0], tot[1], tot[2], 100.0 * tot[2] / max(1, tot[1]), tot[3], 100.0 * tot[3] / max(1, tot[1])))
    elif cmd == "list":
        name = sys.argv[3]
        near = float(sys.argv[sys.argv.index("--near") + 1]) if "--near" in sys.argv else 1.0
        fr = frames(os.path.join(out, name, "seam.csv"))
        t0 = t0_of(name, fr)
        last = -9.0
        for f in fr:
            if not f["qual2" if "--v2" in sys.argv else "qual"] or not (0 < f["foot_m"] <= near):
                continue
            t = (f["ms"] - t0) / 1000.0
            if t - last < 0.5:
                continue
            last = t
            print("t %8.2f  (boot %.1f)  pose (%.2f,%.2f)  foot %.2f m  bands %d clear %d up %d tex %d" % (
                t, f["ms"] / 1000.0, f["x"], f["y"], f["foot_m"], f["bf"], f["bc"], f["up"], f["tex"]))


if __name__ == "__main__":
    main()
