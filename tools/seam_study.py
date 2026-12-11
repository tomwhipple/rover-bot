#!/usr/bin/env python3
"""The seam classifier's evidence over replayed recordings (rover-bot#123, docs/2026-12-10-floor-seam.md).

usage: seam_study.py OUTDIR summary             one line per recording: frames, frames with candidate lines, seams found, seams in the corridor
       seam_study.py OUTDIR list NAME [--all]  the frames of a recording with a seam in them (or with candidates, with --all), with the numbers
OUTDIR is what tools/seam_study_run.sh wrote (OUTDIR/<name>/seam.csv).
"""
import csv
import os
import struct
import sys

WHY = [(1, "line"), (2, "farmodel"), (4, "beyond"), (8, "texture"), (16, "edges"), (32, "view")]


def why_str(w):
    return "+".join(n for b, n in WHY if w & b) or "-"


def load(path):
    frames = []
    cur = None
    with open(path) as f:
        for row in csv.reader(f):
            if row[0] == "F":
                cur = dict(ms=int(row[1]), status=row[2], x=float(row[3]), y=float(row[4]), h=float(row[5]), pan=float(row[6]), n_foot=int(row[7]),
                           n_cand=int(row[8]), n_seam=int(row[9]), corr_m=float(row[10]), corr_band=int(row[11]), corr_is_seam=int(row[12]),
                           corr_seam=int(row[13]), seam_m=float(row[14]), corr_seam_m=float(row[15]), cands=[])
                frames.append(cur)
            elif row[0] == "C" and cur is not None:
                cur["cands"].append(dict(i=int(row[2]), b0=int(row[3]), b1=int(row[4]), n_in=int(row[5]), n_cand=int(row[6]), a=float(row[7]),
                                         b=float(row[8]), rms=float(row[9]), span=float(row[10]), xmin=float(row[11]), xmax=float(row[12]),
                                         far_y=int(row[13]), far_cu=int(row[14]), far_cv=int(row[15]), far_t=int(row[16]), far_share=int(row[17]),
                                         beyond=float(row[18]), beyond_share=int(row[19]), edge_share=int(row[20]), near_t=int(row[21]),
                                         why=int(row[22]), seam=int(row[23]), aniso=int(row[24]) if len(row) > 24 else 0))
    return frames


def main():
    out = sys.argv[1]
    cmd = sys.argv[2]
    if cmd == "summary":
        tot = [0, 0, 0, 0, 0]
        for name in sorted(os.listdir(out)):
            p = os.path.join(out, name, "seam.csv")
            if not os.path.exists(p):
                continue
            fr = load(p)
            n_c = sum(1 for f in fr if f["cands"])
            n_s = sum(1 for f in fr if f["n_seam"] > 0)
            n_cs = sum(1 for f in fr if f["corr_seam"] > 0)
            n_cf = sum(1 for f in fr if f["corr_is_seam"] > 0)
            print("%-16s frames %5d  with candidate line %4d  with seam %4d  seam in corridor %4d  nearest corridor foot is seam %4d" % (name, len(fr), n_c, n_s, n_cs, n_cf))
            for i, v in enumerate((len(fr), n_c, n_s, n_cs, n_cf)):
                tot[i] += v
        print("%-16s frames %5d  with candidate line %4d  with seam %4d  seam in corridor %4d  nearest corridor foot is seam %4d" % tuple(["TOTAL"] + tot))
    elif cmd == "table":  # the evidence table: foot bands classed obstacle and seam, per recording
        print("| recording | used frames | foot bands | of them seam | frames with a seam | in the corridor | nearest seam in the corridor (m) |")
        print("|---|---|---|---|---|---|---|")
        tot = [0, 0, 0, 0, 0]
        for name in sorted(os.listdir(out)):
            p = os.path.join(out, name, "seam.csv")
            if not os.path.exists(p):
                continue
            fr = [f for f in load(p) if f["status"] == "used"]
            feet = sum(f["n_foot"] for f in fr)
            sb = sum(f["n_seam"] for f in fr)
            nf = sum(1 for f in fr if f["n_seam"] > 0)
            nc = sum(1 for f in fr if f["corr_seam"] > 0)
            near = min([f["corr_seam_m"] for f in fr if f["corr_seam"] > 0 and f["corr_seam_m"] > 0] or [0])
            print("| %s | %d | %d | %d | %d | %d | %s |" % (name, len(fr), feet, sb, nf, nc, "%.2f" % near if near else "-"))
            for i, v in enumerate((len(fr), feet, sb, nf, nc)):
                tot[i] += v
        print("| **total** | %d | %d | %d | %d | %d | |" % tuple(tot))
    elif cmd == "list":
        name = sys.argv[3]
        allc = "--all" in sys.argv
        fr = load(os.path.join(out, name, "seam.csv"))
        t0 = fr[0]["ms"]
        rec = os.path.join(os.path.expanduser("~/rover-data/recordings"), name, "frames.idx")
        if os.path.exists(rec):  # seconds from the recording's first frame (what tools/frame_sheet.py takes)
            with open(rec, "rb") as fh:
                t0 = struct.unpack("<q", fh.read(8))[0] // 1000000
        for f in fr:
            if not (f["cands"] if allc else f["n_seam"] > 0):
                continue
            print("t %7.2f pose (%.2f,%.2f,%.0fdeg) status %s feet %d seam_bands %d corr_foot %.2f is_seam %d corr_seam %d seam_m %.2f" % (
                (f["ms"] - t0) / 1000.0, f["x"], f["y"], f["h"] * 57.3, f["status"], f["n_foot"], f["n_seam"], f["corr_m"], f["corr_is_seam"], f["corr_seam"], f["seam_m"]))
            for c in f["cands"]:
                print("    cand b%d-%d in %d/%d b=%+.2f rms %.3f span %.2f x %.2f-%.2f far(y%d cu%d cv%d t%d share%d) near_t %d beyond %.2f (%d%%) edge %d%% aniso %d why %s %s" % (
                    c["b0"], c["b1"], c["n_in"], c["n_cand"], c["b"], c["rms"], c["span"], c["xmin"], c["xmax"], c["far_y"], c["far_cu"], c["far_cv"], c["far_t"],
                    c["far_share"], c["near_t"], c["beyond"], c["beyond_share"], c["edge_share"], c["aniso"], why_str(c["why"]), "SEAM" if c["seam"] else ""))


if __name__ == "__main__":
    main()
