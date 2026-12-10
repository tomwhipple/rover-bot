#!/usr/bin/env python3
"""What the camera's floor model makes of one moment of a recording, in one command (rover-bot#123, docs/2026-12-10-doorway.md).

usage: floor_model_probe.py REC_DIR T [--trace-time] [--width S] [--out DIR] [--replay BIN] [--extra "slam-replay args"] [--rows N]
       needs numpy and OpenCV: robo-control's venv python; needs build/roverslam/slam-replay (make slam-replay)

REC_DIR  a service recording (frames.bin, frames.idx, meta.txt, explore-trace.csv, ...)
T        seconds. By default from the first frame of the recording (the replay's clock, the "ms" of floor.log); with --trace-time from the
         explorer trace's first row (the clock of tools/run_report.py and of the rover's log lines, about 4 s later than the first frame).

It replays the whole recording through the camera layer as the service ran it (the settings of tools/camera_stops_run.sh: no sonar certificate,
3 start frames, exposure compensation 45 %, the far floor held), because the model is learned along the way and cannot be had for one moment
alone, and with `slam-replay --floor-probe` (pi/slam/floor_probe.hpp) writes, for the frames within WIDTH seconds (default 0.5) of T, the
model's prototypes and its verdict on the cells of the nearest rows. For the frame nearest T it prints:
  - the frame's status ("used", or why the layer did not follow it: "model does not describe the floor" is the camera saying there is no floor
    it knows under the lens), the exposure gain tried, and the prototypes (y and t in quarter levels of the 0..255 luma times 4, cu and cv in
    1/256 of the brightness);
  - per cell row from the nearest: its floor distance and the share of cells that a prototype holds, and the median cell (y cu cv t) with its
    median offset from the nearest prototype, so that where a different floor begins shows as the row where the share falls;
  - per band group (left, middle, right of the picture): the follower's verdict (foot row and its distance, or clear), the cells of the nearest row
    and what separates each from the nearest prototype;
and writes OUT/probe_<ms>.png: the frame at twice the half size with each cell of the nearest rows tinted green where a prototype holds it and red
where none does, and each band's foot as a white tick. The feature values are those the follower itself saw (floor_features on the same
half-size decode), except that the exposure gain is the one found after the frame's own learning step.
"""
import argparse
import math
import os
import subprocess
import sys

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from board_truth import Recording  # noqa: E402

REPO = os.path.dirname(HERE)
FOCAL_HALF = 316.0  # px at the half-size image (632 px at 648 wide)


def run_replay(rec, probe_path, lo, hi, replay, extra, work):
    os.makedirs(work, exist_ok=True)
    cmd = [replay, rec, "--conf", os.path.join(REPO, "pi/rover.conf"), "--set", "slam_cam_mount=pan", "--map", os.path.join(work, "m.map"), "--floor",
           "--floor-param", "period_s=0.1", "--floor-param", "sonar_certifies=0", "--floor-param", "start_frames=3", "--floor-param",
           "expose_pct=45", "--floor-param", "far_confirm_m=0.75", "--floor-param", "declare_strip=1",
           "--floor-probe", probe_path, "%.3f" % lo, "%.3f" % hi, "--summary", os.path.join(work, "summary.txt")] + extra
    r = subprocess.run(cmd, stdout=subprocess.DEVNULL, stderr=subprocess.PIPE, text=True)
    if r.returncode != 0:
        sys.exit("floor_model_probe: slam-replay failed: " + r.stderr[-400:])


def parse(path):
    frames = []
    cur = None
    for ln in open(path):
        f = ln.split()
        if not f:
            continue
        if f[0] == "P":
            # P ms status words... n_protos gain
            cur = {"ms": int(f[1]), "status": " ".join(f[2:-2]), "n": int(f[-2]), "gain": int(f[-1]), "M": [], "D": {}, "B": {}, "C": {}, "G": None}
            frames.append(cur)
        elif cur is None:
            continue
        elif f[0] == "M":
            cur["M"].append(tuple(int(x) for x in f[2:]))
        elif f[0] == "G":
            cur["G"] = tuple(int(x) for x in f[1:])
        elif f[0] == "D":
            cur["D"][int(f[1])] = (int(f[2]), int(f[3]))
        elif f[0] == "B":
            cur["B"][int(f[1])] = (int(f[2]), int(f[3]), int(f[4]))
        elif f[0] == "C":
            cur["C"][(int(f[1]), int(f[2]))] = tuple(int(x) for x in f[3:])
    return frames


def band_bearing(g, b):
    w, h, bands, band_w, x0, cell_h, rows = g
    u = x0 + b * band_w + band_w / 2.0
    return math.degrees(math.atan((u - w / 2.0) / FOCAL_HALF))


def report(fr, nrows):
    g = fr["G"]
    w, h, bands, band_w, x0, cell_h, rows = g
    print("frame %.3f s after the first frame: status '%s', exposure gain %d/256, %d prototypes" % (fr["ms"] / 1000.0, fr["status"], fr["gain"], fr["n"]))
    print("prototypes (y cu cv t weight):")
    for i, m in enumerate(fr["M"]):
        print("  #%d  y %4d  cu %4d  cv %4d  t %4d  w %3d" % ((i,) + m))
    print("per cell row (nearest first): floor distance, share of the %d bands whose cell a prototype holds, median cell, median offset from nearest prototype" % bands)
    print("  row  dist_m   in%   y    cu   cv    t    |  dy  dcu  dcv   dt")
    for r in range(min(nrows, rows)):
        cells = [fr["C"][(r, b)] for b in range(bands) if (r, b) in fr["C"]]
        if not cells or r not in fr["D"]:
            continue
        a = np.array(cells)
        inn = 100.0 * a[:, 4].mean()
        med = np.median(a[:, [0, 1, 2, 3]], axis=0)
        off = np.median(a[:, [6, 7, 8, 9]], axis=0)
        print("  %3d  %5.2f  %4.0f  %4d %4d %4d %4d  | %4d %4d %4d %4d" % (r, fr["D"][r][0] / 1000.0, inn, med[0], med[1], med[2], med[3], off[0], off[1], off[2], off[3]))
    print("per band group:")
    groups = {"left": [], "middle": [], "right": []}
    for b in range(bands):
        brg = band_bearing(g, b)
        groups["left" if brg < -8 else "right" if brg > 8 else "middle"].append(b)
    for name, bs in groups.items():
        if not bs or not fr["B"]:
            continue
        st = [fr["B"][b] for b in bs if b in fr["B"]]
        feet = [s[1] for s in st if s[0] == 2]
        d = [fr["D"][f][0] / 1000.0 for f in feet if f in fr["D"]]
        near0 = [fr["C"][(0, b)] for b in bs if (0, b) in fr["C"]]
        in0 = 100.0 * np.mean([c[4] for c in near0]) if near0 else 0
        print("  %-6s bands %2d..%2d (%+.0f..%+.0f deg): foot in %d, clear %d, unknown %d; foot rows %s (nearest foot %.2f m); nearest row held %.0f %%" % (
            name, bs[0], bs[-1], band_bearing(g, bs[0]), band_bearing(g, bs[-1]), len(feet), sum(1 for s in st if s[0] == 1), sum(1 for s in st if s[0] == 0),
            ("%d..%d" % (min(feet), max(feet))) if feet else "-", min(d) if d else float("nan"), in0))
    return


def overlay(fr, image, out, nrows):
    g = fr["G"]
    w, h, bands, band_w, x0, cell_h, rows = g
    big = cv2.resize(image, (2 * w, 2 * h), interpolation=cv2.INTER_LINEAR)
    lay = big.copy()
    for r in range(min(nrows, rows)):
        for b in range(bands):
            c = fr["C"].get((r, b))
            if c is None:
                continue
            xa, xb = 2 * (x0 + b * band_w), 2 * (x0 + (b + 1) * band_w)
            ya, yb = 2 * (h - cell_h * (r + 1)), 2 * (h - cell_h * r)
            col = (0, 200, 0) if c[4] else (0, 0, 230)
            cv2.rectangle(lay, (xa, ya), (xb - 1, yb - 1), col, -1)
    big = cv2.addWeighted(lay, 0.35, big, 0.65, 0)
    for b, (st, foot, reach) in fr["B"].items():
        if st == 2 and foot >= 0:
            xa, xb = 2 * (x0 + b * band_w), 2 * (x0 + (b + 1) * band_w)
            y = 2 * (h - cell_h * foot)
            cv2.line(big, (xa, y), (xb - 1, y), (255, 255, 255), 2)
    cv2.putText(big, "%.3f s %s gain %d" % (fr["ms"] / 1000.0, fr["status"], fr["gain"]), (4, 16), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 255), 1)
    cv2.imwrite(out, big)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("rec")
    ap.add_argument("t", type=float)
    ap.add_argument("--trace-time", action="store_true")
    ap.add_argument("--width", type=float, default=0.5)
    ap.add_argument("--out", default=os.path.join(REPO, "build/floor_probe"))
    ap.add_argument("--replay", default=os.path.join(REPO, "build/roverslam/slam-replay"))
    ap.add_argument("--extra", default="")
    ap.add_argument("--rows", type=int, default=40)
    a = ap.parse_args()
    rec = Recording(a.rec)
    t = a.t
    if a.trace_time:
        tr = open(os.path.join(a.rec, "explore-trace.csv")).readlines()[1].split(",")
        t += float(tr[0]) - rec.t0
    os.makedirs(a.out, exist_ok=True)
    pf = os.path.join(a.out, "probe.txt")
    run_replay(a.rec, pf, max(0.0, t - a.width), t + a.width, a.replay, a.extra.split(), os.path.join(a.out, "work"))
    frames = parse(pf)
    if not frames:
        sys.exit("floor_model_probe: the layer dealt with no frame within %.2f s of %.2f s" % (a.width, t))
    fr = min(frames, key=lambda f: abs(f["ms"] / 1000.0 - t))
    report(fr, a.rows)
    i = int(np.argmin([abs(rec.t(k) - rec.t0 - fr["ms"] / 1000.0) for k in range(len(rec))]))
    rec._bin.seek(rec.frames[i][2])
    img = cv2.imdecode(np.frombuffer(rec._bin.read(rec.frames[i][3]), np.uint8), cv2.IMREAD_COLOR)
    half = cv2.resize(img, (fr["G"][0], fr["G"][1]), interpolation=cv2.INTER_AREA)
    out = os.path.join(a.out, "probe_%d.png" % fr["ms"])
    overlay(fr, half, out, a.rows)
    print("overlay:", out)


if __name__ == "__main__":
    main()
