#!/usr/bin/env python3
"""The camera's pitch and roll against pan from the vertical lines of the scene, as input for `pan_mount_fit_cli`.

    pan_mount_vertical_samples.py VPOOL.json DET_DIR > samples.csv

VPOOL.json is `~/rover-data/maps/2026-12-06/board-truth/det/vpool.json`: per recording and pan bin the pooled vertical
vanishing point (`board_truth.py vertical`: the camera's pitch and roll against gravity, independent of the board and the
tag), with the number of line inliers. DET_DIR holds `floor-*.json` (`board_truth.py detect`) whose frames give the pans
that fell in each bin: a bin's pan is their mean. Output, one line per bin: `recording pan_deg pitch_down_deg roll_deg
nan inliers` (no heading: a vertical line gives none). Standard library only.
"""
from __future__ import annotations

import json
import sys


def main() -> None:
    vpool = json.load(open(sys.argv[1]))
    det_dir = sys.argv[2]
    for rec, bins in vpool.items():
        det = json.load(open("%s/%s.json" % (det_dir, rec)))
        pans = [r["pan"] for r in det["frames"]]
        for b in bins:
            lo, hi = b["bin"]
            in_bin = [p for p in pans if lo <= p < hi]
            pan = sum(in_bin) / len(in_bin) if in_bin else 0.5 * (lo + hi)
            print("%s %.3f %.4f %.4f nan %d" % (rec, pan, b["pitch"], b["roll"], b["n"]))


if __name__ == "__main__":
    main()
