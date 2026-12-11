#!/usr/bin/env python3
"""A contact sheet of frames of a recording (for looking at with the Read tool).

usage: frame_sheet.py REC_DIR OUT.png COLS SCALE T [T...]      T: seconds from the replay's first followed frame (what tools/seam_study.py prints)
       frame_sheet.py REC_DIR OUT.png COLS SCALE --abs T...    T: seconds from the recording's first frame
The label of each tile is its time and the recording's pose when OUTDIR/<rec>/seam.csv is given as SEAM_CSV in the environment.
"""
import os
import sys

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from board_truth import Recording  # noqa: E402


def main():
    rec = Recording(sys.argv[1])
    out = sys.argv[2]
    cols = int(sys.argv[3])
    scale = float(sys.argv[4])
    rest = sys.argv[5:]
    absolute = False
    if rest and rest[0] == "--abs":
        absolute = True
        rest = rest[1:]
    off = float(os.environ.get("T_OFFSET", "0"))
    tiles = []
    for ts in rest:
        t = float(ts) + off
        i = min(range(len(rec)), key=lambda k: abs(rec.t(k) - rec.t0 - t))
        _, _, o, size, _ = rec.frames[i]
        rec._bin.seek(o)
        img = cv2.imdecode(np.frombuffer(rec._bin.read(size), np.uint8), cv2.IMREAD_COLOR)
        img = cv2.resize(img, None, fx=scale, fy=scale, interpolation=cv2.INTER_AREA)
        cv2.putText(img, "%s t=%.1f" % (rec.name[-6:], rec.t(i) - rec.t0), (3, 12), cv2.FONT_HERSHEY_SIMPLEX, 0.4, (0, 255, 255), 1)
        tiles.append(img)
    while len(tiles) % cols:
        tiles.append(np.zeros_like(tiles[0]))
    rows = [np.hstack(tiles[i:i + cols]) for i in range(0, len(tiles), cols)]
    cv2.imwrite(out, np.vstack(rows))


if __name__ == "__main__":
    main()
