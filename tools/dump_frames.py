#!/usr/bin/env python3
"""Write recording frames as JPEGs: dump_frames.py REC OUT_DIR T0 T1 [STEP] (boot seconds; every STEP-th frame, default 1).
Reads with tools/board_truth.py's Recording (the repo's frames.idx / frames.bin reader); names the files f<index>_<t>.jpg."""
import os
import sys

import cv2

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from board_truth import Recording  # noqa: E402

rec = Recording(sys.argv[1])
out = sys.argv[2]
os.makedirs(out, exist_ok=True)
t0, t1 = float(sys.argv[3]), float(sys.argv[4])
step = int(sys.argv[5]) if len(sys.argv) > 5 else 1
for i in range(len(rec)):
    t = rec.t(i)
    if t0 <= t <= t1 and i % step == 0:
        cv2.imwrite(os.path.join(out, "f%04d_%.3f.jpg" % (i, t)), rec.gray(i))
        print(i, "%.3f" % t)
