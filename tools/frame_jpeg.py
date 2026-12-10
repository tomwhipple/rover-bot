#!/usr/bin/env python3
"""Writes the recorded JPEG nearest each time, unchanged (for pi/slam/testdata/seam): frame_jpeg.py REC_DIR OUT_DIR T_S [T_S...]
T_S: seconds from the first frame (the replay's clock, as tools/seam_study.py prints). Files are named <rec>_<t>.jpg."""
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from board_truth import Recording  # noqa: E402

rec_dir, out = sys.argv[1], sys.argv[2]
rec = Recording(rec_dir)
os.makedirs(out, exist_ok=True)
for ts in sys.argv[3:]:
    t = float(ts)
    i = min(range(len(rec)), key=lambda k: abs(rec.t(k) - rec.t0 - t))
    _, _, off, size, _ = rec.frames[i]
    rec._bin.seek(off)
    name = "%s_%s.jpg" % (os.path.basename(rec_dir.rstrip("/"))[-6:], ts.replace(".", "p"))
    with open(os.path.join(out, name), "wb") as f:
        f.write(rec._bin.read(size))
    print(name)
