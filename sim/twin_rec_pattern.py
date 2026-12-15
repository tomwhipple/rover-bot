#!/usr/bin/env python3
"""A twin recording (DIR/rec: frames.bin, frames.idx, events.bin, meta.txt, odom.csv; simulator pictures only) written again with its
pictures changed, to say what part of the picture the front end's floor fit reads short on:

    twin_rec_pattern.py SRC_REC OUT_REC MODE [FIXED_STD]

MODE  copy      decode and encode again, nothing changed (the control: a second JPEG generation)
      nofixed   the fixed pattern of sim/rover_twin.py's Encoder (`--image-fixed`, FIXED_STD grey levels, default 2.3) taken out of every
                picture again (its generator is the Encoder's: default_rng(1234), smoothed [1 2 1] / 4, scaled to the std)
      static    only the static part: the same picture on every frame (frame 0 repeated; the front end then sees a floor that does not move)
Prints the pattern's own numbers. Written for rover-bot#226; not part of the rover."""
import os
import shutil
import struct
import sys

import cv2
import numpy as np


def pattern(shape, fixed):
    p = np.random.default_rng(1234).normal(0.0, fixed, shape).astype(np.float32)
    for ax in (0, 1):
        p = (np.roll(p, 1, ax) + 2.0 * p + np.roll(p, -1, ax)) / 4.0
    return p * (fixed / max(float(p.std()), 1e-6))


def main():
    src, out, mode = sys.argv[1], sys.argv[2], sys.argv[3]
    fixed = float(sys.argv[4]) if len(sys.argv) > 4 else 2.3
    os.makedirs(out, exist_ok=False)
    for name in ("events.bin", "meta.txt", "odom.csv"):
        shutil.copy(os.path.join(src, name), os.path.join(out, name))
    idx = open(os.path.join(src, "frames.idx"), "rb").read()
    data = open(os.path.join(src, "frames.bin"), "rb").read()
    n = len(idx) // 32
    pat = None
    first = None
    new_idx = bytearray()
    new_bin = bytearray()
    for i in range(n):
        t_boot, t_wall, off, size = struct.unpack("<QQQQ", idx[32 * i:32 * i + 32])
        decoded = cv2.imdecode(np.frombuffer(data[off:off + size], np.uint8), cv2.IMREAD_GRAYSCALE)
        if decoded is None:
            raise SystemExit("frame %d does not decode" % i)
        img = decoded.astype(np.float32)
        if pat is None:
            pat = pattern(img.shape, fixed)
            print("pattern std %.2f, picture %d x %d, frames %d" % (pat.std(), img.shape[1], img.shape[0], n))
        if mode == "nofixed":
            img = img - pat
        elif mode.startswith("keep="):  # keep=S: the pattern left at S grey levels of the 2.3 it was recorded with
            img = img - pat * (1.0 - float(mode[5:]) / fixed)
        elif mode == "static":
            if first is None:
                first = img
            img = first
        ok, enc = cv2.imencode(".jpg", np.clip(img, 0, 255).astype(np.uint8), [cv2.IMWRITE_JPEG_QUALITY, 80])
        b = enc.tobytes()
        new_idx += struct.pack("<QQQQ", t_boot, t_wall, len(new_bin), len(b))
        new_bin += b
    open(os.path.join(out, "frames.bin"), "wb").write(bytes(new_bin))
    open(os.path.join(out, "frames.idx"), "wb").write(bytes(new_idx))
    print("wrote", out, mode)


main()
