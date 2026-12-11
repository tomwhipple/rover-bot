"""Frames and contact sheets for the labelled floor set (rover-bot#123): the half-size colour frame of a dumped record, a tile with the patch drawn on it,
and a sheet of tiles. Needs OpenCV and numpy (robo-control's venv python). Read-only on recordings."""
from __future__ import annotations

import os
import struct

import cv2
import numpy as np


class Frames:
    """frames.idx + frames.bin of one recording, by capture time (boot ns)."""

    def __init__(self, rec_dir: str):
        self.dir = rec_dir.rstrip("/")
        idx = open(self.dir + "/frames.idx", "rb").read()
        self.index = [struct.unpack_from("<qqQII", idx, 32 * i) for i in range(len(idx) // 32)]
        self.t = np.array([x[0] for x in self.index], dtype=np.int64)
        self._bin = open(self.dir + "/frames.bin", "rb")

    def at(self, t_ns: int):
        """The decoded frame captured at t_ns (nearest), full size BGR; None when it does not decode."""
        i = int(np.argmin(np.abs(self.t - t_ns)))
        _, _, off, size, _ = self.index[i]
        self._bin.seek(off)
        return cv2.imdecode(np.frombuffer(self._bin.read(size), np.uint8), cv2.IMREAD_COLOR), abs(int(self.t[i]) - int(t_ns))

    def half(self, t_ns: int):
        img, dt = self.at(t_ns)
        if img is None:
            return None
        return cv2.resize(img, (img.shape[1] // 2, img.shape[0] // 2), interpolation=cv2.INTER_AREA)


def patch_rect(geom, r0, b0, nr=3, nb=4):
    """(x0, y0, x1, y1) in half-size pixels of the cells r0..r0+nr, b0..b0+nb."""
    x0 = geom["x0"] + b0 * geom["band_w"]
    x1 = geom["x0"] + (b0 + nb) * geom["band_w"]
    y1 = geom["h"] - geom["cell_h"] * r0
    y0 = geom["h"] - geom["cell_h"] * (r0 + nr)
    return x0, y0, x1, y1


def tile(half, rect, text, scale=1.0):
    img = half.copy()
    x0, y0, x1, y1 = rect
    cv2.rectangle(img, (x0 - 1, y0 - 1), (x1, y1), (0, 255, 255), 1)
    cv2.putText(img, text, (3, 12), cv2.FONT_HERSHEY_SIMPLEX, 0.38, (0, 255, 0), 1, cv2.LINE_AA)
    if scale != 1.0:
        img = cv2.resize(img, None, fx=scale, fy=scale, interpolation=cv2.INTER_AREA)
    return img


def sheet(tiles, cols, path):
    if not tiles:
        return
    h, w = tiles[0].shape[:2]
    rows = (len(tiles) + cols - 1) // cols
    canvas = np.zeros((rows * h, cols * w, 3), np.uint8)
    for k, t in enumerate(tiles):
        r, c = divmod(k, cols)
        canvas[r * h:(r + 1) * h, c * w:(c + 1) * w] = t
    cv2.imwrite(path, canvas)
