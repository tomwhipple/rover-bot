"""Reads what the wheels were told and what the gyro said, from a roverslam recording (pi/vision/recording.hpp), for fitting the
per-side motor model (sim/fit_wheels.py, docs/2026-12-07-unequal-wheels.md).

load(dir) -> Rec with
  st_t, left, right     State's applied wheel PWM (counts, signed) at the State times (boot seconds)
  pack_v                State's pack voltage at the same times (nan where the message has none)
  gyro_t, gyro_z        the hub's yaw rate (rad/s, counter-clockwise positive, the recording's gyro_sign applied) at 100 Hz
  odom                  odom.csv as a dict of numpy columns (heading_deg, w_dps, ... at the frame rate), when it is there
"""
import math
import os
import struct
from typing import Any

import numpy as np

KIND_STATE, KIND_IMU = 1, 16


def _varint(b, i):
    v = s = 0
    while True:
        c = b[i]
        i += 1
        v |= (c & 0x7F) << s
        if not c & 0x80:
            return v, i
        s += 7


def _fields(b):
    i, out = 0, []
    while i < len(b):
        t, i = _varint(b, i)
        f, w = t >> 3, t & 7
        if w == 0:
            v, i = _varint(b, i)
        elif w == 2:
            n, i = _varint(b, i)
            v = b[i:i + n]
            i += n
        elif w == 5:
            v = struct.unpack_from("<f", b, i)[0]
            i += 4
        elif w == 1:
            v = struct.unpack_from("<d", b, i)[0]
            i += 8
        else:
            raise ValueError("wire type %d" % w)
        out.append((f, w, v))
    return out


def _state(b):
    """left_wheel, right_wheel (the 'c' value of their entry in field 3), pack_v (field 1 of the sensor list named 'pack' if any)."""
    r = {}
    for f, w, v in _fields(b):
        if w != 2 or f not in (3, 4):
            continue
        name, a, c = "", 0.0, 0.0
        for g, gw, gv in _fields(v):
            if g == 1 and gw == 2:
                name = gv.decode()
            elif g == 2 and gw == 5:
                a = gv
            elif g == 3 and gw == 5:
                c = gv
        if f == 3 and name in ("left_wheel", "right_wheel"):
            r[name] = c
        if name in ("pack", "pack_v", "battery"):
            r["pack"] = a
    return r


class Rec:
    """One recording's columns (filled in by load)."""

    path: str
    name: str
    st_t: np.ndarray
    left: np.ndarray
    right: np.ndarray
    pack_v: np.ndarray
    gyro_t: np.ndarray
    gyro_z: np.ndarray
    odom: Any


def load(path):
    path = path.rstrip("/")
    rec = Rec()
    rec.path, rec.name = path, os.path.basename(path)
    sign = 1.0
    for ln in open(path + "/meta.txt"):
        if ln.startswith("gyro_sign="):
            sign = float(ln.split("=")[1])
    data = open(path + "/events.bin", "rb").read()
    i = 0
    st_t, left, right, pack = [], [], [], []
    gt, gz = [], []
    last = [0.0, 0.0]
    while i + 16 <= len(data):
        t, kind, _r, ln = struct.unpack_from("<qHHI", data, i)
        i += 16
        pl = data[i:i + ln]
        i += ln
        if kind == KIND_STATE:
            try:
                s = _state(pl)
            except (ValueError, IndexError, struct.error):
                continue
            last[0] = s.get("left_wheel", last[0])
            last[1] = s.get("right_wheel", last[1])
            st_t.append(t / 1e9)
            left.append(last[0])
            right.append(last[1])
            pack.append(s.get("pack", math.nan))
        elif kind == KIND_IMU and ln == 20:
            rid = pl[0]
            if rid == 2:
                raw = struct.unpack_from("<4h", pl, 4)
                gt.append(t / 1e9)
                gz.append(sign * raw[2] / 512.0)
    rec.st_t, rec.left, rec.right, rec.pack_v = (np.array(x) for x in (st_t, left, right, pack))
    rec.gyro_t, rec.gyro_z = np.array(gt), np.array(gz)
    rec.odom = None
    p = path + "/odom.csv"
    if os.path.exists(p):
        rows = np.genfromtxt(p, delimiter=",", names=True)
        rec.odom = {k: rows[k] for k in (rows.dtype.names or ())}
        rec.odom["t"] = rows["t_ns"] / 1e9
    return rec
