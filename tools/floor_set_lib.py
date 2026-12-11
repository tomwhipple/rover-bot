"""Shared pieces of the labelled floor set (rover-bot#123, docs/2026-12-11-floor-model.md): the reader of slam-replay's binary frame dump
(pi/slam/floor_dump.hpp), the numpy copy of the floor follower (v1) with the candidate rules, and the recording helpers.
Needs numpy and OpenCV (robo-control's venv python). Read-only on recordings."""
from __future__ import annotations

import math
import os
import struct
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

NB = 48  # kFloorBands (the array width in the dump)
NP = 6  # kFloorProtos


def read_dump(path: str):
    """-> (geometry dict, structured array of records, one per dumped frame)."""
    with open(path, "rb") as f:
        head = f.read(8 + 32 + 8)
        if head[:5] != b"FDMP2":
            raise ValueError("not a frame dump: " + path)
        R, bands, w, h, band_w, x0, cell_h, rows = struct.unpack_from("<8i", head, 8)
        focal, cx = struct.unpack_from("<2f", head, 40)
        data_off = 48
    proto = np.dtype([("q", "<i2", 6), ("w", "<i4")])
    rec = np.dtype([
        ("t_ns", "<i8"), ("status", "S24"), ("pose", "<f4", 7), ("flags", "u1"), ("gain", "<i4"), ("learned", "<i4"), ("nproto", "<i4"),
        ("protos", proto, NP), ("grey", "<i2", 2), ("state", "i1", NB), ("foot", "i1", NB), ("reach", "i1", NB),
        ("gx", "<f4", (R, NB)), ("gy", "<f4", (R, NB)), ("cell", "<i2", (4, R, NB)),
    ])
    raw = np.fromfile(path, dtype=np.uint8, offset=data_off)
    n = raw.size // rec.itemsize
    arr = np.frombuffer(raw[: n * rec.itemsize].tobytes(), dtype=rec)
    geom = dict(R=R, bands=bands, w=w, h=h, band_w=band_w, x0=x0, cell_h=cell_h, rows=rows, focal=focal, cx=cx)
    return geom, arr


def status_str(rec) -> str:
    return rec["status"].decode("ascii", "replace").rstrip("\x00")


# ---- the v1 model's verdicts, as a numpy copy of pi/slam/floor_follower.hpp (floor_follow, the fast form) ----

V1 = dict(in_y=48, in_y_dark=80, in_c=32, in_t=24, step_y=20, step_y_dark=28, step_c=12, step_t=24, drift_y=100, drift_c=40, drift_t=80,
          persist_win=4, persist_need=3, ref_shift=1)


def protos_of(rec, full: bool = False) -> np.ndarray:
    """(n, 4) int array y cu cv t of the model in this record ((n, 6) with the grey estimate gu gv when full)."""
    n = int(rec["nproto"])
    a = np.array([rec["protos"]["q"][i] for i in range(n)], dtype=np.int32).reshape(n, 6)
    return a if full else a[:, :4]


def in_model(y, cu, cv, t, P, prm=V1):
    """Cell arrays of any shape; P (n,4). True where a prototype holds the cell (floor_in_proto)."""
    out = np.zeros(y.shape, dtype=bool)
    for q in P:
        dy = y - q[0]
        ok = (np.where(dy >= 0, dy <= prm["in_y"], -dy <= prm["in_y_dark"])) & (np.abs(cu - q[1]) <= prm["in_c"]) & (np.abs(cv - q[2]) <= prm["in_c"]) & (t - q[3] <= prm["in_t"])
        out |= ok
    return out


def with_gain(cells, gain256):
    """The cells after the exposure compensation the layer applied (floor_apply_gain: y and t divided by gain/256)."""
    if gain256 == 256 or gain256 <= 0:
        return cells.astype(np.int32)
    c = cells.astype(np.int32).copy()
    c[0] = c[0] * 256 // gain256
    c[3] = c[3] * 256 // gain256
    return c


def follow(cells, P, prm=V1, in_override=None, rows=None):
    """The follower on cells (4, R, B) int: returns (floor_like (R,B) bool, foot (B,) int -1 none, reach (B,)). Same arithmetic as floor_follow.
    in_override: a (R,B) bool of cells to count as in the model (a candidate's rule), or None for the prototypes' own."""
    c = cells.astype(np.int32)
    Y, CU, CV, T = c[0], c[1], c[2], c[3]
    R, B = Y.shape
    if rows is not None:
        R = rows
    inm = in_model(Y, CU, CV, T, P, prm) if in_override is None else in_override
    # starting prototype per band: nearest to row 0 by |dy| + 2(|dcu| + |dcv|)
    d = np.abs(Y[0][:, None] - P[None, :, 0]) + 2 * (np.abs(CU[0][:, None] - P[None, :, 1]) + np.abs(CV[0][:, None] - P[None, :, 2]))
    bi = np.argmin(d, axis=1)
    q0 = P[bi]
    ry, rcu, rcv, rt = (q0[:, 0].copy(), q0[:, 1].copy(), q0[:, 2].copy(), q0[:, 3].copy())
    fl = np.zeros((R, B), dtype=bool)
    sh = prm["ref_shift"]
    for r in range(R):
        y, cu, cv, t = Y[r], CU[r], CV[r], T[r]
        dy = y - ry
        yok = np.where(dy >= 0, dy <= prm["step_y"], -dy <= prm["step_y_dark"])
        step = (np.abs(cu - rcu) <= prm["step_c"]) & (np.abs(cv - rcv) <= prm["step_c"]) & yok & (t - rt <= prm["step_t"])
        drift = (np.abs(y - q0[:, 0]) <= prm["drift_y"]) & (np.abs(cu - q0[:, 1]) <= prm["drift_c"]) & (np.abs(cv - q0[:, 2]) <= prm["drift_c"]) & (t - q0[:, 3] <= prm["drift_t"])
        like = inm[r] | (step & drift)
        fl[r] = like
        ry = ry + np.where(like, (y - ry) >> sh, 0)
        rcu = rcu + np.where(like, (cu - rcu) >> sh, 0)
        rcv = rcv + np.where(like, (cv - rcv) >> sh, 0)
        rt = rt + np.where(like, (t - rt) >> sh, 0)
    foot = -np.ones(B, dtype=np.int32)
    win, need = prm["persist_win"], prm["persist_need"]
    for r in range(0, R - win + 1):
        cnt = (~fl[r:r + win]).sum(axis=0)
        hit = (~fl[r]) & (cnt >= need) & (foot < 0)
        foot = np.where(hit, r, foot)
    reach = np.where(foot >= 0, foot, R)
    return fl, foot, reach


# ---- the recording ----

def load_trace(rec_dir: str):
    """explore-trace.csv as a dict of numpy columns (empty dict when none)."""
    p = os.path.join(rec_dir, "explore-trace.csv")
    if not os.path.exists(p):
        return {}
    lines = open(p).read().splitlines()
    cols = lines[0].split(",")
    rows = [ln.split(",") for ln in lines[1:] if ln]
    out = {}
    for i, c in enumerate(cols):
        try:
            out[c] = np.array([float(r[i]) if i < len(r) and r[i] != "" else math.nan for r in rows])
        except ValueError:
            out[c] = np.array([r[i] if i < len(r) else "" for r in rows])
    return out


def stop_events(rec_dir: str):
    """[(boot_seconds_of_the_stop_frame, stop_by, range_cm, bearing_deg)] for each rise of stop_n in the trace."""
    tr = load_trace(rec_dir)
    if not tr or "stop_n" not in tr:
        return []
    out = []
    prev = 0
    for i in range(len(tr["stop_n"])):
        n = int(tr["stop_n"][i])
        if n > prev:
            out.append((float(tr["stop_frame_ms"][i]) / 1000.0, str(tr["stop_by"][i]), float(tr["stop_range_cm"][i]), float(tr["stop_bearing"][i])))
        prev = n
    return out


def meta_of(rec_dir: str) -> dict:
    m = {}
    for ln in open(os.path.join(rec_dir, "meta.txt")):
        if "=" in ln:
            k, v = ln.rstrip("\n").split("=", 1)
            m[k] = v
    return m
