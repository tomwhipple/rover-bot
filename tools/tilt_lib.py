"""Body tilt from a roverslam recording's game rotation vector (rover-bot#123, docs/2026-12-11-tilt-stop.md).

Reads events.bin (kEvImu = 16, 20-byte payload: u8 report, u8 accuracy, u8 seq, u8 count, i16 raw[4], i64 packet_ns;
game rotation vector report 0x08, Q14, order i j k real) and gives, per sample, the body's pitch and roll relative to
the level it had at rest at the start of the run, plus the total tilt angle. Yaw-free: it uses only the world-up
vector in the sensor frame, u = (2(xz - wy), 2(yz + wx), 1 - 2(x^2 + y^2)).

Signs follow pi/slam/attitude.hpp: pitch_down positive when the nose is lower, roll_right positive when the right side
is lower, taking the sensor's x as ahead and y as left (not confirmed by the recordings). Magnitudes do not depend on it.
Read-only; numpy only.
"""
import math
import os
import struct

import numpy as np

GRV = 8
GYRO = 2
ACCEL = 1


def load_events(rec):
    """-> dict report_id -> (t_s array, values array) for the IMU reports of one recording."""
    with open(os.path.join(rec, "events.bin"), "rb") as f:
        data = f.read()
    i = 0
    out = {GRV: ([], []), GYRO: ([], []), ACCEL: ([], [])}
    n = len(data)
    while i + 16 <= n:
        t, kind, _res, ln = struct.unpack_from("<qHHI", data, i)
        i += 16
        if kind == 16 and ln == 20:
            rid = data[i]
            if rid in out:
                raw = struct.unpack_from("<4h", data, i + 4)
                if rid == GRV:
                    v = [x / 16384.0 for x in raw]
                    if abs(math.sqrt(sum(x * x for x in v)) - 1.0) <= 0.02:
                        out[rid][0].append(t / 1e9)
                        out[rid][1].append(v)
                else:
                    q = 512.0 if rid == GYRO else 256.0
                    out[rid][0].append(t / 1e9)
                    out[rid][1].append([x / q for x in raw[:3]])
        i += ln
    return {k: (np.array(a), np.array(b)) for k, (a, b) in out.items()}


def up_vectors(q):
    x, y, z, w = q[:, 0], q[:, 1], q[:, 2], q[:, 3]
    u = np.stack([2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)], axis=1)
    return u / np.linalg.norm(u, axis=1)[:, None]


def pitch_roll_of(u):
    pitch_down = -np.arctan2(u[:, 0], np.hypot(u[:, 1], u[:, 2]))
    roll_right = np.arctan2(u[:, 1], u[:, 2])
    return pitch_down, roll_right


def tilt_series(rec, ref_s=2.0):
    """-> t (s, boot), pitch_down_deg, roll_right_deg, total_deg relative to the first ref_s seconds' level."""
    d = load_events(rec)
    t, q = d[GRV]
    if len(t) < 100:
        return None
    u = up_vectors(q)
    sel = t < t[0] + ref_s
    u0 = np.median(u[sel], axis=0)
    u0 /= np.linalg.norm(u0)
    p, r = pitch_roll_of(u)
    p0, r0 = pitch_roll_of(u0[None, :])
    tot = np.degrees(np.arccos(np.clip(u @ u0, -1, 1)))
    return t, np.degrees(p - p0[0]), np.degrees(r - r0[0]), tot


def read_csv_cols(path, cols):
    """A tiny csv reader (header row, numeric columns by name) -> dict name -> np.array (nan for blanks)."""
    with open(path) as f:
        head = f.readline().strip().split(",")
        idx = {c: head.index(c) for c in cols if c in head}
        rows = [line.rstrip("\n").split(",") for line in f if line.strip()]
    out = {}
    for c, k in idx.items():
        vals = []
        for r in rows:
            try:
                vals.append(float(r[k]))
            except (ValueError, IndexError):
                vals.append(float("nan"))
        out[c] = np.array(vals)
    return out


def exceed_runs(t, x, thr):
    """Durations (s) of the stretches where |x| > thr, as (start_t, duration) pairs."""
    above = np.abs(x) > thr
    runs = []
    i = 0
    n = len(x)
    while i < n:
        if above[i]:
            j = i
            while j + 1 < n and above[j + 1]:
                j += 1
            runs.append((t[i], t[j] - t[i] + (t[1] - t[0] if n > 1 else 0)))
            i = j + 1
        else:
            i += 1
    return runs
