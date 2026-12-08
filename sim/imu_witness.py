"""The IMU as a witness of motion: loading a recording's IMU and drive state, and the window features (rover-bot#42,
docs/2026-12-07-imu-motion-witness.md). Analysis only; the Pi's cheap version of the chosen feature is pi/slam/imu_witness.hpp.

load(dir) -> Rec: the accelerometer (report 1, about 125 Hz), the gyro (report 2, 100 Hz) with sample times rebuilt from the hub's
sequence numbers (the packet stamps jitter by the 4 ms poll), the State's wheel PWM, head position and pack voltage, and the
reader's restarts. Needs numpy only; the figures are in imu_witness_study.py.
"""
import math
import os
import struct
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Tuple

import numpy as np

KIND_STATE, KIND_INTENT, KIND_IMU, KIND_RESTART = 1, 2, 16, 17
REPORT_ACCEL, REPORT_GYRO, REPORT_GRV = 1, 2, 8
QPOINT = {REPORT_ACCEL: 256.0, REPORT_GYRO: 512.0, REPORT_GRV: 16384.0}
NOMINAL_S = {REPORT_ACCEL: 0.008, REPORT_GYRO: 0.010, REPORT_GRV: 0.010}


def _varint(b: bytes, i: int) -> Tuple[int, int]:
    v = s = 0
    while True:
        c = b[i]
        i += 1
        v |= (c & 0x7F) << s
        if not c & 0x80:
            return v, i
        s += 7


def _fields(b: bytes) -> List[Tuple[int, int, object]]:
    i = 0
    out: List[Tuple[int, int, object]] = []
    while i < len(b):
        t, i = _varint(b, i)
        f, w = t >> 3, t & 7
        v: object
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


def parse_state(b: bytes) -> Dict[str, float]:
    """left, right (applied PWM counts), pan (head, degrees, actual), pack (volts) of a State message; what is absent is left out."""
    r: Dict[str, float] = {}
    for f, w, v in _fields(b):
        if w != 2 or f not in (3, 4) or not isinstance(v, bytes):
            continue
        name = ""
        vals: Dict[int, float] = {}
        for g, gw, gv in _fields(v):
            if g == 1 and gw == 2 and isinstance(gv, bytes):
                name = gv.decode()
            elif gw == 5 and isinstance(gv, float):
                vals[g] = gv
        if f == 3 and name in ("left_wheel", "right_wheel", "pan"):
            r[{"left_wheel": "left", "right_wheel": "right", "pan": "pan"}[name]] = vals.get(3, 0.0)
        if f == 4 and name == "pack":
            r["pack"] = vals.get(2, math.nan)
    return r


@dataclass
class Series:
    """One report's samples: time (boot s, rebuilt), values (n x k), and the segment each belongs to (a restart or a long gap starts one)."""
    t: np.ndarray
    v: np.ndarray
    seg: np.ndarray
    rate_hz: float


@dataclass
class Rec:
    name: str = ""
    path: str = ""
    accel: Optional[Series] = None
    gyro: Optional[Series] = None
    st_t: np.ndarray = field(default_factory=lambda: np.zeros(0))
    left: np.ndarray = field(default_factory=lambda: np.zeros(0))
    right: np.ndarray = field(default_factory=lambda: np.zeros(0))
    pan: np.ndarray = field(default_factory=lambda: np.zeros(0))
    pack: np.ndarray = field(default_factory=lambda: np.zeros(0))
    restarts_t: np.ndarray = field(default_factory=lambda: np.zeros(0))
    started_wall_s: float = 0.0
    started_boot_s: float = 0.0
    imu_dev: str = ""
    gyro_sign: float = 1.0
    odom: Optional[Dict[str, np.ndarray]] = None


def rebuild_times(t_ns: np.ndarray, seq: np.ndarray, interval_s: float, block: int = 200) -> Tuple[np.ndarray, np.ndarray]:
    """Sample times from sequence numbers: the hub numbers its samples, so within a stretch without a restart the n-th sample is at
    a + b n; a least-squares line over blocks of `block` samples removes the poll jitter (the stamps are when a packet was READ).
    Returns (times in s, segment number). A new segment starts where the sequence cannot be reconciled with the clock (a restart:
    the numbering begins again) or after a gap of over 0.25 s."""
    n = len(t_ns)
    if n == 0:
        return np.zeros(0), np.zeros(0, dtype=np.int64)
    t = t_ns.astype(np.float64) / 1e9
    idx = np.zeros(n)
    seg = np.zeros(n, dtype=np.int64)
    cur = 0
    for i in range(1, n):
        dt = t[i] - t[i - 1]
        expect = dt / interval_s
        d = (int(seq[i]) - int(seq[i - 1])) % 256
        k = max(0, int(round((expect - d) / 256.0)))
        dn = d + 256 * k
        if dn < 1 or abs(dt - dn * interval_s) > 0.05 or dt > 0.25:
            cur += 1
            dn = max(1, int(round(expect)))
        idx[i] = idx[i - 1] + dn
        seg[i] = cur
    out = t.copy()
    for s in np.unique(seg):
        m = np.nonzero(seg == s)[0]
        for a in range(0, len(m), block):
            b = m[a:a + block]
            if len(b) < 8:
                continue
            p = np.polyfit(idx[b], t[b], 1)
            out[b] = np.polyval(p, idx[b])
    return out, seg


def load(path: str, odom_dir: Optional[str] = None) -> Rec:
    """A recording's IMU and State; the filter's odom.csv (slam-replay --odom) from odom_dir/<name>.csv when given, else the recording's own."""
    path = path.rstrip("/")
    rec = Rec(name=os.path.basename(path), path=path)
    for ln in open(path + "/meta.txt"):
        k, _, v = ln.strip().partition("=")
        if k == "gyro_sign":
            rec.gyro_sign = float(v)
        elif k == "started_wall_ns":
            rec.started_wall_s = int(v) / 1e9
        elif k == "started_boot_ns":
            rec.started_boot_s = int(v) / 1e9
        elif k == "imu_dev":
            rec.imu_dev = v
    data = open(path + "/events.bin", "rb").read()
    raw: Dict[int, List[Tuple[int, int, int, int, int, int]]] = {REPORT_ACCEL: [], REPORT_GYRO: []}
    st: List[Tuple[float, float, float, float, float]] = []
    last = [0.0, 0.0, 0.0, math.nan]
    restarts: List[float] = []
    i = 0
    while i + 16 <= len(data):
        t, kind, _r, ln = struct.unpack_from("<qHHI", data, i)
        i += 16
        pl = data[i:i + ln]
        i += ln
        if kind == KIND_IMU and ln == 20:
            rid, _acc, seq, _cnt = struct.unpack_from("<BBBB", pl, 0)
            if rid in raw:
                x, y, z, _w = struct.unpack_from("<4h", pl, 4)
                raw[rid].append((t, seq, x, y, z, 0))
        elif kind == KIND_RESTART:
            restarts.append(t / 1e9)
        elif kind == KIND_STATE:
            try:
                s = parse_state(pl)
            except (ValueError, IndexError, struct.error):
                continue
            # a wheel entry that is absent means zero (proto3 omits it); pan and pack keep their last value when absent
            last[0], last[1] = s.get("left", 0.0), s.get("right", 0.0)
            last[2] = s.get("pan", 0.0)
            if "pack" in s:
                last[3] = s["pack"]
            st.append((t / 1e9, last[0], last[1], last[2], last[3]))
    for rid, rows in raw.items():
        if not rows:
            continue
        a = np.array(rows, dtype=np.int64)
        times, seg = rebuild_times(a[:, 0], a[:, 1], NOMINAL_S[rid])
        vals = a[:, 2:5].astype(np.float64) / QPOINT[rid]
        if rid == REPORT_GYRO:
            vals = vals * rec.gyro_sign
        ser = Series(times, vals, seg, 1.0 / NOMINAL_S[rid])
        if rid == REPORT_ACCEL:
            rec.accel = ser
        else:
            rec.gyro = ser
    if st:
        s_arr = np.array(st)
        rec.st_t, rec.left, rec.right, rec.pan, rec.pack = (s_arr[:, k] for k in range(5))
    rec.restarts_t = np.array(restarts)
    odom_p = (odom_dir + "/" + rec.name + ".csv") if odom_dir else path + "/odom.csv"
    if os.path.exists(odom_p):
        rows_ = np.genfromtxt(odom_p, delimiter=",", names=True)
        rec.odom = {k: rows_[k] for k in (rows_.dtype.names or ())}
        rec.odom["t"] = rows_["t_ns"] / 1e9
    return rec


ACCEL_BANDS = ((1.5, 6.0), (6.0, 15.0), (15.0, 30.0), (30.0, 62.0))
GYRO_BANDS = ((1.5, 6.0), (6.0, 15.0), (15.0, 30.0), (30.0, 50.0))


def band_rms(x: np.ndarray, rate: float, bands: Tuple[Tuple[float, float], ...]) -> np.ndarray:
    """RMS of one axis in each band, from the Hann-windowed FFT of the window with its mean removed (Parseval: the units of x)."""
    n = len(x)
    w = np.hanning(n)
    y = (x - x.mean()) * w
    spec = np.abs(np.fft.rfft(y, 2 * n)) ** 2
    f = np.fft.rfftfreq(2 * n, 1.0 / rate)
    norm = float(np.sum(w * w)) * 2 * n / 2.0  # so that sum over all bins of spec / norm = mean square of x
    out = np.zeros(len(bands))
    for k, (lo, hi) in enumerate(bands):
        m = (f >= lo) & (f < hi)
        out[k] = math.sqrt(max(0.0, 2.0 * float(spec[m].sum()) / norm))
    return out


def window_features(rec: Rec, t_end: float, width_s: float) -> Optional[Dict[str, float]]:
    """FFT-based exploration features of the window (t_end - width_s, t_end]; None when either sensor lacks samples
    (a window with a gap of over 3 samples counts as a dropout: returned with dropout = 1 and no spectra)."""
    out: Dict[str, float] = {}
    assert rec.accel is not None and rec.gyro is not None
    ok = True
    for tag, ser, bands in (("a", rec.accel, ACCEL_BANDS), ("g", rec.gyro, GYRO_BANDS)):
        i1 = int(np.searchsorted(ser.t, t_end, side="right"))
        i0 = int(np.searchsorted(ser.t, t_end - width_s, side="right"))
        n_exp = int(round(width_s * ser.rate_hz))
        t = ser.t[i0:i1]
        if len(t) < 0.8 * n_exp or (len(t) > 1 and float(np.max(np.diff(t))) > 3.5 / ser.rate_hz):
            ok = False
            continue
        v = ser.v[i0:i1]
        # a short hole (a few samples) is bridged by the previous sample's value; an even grid is assumed (the times were rebuilt)
        seg = v[-n_exp:] if len(v) >= n_exp else np.vstack([v, np.repeat(v[-1:], n_exp - len(v), axis=0)])
        tot = np.zeros(len(bands))
        for k in range(3):
            b = band_rms(seg[:, k], ser.rate_hz, bands)
            tot += b * b
            out["%s_var%s" % (tag, "xyz"[k])] = float(np.var(seg[:, k]))
            for j, bj in enumerate(b):
                out["%s_b%d%s" % (tag, j, "xyz"[k])] = float(bj)
        for j in range(len(bands)):
            out["%s_b%d" % (tag, j)] = math.sqrt(float(tot[j]))
        out["%s_rms" % tag] = math.sqrt(float(np.sum(np.var(seg, axis=0))))
        # the first difference's rms: a cheap high-pass (the jerk), with no filter state at all
        out["%s_jerk" % tag] = float(np.sqrt(np.sum(np.mean(np.diff(seg, axis=0) ** 2, axis=0))))
    out["dropout"] = 0.0 if ok else 1.0
    return out


Biquad = Tuple[float, float, float, float, float]  # b0, b1, b2, a1, a2 (a0 = 1), as pi/slam/imu_witness.hpp


def biquad(kind: str, fs: float, f0: float, q: float = 0.7071067811865476) -> Biquad:
    """RBJ cookbook second-order high-pass ("hp") or low-pass ("lp") at f0 Hz for a stream of fs Hz (the same arithmetic as the C++)."""
    w0 = 2.0 * math.pi * f0 / fs
    cw, sw = math.cos(w0), math.sin(w0)
    alpha = sw / (2.0 * q)
    a0 = 1.0 + alpha
    if kind == "hp":
        b0, b1, b2 = (1.0 + cw) / 2.0, -(1.0 + cw), (1.0 + cw) / 2.0
    elif kind == "lp":
        b0, b1, b2 = (1.0 - cw) / 2.0, 1.0 - cw, (1.0 - cw) / 2.0
    else:
        raise ValueError(kind)
    return (b0 / a0, b1 / a0, b2 / a0, -2.0 * cw / a0, (1.0 - alpha) / a0)


def run_biquad(x: np.ndarray, c: Biquad, reset: Optional[np.ndarray] = None) -> np.ndarray:
    """Direct form I, causal, from zero state; `reset[i]` true restarts the filter at sample i (a gap in the stream)."""
    b0, b1, b2, a1, a2 = c
    y = np.zeros(len(x))
    x1 = x2 = y1 = y2 = 0.0
    for i in range(len(x)):
        if reset is not None and reset[i]:
            x1 = x2 = y1 = y2 = 0.0
        xi = float(x[i])
        yi = b0 * xi + b1 * x1 + b2 * x2 - a1 * y1 - a2 * y2
        x2, x1 = x1, xi
        y2, y1 = y1, yi
        y[i] = yi
    return y


SETTLE_S = 0.4  # after the filter's (re)start its output is not trusted for this long


def band_power(ser: Series, f_lo: float, f_hi: float, gap_s: float = 0.05) -> Tuple[np.ndarray, np.ndarray]:
    """Per sample, the power (summed over the three axes) of the stream's f_lo..f_hi band, the causal way the Pi would compute it
    (a high-pass at f_lo then a low-pass at f_hi, one biquad each, state zero and restarted at a gap of over gap_s), and whether
    the filter had settled (SETTLE_S since its start)."""
    t = ser.t
    reset = np.zeros(len(t), dtype=bool)
    reset[0] = True
    if len(t) > 1:
        reset[1:] = np.diff(t) > gap_s
    start = np.maximum.accumulate(np.where(reset, t, -1e18))
    settled = (t - start) >= SETTLE_S
    hp, lp = biquad("hp", ser.rate_hz, f_lo), biquad("lp", ser.rate_hz, f_hi)
    p = np.zeros(len(t))
    for k in range(3):
        y = run_biquad(run_biquad(ser.v[:, k], hp, reset), lp, reset)
        p += y * y
    return p, settled


def window_rms_at(ser: Series, p: np.ndarray, settled: np.ndarray, t_end: float, width_s: float) -> Tuple[float, bool]:
    """sqrt of the mean power over (t_end - width_s, t_end] and whether the window is whole: samples all there (at least 80 % of the
    expected number, none missing in a run over 3 samples) and the filter settled."""
    i1 = int(np.searchsorted(ser.t, t_end, side="right"))
    i0 = int(np.searchsorted(ser.t, t_end - width_s, side="right"))
    n = i1 - i0
    exp = width_s * ser.rate_hz
    if n < 0.8 * exp or not bool(np.all(settled[i0:i1])):
        return math.nan, False
    if n > 1 and float(np.max(np.diff(ser.t[i0:i1]))) > 3.5 / ser.rate_hz:
        return math.nan, False
    return math.sqrt(float(np.mean(p[i0:i1]))), True


def sample_at(t_query: np.ndarray, t: np.ndarray, v: np.ndarray) -> np.ndarray:
    """The step value (the last State at or before each query time)."""
    k = np.searchsorted(t, t_query, side="right") - 1
    return v[np.clip(k, 0, len(v) - 1)]
