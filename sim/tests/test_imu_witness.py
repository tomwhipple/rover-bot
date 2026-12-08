"""sim/imu_witness.py and the study's helpers (rover-bot#42, docs/2026-12-07-imu-motion-witness.md) on synthetic signals: the band filter passes
what rolling shakes with and rejects a turn and the gear tones, a hole in the stream restarts it, the sequence numbers rebuild the time, the window
is not whole across a hole, the labels come out as the State says, and the figures of merit are right on small known sets."""
import math
import pathlib
import struct
import sys
from typing import List

import numpy as np

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
import imu_witness as iw  # noqa: E402
import imu_witness_labels as lb  # noqa: E402
import imu_witness_study as st  # noqa: E402


def series(f_hz: float, amp: float, seconds: float = 4.0, rate: float = 100.0, axis: int = 0) -> iw.Series:
    t = np.arange(0.0, seconds, 1.0 / rate) + 10.0
    v = np.zeros((len(t), 3))
    v[:, axis] = amp * np.sin(2 * math.pi * f_hz * (t - 10.0))
    return iw.Series(t, v, np.zeros(len(t), dtype=np.int64), rate)


def rms_at_end(ser: iw.Series) -> float:
    p, settled = iw.band_power(ser, 1.5, 6.0)
    r, ok = iw.window_rms_at(ser, p, settled, float(ser.t[-1]), 0.5)
    assert ok
    return r


def test_the_band_passes_rocking_and_rejects_a_turn_and_gear_tones():
    in_band = rms_at_end(series(3.0, 0.1))
    assert 0.1 / math.sqrt(2) * 0.8 < in_band < 0.1 / math.sqrt(2) * 1.15  # near unity at 3 Hz
    assert rms_at_end(series(0.3, 0.1)) < 0.1 / math.sqrt(2) * 0.1  # a turn's own slow rate
    assert rms_at_end(series(25.0, 0.1)) < 0.1 / math.sqrt(2) * 0.1  # the gear tones
    assert rms_at_end(series(0.0, 0.0)) == 0.0
    # the three axes add in power
    s = series(3.0, 0.1)
    s.v[:, 1] = s.v[:, 0]
    assert abs(rms_at_end(s) - math.sqrt(2) * in_band) < 0.01 * in_band


def test_a_reference_value_shared_with_the_c_plus_plus_test():
    # pi/slam/test_imu_witness.cpp checks the same number: 3 Hz, 0.1 rad/s amplitude on x, 100 Hz, the window ending at 3.99 s
    assert abs(rms_at_end(series(3.0, 0.1)) - 0.066637742) < 2e-8


def test_a_hole_restarts_the_filters_and_the_window_is_not_whole_across_it():
    s = series(3.0, 0.1, seconds=6.0)
    keep = ~((s.t > 13.0) & (s.t < 13.3))  # 0.3 s hole at 3 s
    h = iw.Series(s.t[keep], s.v[keep], s.seg[keep], s.rate_hz)
    p, settled = iw.band_power(h, 1.5, 6.0)
    r0, ok0 = iw.window_rms_at(h, p, settled, 13.0, 0.5)  # just before the hole
    r1, ok1 = iw.window_rms_at(h, p, settled, 13.5, 0.5)  # the hole is inside the window
    r2, ok2 = iw.window_rms_at(h, p, settled, 13.5 + 0.2, 0.5)  # the filters have run 0.4 s since the hole
    r3, ok3 = iw.window_rms_at(h, p, settled, 14.4, 0.5)  # the whole window is settled
    assert ok0 and not ok1 and not ok2 and ok3
    assert math.isnan(r1) and abs(r3 - r0) < 0.08 * r0


def test_a_short_window_or_a_missing_run_is_not_whole():
    s = series(3.0, 0.1)
    p, settled = iw.band_power(s, 1.5, 6.0)
    assert not iw.window_rms_at(s, p, settled, float(s.t[-1]) + 3.0, 0.5)[1]  # no samples at all
    assert not iw.window_rms_at(s, p, settled, 10.2, 0.5)[1]  # inside the settling time


def test_sequence_numbers_rebuild_the_times():
    rng = np.random.default_rng(3)
    n = 600
    true = 5.0 + 0.01 * np.arange(n)
    stamp = (true + rng.uniform(0.0, 0.004, n)) * 1e9  # read late by up to a poll period
    seq = (np.arange(n) + 200) % 256
    t, seg = iw.rebuild_times(stamp.astype(np.int64), seq, 0.01)
    assert len(np.unique(seg)) == 1
    assert np.std(np.diff(t)) < 1e-4  # the jitter is gone
    # a lost stretch of 20 samples (the sequence skips) keeps the grid
    keep = np.ones(n, dtype=bool)
    keep[300:320] = False
    t2, seg2 = iw.rebuild_times(stamp[keep].astype(np.int64), seq[keep], 0.01)
    assert len(np.unique(seg2)) == 1
    assert abs(t2[300] - true[320]) < 0.005
    # a restart (the numbering begins again and the clock jumps 2 s) is a new segment
    stamp3 = np.concatenate([stamp[:300], stamp[300:] + 2e9])
    seq3 = np.concatenate([seq[:300], (np.arange(300) + 7) % 256])
    _t3, seg3 = iw.rebuild_times(stamp3.astype(np.int64), seq3, 0.01)
    assert len(np.unique(seg3)) == 2


def _varint(v: int) -> bytes:
    out = bytearray()
    while True:
        b = v & 0x7F
        v >>= 7
        out.append(b | (0x80 if v else 0))
        if not v:
            return bytes(out)


def _ld(field: int, payload: bytes) -> bytes:
    return _varint(field << 3 | 2) + _varint(len(payload)) + payload


def _fl(field: int, v: float) -> bytes:
    return _varint(field << 3 | 5) + struct.pack("<f", v)


def test_a_state_message_gives_the_wheels_the_head_and_the_pack():
    wheel = lambda n, a, c: _ld(3, _ld(1, n.encode()) + (_fl(2, a) if a else b"") + (_fl(3, c) if c else b""))  # noqa: E731
    msg = wheel("left_wheel", 52.0, 52.0) + wheel("right_wheel", -52.0, -52.0) + wheel("pan", -20.0, 12.0) + _ld(4, _ld(1, b"pack") + _fl(2, 12.25))
    s = iw.parse_state(msg)
    assert s == {"left": 52.0, "right": -52.0, "pan": 12.0, "pack": 12.25}
    assert iw.parse_state(wheel("left_wheel", 0.0, 0.0)) == {"left": 0.0}  # proto3 leaves a zero out


def synthetic_recording(name: str) -> iw.Rec:
    """30 s at 100 Hz: rest, a drive from 10 s to 13 s (wheels-up-03's first run is at 6.83: shifted by the recording's start below), the head
    sweeping from 20 s to 25 s."""
    rec = iw.Rec(name=name)
    t = np.arange(0.0, 30.0, 0.01) + 100.0
    gyro = np.zeros((len(t), 3))
    drv = (t >= 106.83) & (t < 108.33)
    gyro[drv, 0] = 0.003 * np.sin(2 * math.pi * 3.0 * t[drv])
    rec.gyro = iw.Series(t, gyro, np.zeros(len(t), dtype=np.int64), 100.0)
    ta = np.arange(0.0, 30.0, 0.008) + 100.0
    rec.accel = iw.Series(ta, np.zeros((len(ta), 3)), np.zeros(len(ta), dtype=np.int64), 125.0)
    st_t = np.arange(0.0, 30.0, 0.05) + 100.0
    drive = ((st_t >= 106.83) & (st_t < 108.33)).astype(float) * 45.0
    rec.st_t, rec.left, rec.right = st_t, drive, drive.copy()
    rec.pan = np.where((st_t >= 120) & (st_t < 125), 20.0 * np.sin(2 * math.pi * (st_t - 120) / 2.0), 0.0)
    rec.pack = np.full(len(st_t), 12.0)
    return rec


def test_the_labels_follow_the_state():
    rec = synthetic_recording("wheels-up-03")
    t0 = lb.first_time(rec)
    te = np.array([3.0, 6.7, 7.9, 8.9, 10.5, 12.0, 21.5, 24.0, 27.0])
    lab = lb.label_windows(rec, te, 0.5)
    # rest before the drive; a window that ends under 0.2 s before the run is nothing; the run's windows are the class of the run; the first
    # second after the run is nothing (the body is still settling); then rest, the head's sweep, and rest again
    assert lab[0] == "rest" and lab[1] == ""
    assert lab[2] == "wheelsup" and lab[3] == ""
    assert lab[4] == "rest" and lab[5] == "rest"
    assert lab[6] == "head" and lab[7] == "head" and lab[8] == "rest"
    assert abs(t0 - 100.0) < 1e-9


def test_the_wheels_up_run_is_a_labelled_run():
    rec = synthetic_recording("wheels-up-03")
    runs = lb.run_classes(rec)
    assert len(runs) == 1 and runs[0][2] == "wheelsup" and abs(runs[0][0] - 6.85) < 0.1


def test_figures_of_merit():
    assert st.auc([2.0, 3.0], [0.0, 1.0]) == 1.0
    assert st.auc([0.0, 1.0], [2.0, 3.0]) == 0.0
    assert st.auc([1.0, 1.0], [1.0, 1.0]) == 0.5
    lo, hi = st.wilson(0, 30)
    assert lo == 0.0 and 0.10 < hi < 0.12  # no false alarm in 30: the 95 % bound is about 11 %
    lo2, hi2 = st.wilson(15, 30)
    assert lo2 < 0.5 < hi2
    assert abs(st.spearman([1, 2, 3, 4], [10, 20, 30, 40]) - 1.0) < 1e-12
    assert abs(st.spearman([1, 2, 3, 4], [4, 3, 2, 1]) + 1.0) < 1e-12


def test_the_rule_fires_on_a_quiet_run_and_not_on_a_noisy_one():
    quiet: List[tuple] = [(0.5 + 0.1 * k, 0.002, True) for k in range(40)]
    assert abs(st.fire_time(quiet, 0.008, 1.0, 1.5) - 1.5) < 1e-6  # quiet since 0.5 s, driven 1.5 s
    assert not math.isnan(st.fire_time(quiet, 0.008, 1.0, 3.0))  # and later when the drive guard is longer
    broken = [(0.5 + 0.1 * k, 0.002 if k % 8 else 0.05, True) for k in range(40)]
    assert math.isnan(st.fire_time(broken, 0.008, 1.0, 1.5))
    holes = [(0.5 + 0.1 * k, 0.002, k % 9 != 0) for k in range(40)]
    assert math.isnan(st.fire_time(holes, 0.008, 1.0, 1.5))  # a window that is not whole restarts the count
