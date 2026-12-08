"""The labelled intervals of the IMU motion-witness study (rover-bot#42, docs/2026-12-07-imu-motion-witness.md).

A class per window of a recording, from two sources:

* by rule, from the State: `rest` (wheels off for 1 s or more, the head still), `head` (wheels off, the head sweeping), and the quiet before a drive;
* by drive run: each run of non-zero wheel PWM gets a class from RUNS below. The sources are in the comments: the lab camera and the floor/far-field
  images of the moving-rule study (docs/2026-12-07-moving-rule.md, drives.json there), the tape (tape-leg2 to 7), the gyro's net turn (pulses), the
  camera filter's own speed (the creep/cruise split of floor-05 and x-a; docs/2026-12-07-false-stuck.md for x-a's frames), and the wheels-up bench.

Classes of a driven window: `cruise` (rolling straight at 0.1 m/s or more), `creep` (rolling straight, 3 to 5 cm/s), `pivot` (turning in place or
about the right wheel, rotation seen by the gyro), `stall` (wheels driven, nothing moves: stalled, slipping, pushing), `wheelsup` (wheels in the air).
"""
from typing import Dict, List, Optional, Tuple

import numpy as np

import imu_witness as iw

# Recordings held out of the tuning (the thresholds and the features were chosen on TRAIN only; TEST is read once, at the end).
TRAIN = ("floor-02", "floor-03", "floor-05-straight", "tape-leg2", "tape-leg3", "tape-leg5")
TEST = ("floor-04-pivots", "floor-06-wander50", "starts-fwd-rev-01", "tape-leg6", "tape-leg7", "x-a", "x-leg1", "wheels-up-03")

# (recording, run start in s from the recording's first IMU sample, class, settle s, source). A run is the stretch of non-zero wheel PWM that
# starts within 0.4 s of the time given. Windows count from `settle` seconds after the run's start (the rover has been told to go; a moving class
# waits for it to be moving) to the run's end.
RunSpec = Tuple[str, float, str, float, str]
RUNS: List[RunSpec] = [
    # tape legs: tape-measured straight legs (truth.md), 2 s (leg 6: 4 s) at about 0.17 m/s over the whole leg
    ("tape-leg2", 4.15, "cruise", 0.5, "tape 368 mm"),
    ("tape-leg3", 4.24, "cruise", 0.5, "tape 356 mm"),
    ("tape-leg5", 4.05, "cruise", 0.5, "tape 432 mm"),
    ("tape-leg6", 4.31, "cruise", 0.5, "tape 800 mm"),
    ("tape-leg7", 4.38, "cruise", 0.5, "tape 343 mm"),
    # the explorer's runs: x-leg1 distance by odometry 0.97 m (cruise); x-a: lab video, the first leg moved 0.2 to 0.3 m, the second (the "stuck" one) crept at
    # 3 to 5 cm/s (docs/2026-12-07-false-stuck.md); pivots by the gyro
    ("x-leg1", 7.22, "cruise", 0.5, "odometry 688 mm in 5.5 s"),
    ("x-leg1", 21.17, "cruise", 0.5, "odometry 188 mm"),
    ("x-leg1", 19.22, "pivot", 0.3, "gyro -68 deg"),
    ("x-a", 7.34, "pivot", 0.3, "gyro -88 deg"),
    ("x-a", 9.49, "cruise", 0.5, "lab video: moved 0.2 to 0.3 m"),
    ("x-a", 18.84, "pivot", 0.3, "gyro +140 deg"),
    ("x-a", 22.49, "creep", 0.7, "lab video: creep 3 to 5 cm/s (false-stuck doc)"),
    ("x-a", 27.94, "creep", 0.7, "lab video: creep (second leg, 111 mm in 2.75 s)"),
    # floor-05: forward and reverse 2 s at 0.35, 0.45, 0.55, 0.70 (PWM 52, 67, 83, 105). The moving-rule study's floor-image phase-correlation says it moved from
    # the first frame; 0.35 moves 87 mm in 1.9 s (creep); the others at cruise
    ("floor-05-straight", 1.89, "creep", 0.7, "moving-rule: floor image, 87 mm in 1.9 s"),
    ("floor-05-straight", 6.44, "creep", 0.7, "moving-rule: floor image"),
    ("floor-05-straight", 10.94, "cruise", 0.5, "moving-rule: floor image"),
    ("floor-05-straight", 15.44, "cruise", 0.5, "moving-rule: floor image"),
    ("floor-05-straight", 19.94, "cruise", 0.5, "moving-rule: floor image"),
    ("floor-05-straight", 24.44, "cruise", 0.5, "moving-rule: floor image"),
    ("floor-05-straight", 33.49, "cruise", 0.5, "moving-rule: floor image"),
    # floor-03: the real stall. PWM 52 forward 98.5 to 108.5 s, the head sweeping; the lab camera shows the rover in the same place 98.3 to 105.5 s and
    # the owner watched it not move; (the stretch after 105.5 s is not labelled: nobody looked). The other floor-03 drives are the pivot pulses of 0.35 s.
    ("floor-03", 98.52, "stall", 0.0, "lab camera + owner: did not move (98.3 to 105.5 s, head sweeping)"),
    ("floor-03", 31.41, "creep", 0.7, "moving-rule: still-frames/sonar moved; filter 0.047 m/s"),
    ("floor-03", 33.76, "creep", 1.0, "moving-rule: floor image, started at 0.8 s; filter 0.065 m/s"),
    ("floor-02", 35.41, "creep", 0.7, "moving-rule: still-frames/sonar moved; filter 0.044 m/s"),
    # floor-02: rev 0.35 at 38.4 s judged stalled by the floor image (weak: a creep cannot be ruled out); rev at 16.6 s moved (floor image)
    ("floor-02", 38.41, "stall", 0.0, "moving-rule: floor image (weak)"),
    ("floor-02", 16.61, "creep", 0.7, "moving-rule: floor image, moved"),
    # floor-04: left 0.35 (PWM 52) turned 0.9 deg: stalled (gyro); the rest of the pivots moved by the gyro and the far field
    ("floor-04-pivots", 4.79, "stall", 0.0, "gyro 0.9 deg in 1.5 s (moving-rule)"),
    ("floor-04-pivots", 8.79, "pivot", 0.4, "gyro -29 deg"),
    ("floor-04-pivots", 12.79, "pivot", 0.4, "gyro +49 deg"),
    ("floor-04-pivots", 16.79, "pivot", 0.4, "gyro -55 deg"),
    ("floor-04-pivots", 20.79, "pivot", 0.4, "gyro +20 deg"),
    ("floor-04-pivots", 28.79, "pivot", 0.4, "gyro +47 deg"),
    ("floor-04-pivots", 32.79, "pivot", 0.4, "gyro -42 deg"),
    # floor-06: wander at 0.45 pulses (0.35 s): the five that the gyro says did not turn are stalls (moving-rule), and the long forward drives moved
    ("floor-06-wander50", 39.28, "stall", 0.0, "gyro 0.4 deg (moving-rule)"),
    ("floor-06-wander50", 44.23, "stall", 0.0, "gyro 0.3 deg (moving-rule)"),
    ("floor-06-wander50", 49.08, "stall", 0.0, "gyro 1.3 deg (moving-rule)"),
    ("floor-06-wander50", 54.13, "stall", 0.0, "gyro 1.2 deg (moving-rule)"),
    ("floor-06-wander50", 19.52, "pivot", 0.0, "gyro 12 deg"),
    ("floor-06-wander50", 63.43, "cruise", 0.7, "moving-rule: still-frames/sonar moved"),
    ("floor-06-wander50", 87.23, "cruise", 0.7, "moving-rule: still-frames/sonar moved"),
    ("floor-06-wander50", 73.53, "cruise", 0.7, "moving-rule: floor image, moved"),
    ("floor-06-wander50", 92.23, "cruise", 0.7, "moving-rule: floor image, moved"),
    # wheels in the air: bench, motors running, no rolling
    ("wheels-up-03", 6.83, "wheelsup", 0.0, "bench"),
    ("wheels-up-03", 9.33, "wheelsup", 0.0, "bench"),
    ("wheels-up-03", 11.83, "wheelsup", 0.0, "bench"),
    ("wheels-up-03", 14.38, "wheelsup", 0.0, "bench"),
]
# starts-fwd-rev-01: ten forward and ten reverse 1 s pulses at PWM 38 to 105; the gyro's net turn decides: under 1.5 deg is `stall` (the four lowest
# pulses: the rover did not move), over it `pivot` (the rover turns about its right wheel and moves at most 13 cm).
STARTS_PULSES = (3.93, 6.93, 9.93, 12.93, 15.93, 18.98, 21.98, 24.98, 27.98, 30.98, 33.98, 36.98, 39.98, 42.98, 45.98, 48.98, 51.98, 55.03, 58.03, 61.03)
STARTS_NO_MOVE = (3.93, 6.93, 9.93, 12.93)

CLASSES = ("rest", "head", "wheelsup", "stall", "creep", "cruise", "pivot")
MOVING = ("creep", "cruise", "pivot")


def runs_of(rec: iw.Rec) -> List[Tuple[float, float, float, float]]:
    """(start, end, max PWM, min pack V) of each run of non-zero wheel PWM, in s from the recording's first IMU sample."""
    t0 = first_time(rec)
    drv = (np.abs(rec.left) + np.abs(rec.right)) > 0
    e = np.diff(drv.astype(int))
    starts = np.nonzero(e == 1)[0] + 1
    ends = np.nonzero(e == -1)[0] + 1
    out = []
    for s, en in zip(starts, ends):
        pw = float(np.max(np.maximum(np.abs(rec.left[s:en]), np.abs(rec.right[s:en]))))
        pk = rec.pack[s:en + 1]
        out.append((rec.st_t[s] - t0, rec.st_t[en] - t0, pw, float(np.nanmin(pk)) if np.isfinite(pk).any() else float("nan")))
    return out


def first_time(rec: iw.Rec) -> float:
    assert rec.accel is not None and rec.gyro is not None
    return float(min(rec.accel.t[0], rec.gyro.t[0]))


def run_classes(rec: iw.Rec) -> List[Tuple[float, float, str, float]]:
    """The labelled runs of a recording: (start, end, class, settle s)."""
    out: List[Tuple[float, float, str, float]] = []
    runs = runs_of(rec)
    for name, t, cls, settle, _src in RUNS:
        if name != rec.name:
            continue
        for (s, e, _pw, _pk) in runs:
            if abs(s - t) < 0.4:
                out.append((s, e, cls, settle))
                break
    if rec.name == "starts-fwd-rev-01":
        assert rec.gyro is not None
        t0 = first_time(rec)
        for t in STARTS_PULSES:
            for (s, e, _pw, _pk) in runs:
                if abs(s - t) < 0.4:
                    out.append((s, e, "stall" if t in STARTS_NO_MOVE else "pivot", 0.0 if t in STARTS_NO_MOVE else 0.3))
                    break
        _ = t0
    return out


def label_windows(rec: iw.Rec, t_end: np.ndarray, width_s: float) -> np.ndarray:
    """A class name (or "" for a window that is in no class) for each window (t_end - width_s, t_end], t_end in s from the first IMU sample."""
    t0 = first_time(rec)
    st = rec.st_t - t0
    drv = (np.abs(rec.left) + np.abs(rec.right)) > 0
    runs = runs_of(rec)
    classed = run_classes(rec)
    out = np.array([""] * len(t_end), dtype=object)
    for i, te in enumerate(t_end):
        ts = te - width_s
        k0, k1 = np.searchsorted(st, ts, side="right") - 1, np.searchsorted(st, te, side="right")
        k0 = max(k0, 0)
        if k1 <= k0 or k1 > len(st):
            continue
        d = drv[k0:k1]
        if not d.any():
            ends = [e for (_s, e, _p, _k) in runs if e <= te]
            nxt = [s for (s, _e, _p, _k) in runs if s > te]
            if (ends and te - ends[-1] < 1.0) or (nxt and nxt[0] - te < 0.2):
                continue
            pan = rec.pan[k0:k1]
            still = float(pan.max() - pan.min()) < 1.0
            out[i] = "rest" if still else "head"
            if not still and float(pan.max() - pan.min()) < 3.0:
                out[i] = ""
        elif d.all():
            for (s, e, cls, settle) in classed:
                if ts >= s + settle - 1e-9 and te <= e + 1e-9:
                    out[i] = cls
                    break
    return out


def split_of(name: str) -> Optional[str]:
    if name in TRAIN:
        return "train"
    if name in TEST:
        return "test"
    return None


def pack_of(rec: iw.Rec, t_end: np.ndarray) -> np.ndarray:
    t0 = first_time(rec)
    ok = np.isfinite(rec.pack) & (rec.pack > 5.0)
    return iw.sample_at(t_end + t0, rec.st_t[ok], rec.pack[ok])


def level_of(rec: iw.Rec, t_end: np.ndarray) -> np.ndarray:
    """The larger wheel's PWM magnitude at each window's end."""
    t0 = first_time(rec)
    return iw.sample_at(t_end + t0, rec.st_t, np.maximum(np.abs(rec.left), np.abs(rec.right)))


def table_rows() -> Dict[str, List[Tuple[float, float, str, str]]]:
    return {}
