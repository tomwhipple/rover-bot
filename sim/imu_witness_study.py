#!/usr/bin/env python3
"""The numbers and figures of docs/2026-12-07-imu-motion-witness.md (rover-bot#42).

    imu_witness_study.py FIGDIR [--odom-dir DIR] [--recordings DIR] [--labels-csv FILE]

Reads the recordings in imu_witness_labels (TRAIN and TEST), computes the candidate features over windows of 0.3, 0.5 and 1 s, and prints the
tables the study quotes: per class the share of windows below the quiet threshold, the ROC of moving against stalled on the held-out recordings,
the dependence on drive level and pack voltage, the run-level rule (quiet for T seconds while driven), its latency, and the effect of the IMU's
dropouts. Writes the PNGs into FIGDIR. Needs numpy and matplotlib (the repo's robo-control venv has no matplotlib: run it with a Python that has
both; the figures are not part of any gate).
"""
import argparse
import csv
import math
import os
import sys
from typing import Any, Dict, List, Sequence, Tuple

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import imu_witness as iw  # noqa: E402
import imu_witness_labels as lb  # noqa: E402

THETA = 0.008        # rad/s: the quiet threshold on the gyro's 1.5 to 6 Hz band rms (the chosen one; see the study)
BAND = (1.5, 6.0)
WIDTHS = (0.3, 0.5, 1.0)
CLASS_ORDER = ("rest", "head", "wheelsup", "stall", "creep", "cruise", "pivot")


def auc(pos: Any, neg: Any) -> float:
    """P(pos > neg) + half the ties: the area under the ROC of "bigger means positive"."""
    p, n = np.asarray(pos, dtype=float), np.asarray(neg, dtype=float)
    if len(p) == 0 or len(n) == 0:
        return math.nan
    allv = np.concatenate([p, n])
    u, inv = np.unique(allv, return_inverse=True)
    order = allv.argsort(kind="stable")
    ranks = np.empty(len(allv))
    ranks[order] = np.arange(1, len(allv) + 1)
    ranks = (np.bincount(inv, weights=ranks) / np.bincount(inv))[inv]
    return float((ranks[:len(p)].sum() - len(p) * (len(p) + 1) / 2) / (len(p) * len(n)))


def wilson(k: int, n: int, z: float = 1.96) -> Tuple[float, float]:
    """Wilson 95 % interval of a proportion k / n."""
    if n == 0:
        return (math.nan, math.nan)
    p = k / n
    d = 1 + z * z / n
    c = (p + z * z / (2 * n)) / d
    h = z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / d
    return (max(0.0, c - h), min(1.0, c + h))


def spearman(x: Sequence[float], y: Sequence[float]) -> float:
    a, b = np.asarray(x, dtype=float), np.asarray(y, dtype=float)
    if len(a) < 3:
        return math.nan
    ra, rb = a.argsort().argsort().astype(float), b.argsort().argsort().astype(float)
    if ra.std() == 0 or rb.std() == 0:
        return math.nan
    return float(np.corrcoef(ra, rb)[0, 1])


Row = Dict[str, Any]


def build_rows(rec_dir: str, odom_dir: str, width: float, hop: float = 0.1) -> Tuple[List[Row], Dict[str, iw.Rec]]:
    """One row per labelled window: class, split, recording, time, the causal 1.5-6 Hz band rms of the gyro (g) and the accelerometer (a),
    whether the gyro window was whole (okg), the drive level (PWM) and the pack voltage."""
    rows: List[Row] = []
    recs: Dict[str, iw.Rec] = {}
    for name in lb.TRAIN + lb.TEST:
        rec = iw.load(os.path.join(rec_dir, name), odom_dir)
        recs[name] = rec
        assert rec.gyro is not None and rec.accel is not None
        t0 = lb.first_time(rec)
        pg, sg = iw.band_power(rec.gyro, BAND[0], BAND[1])
        pa, sa = iw.band_power(rec.accel, BAND[0], BAND[1])
        te = np.arange(width + 0.05, (float(rec.st_t[-1]) - t0) - 0.05, hop)
        lab = lb.label_windows(rec, te, width)
        pack = lb.pack_of(rec, te)
        lev = lb.level_of(rec, te)
        for i, t in enumerate(te):
            if lab[i] == "":
                continue
            g, okg = iw.window_rms_at(rec.gyro, pg, sg, float(t) + t0, width)
            a, oka = iw.window_rms_at(rec.accel, pa, sa, float(t) + t0, width)
            rows.append(dict(rec=name, cls=str(lab[i]), t=float(t), g=g, a=a, okg=okg, oka=oka, pack=float(pack[i]), level=float(lev[i]),
                             split=lb.split_of(name), era="new bus" if rec.imu_dev.endswith("3") else "old bus"))
    return rows, recs


def sel(rows: List[Row], split: str, classes: Sequence[str], key: str = "g", valid: bool = True) -> np.ndarray:
    return np.array([r[key] for r in rows if r["split"] == split and r["cls"] in classes and (r["okg"] or not valid)], dtype=float)


def roc_points(pos: np.ndarray, neg: np.ndarray, grid: np.ndarray) -> Tuple[np.ndarray, np.ndarray]:
    """For "quiet = below the threshold": (false alarm rate = share of `neg` windows quiet, hit rate = share of `pos` windows quiet)."""
    fa = np.array([(neg < th).mean() if len(neg) else math.nan for th in grid])
    hit = np.array([(pos < th).mean() if len(pos) else math.nan for th in grid])
    return fa, hit


def class_table(rows: List[Row]) -> None:
    print("\n== share of windows (0.5 s) below THETA = %.3f rad/s (gyro 1.5-6 Hz), by class and split; dropout = window not whole ==" % THETA)
    print("%-9s %-5s %5s %8s %8s %24s   %s" % ("class", "split", "n", "dropout", "quiet", "quiet share (Wilson 95%)", "g percentiles 5/50/95"))
    for cls in CLASS_ORDER:
        for split in ("train", "test"):
            allr = [r for r in rows if r["cls"] == cls and r["split"] == split]
            if not allr:
                continue
            g = np.array([r["g"] for r in allr if r["okg"]])
            k = int((g < THETA).sum())
            lo, hi = wilson(k, len(g))
            pc = np.percentile(g, [5, 50, 95]) if len(g) else [math.nan] * 3
            print("%-9s %-5s %5d %7.0f%% %8d %8.1f%% (%4.1f - %5.1f)   %.4f %.4f %.4f" % (cls, split, len(allr), 100.0 * (1 - len(g) / len(allr)), k, 100.0 * k / max(1, len(g)),
                                                                                  100 * lo, 100 * hi, pc[0], pc[1], pc[2]))


def roc_table(rows: List[Row]) -> None:
    grid = np.array([0.003, 0.004, 0.005, 0.006, 0.008, 0.010, 0.012, 0.015])
    print("\n== moving (creep, cruise, pivot) against stalled windows, 0.5 s: AUC and (false alarm, hit) at thresholds; hit = a stalled window quiet, false alarm = a moving one ==")
    for split in ("train", "test"):
        for name, mv in (("moving", ("creep", "cruise", "pivot")), ("creep", ("creep",)), ("cruise", ("cruise",)), ("pivot", ("pivot",))):
            for key in ("g", "a"):
                pos, neg = sel(rows, split, ("stall",), key), sel(rows, split, mv, key)
                if len(pos) == 0 or len(neg) == 0:
                    continue
                a = auc(neg, pos)
                fa, hit = roc_points(pos, neg, grid)
                print("%-5s %-7s %s: AUC %.3f  n_stall %3d n_mov %3d  " % (split, name, "gyro" if key == "g" else "accel", a, len(pos), len(neg)) +
                      " ".join("%.3f:(%.2f,%.2f)" % (th, f, h) for th, f, h in zip(grid, fa, hit)))
    print("\n== the other contrasts on the held-out recordings (AUC of the feature separating the first class from the second) ==")
    for a_name, a_cl, b_name, b_cl in (("moving", ("creep", "cruise", "pivot"), "wheels-up", ("wheelsup",)), ("moving", ("creep", "cruise", "pivot"), "head sweeping", ("head",)),
                                       ("moving", ("creep", "cruise", "pivot"), "rest", ("rest",)), ("stall", ("stall",), "rest", ("rest",)),
                                       ("stall", ("stall",), "head sweeping", ("head",)), ("stall", ("stall",), "wheels-up", ("wheelsup",)),
                                       ("creep", ("creep",), "cruise", ("cruise",))):
        for key in ("g", "a"):
            print("%-8s vs %-14s %s: AUC %.3f  (n %d, %d)" % (a_name, b_name, "gyro " if key == "g" else "accel", auc(sel(rows, "test", a_cl, key), sel(rows, "test", b_cl, key)),
                                                                  len(sel(rows, "test", a_cl, key)), len(sel(rows, "test", b_cl, key))))


def width_table(rec_dir: str, odom_dir: str) -> None:
    print("\n== window length: held-out AUC and quiet shares (THETA) ==")
    for w in WIDTHS:
        rows, _ = build_rows(rec_dir, odom_dir, w)
        mv = sel(rows, "test", ("creep", "cruise", "pivot"))
        st = sel(rows, "test", ("stall",))
        wu = sel(rows, "test", ("wheelsup",))
        print("W %.1f s: moving>stall AUC %.3f; stall quiet %d/%d, wheels-up quiet %d/%d, moving quiet %d/%d (moving windows 0 means none below THETA)" %
              (w, auc(mv, st), int((st < THETA).sum()), len(st), int((wu < THETA).sum()), len(wu), int((mv < THETA).sum()), len(mv)))


def dependence(rows: List[Row]) -> None:
    print("\n== dependence on drive level (PWM) and pack voltage: Spearman of the band rms with each, within a class, valid windows ==")
    for cls in ("stall", "creep", "cruise", "pivot", "wheelsup", "rest"):
        rs = [r for r in rows if r["cls"] == cls and r["okg"] and math.isfinite(r["pack"])]
        if len(rs) < 5:
            continue
        g = [r["g"] for r in rs]
        print("%-9s n=%4d  vs level %+.2f (levels %.0f..%.0f)   vs pack %+.2f (%.2f..%.2f V)" % (cls, len(rs), spearman(g, [r["level"] for r in rs]), min(r["level"] for r in rs),
                                                                                       max(r["level"] for r in rs), spearman(g, [r["pack"] for r in rs]),
                                                                                       min(r["pack"] for r in rs), max(r["pack"] for r in rs)))


def run_rule(rec: iw.Rec, s: float, e: float, theta: float, width: float = 0.5, hop: float = 0.1) -> Tuple[List[Tuple[float, float, bool]], float]:
    """The window rms at each step of a run (time since the run's start, g, valid), computed only from windows that lie wholly inside the run
    (so rest before the drive is never counted as a quiet drive), and the longest quiet stretch."""
    assert rec.gyro is not None
    t0 = lb.first_time(rec)
    pg, sg = iw.band_power(rec.gyro, BAND[0], BAND[1])
    out: List[Tuple[float, float, bool]] = []
    best = q = 0.0
    for t in np.arange(s + width, e + 1e-9, hop):
        g, ok = iw.window_rms_at(rec.gyro, pg, sg, float(t) + t0, width)
        out.append((float(t - s), g, ok))
        if ok and g < theta:
            q += hop
            best = max(best, q)
        else:
            q = 0.0
    return out, best


def fire_time(steps: List[Tuple[float, float, bool]], theta: float, quiet_s: float, drive_s: float, hop: float = 0.1) -> float:
    """When the rule would raise STUCK: the wheels driven for drive_s and the gyro quiet (valid windows under theta) for quiet_s in a row; nan if never."""
    q = 0.0
    for t, g, ok in steps:
        if ok and g < theta:
            q += hop
        else:
            q = 0.0
        if q >= quiet_s - 1e-9 and t >= drive_s - 1e-9:
            return t
    return math.nan


def run_table(recs: Dict[str, iw.Rec]) -> List[Tuple[str, str, str, float, float, float, float]]:
    print("\n== the rule per labelled run: quiet (valid window under THETA) for T s in a row, driven for at least 1.5 s ==")
    print("%-18s %7s %-8s %-5s %6s %8s %8s %8s %6s" % ("recording", "start", "class", "split", "len s", "maxquiet", "T=1.0", "T=1.5", "valid"))
    out = []
    for name in lb.TRAIN + lb.TEST:
        rec = recs[name]
        for (s, e, cls, _settle) in lb.run_classes(rec):
            if e - s < 0.9:
                continue
            steps, best = run_rule(rec, s, e, THETA)
            if not steps:
                continue
            f10 = fire_time(steps, THETA, 1.0, 1.5)
            f15 = fire_time(steps, THETA, 1.5, 1.5)
            valid = sum(1 for _t, _g, ok in steps if ok) / len(steps)
            print("%-18s %7.2f %-8s %-5s %6.2f %8.1f %8s %8s %5.0f%%" % (name, s, cls, lb.split_of(name), e - s, best, "%.1f" % f10 if math.isfinite(f10) else "-",
                                                                     "%.1f" % f15 if math.isfinite(f15) else "-", 100 * valid))
            out.append((name, cls, str(lb.split_of(name)), e - s, best, f10, valid))
    return out


def run_summary(table: List[Tuple[str, str, str, float, float, float, float]]) -> None:
    print("\n== run level, T = 1.0 s (the rule's setting): stalls caught (fired / runs long enough: 2.5 s or more), moving runs flagged (false STUCK), by split and old/new IMU bus ==")
    for split in ("train", "test"):
        for kind, classes in (("stall", ("stall", "wheelsup")), ("moving", ("creep", "cruise", "pivot"))):
            runs = [r for r in table if r[2] == split and r[1] in classes and (kind == "moving" or r[3] >= 1.4)]
            fired = [r for r in runs if math.isfinite(r[5])]
            lat = [r[5] for r in fired]
            print("%-5s %-6s runs %3d fired %3d  %s" % (split, kind, len(runs), len(fired), ("latency from the start of the drive %s s" % ", ".join("%.1f" % v for v in lat)) if lat else ""))


def pulse_table(recs: Dict[str, iw.Rec]) -> None:
    """The contact detector's question: is the deceleration pulse of a body meeting a wall different from the pulse of a commanded stop? The
    accelerometer's 1.5 to 20 Hz magnitude (the three axes) peak in the 0.4 s after the wheels were stopped, over its median in the run, for each
    labelled run that rolled, and for floor-03's reverse onto the board (108.6 to 110.1 s: "backed onto a board that stopped it": the one candidate
    contact in the recordings, its time of contact not known)."""
    print("\n== stop pulses: peak of the accelerometer's 1.5-20 Hz magnitude in the 0.4 s after the wheels stop, m/s^2 ==")
    peaks: Dict[str, List[float]] = {"cruise stop": [], "creep stop": [], "pivot stop": [], "stall (stop of the drive)": []}
    for name in ("tape-leg2", "tape-leg3", "tape-leg5", "tape-leg6", "tape-leg7", "x-leg1", "x-a", "floor-03", "floor-05-straight", "floor-02", "starts-fwd-rev-01", "floor-04-pivots"):
        rec = recs.get(name)
        if rec is None or rec.accel is None:
            continue
        ser = rec.accel
        t0 = lb.first_time(rec)
        reset = np.zeros(len(ser.t), dtype=bool)
        reset[0] = True
        reset[1:] = np.diff(ser.t) > 0.05
        hp, lp = iw.biquad("hp", ser.rate_hz, 1.5), iw.biquad("lp", ser.rate_hz, 20.0)
        mag = np.sqrt(sum(iw.run_biquad(iw.run_biquad(ser.v[:, k], hp, reset), lp, reset) ** 2 for k in range(3)))
        events = [(e, cls) for (_s, e, cls, _st) in lb.run_classes(rec)]
        if name == "floor-03":
            events.append((110.07, "board"))
        for e, cls in events:
            m = (ser.t - t0 >= e - 0.05) & (ser.t - t0 <= e + 0.4)
            if not m.any():
                continue
            pk = float(mag[m].max())
            if cls == "board":
                print("floor-03 reverse onto the board, the end of the drive at %.2f s: %.2f" % (e, pk))
            elif cls in ("cruise", "creep", "pivot", "stall"):
                peaks["stall (stop of the drive)" if cls == "stall" else "%s stop" % cls].append(pk)
    for k, v in peaks.items():
        if v:
            print("%-26s n=%2d  min %.2f  median %.2f  max %.2f" % (k, len(v), min(v), float(np.median(v)), max(v)))


def figure_psd(recs: Dict[str, iw.Rec], rows: List[Row], figdir: str) -> None:
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, axs = plt.subplots(1, 2, figsize=(11, 3.8))
    for ax, tag in zip(axs, ("gyro", "accel")):
        psd: Dict[str, List[np.ndarray]] = {c: [] for c in CLASS_ORDER}
        for r in rows:
            if r["cls"] not in psd or int(r["t"] * 10) % 3 != 0:
                continue
            rec = recs[r["rec"]]
            ser = rec.gyro if tag == "gyro" else rec.accel
            assert ser is not None
            te = r["t"] + lb.first_time(rec)
            i1 = int(np.searchsorted(ser.t, te, side="right"))
            i0 = int(np.searchsorted(ser.t, te - 0.5, side="right"))
            n = int(0.5 * ser.rate_hz)
            if i1 - i0 < n or (ser.t[i1 - 1] - ser.t[i0]) > 0.52:
                continue
            seg = ser.v[i1 - n:i1]
            w = np.hanning(n)
            tot = np.zeros(65)
            for k in range(3):
                tot += np.abs(np.fft.rfft((seg[:, k] - seg[:, k].mean()) * w, 128)) ** 2 / (np.sum(w * w) * ser.rate_hz / 2.0)
            psd[r["cls"]].append(tot)
        f = np.fft.rfftfreq(128, 1.0 / (100.0 if tag == "gyro" else 125.0))
        for cls in CLASS_ORDER:
            if len(psd[cls]) >= 3:
                ax.semilogy(f, np.median(np.array(psd[cls]), axis=0) + 1e-12, label="%s (%d)" % (cls, len(psd[cls])))
        ax.axvspan(BAND[0], BAND[1], color="k", alpha=0.08)
        ax.set_title("%s: median power spectral density by class" % tag)
        ax.set_xlabel("Hz")
        ax.set_ylabel("(rad/s)^2/Hz" if tag == "gyro" else "(m/s^2)^2/Hz")
        ax.grid(alpha=0.3)
    axs[0].legend(fontsize=7, ncol=2)
    plt.tight_layout()
    plt.savefig(os.path.join(figdir, "imu-witness-psd.png"), dpi=75)
    plt.close(fig)


def figure_traces(recs: Dict[str, iw.Rec], figdir: str) -> None:
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    spans = (("floor-03", 92.0, 112.0, "floor-03: PWM 52 for 10 s on carpet, the rover did not move (lab camera), head sweeping"),
             ("x-a", 17.0, 31.5, "x-a: pivot, then the creep at 3 to 5 cm/s (lab camera), then a stop"),
             ("starts-fwd-rev-01", 2.0, 30.0, "starts-fwd-rev-01: 1 s pulses at PWM 38, -38, 45, -45 (no motion), then 52 up (turns, a few cm)"))
    fig, axs = plt.subplots(len(spans), 1, figsize=(11, 8.2))
    for ax, (name, a, b, title) in zip(axs, spans):
        rec = recs[name]
        assert rec.gyro is not None
        t0 = lb.first_time(rec)
        pg, sg = iw.band_power(rec.gyro, BAND[0], BAND[1])
        te = np.arange(a + 0.5, b, 0.05)
        g = np.array([iw.window_rms_at(rec.gyro, pg, sg, float(t) + t0, 0.5)[0] for t in te])
        ax.semilogy(te, np.where(np.isfinite(g), g, np.nan) + 1e-5, color="C0", label="gyro 1.5-6 Hz rms, 0.5 s window")
        ax.axhline(THETA, color="C3", ls="--", lw=1, label="THETA = %.3f rad/s" % THETA)
        drv = (np.abs(rec.left) + np.abs(rec.right)) > 0
        st = rec.st_t - t0
        ax.fill_between(st, 1e-4, 1.0, where=drv, color="C1", alpha=0.18, step="post", label="wheels driven")
        gone = ~np.isfinite(g)
        ax.fill_between(te, 1e-4, 1.0, where=gone, color="k", alpha=0.25, step="post", label="IMU window not whole")
        ax.set_xlim(a, b)
        ax.set_ylim(1e-4, 1.0)
        ax.set_title(title, fontsize=9)
        ax.grid(alpha=0.3)
    axs[0].legend(fontsize=7, loc="upper left", ncol=2)
    axs[-1].set_xlabel("s from the recording's first IMU sample")
    plt.tight_layout()
    plt.savefig(os.path.join(figdir, "imu-witness-traces.png"), dpi=75)
    plt.close(fig)


def figure_dist(rows: List[Row], figdir: str) -> None:
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(figsize=(9, 4))
    rng = np.random.default_rng(1)
    for i, cls in enumerate(CLASS_ORDER):
        for split, col, dx in (("train", "C0", -0.17), ("test", "C1", 0.17)):
            g = sel(rows, split, (cls,))
            if len(g) == 0:
                continue
            ax.scatter(i + dx + rng.uniform(-0.12, 0.12, len(g)), g + 1e-5, s=4, color=col, alpha=0.5, label=split if i == 0 else None)
    ax.axhline(THETA, color="C3", ls="--", lw=1)
    ax.set_yscale("log")
    ax.set_ylim(1e-4, 3)
    ax.set_xticks(range(len(CLASS_ORDER)))
    ax.set_xticklabels(CLASS_ORDER)
    ax.set_ylabel("gyro 1.5-6 Hz rms, rad/s (0.5 s windows)")
    ax.set_title("train (blue) and held-out (orange) windows by class; dashed: THETA")
    ax.grid(alpha=0.3)
    plt.tight_layout()
    plt.savefig(os.path.join(figdir, "imu-witness-dist.png"), dpi=75)
    plt.close(fig)


def figure_roc(rows: List[Row], figdir: str) -> None:
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    grid = np.concatenate([[0.0], np.geomspace(5e-4, 0.5, 80), [10.0]])
    fig, axs = plt.subplots(1, 2, figsize=(10, 4))
    for ax, split in zip(axs, ("train", "test")):
        for name, mv, key, ls in (("moving, gyro", ("creep", "cruise", "pivot"), "g", "-"), ("creep only, gyro", ("creep",), "g", "-"), ("moving, accel", ("creep", "cruise", "pivot"), "a", ":"),
                                  ("creep only, accel", ("creep",), "a", ":")):
            pos, neg = sel(rows, split, ("stall",), key), sel(rows, split, mv, key)
            if len(pos) == 0 or len(neg) == 0:
                continue
            fa, hit = roc_points(pos, neg, grid)
            ax.plot(fa, hit, ls, label="%s  AUC %.3f (n %d / %d)" % (name, auc(neg, pos), len(pos), len(neg)))
        th_fa, th_hit = roc_points(sel(rows, split, ("stall",)), sel(rows, split, ("creep", "cruise", "pivot")), np.array([THETA]))
        ax.plot(th_fa, th_hit, "o", color="C3", label="THETA (gyro)")
        ax.set_xlabel("false alarm: share of moving windows called quiet")
        ax.set_ylabel("share of stalled windows called quiet")
        ax.set_title("%s recordings" % ("tuning" if split == "train" else "held-out"))
        ax.grid(alpha=0.3)
        ax.legend(fontsize=7, loc="lower right")
    plt.tight_layout()
    plt.savefig(os.path.join(figdir, "imu-witness-roc.png"), dpi=75)
    plt.close(fig)


def figure_level(rows: List[Row], figdir: str) -> None:
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, axs = plt.subplots(1, 2, figsize=(10, 3.8))
    colors = {"stall": "C3", "creep": "C2", "cruise": "C0", "pivot": "C4", "wheelsup": "C1"}
    for cls, col in colors.items():
        rs = [r for r in rows if r["cls"] == cls and r["okg"]]
        if not rs:
            continue
        axs[0].scatter([r["level"] for r in rs], [r["g"] + 1e-5 for r in rs], s=5, color=col, alpha=0.5, label=cls)
        axs[1].scatter([r["pack"] for r in rs], [r["g"] + 1e-5 for r in rs], s=5, color=col, alpha=0.5)
    for ax, xl in zip(axs, ("larger wheel's PWM (counts)", "pack voltage (V)")):
        ax.set_yscale("log")
        ax.axhline(THETA, color="k", ls="--", lw=1)
        ax.set_xlabel(xl)
        ax.set_ylabel("gyro 1.5-6 Hz rms (rad/s)")
        ax.grid(alpha=0.3)
    axs[0].legend(fontsize=7)
    plt.tight_layout()
    plt.savefig(os.path.join(figdir, "imu-witness-level.png"), dpi=75)
    plt.close(fig)


def write_labels(recs: Dict[str, iw.Rec], path: str) -> None:
    """The labelled runs as a CSV (recording, start s, end s, class, split, settle s, source): the drive runs; rest and head are by rule (imu_witness_labels.py)."""
    src = {(n, round(t, 2)): s for (n, t, _c, _st, s) in lb.RUNS}
    with open(path, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["recording", "start_s", "end_s", "class", "split", "settle_s", "source"])
        for name in lb.TRAIN + lb.TEST:
            rec = recs[name]
            for (s, e, cls, settle) in lb.run_classes(rec):
                source = ""
                for (n, t, _c, _st, sc) in lb.RUNS:
                    if n == name and abs(t - s) < 0.4:
                        source = sc
                if name == "starts-fwd-rev-01":
                    source = "gyro net turn: under 1.5 deg is a stall, else a pivot"
                w.writerow([name, "%.2f" % s, "%.2f" % e, cls, lb.split_of(name), "%.1f" % settle, source])
    _ = src


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("figdir")
    ap.add_argument("--recordings", default=os.path.expanduser("~/rover-data/recordings"))
    ap.add_argument("--odom-dir", default=None, help="slam-replay --odom outputs named <recording>.csv (for the odometry's own view; the study does not need them)")
    ap.add_argument("--labels-csv", default=None)
    a = ap.parse_args()
    os.makedirs(a.figdir, exist_ok=True)
    rows, recs = build_rows(a.recordings, a.odom_dir or "", 0.5)
    class_table(rows)
    roc_table(rows)
    dependence(rows)
    width_table(a.recordings, a.odom_dir or "")
    table = run_table(recs)
    run_summary(table)
    pulse_table(recs)
    figure_psd(recs, rows, a.figdir)
    figure_traces(recs, a.figdir)
    figure_dist(rows, a.figdir)
    figure_roc(rows, a.figdir)
    figure_level(rows, a.figdir)
    if a.labels_csv:
        write_labels(recs, a.labels_csv)
    return 0


if __name__ == "__main__":
    sys.exit(main())
