"""The numbers of docs/2026-12-06-slam-front-end.md from slam-replay's CSV (stdlib only).

    slam_evidence.py still  CSV                 noise floor of a recording with the body still
    slam_evidence.py drive  CSV                 camera and gyro while the wheels were driven (on a stand)
    slam_evidence.py pan    CSV [FROM TO]       the head's pan sweep against the image's far-field turn
    slam_evidence.py gyro   CSV                 gyro bias, spread and what a restart did

CSV is `slam-replay DIR --csv CSV` output (one row per frame, angles in degrees, lengths in mm).
Times in the CSV are boot-clock ns; seconds below are from the first frame.
"""
import csv
import math
import statistics
import sys
from typing import Dict, List, Sequence, Tuple

Row = Dict[str, float]


def load(path: str) -> List[Row]:
    rows: List[Row] = []
    with open(path, newline="") as f:
        for r in csv.DictReader(f):
            rows.append({k: float(v) for k, v in r.items()})
    t0 = rows[0]["t_ns"]
    for r in rows:
        r["t_s"] = (r["t_ns"] - t0) / 1e9
    return rows


def stats(xs: Sequence[float]) -> Tuple[float, float, float, float]:
    """mean, standard deviation, min, max."""
    if not xs:
        return (float("nan"),) * 4
    m = statistics.fmean(xs)
    sd = statistics.pstdev(xs) if len(xs) > 1 else 0.0
    return m, sd, min(xs), max(xs)


def line(name: str, xs: Sequence[float], unit: str) -> None:
    m, sd, lo, hi = stats(xs)
    print(f"  {name:<28} n {len(xs):5d}  mean {m:+9.4f}  sd {sd:8.4f}  min {lo:+9.4f}  max {hi:+9.4f}  {unit}")


def with_prev(rows: List[Row]) -> List[Row]:
    return [r for r in rows if r["have_prev"] == 1]


def cmd_still(rows: List[Row]) -> None:
    rs = with_prev(rows)
    print(f"frames {len(rows)}, with a frame before {len(rs)}, {rows[-1]['t_s']:.1f} s")
    line("far-field turn", [r["far_turn_deg"] for r in rs if r["far_valid"]], "deg / frame")
    line("floor turn", [r["floor_turn_deg"] for r in rs if r["floor_valid"]], "deg / frame")
    line("floor forward", [r["floor_fwd_mm"] for r in rs if r["floor_valid"]], "mm / frame")
    line("floor sideways", [r["floor_left_mm"] for r in rs if r["floor_valid"]], "mm / frame")
    line("median shift of all tracks", [r["median_shift_px"] for r in rs], "px")
    line("kept tracks", [r["kept_total"] for r in rs], "points")
    line("floor inliers", [r["floor_inliers"] for r in rs if r["floor_valid"]], "points")
    line("floor rms residual", [r["floor_rms_px"] for r in rs if r["floor_valid"]], "px")
    n = len(rs)
    moving = [r for r in rs if r["no_motion"] == 0]
    print(f"  frames not flagged 'no motion': {len(moving)} of {n} ({100.0 * len(moving) / n:.2f} %)")
    if moving:
        print("   at s:", " ".join(f"{r['t_s']:.1f}" for r in moving[:20]))
    big = [r for r in rs if r["floor_valid"] and (abs(r["floor_fwd_mm"]) > 2.0 or abs(r["floor_turn_deg"]) > 0.05)]
    print(f"  frames whose floor fit says more than 2 mm or 0.05 deg: {len(big)} of {n} ({100.0 * len(big) / n:.2f} %)")
    bigf = [r for r in rs if r["far_valid"] and abs(r["far_turn_deg"]) > 0.05]
    print(f"  frames whose far-field turn is over 0.05 deg: {len(bigf)} of {n} ({100.0 * len(bigf) / n:.2f} %)")
    cum_far = sum(r["far_turn_deg"] for r in rs if r["far_valid"])
    cum_fwd = sum(r["floor_fwd_mm"] for r in rs if r["floor_valid"])
    cum_left = sum(r["floor_left_mm"] for r in rs if r["floor_valid"])
    cum_turn = sum(r["floor_turn_deg"] for r in rs if r["floor_valid"])
    print(f"  summed over the run: far turn {cum_far:+.3f} deg, floor turn {cum_turn:+.3f} deg, forward {cum_fwd:+.1f} mm, sideways {cum_left:+.1f} mm")


def segments(rows: List[Row], key: str, thresh: float) -> List[Tuple[float, float]]:
    """Stretches of time (s) where |key| is above thresh, joined over gaps under 0.3 s."""
    out: List[List[float]] = []
    for r in rows:
        if r[key] > thresh:
            if out and r["t_s"] - out[-1][1] < 0.3:
                out[-1][1] = r["t_s"]
            else:
                out.append([r["t_s"], r["t_s"]])
    return [(a, b) for a, b in out]


def cmd_drive(rows: List[Row]) -> None:
    rs = with_prev(rows)
    drive = segments(rs, "drive_pwm", 0.5)
    print(f"stretches with the wheels driven (applied |PWM| over 0.5): {len(drive)}")
    for a, b in drive:
        sel = [r for r in rs if a - 0.0 <= r["t_s"] <= b + 0.2]
        pwm = max(r["drive_pwm"] for r in sel)
        cmd = [r for r in sel if r["command_valid"] and (abs(r["cmd_linear"]) > 0 or abs(r["cmd_angular"]) > 0)]
        nm = [r for r in sel if r["no_motion"] == 1]
        print(f"- {a:6.2f} to {b:6.2f} s: {len(sel)} frames, PWM up to {pwm:.0f}, non-zero command on {len(cmd)}, 'no motion seen' on {len(nm)} ({100.0 * len(nm) / len(sel):.1f} %)")
        line("median shift", [r["median_shift_px"] for r in sel], "px")
        line("far-field turn", [r["far_turn_deg"] for r in sel if r["far_valid"]], "deg / frame")
        line("floor forward", [r["floor_fwd_mm"] for r in sel if r["floor_valid"]], "mm / frame")
        line("floor turn", [r["floor_turn_deg"] for r in sel if r["floor_valid"]], "deg / frame")
        line("gyro turn", [r["gyro_turn_deg"] for r in sel if r["gyro_valid"]], "deg / frame")
    allsel = [r for r in rs if r["drive_pwm"] > 0.5]
    nm = [r for r in allsel if r["no_motion"] == 1]
    print(f"all driven frames: {len(allsel)}, 'no motion seen' on {len(nm)} ({100.0 * len(nm) / max(1, len(allsel)):.1f} %)")
    idle = [r for r in rs if r["drive_pwm"] <= 0.5 and r["pan_change_deg"] == 0.0]
    nmi = [r for r in idle if r["no_motion"] == 1]
    print(f"frames with the wheels off and the head still: {len(idle)}, 'no motion seen' on {len(nmi)} ({100.0 * len(nmi) / max(1, len(idle)):.1f} %)")
    print("(the STUCK signature is wheels driven, no motion seen, gyro still)")


def xcorr_lag(a: List[float], b: List[float], dt: float, max_lag_frames: int) -> List[Tuple[float, float]]:
    """Correlation of a[i] with b[i+k] for lags k in frames; returns (lag in s, normalised correlation)."""
    out = []
    for k in range(-max_lag_frames, max_lag_frames + 1):
        xs, ys = [], []
        for i in range(len(a)):
            j = i + k
            if 0 <= j < len(b):
                xs.append(a[i])
                ys.append(b[j])
        if len(xs) < 5:
            continue
        mx, my = statistics.fmean(xs), statistics.fmean(ys)
        sxx = sum((x - mx) ** 2 for x in xs)
        syy = sum((y - my) ** 2 for y in ys)
        sxy = sum((x - mx) * (y - my) for x, y in zip(xs, ys))
        out.append((k * dt, sxy / math.sqrt(sxx * syy) if sxx > 0 and syy > 0 else 0.0))
    return out


def cmd_pan(rows: List[Row], t_from: float, t_to: float) -> None:
    rs = [r for r in with_prev(rows) if t_from <= r["t_s"] <= t_to]
    dt = statistics.median(r["dt_ms"] for r in rs) / 1000.0
    pan_change = [r["pan_change_deg"] for r in rs]
    cam = [r["far_turn_deg"] if r["far_valid"] else 0.0 for r in rs]
    moving = [r for r in rs if abs(r["pan_change_deg"]) > 0.5]
    print(f"frames {len(rs)} from {t_from:.1f} to {t_to:.1f} s, frame step {dt * 1000:.2f} ms; the head moved more than 0.5 deg on {len(moving)}")
    pan_sum = sum(pan_change)
    cam_sum = sum(cam)
    print(f"  summed pan change (State, interpolated, pan sign applied): {pan_sum:+.3f} deg; summed far-field turn: {cam_sum:+.3f} deg")
    # Peak-to-peak excursions: cumulative sums.
    cp, cc = 0.0, 0.0
    cps, ccs = [], []
    for p, c in zip(pan_change, cam):
        cp += p
        cc += c
        cps.append(cp)
        ccs.append(cc)
    print(f"  cumulative pan: min {min(cps):+.2f} max {max(cps):+.2f} deg; cumulative image turn: min {min(ccs):+.2f} max {max(ccs):+.2f} deg")
    # Scale: slope of image turn on pan change over the moving frames (least squares through the origin and with intercept).
    px = [r["pan_change_deg"] for r in moving]
    py = [r["far_turn_deg"] for r in moving if True]
    if len(px) >= 3:
        sxx = sum(x * x for x in px)
        sxy = sum(x * y for x, y in zip(px, py))
        print(f"  scale, image turn on pan change, through the origin, moving frames: {sxy / sxx:+.4f}  (n {len(px)})")
        mx, my = statistics.fmean(px), statistics.fmean(py)
        slope = sum((x - mx) * (y - my) for x, y in zip(px, py)) / sum((x - mx) ** 2 for x in px)
        print(f"  scale with an intercept: {slope:+.4f}")
        res = [y - sxy / sxx * x for x, y in zip(px, py)]
        print(f"  residual per frame after the scale: rms {math.sqrt(statistics.fmean([e * e for e in res])):.3f} deg, max {max(abs(e) for e in res):.3f} deg")
    ratio = cam_sum / pan_sum if pan_sum else float("nan")
    print(f"  ratio of the sums: {ratio:+.4f}")
    # Per-frame behaviour against the rate of the pan.
    print("  by pan rate (deg per frame):  frames, far points kept, far spread, tracked share, image turn / pan change")
    for lo, hi in ((0.0, 0.5), (0.5, 1.5), (1.5, 2.5), (2.5, 3.5), (3.5, 99.0)):
        sel = [r for r in rs if lo <= abs(r["pan_change_deg"]) < hi]
        if not sel:
            continue
        kept = statistics.fmean(r["far_kept"] for r in sel)
        pts = statistics.fmean(r["far_pts"] for r in sel)
        spread = statistics.fmean(r["far_spread_deg"] for r in sel if r["far_valid"]) if any(r["far_valid"] for r in sel) else float("nan")
        sp = sum(r["pan_change_deg"] for r in sel)
        ratio_b = sum(r["far_turn_deg"] for r in sel if r["far_valid"]) / sp if sp else float("nan")
        invalid = sum(1 for r in sel if not r["far_valid"])
        print(f"    {lo:3.1f} to {hi:4.1f}: {len(sel):4d} frames, kept {kept:5.1f} of {pts:5.1f}, spread {spread:6.3f} deg, no far turn on {invalid}, ratio {ratio_b:+.3f}")
    # Lag: correlate the image turn with the pan change at shifts of the image against State.
    print("  cross-correlation of the far-field turn (frame k+lag) with the pan change (frame k): lag in ms, correlation")
    cc_ = xcorr_lag(pan_change, cam, dt, 6)
    best = max(cc_, key=lambda p: p[1])
    for lag, c in cc_:
        mark = "  <- best" if (lag, c) == best else ""
        print(f"    {lag * 1000:+7.1f} {c:+.4f}{mark}")
    # Parabolic refinement around the best lag.
    i = cc_.index(best)
    if 0 < i < len(cc_) - 1:
        y0, y1, y2 = cc_[i - 1][1], cc_[i][1], cc_[i + 1][1]
        den = y0 - 2 * y1 + y2
        off = 0.5 * (y0 - y2) / den if den else 0.0
        print(f"  best lag {best[0] * 1000:+.1f} ms, refined {(best[0] + off * dt) * 1000:+.1f} ms (positive: the image turns after State says the head did)")


def cmd_gyro(rows: List[Row]) -> None:
    rs = with_prev(rows)
    ok = [r for r in rs if r["gyro_valid"]]
    dt = statistics.median(r["dt_ms"] for r in rs) / 1000.0
    rate = [r["gyro_turn_deg"] / dt for r in ok]
    m, sd, lo, hi = stats(rate)
    print(f"frames {len(rs)}, with gyro {len(ok)}, without {len(rs) - len(ok)}")
    print(f"  yaw rate over the frames with gyro: mean (bias) {m:+.4f} deg/s, sd {sd:.4f}, min {lo:+.3f}, max {hi:+.3f}")
    drift = sum(r["gyro_turn_deg"] for r in ok)
    print(f"  summed gyro turn {drift:+.3f} deg over {rows[-1]['t_s']:.1f} s")
    for r in rs:
        if not r["gyro_valid"]:
            print(f"  frame at {r['t_s']:.3f} s: no gyro (covered {100 * r['gyro_covered']:.0f} % of the interval)")
    # The stretch around the gap: the rates just before and after.
    # (the first frames of a recording have no gyro before it starts: not a gap)
    gaps = [r["t_s"] for r in rs if not r["gyro_valid"] and r["t_s"] > 1.0]
    if gaps:
        a, b = min(gaps), max(gaps)
        before = [r["gyro_turn_deg"] / dt for r in ok if a - 3.0 <= r["t_s"] < a]
        after = [r["gyro_turn_deg"] / dt for r in ok if b < r["t_s"] <= b + 3.0]
        line("rate, 3 s before the gap", before, "deg/s")
        line("rate, 3 s after the gap", after, "deg/s")
    # Gyro against the camera: the body turn is the far-field turn less the head's.
    both = [r for r in ok if r["body_turn_valid"]]
    if both:
        line("gyro minus camera body turn", [r["gyro_turn_deg"] - r["cam_minus_head_deg"] for r in both], "deg / frame")


def main(argv: List[str]) -> int:
    if len(argv) < 3 or argv[1] not in ("still", "drive", "pan", "gyro"):
        print(__doc__)
        return 2
    rows = load(argv[2])
    if argv[1] == "still":
        cmd_still(rows)
    elif argv[1] == "drive":
        cmd_drive(rows)
    elif argv[1] == "pan":
        cmd_pan(rows, float(argv[3]) if len(argv) > 3 else 0.0, float(argv[4]) if len(argv) > 4 else 1e9)
    else:
        cmd_gyro(rows)
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv))
