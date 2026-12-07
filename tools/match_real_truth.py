#!/usr/bin/env python3
"""True relative poses of real station views from the printed board and the floor tag (rover-bot#45, docs/2026-12-07-match-real.md).

    match_real_truth.py windows OUTDIR REC_DIR... [--det DETDIR] [--frame FRAME.json]
        Rest windows of each recording (the wheels not driven) in which the board (or the floor tag) gives the camera's pose,
        and the body's pose in the floor frame from them through the recorded pan and the measured mount (pi/slam/pan_mount.hpp's
        model, the values of docs/2026-12-07-pan-mount.md). Writes OUTDIR/windows.tsv (one row per window: boot times, body pose,
        its uncertainty), OUTDIR/frames.tsv (one row per frame that has a pose: the body's yaw and the residual tilt it implies) and
        OUTDIR/masks.tsv (per frame of a window: the board's and the tag's outline in pixels, for the masked run).
    match_real_truth.py summary TSV...
        The summary of slam-match-real's table (acceptance, share within 2 and 3 sd, worst accepted error, heading-only against full).

The detections are board_truth.py's (`board_truth.py detect REC OUT.json`; read-only recordings). Body frame: x ahead, y left, z up;
the floor frame is board_truth.Floor's (x along the board's normal projected on the floor, y to its left, z up).
Needs numpy and cv2 (robo-control's .venv).
"""
from __future__ import annotations

import argparse
import collections
import csv
import json
import math
import os
import sys
from typing import Any

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import board_truth as bt  # noqa: E402  (the same directory)

DEG = math.pi / 180.0
HEAD_AHEAD_M = 0.08          # pi/slam/sweep_check.hpp: the pan axis ahead of the axle's middle; the "body origin" of the table
WINDOW_SETTLE_S = 0.4        # after the wheels stop
MAX_WINDOW_S = 11.0          # the collector keeps 224 frames (15 s) of history
MIN_WINDOW_S = 1.5
MASK_DILATE_PX = 24

# The measured mount (pi/rover.conf's slam_mount_*): axis pitch, axis roll, mount pitch, mount roll (decidegrees), gain, lens ahead.
MOUNT = dict(axis_pitch=-2.0 * DEG, axis_roll=-0.2 * DEG, mount_pitch=-2.7 * DEG, mount_roll=2.3 * DEG, gain=1.016, lens=0.05)
# The alternative for the truth's own uncertainty: no tilted axis, the pan-0 attitude (-4.7, +2.2) as a fixed mount, gain 1.
MOUNT_ALT = dict(axis_pitch=0.0, axis_roll=0.0, mount_pitch=-4.7 * DEG, mount_roll=2.2 * DEG, gain=1.0, lens=0.034)


def rx(a: float) -> np.ndarray:
    c, s = math.cos(a), math.sin(a)
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])


def ry(a: float) -> np.ndarray:
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def rz(a: float) -> np.ndarray:
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def pan_pose(m: dict[str, float], pan_deg: float) -> tuple[np.ndarray, np.ndarray]:
    """pan_mount.hpp's pan_pose: R (camera forward frame -> body) and the lens relative to the pivot in the body frame."""
    head = ry(m["axis_pitch"]) @ rx(m["axis_roll"]) @ rz(m["gain"] * pan_deg * DEG)
    return head @ ry(m["mount_pitch"]) @ rx(m["mount_roll"]), m["lens"] * head[:, 0]


# OpenCV camera axes (x right, y down, z forward) -> the forward frame (x ahead, y left, z up)
M_CV2FWD = np.array([[0, 0, 1.0], [-1, 0, 0], [0, -1, 0]])


def floor_matrix(fl: bt.Floor) -> np.ndarray:
    """Columns ez, eL, up (board coordinates): floor coordinates = F^T v."""
    return np.stack([fl.ez, fl.eL, fl.up], axis=1)


def body_from_camera(Rbc: np.ndarray, C: np.ndarray, pan_deg: float, F: np.ndarray, m: dict[str, float]) -> dict[str, Any]:
    """From the camera's pose in the board's frame (camera axes as columns, position) and the pan: the body's rotation in the floor
    frame (yaw, residual pitch and roll), the pan axis's position in the floor frame."""
    R, lens = pan_pose(m, pan_deg)
    Rb = F.T @ Rbc @ M_CV2FWD.T @ R.T
    yaw = math.atan2(Rb[1, 0], Rb[0, 0])
    pitch_down = -math.asin(max(-1.0, min(1.0, Rb[2, 0])))
    roll = math.atan2(Rb[2, 1], Rb[2, 2])
    pivot = F.T @ C - Rb @ lens
    return {"yaw": yaw, "pitch": pitch_down, "roll": roll, "pivot": pivot, "Rb": Rb}


def camera_from_body(yaw: float, pitch: float, roll: float, pivot: np.ndarray, pan_deg: float, F: np.ndarray, m: dict[str, float]) -> tuple[np.ndarray, np.ndarray]:
    """The inverse: the camera's rotation (camera axes as columns, in the board frame) and position from the body's pose and the pan."""
    R, lens = pan_pose(m, pan_deg)
    Rb = rz(yaw) @ ry(pitch) @ rx(roll)
    Rcf = Rb @ R                               # forward frame -> floor
    Rbc = F @ Rcf @ M_CV2FWD                   # camera (cv) axes -> board
    C = F @ (pivot + Rb @ lens)
    return Rbc, C


# ------------------------------------------------------------------ the pose of one frame, with its uncertainty

def pose_sd(row: dict[str, Any], det: Any, rng: np.random.Generator, F: np.ndarray, pan: float, n: int = 60) -> tuple[float, float]:
    """The formal sd of the body's yaw (deg) and of the pivot's position (mm, rms of x and y) from the board's corners: the
    solvePnP Jacobian with the sigma of the reprojection rms (at least 0.25 px), perturbed n times."""
    ids = np.array(row["ids"], int)
    px = np.array(row["px"], float)
    o = det.obj[ids].astype(np.float64).reshape(-1, 1, 3)
    rv = np.array(row["rvec"], float).reshape(3, 1)
    tv = np.array(row["tvec"], float).reshape(3, 1)
    _, jac = bt.cv2.projectPoints(o, rv, tv, bt.K, bt.DIST)
    J = jac[:, :6]
    sigma = max(row["rms"] * math.sqrt(2.0 * len(ids) / max(2.0 * len(ids) - 6.0, 1.0)), 0.25)
    try:
        cov = np.linalg.inv(J.T @ J) * sigma * sigma
        L = np.linalg.cholesky(cov)
    except np.linalg.LinAlgError:
        return 9.9, 99.0
    ys, ps = [], []
    for _ in range(n):
        d = L @ rng.standard_normal(6)
        r2 = rv.ravel() + d[:3]
        t2 = tv.ravel() + d[3:]
        C, Rbc = bt.camera_in_board(r2, t2)
        b = body_from_camera(Rbc, C, pan, F, MOUNT)
        ys.append(b["yaw"])
        ps.append(b["pivot"][:2])
    ps_a = np.array(ps)
    return float(np.std(np.unwrap(ys))) / DEG, 1000.0 * float(np.sqrt(np.sum(np.var(ps_a, axis=0))))


# ------------------------------------------------------------------ windows

def rest_windows(rec: bt.Recording) -> list[tuple[float, float]]:
    """Intervals (boot seconds) in which no State has the wheels driven, trimmed by WINDOW_SETTLE_S after the last driven one."""
    st_t, st_v, _ = rec.events()
    driven = (np.abs(np.nan_to_num(st_v[:, 2])) + np.abs(np.nan_to_num(st_v[:, 3]))) > 1e-6
    t1 = rec.t(len(rec) - 1)
    out: list[tuple[float, float]] = []
    start: float | None = None
    seen_driven = False
    for t, d in zip(st_t, driven):
        if d:
            if start is not None:
                out.append((start, float(t)))
                start = None
            seen_driven = True
        elif start is None:
            start = float(t) + (WINDOW_SETTLE_S if seen_driven else 0.0)
    if start is not None:
        out.append((start, t1))
    return [(a, b) for a, b in out if b - a >= MIN_WINDOW_S]


def split_window(a: float, b: float, per: float = MAX_WINDOW_S, keep: int = 2) -> list[tuple[float, float]]:
    """A long rest is cut into pieces of at most `per` seconds; only the first and the last `keep // 2` are kept (the rest repeat the same pose)."""
    n = max(1, int(math.ceil((b - a) / per)))
    pieces = [(a + (b - a) * k / n, a + (b - a) * (k + 1) / n) for k in range(n)]
    if n <= keep:
        return pieces
    return pieces[: keep // 2] + pieces[-(keep // 2):]


def board_outline() -> np.ndarray:
    w, h = bt.BOARD_W_M, bt.BOARD_H_M
    return np.array([[0, 0, 0], [w, 0, 0], [w, h, 0], [0, h, 0]], float)


def project(pts_board: np.ndarray, Rbc: np.ndarray, C: np.ndarray) -> np.ndarray | None:
    Rcb = Rbc.T
    tvec = -Rcb @ C
    cam = (Rcb @ pts_board.T).T + tvec
    if np.any(cam[:, 2] < 0.05):
        return None
    rv, _ = bt.cv2.Rodrigues(Rcb)
    px, _ = bt.cv2.projectPoints(pts_board.reshape(-1, 1, 3), rv, tvec.reshape(3, 1), bt.K, bt.DIST)
    return px.reshape(-1, 2)


def cmd_windows(args: argparse.Namespace) -> int:
    os.makedirs(args.outdir, exist_ok=True)
    tf = json.load(open(args.frame))
    fl = bt.Floor(tf["up_board"])
    F = floor_matrix(fl)
    tag_pts = np.array(tf["centre_board_m"]) + (np.array(tf["rotation_board"]) @ bt.tag_object_points(bt.TAG_SIZE_M).T).T
    outline = board_outline()
    det = bt.Detector()
    rng = np.random.default_rng(7)
    wf = open(os.path.join(args.outdir, "windows.tsv"), "w")
    ff = open(os.path.join(args.outdir, "frames.tsv"), "w")
    mf = open(os.path.join(args.outdir, "masks.tsv"), "w")
    wf.write("win\trec\tt0_boot_s\tt1_boot_s\tsrc\tn_frames\tn_board\tn_tag\tcorners_min\trms_mean\tx_m\ty_m\tyaw_deg\tpitch_res_deg\troll_res_deg\tpivot_z_m\t"
             "sd_xy_mm\tsd_yaw_deg\tscatter_yaw_deg\tscatter_xy_mm\tformal_yaw_deg\tformal_xy_mm\talt_dyaw_deg\talt_dxy_mm\tpans\n")
    ff.write("win\trec\tframe\tts\tpan\tsrc\tcorners\trms\tyaw_deg\tpitch_res_deg\troll_res_deg\tx_m\ty_m\tsd_yaw_deg\tsd_xy_mm\n")
    mf.write("rec\tframe\tt_boot_s\tboard\ttag\n")
    wid = 0
    for rec_dir in args.rec:
        rec = bt.Recording(rec_dir)
        d = json.load(open(os.path.join(args.det, rec.name + ".json")))
        rows = d["frames"]
        rest = rest_windows(rec)
        for (a, b) in rest:
            # the frames of the rest with a pose
            use: list[dict[str, Any]] = []
            for r in rows:
                if not (a <= r["t"] <= b):
                    continue
                src = None
                if bt.good_pose(r, 8, 1.0):
                    C, Rbc = bt.camera_in_board(np.array(r["rvec"]), np.array(r["tvec"]))
                    src = "board"
                else:
                    cp = bt.tag_camera_pose(r, tf) if r.get("tags") else None
                    if cp is not None:
                        C, Rbc = cp
                        src = "tag"
                if src is None:
                    continue
                bm = body_from_camera(Rbc, C, r["pan"], F, MOUNT)
                ba = body_from_camera(Rbc, C, r["pan"], F, MOUNT_ALT)
                if src == "board":
                    sdy, sdp = pose_sd(r, det, rng, F, r["pan"])
                else:
                    sdy, sdp = 1.5, 10.0  # the 80 mm tag at 0.6 to 0.8 m: 1 to 2 deg, about 1 cm (docs/2026-12-06-board-ground-truth.md)
                use.append({"r": r, "src": src, "m": bm, "a": ba, "sdy": sdy, "sdp": sdp, "C": C, "Rbc": Rbc})
            if len(use) < 3:
                continue
            yaws = np.unwrap([u["m"]["yaw"] for u in use])
            xy = np.array([u["m"]["pivot"][:2] for u in use])
            yaw_m = float(np.mean(yaws))
            yaw_a = float(np.mean(np.unwrap([u["a"]["yaw"] for u in use])))
            xy_m = xy.mean(axis=0)
            xy_a = np.mean([u["a"]["pivot"][:2] for u in use], axis=0)
            body_xy = xy_m - HEAD_AHEAD_M * np.array([math.cos(yaw_m), math.sin(yaw_m)])
            scat_y = float(np.std(yaws)) / DEG
            scat_xy = 1000.0 * float(np.sqrt(np.sum(np.var(xy, axis=0))))
            form_y = float(np.mean([u["sdy"] for u in use]))
            form_xy = float(np.mean([u["sdp"] for u in use]))
            n_eff = min(len(use), 4)
            alt_dy = (yaw_a - yaw_m) / DEG
            alt_dxy = 1000.0 * float(np.linalg.norm(xy_a - xy_m))
            sd_y = math.sqrt(form_y ** 2 / n_eff + scat_y ** 2 + (0.5 * alt_dy) ** 2)
            sd_xy = math.sqrt(form_xy ** 2 / n_eff + scat_xy ** 2 + (0.5 * alt_dxy) ** 2)
            nb = sum(1 for u in use if u["src"] == "board")
            nt = len(use) - nb
            pitch_m = float(np.mean([u["m"]["pitch"] for u in use]))
            roll_m = float(np.mean([u["m"]["roll"] for u in use]))
            z_m = float(np.mean([u["m"]["pivot"][2] for u in use]))
            pans = sorted({round(u["r"]["pan"]) for u in use})
            src_w = "board" if nt == 0 else ("tag" if nb == 0 else "board+tag")
            rms_mean = float(np.mean([u["r"]["rms"] for u in use if u["src"] == "board"])) if nb else float("nan")
            cmin = min((u["r"]["n"] for u in use if u["src"] == "board"), default=0)
            for (pa, pb) in split_window(a, b):
                if pb - pa < MIN_WINDOW_S:
                    continue
                wf.write("%d\t%s\t%.6f\t%.6f\t%s\t%d\t%d\t%d\t%d\t%.3f\t%.5f\t%.5f\t%.3f\t%.3f\t%.3f\t%.4f\t%.2f\t%.3f\t%.3f\t%.2f\t%.3f\t%.2f\t%.3f\t%.2f\t%s\n" % (
                    wid, rec.name, pa, pb, src_w, len(use), nb, nt, cmin, rms_mean, body_xy[0], body_xy[1], yaw_m / DEG, pitch_m / DEG, roll_m / DEG, z_m,
                    sd_xy, sd_y, scat_y, scat_xy, form_y, form_xy, alt_dy, alt_dxy, ",".join(str(p) for p in pans)))
                wid += 1
            wnum = wid - 1
            for u in use:
                r = u["r"]
                ff.write("%d\t%s\t%d\t%.3f\t%.1f\t%s\t%d\t%.3f\t%.3f\t%.3f\t%.3f\t%.4f\t%.4f\t%.3f\t%.1f\n" % (
                    wnum, rec.name, r["i"], r["ts"], r["pan"], u["src"], r["n"], r.get("rms", float("nan")), u["m"]["yaw"] / DEG, u["m"]["pitch"] / DEG,
                    u["m"]["roll"] / DEG, u["m"]["pivot"][0], u["m"]["pivot"][1], u["sdy"], u["sdp"]))
            # masks of every frame of the rest: the detection's own pose where there is one, else the pose the window's mean body pose and the
            # frame's pan predict
            for r in rows:
                if not (a <= r["t"] <= b):
                    continue
                own = next((u for u in use if u["r"]["i"] == r["i"]), None)
                if own is not None and own["src"] == "board":
                    Rbc, C = own["Rbc"], own["C"]
                else:
                    Rbc, C = camera_from_body(yaw_m, pitch_m, roll_m, np.array([xy_m[0], xy_m[1], z_m]), r["pan"], F, MOUNT)
                bp = project(outline, Rbc, C)
                tp = project(tag_pts, Rbc, C)
                mf.write("%s\t%d\t%.6f\t%s\t%s\n" % (rec.name, r["i"], r["t"], ",".join("%.1f,%.1f" % (x, y) for x, y in bp) if bp is not None else "-",
                                               ",".join("%.1f,%.1f" % (x, y) for x, y in tp) if tp is not None else "-"))
    for f in (wf, ff, mf):
        f.close()
    return 0


# ------------------------------------------------------------------ the summary of the match table

def fnum(s: Any) -> float:
    try:
        return float(s)
    except (TypeError, ValueError):
        return math.nan


def share(vals: list[float], k: float) -> str:
    vals = [v for v in vals if not math.isnan(v)]
    if not vals:
        return "n/a"
    n = sum(1 for v in vals if abs(v) <= k)
    return "%d of %d (%.0f %%)" % (n, len(vals), 100.0 * n / len(vals))


def summarise(rows: list[dict[str, str]], title: str, out: Any) -> None:
    out.write("== %s ==\n" % title)
    n = len(rows)
    if n == 0:
        out.write("  no rows\n")
        return
    acc = [r for r in rows if r["verdict"] in ("full", "heading")]
    full = [r for r in rows if r["verdict"] == "full"]
    hd = [r for r in rows if r["verdict"] == "heading"]
    out.write("  pairs %d: accepted %d (%.0f %%): full %d, heading only %d; refused %d\n" % (n, len(acc), 100.0 * len(acc) / n, len(full), len(hd), n - len(acc)))
    for g, c in collections.Counter(r["why"] for r in rows if r["verdict"] == "refused").most_common():
        out.write("    refused by %-62s %d\n" % (g, c))
    if acc:
        ed = [fnum(r["err_delta_sd"]) for r in acc]
        out.write("  accepted, heading: within 2 claimed sd %s, within 3 sd %s; worst %.1f deg; median |error| %.2f deg; mean claimed sd %.2f deg\n" % (
            share(ed, 2), share(ed, 3), max(abs(fnum(r["err_delta"])) for r in acc),
            sorted(abs(fnum(r["err_delta"])) for r in acc)[len(acc) // 2], sum(fnum(r["sd_delta"]) for r in acc) / len(acc)))
        ed_t = [fnum(r["err_delta"]) / math.hypot(fnum(r["sd_delta"]), fnum(r["true_sd_delta"])) for r in acc]
        out.write("    ... with the truth's own sd added in quadrature: within 2 sd %s, within 3 sd %s\n" % (share(ed_t, 2), share(ed_t, 3)))
        ed2 = [fnum(r["err_delta"]) / math.hypot(fnum(r["sd_delta"]), 2.0) for r in acc]
        out.write("    ... with a 2 deg floor on the claimed sd (quadrature): within 2 sd %s, within 3 sd %s\n" % (share(ed2, 2), share(ed2, 3)))
    if full:
        ea = [fnum(r["err_alpha_sd"]) for r in full]
        out.write("  accepted full, direction: within 2 claimed sd %s, within 3 sd %s; worst %.1f deg\n" % (
            share(ea, 2), share(ea, 3), max(abs(fnum(r["err_alpha"])) for r in full)))
        ea2 = [fnum(r["err_alpha"]) / math.hypot(fnum(r["sd_alpha"]), 2.0) for r in full]
        out.write("    ... with a 2 deg floor on the direction's sd: within 2 sd %s, within 3 sd %s\n" % (share(ea2, 2), share(ea2, 3)))
    if hd:
        out.write("  heading-only accepted %d: within 2 sd %s; worst %.1f deg\n" % (len(hd), share([fnum(r["err_delta_sd"]) for r in hd], 2), max(abs(fnum(r["err_delta"])) for r in hd)))
    if full:
        out.write("  full accepted %d: heading within 2 sd %s; worst %.1f deg\n" % (len(full), share([fnum(r["err_delta_sd"]) for r in full], 2), max(abs(fnum(r["err_delta"])) for r in full)))


def cmd_summary(args: argparse.Namespace) -> int:
    rows: list[dict[str, str]] = []
    for p in args.tsv:
        with open(p) as f:
            rows += list(csv.DictReader(f, delimiter="\t"))
    summarise(rows, "all %d pairs" % len(rows), sys.stdout)
    if args.by:
        groups: dict[str, list[dict[str, str]]] = collections.OrderedDict()
        for r in rows:
            groups.setdefault(r[args.by], []).append(r)
        for k, v in groups.items():
            summarise(v, "%s = %s" % (args.by, k), sys.stdout)
    return 0


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)
    w = sub.add_parser("windows")
    w.add_argument("outdir")
    w.add_argument("rec", nargs="+")
    w.add_argument("--det", default=os.path.expanduser("~/rover-data/maps/2026-12-06/board-truth/det"))
    w.add_argument("--frame", default=os.path.expanduser("~/rover-data/maps/2026-12-06/board-truth/frame.json"))
    s = sub.add_parser("summary")
    s.add_argument("tsv", nargs="+")
    s.add_argument("--by", default="")
    args = ap.parse_args()
    return cmd_windows(args) if args.cmd == "windows" else cmd_summary(args)


if __name__ == "__main__":
    sys.exit(main())
