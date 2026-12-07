#!/usr/bin/env python3
"""The camera's attitude against pan, from the board's poses, as input for `pan_mount_fit_cli` (rover-bot#39).

    pan_mount_samples.py DET.json... --frame FRAME.json [--bin-deg 2] [--min-corners 10] [--max-rms 0.6] > samples.csv

DET.json are the outputs of `board_truth.py detect`; FRAME.json is `board_truth.py frame`'s (it holds the vertical in
the board's frame, `up_board`). For every frame with a good board pose it takes the camera's pitch (down positive) and
roll (right side down) against gravity, and the camera's heading in the floor's frame; frames are then averaged in bins
of pan (per recording), because the rover stood still at pan 0 for most of the time and would otherwise outweigh the
rest. The heading is only a heading CHANGE: the camera's heading less its heading at pan 0 in the same unbroken view
(frames less than 1.5 s apart, one of them within 1.5 degrees of pan 0); a bin without such a view has no heading.

Output, one line per bin: `recording pan_deg pitch_down_deg roll_deg heading_deg|nan frames`. Read-only; needs
numpy and cv2 (robo-control's .venv: `/home/claw/code/robo-control/.venv/bin/python -I`).
"""
from __future__ import annotations

import argparse
import json
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import board_truth as bt  # noqa: E402


def frames_of(det: dict, up_board: np.ndarray, fl: "bt.Floor", min_corners: int, max_rms: float) -> list[dict]:
    rows = []
    for r in det["frames"]:
        if not bt.good_pose(r, min_corners, max_rms):
            continue
        _, Rbc = bt.camera_in_board(np.array(r["rvec"]), np.array(r["tvec"]))
        u = Rbc.T @ up_board  # the vertical in the camera's frame (x right, y down, z forward)
        pitch, roll = bt.pitch_roll_from_up(u)
        rows.append({"t": r["t"], "pan": r["pan"], "pitch": pitch, "roll": roll, "psi": fl.heading_deg(Rbc[:, 2])})
    return rows


def with_heading_change(rows: list[dict], gap: float = 1.5, pan0_tol: float = 1.5) -> None:
    run: list[dict] = []
    runs: list[list[dict]] = []
    for r in rows:
        if run and r["t"] - run[-1]["t"] > gap:
            runs.append(run)
            run = []
        run.append(r)
    if run:
        runs.append(run)
    for run in runs:
        ref = [r["psi"] for r in run if abs(r["pan"]) <= pan0_tol]
        for r in run:
            r["dpsi"] = (r["psi"] - float(np.mean(ref))) if ref else float("nan")
            if not math.isnan(r["dpsi"]):
                r["dpsi"] = (r["dpsi"] + 180.0) % 360.0 - 180.0


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("det", nargs="+")
    ap.add_argument("--frame", required=True)
    ap.add_argument("--bin-deg", type=float, default=2.0)
    ap.add_argument("--min-corners", type=int, default=10)
    ap.add_argument("--max-rms", type=float, default=0.6)
    a = ap.parse_args()
    up = np.array(json.load(open(a.frame))["up_board"], float)
    up /= np.linalg.norm(up)
    fl = bt.Floor(up)
    for path in a.det:
        det = json.load(open(path))
        rows = frames_of(det, up, fl, a.min_corners, a.max_rms)
        with_heading_change(rows)
        bins: dict[int, list[dict]] = {}
        for r in rows:
            bins.setdefault(int(round(r["pan"] / a.bin_deg)), []).append(r)
        for k in sorted(bins):
            b = bins[k]
            d = [r["dpsi"] for r in b if not math.isnan(r["dpsi"])]
            print("%s %.3f %.4f %.4f %s %d" % (det["recording"], float(np.mean([r["pan"] for r in b])), float(np.mean([r["pitch"] for r in b])),
                                              float(np.mean([r["roll"] for r in b])), ("%.4f" % float(np.mean(d))) if len(d) >= max(1, len(b) // 2) else "nan", len(b)))


if __name__ == "__main__":
    main()
