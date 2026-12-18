#!/usr/bin/env python3
"""The head's mount from one recording of the calibration board during a pan sweep (rover-bot#39, #226): the slam_mount_* keys with their
uncertainties, or the reason why this recording cannot give them. `make head-calibration REC=...`; the operator's steps are in
docs/head-calibration.md.

    head_calibration.py REC [--bottom MM[,MM]] [--height MM] [--floor-tag ID] [--lens-ahead MM] [--out FILE]

REC is a recording directory (roverslam's: frames.bin, events.bin, meta.txt), or a directory of stills with a sweep.json (2026-12-04's). The
board is tools/board_truth.py's ChArUco board. The rover stands still and the head stops at a number of pans. What ties the board to the FLOOR
(without it the pan axis's tilt and the lens's height cannot be had, and nothing is written) is one or both of:
    --bottom MM[,MM] the height of the lower edge of the lowest squares above the floor, by ruler (at its left and right end, seen from the
                     rover), with --height, the lens's height by ruler (default: the recording's own setting). How far the board leans is fitted.
    --floor-tag ID   a tag36h11 tag (80 mm) lying flat on the floor in view. The ruler's height is then not used unless --height is given.

The model is pi/slam/pan_mount.hpp's: R(pan) = Ry(axis_pitch) Rx(axis_roll) Rz(gain pan) Ry(mount_pitch) Rx(mount_roll), the lens ahead of the pan
axis. How far ahead is NOT measured: at one distance of the board it and the gain do almost the same to the picture, so it is held at the recording's
own setting (the new head's 27 mm is its drawing's) or --lens-ahead, known to 3 mm. A second fit leaves it free: half the change of the angles is added
to their sds, and when its place is far from the given one the gain keeps its setting. One least-squares fit over the corners' pixels of all stops: the mount, the board's pose per stand of the rover (the wheels turned
between two stands), and at each stop a small error of the head (pan, and tilt: the servo's slop and the mast's play), whose sizes are estimated
from the data. So the uncertainties are those of a head that does not come to the same place twice, not of the corners' pixels alone; the
change of the answer for a focal length 10 px either way is added to them.

It writes OUT (default build/head-calibration/REC.conf, the form of pi/mounts/*.conf) and never anything on the rover. Exit 0: written; 1: refused
(a file from an earlier run at OUT is removed); 2: usage. Needs numpy and cv2 with aruco (robo-control's .venv). Local: no picture leaves it.
"""
from __future__ import annotations

import argparse
import json
import math
import os
import re
import sys
from dataclasses import dataclass, field, replace
from typing import Any

import cv2
import numpy as np

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(REPO, "tools"))
import board_truth as bt  # noqa: E402

D2R = math.pi / 180.0
SETTLE_S = 0.25           # the reported pan unchanged this long before a frame counts as a stop
WHEELS_S = 0.5            # and no wheel driven for this long
MIN_CORNERS = 8           # of the board's 24, for a stop to count
FOCAL_SD_PX = 10.0        # 625 to 646 px by which terms are free (docs/2026-12-04-slam-measurements.md)
RULER_HEIGHT_SD_M = 0.002
RULER_BOTTOM_SD_M = 0.0007
AHEAD_SD_M = 0.003        # the lens ahead of the pan axis: a drawing's or a ruler's
AHEAD_FREE_SD_M = 0.05
MAX_PLACE_SPLIT_M = 0.045  # that place left free against the given one: more and the gain is not written. A lens model 0.3 px wrong at the picture's
#                          corners moves the free one by about 20 mm (docs/2026-12-18-head-calibration.md), so it finds a gross error only
PAN_SLOP_FLOOR_DEG = 0.3  # the servo's dead band and its curve: a few stops that happen to agree are no evidence of less

NEW_HEAD_FROM_WALL_NS = 1797231600 * 10 ** 9  # recording_mount.hpp's kNewHeadFromWallNs: 2026-12-14 00:00 MST

# The refusals.
MIN_STOPS = 8
MIN_PANS = 5              # different pans among them, 3 degrees apart
MIN_PAN_RANGE = 35.0      # degrees
MAX_DISTANCE_M = 1.0      # a square is then 23 px
MAX_OBLIQUE_DEG = 45.0    # the line of sight against the board's normal
MAX_RMS_PX = 1.0
MAX_TILT_SLOP_DEG = 0.7   # the head's error in tilt from stop to stop: more is not a pan axis
MAX_PAN_SLOP_DEG = 2.5
# The board's place in the sweep's second half against its first: nearer or further (the corners' spacing says it well), aside (degrees as the lens
# sees it; the servo's own curve looks the same, 0.7 on the stand sweep of 2026-12-04), turned.
MAX_MOVED = (0.006, 1.5, 2.5)

# key -> (scale from the fit's unit to the key's, the largest sd with which it is written, in the key's unit)
KEY_LIMITS = {
    "slam_mount_axis_pitch_decideg": (10 / D2R, 6.0),
    "slam_mount_axis_roll_decideg": (10 / D2R, 6.0),
    "slam_mount_pitch_decideg": (10 / D2R, 6.0),
    "slam_mount_roll_decideg": (10 / D2R, 6.0),
    "slam_mount_gain_permille": (1000.0, 25.0),
    "slam_mount_lens_ahead_mm": (1000.0, 5.0),
    "slam_mount_height_mm": (1000.0, 5.0),
}
KEYS = list(KEY_LIMITS)
G_AP, G_AR, G_MP, G_MR, G_GAIN, G_AHEAD, G_LEFT, G_H = range(8)
KEY_PARAM = dict(zip(KEYS, (G_AP, G_AR, G_MP, G_MR, G_GAIN, G_AHEAD, G_H)))
NG, NS, NW = 8, 9, 3  # parameters: the mount's; a stand's (board pose 6, floor tag x, y, yaw); a stop's (pan, pitch, roll)


class Refused(Exception):
    """This recording does not give the answer; the message says why."""


@dataclass
class Stop:
    pan: float                    # State's, degrees
    stand: int
    ids: np.ndarray
    px: np.ndarray
    frames: int = 1
    tag: np.ndarray | None = None  # the floor tag's corners (4, 2)


# ---------------------------------------------------------------- the stops of a recording

def mean_corners(views: list[tuple[np.ndarray, np.ndarray]]) -> tuple[np.ndarray, np.ndarray]:
    """The corners seen in at least half the frames, each the mean of its places."""
    acc: dict[int, list[np.ndarray]] = {}
    for ids, px in views:
        for i, p in zip(ids, px):
            acc.setdefault(int(i), []).append(p)
    keep = sorted(i for i, v in acc.items() if 2 * len(v) >= len(views))
    return np.array(keep, int), np.array([np.median(acc[i], axis=0) for i in keep]).reshape(-1, 2)


def stops_of_recording(rec: bt.Recording, floor_tag: int | None, max_frames: int = 12) -> list[Stop]:
    """The head at rest and the wheels still: one Stop per pause of the head that sees the board."""
    st_t, st_v, _ = rec.events()
    ok = ~np.isnan(st_v[:, 0]) if len(st_t) else np.zeros(0, bool)
    if not ok.any():
        raise Refused("the recording holds no State with the head's pan (was roverd running?)")
    t, pan = st_t[ok], st_v[ok, 0]
    driven = np.abs(np.nan_to_num(st_v[ok, 2])) + np.abs(np.nan_to_num(st_v[ok, 3])) > 1e-6
    ndriven = np.cumsum(driven)
    groups: list[tuple[float, int, list[int]]] = []
    for i in range(len(rec)):
        te = rec.t(i) - bt.PAN_LAG_S
        a, b = int(np.searchsorted(t, te - SETTLE_S)), int(np.searchsorted(t, te, side="right"))
        w = int(np.searchsorted(t, te - WHEELS_S))
        if a >= b or np.ptp(pan[a:b]) > 0.01 or driven[w:b].any():
            continue
        p, stand = float(pan[b - 1]), int(ndriven[b - 1])
        if groups and groups[-1][0] == p and groups[-1][1] == stand and i - groups[-1][2][-1] <= 3:
            groups[-1][2].append(i)
        else:
            groups.append((p, stand, [i]))
    det = bt.Detector()
    out: list[Stop] = []
    stands: dict[int, int] = {}
    for p, stand, idx in groups:
        pick = idx if len(idx) <= max_frames else [idx[int(k)] for k in np.linspace(0, len(idx) - 1, max_frames)]
        views, tags = [], []
        for i in pick:
            g = rec.gray(i)
            ids, px = det.board_corners(g)
            if len(ids):
                views.append((ids, px))
            if floor_tag is not None:
                tags += [c for k, c in det.find_tags(g) if k == floor_tag]
        if 2 * len(views) < len(pick) or not views:
            continue
        ids, px = mean_corners(views)
        tag = np.median(np.array(tags), axis=0) if 2 * len(tags) >= len(pick) else None
        out.append(Stop(p, stands.setdefault(stand, len(stands)), ids, px, len(pick), tag))
    return out


def stops_of_stills(path: str, floor_tag: int | None) -> list[Stop]:
    """The stand sweep of 2026-12-04: sweep.json (pan, frame) and frames/."""
    det = bt.Detector()
    out = []
    for row in json.load(open(os.path.join(path, "sweep.json"))):
        g = cv2.imread(os.path.join(path, "frames", row["frame"]), cv2.IMREAD_GRAYSCALE)
        if g is None:
            continue
        ids, px = det.board_corners(np.asarray(g))
        tags = [c for k, c in det.find_tags(np.asarray(g)) if k == floor_tag]
        if len(ids):
            out.append(Stop(float(row["reported"]), 0, ids, px, 1, tags[0] if tags else None))
    return out


# ---------------------------------------------------------------- the model

def _rx(a: float) -> np.ndarray:
    c, s = math.cos(a), math.sin(a)
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])


def _ry(a: float) -> np.ndarray:
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def _rz(a: float) -> np.ndarray:
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def camera_pose(g: np.ndarray, pan_deg: float, w: np.ndarray | None = None) -> tuple[np.ndarray, np.ndarray]:
    """R(pan) (camera's forward frame to body) and the lens relative to the pivot: pan_mount.hpp's pan_pose, with a stop's error w."""
    e = (0.0, 0.0, 0.0) if w is None else w
    head = _ry(g[G_AP]) @ _rx(g[G_AR]) @ _rz(g[G_GAIN] * pan_deg * D2R + e[0])
    return head @ _ry(g[G_MP] + e[1]) @ _rx(g[G_MR] + e[2]), head[:, 0] * g[G_AHEAD] + head[:, 1] * g[G_LEFT]


def attitude_deg(g: np.ndarray, pan_deg: float) -> np.ndarray:
    """The camera's (pitch down, roll right side down) at a pan, degrees (camera_attitude())."""
    r, _ = camera_pose(g, pan_deg)
    return np.array([-math.asin(r[2, 0]), math.atan2(r[2, 1], r[2, 2])]) / D2R


def project(points: np.ndarray, r: np.ndarray, lens: np.ndarray, focal: float) -> np.ndarray:
    """Body points (n, 3) to pixels: the forward frame is x ahead, y left, z up; one distortion term, board_truth's."""
    p = (points - lens) @ r
    x, y = -p[:, 1] / p[:, 0], -p[:, 2] / p[:, 0]
    d = 1.0 + bt.DIST[0] * (x * x + y * y)
    return np.stack([bt.CX + focal * x * d, bt.CY + focal * y * d], axis=1)


def tag_on_floor(s: np.ndarray, height: float) -> np.ndarray:
    """The floor tag's corners in the body frame: OpenCV's order (top-left first, as printed, seen from above)."""
    h = bt.TAG_SIZE_M / 2
    c, n = math.cos(s[8]), math.sin(s[8])
    xy = np.array([[h, h], [h, -h], [-h, -h], [-h, h]]) @ np.array([[c, n], [-n, c]])
    return np.column_stack([xy + s[6:8], np.full(4, -height)])


@dataclass
class Evidence:
    bottom_m: tuple[float, float] | None = None  # the ruler at the lowest squares' lower edge: left end, right end
    height_m: float | None = None                # the ruler at the lens
    floor_tag: bool = False
    ahead_m: float | None = None                 # the lens ahead of the pan axis (None: the setting)


@dataclass
class Fit:
    g: np.ndarray
    cov: np.ndarray            # of g
    s: np.ndarray              # stands (n, NS)
    r0: np.ndarray             # stands' starting rotations
    w: np.ndarray              # stops' errors (n, NW), radians
    rms_px: float
    pan_slop_deg: float
    tilt_slop_deg: float
    stop_rms: list[float] = field(default_factory=list)


def _blocks(f: Any, x: list[np.ndarray], steps: list[np.ndarray]) -> tuple[np.ndarray, list[np.ndarray]]:
    """f's value and its central-difference Jacobian for each of the argument vectors."""
    out = []
    for k, (v, h) in enumerate(zip(x, steps)):
        cols = []
        for j in range(len(v)):
            hi, lo = v.copy(), v.copy()
            hi[j] += h[j]
            lo[j] -= h[j]
            cols.append((f(*x[:k], hi, *x[k + 1:]) - f(*x[:k], lo, *x[k + 1:])) / (2 * h[j]))
        out.append(np.array(cols).T)
    return f(*x), out


def fit_stops(stops: list[Stop], ev: Evidence, start: np.ndarray, focal: float = bt.FOCAL_PX, slop: tuple[float, float, float] | None = None,
              ahead_sd: float = 1e-6, like: Fit | None = None) -> Fit:
    """The least-squares fit. `slop` = (pan, tilt, px) fixes the errors' sizes (the refits for the focal length use the first fit's), `like` is
    a fit of the same stops to start from."""
    obj = bt.make_board().getChessboardCorners().astype(float)
    n_st, n = max(s.stand for s in stops) + 1, len(stops)
    g = start.copy()
    s = np.zeros((n_st, NS))
    r0 = np.tile(np.eye(3), (n_st, 1, 1))
    w = np.zeros((n, NW))
    cv_to_fwd = np.array([[0, 0, 1.0], [-1, 0, 0], [0, -1, 0]])
    k_cv = np.array([[focal, 0, bt.CX], [0, focal, bt.CY], [0, 0, 1.0]])
    if like is not None:
        s, r0, w = like.s.copy(), like.r0, like.w.copy()
    for k in range(n_st if like is None else 0):
        mine = [x for x in stops if x.stand == k]
        x = max(mine, key=lambda q: (len(q.ids), -abs(q.pan)))
        rv, tv, _ = pnp(x)
        r, lens = camera_pose(g, x.pan)
        r0[k] = r @ cv_to_fwd @ cv2.Rodrigues(rv)[0]
        s[k, 3:6] = r @ cv_to_fwd @ tv + lens
        tg = next((q for q in mine if q.tag is not None), None)
        if tg is not None:
            assert tg.tag is not None
            r, lens = camera_pose(g, tg.pan)
            u = cv2.undistortPoints(tg.tag.reshape(-1, 1, 2), k_cv, bt.DIST).reshape(-1, 2)
            d = np.column_stack([np.ones(4), -u[:, 0], -u[:, 1]]) @ r.T
            if (d[:, 2] < -0.02).all():
                p = (lens + d * ((-g[G_H] - lens[2]) / d[:, 2])[:, None])[:, :2]
                s[k, 6:8] = p.mean(axis=0)
                side = p[0] - p[3]
                s[k, 8] = math.atan2(side[1], side[0])
    sd_pan, sd_tilt, sd_px = slop or (0.5 * D2R, 0.2 * D2R, 0.3)
    prior_sd_g = np.array([0.5, 0.5, 0.5, 0.5, 0.2, ahead_sd, 0.003, 0.2])  # weak, but the lens on the axis sideways within 3 mm (the head's design)
    if ev.height_m is not None:
        prior_sd_g[G_H] = RULER_HEIGHT_SD_M
    prior_g = start.copy()
    if ev.height_m is not None:
        prior_g[G_H] = ev.height_m
    prior_g[G_LEFT] = 0.0
    low = np.array([[0.0, bt.BOARD_H_M, 0.0], [bt.BOARD_W_M, bt.BOARD_H_M, 0.0]])
    step_g = np.full(NG, 1e-5)
    step_s = np.full(NS, 1e-5)
    step_w = np.full(NW, 1e-5)
    size = NG + NS * n_st + NW * n

    def stop_res(x: Stop, gg: np.ndarray, ss: np.ndarray, ww: np.ndarray) -> np.ndarray:
        r, lens = camera_pose(gg, x.pan, ww)
        pts = obj[x.ids] @ (cv2.Rodrigues(ss[:3])[0] @ r0[x.stand]).T + ss[3:6]
        res = (project(pts, r, lens, focal) - x.px).ravel()
        if ev.floor_tag and x.tag is not None:
            res = np.concatenate([res, (project(tag_on_floor(ss, gg[G_H]), r, lens, focal) - x.tag).ravel()])
        return np.asarray(res)

    def low_res(k: int, gg: np.ndarray, ss: np.ndarray) -> np.ndarray:
        assert ev.bottom_m is not None
        z = (low @ (cv2.Rodrigues(ss[:3])[0] @ r0[k]).T + ss[3:6])[:, 2]
        return np.asarray((z + gg[G_H] - np.array(ev.bottom_m)) / RULER_BOTTOM_SD_M)

    def assemble(gg: np.ndarray, ss: np.ndarray, ww: np.ndarray, jac: bool) -> tuple[float, np.ndarray, np.ndarray, list[np.ndarray]]:
        a, b, cost, each = np.zeros((size, size)), np.zeros(size), 0.0, []

        def add(res: np.ndarray, js: list[np.ndarray], at: list[int]) -> None:
            for i, ji in zip(at, js):
                b[i:i + ji.shape[1]] += ji.T @ res
                for m, jm in zip(at, js):
                    a[i:i + ji.shape[1], m:m + jm.shape[1]] += ji.T @ jm

        for i, x in enumerate(stops):
            def f(p: np.ndarray, q: np.ndarray, o: np.ndarray, x: Stop = x) -> np.ndarray:
                return stop_res(x, p, q, o) / sd_px
            if jac:
                res, js = _blocks(f, [gg, ss[x.stand], ww[i]], [step_g, step_s, step_w])
                add(res, js, [0, NG + NS * x.stand, NG + NS * n_st + NW * i])
            else:
                res = f(gg, ss[x.stand], ww[i])
            each.append(res * sd_px)
            cost += float(res @ res)
        if ev.bottom_m is not None:
            for k in range(n_st):
                def fl(p: np.ndarray, q: np.ndarray, k: int = k) -> np.ndarray:
                    return low_res(k, p, q)
                res, js = _blocks(fl, [gg, ss[k]], [step_g, step_s])
                cost += float(res @ res)
                add(res, js, [0, NG + NS * k])
        sd_w = np.array([sd_pan, sd_tilt, sd_tilt])
        pri = np.concatenate([(gg - prior_g) / prior_sd_g, (ss / 10.0).ravel(), (ww / sd_w).ravel()])
        inv = np.concatenate([1 / prior_sd_g, np.full(NS * n_st, 0.1), np.tile(1 / sd_w, n)])
        a[np.diag_indices(size)] += inv ** 2
        b += inv * pri
        return cost + float(pri @ pri), a, b, each

    lam = 1e-3
    cov = np.eye(size)
    each: list[np.ndarray] = []
    for outer in range(12):
        cost, a, b, each = assemble(g, s, w, True)
        for _ in range(40):
            step = -np.linalg.solve(a + lam * np.diag(np.diag(a)), b)
            g1, s1 = g + step[:NG], s + step[NG:NG + NS * n_st].reshape(n_st, NS)
            w1 = w + step[NG + NS * n_st:].reshape(n, NW)
            new = assemble(g1, s1, w1, False)[0]
            if np.isfinite(new) and new <= cost:
                done = cost - new < 1e-7 * (1 + cost)
                g, s, w, lam = g1, s1, w1, max(lam / 10, 1e-9)
                cost, a, b, each = assemble(g, s, w, True)
                if done:
                    break
            else:
                lam *= 10
                if lam > 1e9:
                    break
        cov = np.linalg.inv(a)
        if slop is not None:
            break
        # the errors' sizes from the data: their squares plus what is not known of them, on average
        var_w = np.diag(cov)[NG + NS * n_st:].reshape(n, NW)
        m2 = w ** 2 + var_w
        raw = np.concatenate(each)
        dof = max(len(raw) - NG - 6 * n_st - NW * n, len(raw) // 4)
        new_sd = (max(math.sqrt(m2[:, 0].mean()), PAN_SLOP_FLOOR_DEG * D2R), max(math.sqrt(m2[:, 1:].mean()), 0.02 * D2R),
                  max(math.sqrt(float(raw @ raw) / dof), 0.1))
        change = max(abs(math.log(p / q)) for p, q in zip(new_sd, (sd_pan, sd_tilt, sd_px)))
        sd_pan, sd_tilt, sd_px = new_sd
        if change < 0.03:
            break
    raw = np.concatenate(each)
    return Fit(g, cov[:NG, :NG], s, r0, w, math.sqrt(2 * float(raw @ raw) / len(raw)), sd_pan / D2R, sd_tilt / D2R,
               [math.sqrt(2 * float(e @ e) / len(e)) for e in each])


def pnp(x: Stop) -> tuple[np.ndarray, np.ndarray, float]:
    got = bt.board_pose(x.ids, x.px, bt.make_board().getChessboardCorners())
    if got is None:
        raise Refused("the board's pose cannot be had at pan %+.0f (%d corners)" % (x.pan, len(x.ids)))
    return got


# ---------------------------------------------------------------- what a recording can say, and the answer

@dataclass
class Result:
    stops: list[Stop]
    evidence: Evidence
    distance_m: float
    oblique_deg: float
    fit: Fit | None = None
    free: Fit | None = None    # with the lens's place ahead of the axis left free
    sd_g: np.ndarray = field(default_factory=lambda: np.zeros(NG))
    cov_g: np.ndarray = field(default_factory=lambda: np.zeros((NG, NG)))
    moved: tuple[float, float, float] | None = None  # board_moved()
    reasons: list[str] = field(default_factory=list)       # why nothing is written
    undetermined: dict[str, str] = field(default_factory=dict)  # key -> why it keeps its setting


def board_moved(stops: list[Stop], ev: Evidence, fit: Fit, slop: tuple[float, float, float]) -> tuple[float, float, float] | None:
    """One stand's sweep cut in two, each half with a board of its own: how far apart the two boards are
    (m along the lens's line of sight at the middle, degrees across it, degrees turned). The pixels alone
    hide it: a small error of the head at each stop makes up for most of it. None for several stands or too short a sweep."""
    half = len(stops) // 2
    if any(x.stand for x in stops) or half < 4:
        return None
    two = [replace(x, stand=int(i >= half)) for i, x in enumerate(stops)]
    f = fit_stops(two, ev, fit.g, slop=slop)
    middle = np.array([bt.BOARD_W_M / 2, bt.BOARD_H_M / 2, 0.0])
    r = [cv2.Rodrigues(f.s[k, :3])[0] @ f.r0[k] for k in (0, 1)]
    c = [r[k] @ middle + f.s[k, 3:6] for k in (0, 1)]
    sight = c[0] - camera_pose(f.g, 0.0)[1]
    away = float(np.linalg.norm(sight))
    along = float((c[1] - c[0]) @ sight) / away
    aside = float(np.linalg.norm(c[1] - c[0] - along * sight / away)) / away
    return abs(along), math.degrees(aside), math.degrees(float(np.linalg.norm(cv2.Rodrigues(r[1] @ r[0].T)[0])))


def distinct_pans(pans: list[float], apart: float = 3.0) -> int:
    n, last = 0, -1e9
    for p in sorted(pans):
        if p - last >= apart:
            n, last = n + 1, p
    return n


def calibrate(stops: list[Stop], ev: Evidence, current: dict[str, int]) -> Result:
    """The whole decision: the checks on the views, the fit, the checks on the fit."""
    seen = len(stops)
    stops = [x for x in stops if len(x.ids) >= MIN_CORNERS and bt.board_pose(x.ids, x.px, bt.make_board().getChessboardCorners(), MIN_CORNERS)]
    if not stops:
        raise Refused("the board is in no view with the head and the wheels at rest" if not seen else
                      "no stop of the head sees %d or more corners of the board (%d stops saw some of it)" % (MIN_CORNERS, seen))
    order = sorted({x.stand for x in stops})
    stops = [Stop(x.pan, order.index(x.stand), x.ids, x.px, x.frames, x.tag) for x in stops]
    poses = [pnp(x) for x in stops]
    dist = [float(np.linalg.norm(t)) for _, t, _ in poses]
    middle = np.array([bt.BOARD_W_M / 2, bt.BOARD_H_M / 2, 0.0])
    angles = []
    for rv, tv, _ in poses:
        r = cv2.Rodrigues(rv)[0]
        sight = r @ middle + tv
        angles.append(math.degrees(math.acos(min(1.0, abs(float(r[:, 2] @ sight)) / float(np.linalg.norm(sight))))))
    out = Result(stops, ev, float(np.median(dist)), float(np.median(angles)))
    pans = [x.pan for x in stops]
    n_pans, span = distinct_pans(pans), max(pans) - min(pans)
    if len(stops) < MIN_STOPS or n_pans < MIN_PANS:
        out.reasons.append("too few views: %d stops of the head see the board, at %d different pans; %d stops at %d pans are needed"
                           % (len(stops), n_pans, MIN_STOPS, MIN_PANS))
    if span < MIN_PAN_RANGE:
        out.reasons.append("too narrow a pan range: the board is seen from pan %+.0f to %+.0f, %.0f degrees; %.0f are needed (sweep further, until the "
                           "board leaves the picture on each side)" % (min(pans), max(pans), span, MIN_PAN_RANGE))
    if out.distance_m > MAX_DISTANCE_M:
        out.reasons.append("the board is too far: %.2f m from the lens; at most %.1f m" % (out.distance_m, MAX_DISTANCE_M))
    if out.oblique_deg > MAX_OBLIQUE_DEG:
        out.reasons.append("the board is too oblique: seen %.0f degrees off its normal; at most %.0f (turn it to face the rover)" % (out.oblique_deg, MAX_OBLIQUE_DEG))
    if len(stops) < 4 or span < 15:
        return out
    if ev.floor_tag and not any(x.tag is not None for x in stops):
        out.reasons.append("the floor tag is in none of the stops")
        ev = replace(ev, floor_tag=False)
    floor = ev.bottom_m is not None or ev.floor_tag
    if not floor:
        out.reasons.append("nothing ties the board to the floor: measure the height of the lowest squares' lower edge (BOTTOM=mm), or lay a tag on the "
                           "floor in view (FLOOR_TAG=id); without it the pan axis's tilt and the lens's height are unknown")
    elif not ev.floor_tag and ev.height_m is None:
        raise Refused("BOTTOM needs the lens's height by ruler too (HEIGHT=mm)")
    start = np.array([0.0, 0.0, 0.0, 0.0, current["slam_mount_gain_permille"] / 1000,
                      ev.ahead_m if ev.ahead_m is not None else current["slam_mount_lens_ahead_mm"] / 1000, 0.0,
                      ev.height_m or current["slam_mount_height_mm"] / 1000])
    fit = fit_stops(stops, ev, start)
    slop = (fit.pan_slop_deg * D2R, fit.tilt_slop_deg * D2R, max(fit.rms_px / math.sqrt(2), 0.1))
    moved = np.zeros(NG)
    moved[G_AHEAD] = AHEAD_SD_M
    focal = [fit_stops(stops, ev, fit.g, bt.FOCAL_PX + df, slop, like=fit).g for df in (-FOCAL_SD_PX, FOCAL_SD_PX)]
    place = [fit_stops(stops, ev, fit.g + k * moved, slop=slop, like=fit).g for k in (-1, 1)]
    free = fit_stops(stops, ev, fit.g, slop=slop, ahead_sd=AHEAD_FREE_SD_M, like=fit)
    to_free = (free.g - fit.g) / 2
    to_free[[G_GAIN, G_AHEAD, G_LEFT]] = 0.0
    out.fit, out.free, out.cov_g = fit, free, fit.cov.copy()
    for half in ((focal[1] - focal[0]) / 2, (place[1] - place[0]) / 2, to_free):
        out.cov_g += np.outer(half, half)
    out.sd_g = np.sqrt(np.diag(out.cov_g))
    if fit.rms_px > MAX_RMS_PX:
        out.reasons.append("the model does not fit: the corners are %.2f px off it (rms; at most %.1f). Did the board or the rover move during the sweep? "
                           "Is the board flat, printed at 100 %%?" % (fit.rms_px, MAX_RMS_PX))
    if fit.tilt_slop_deg > MAX_TILT_SLOP_DEG or fit.pan_slop_deg > MAX_PAN_SLOP_DEG:
        out.reasons.append("the model does not fit: from stop to stop the camera is %.2f degrees in tilt and %.2f in pan off one pan axis (at most %.1f and "
                           "%.1f). Did the board or the rover move during the sweep? Is the head loose on its horn?"
                           % (fit.tilt_slop_deg, fit.pan_slop_deg, MAX_TILT_SLOP_DEG, MAX_PAN_SLOP_DEG))
    out.moved = board_moved(stops, ev, fit, slop)
    if out.moved is not None and any(a > b for a, b in zip(out.moved, MAX_MOVED)):
        out.reasons.append("the board or the rover moved during the sweep: the second half has the board %.0f mm nearer or further, %.1f degrees aside and turned "
                           "by %.1f against the first (at most %.0f, %.1f and %.1f)" % (1000 * out.moved[0], *out.moved[1:], 1000 * MAX_MOVED[0], *MAX_MOVED[1:]))
    split = abs(free.g[G_AHEAD] - fit.g[G_AHEAD]) > MAX_PLACE_SPLIT_M
    for key, (scale, limit) in KEY_LIMITS.items():
        sd = out.sd_g[KEY_PARAM[key]] * scale
        if not floor and KEY_PARAM[key] in (G_AP, G_AR, G_H):
            out.undetermined[key] = "nothing ties the board to the floor"
        elif split and KEY_PARAM[key] == G_GAIN:
            out.undetermined[key] = "%d with the lens %d mm ahead of the axis as given, %d with the %d mm the picture prefers" % (
                round(1000 * fit.g[G_GAIN]), round(1000 * fit.g[G_AHEAD]), round(1000 * free.g[G_GAIN]), round(1000 * free.g[G_AHEAD]))
        elif sd > limit:
            out.undetermined[key] = "its sd is %.1f; at most %.0f" % (sd, limit)
    if floor and any(KEY_PARAM[k] <= G_MR for k in out.undetermined):
        out.reasons.append("the camera's angles are not determined: " + "; ".join("%s: %s" % kv for kv in out.undetermined.items() if KEY_PARAM[kv[0]] <= G_MR))
    return out


# ---------------------------------------------------------------- the settings, the report, the file

def read_conf(path: str) -> dict[str, str]:
    out = {}
    for ln in open(path):
        m = re.match(r"\s*(\w+)\s*=\s*(\S+)\s*$", ln)
        if m:
            out[m.group(1)] = m.group(2)
    return out


def current_mount(meta: dict[str, str] | None) -> tuple[dict[str, str], str]:
    """The mount settings the recording was made with: its own (meta.txt's mount_ lines), else by its date (recording_mount.hpp's rule for a saved map):
    the old mast's before the new head was fitted, the shipped defaults, the new head's, after it."""
    own = {k[6:]: v for k, v in (meta or {}).items() if k.startswith("mount_")}
    old = read_conf(os.path.join(REPO, "pi", "mounts", "mast-2026-12-06.conf"))
    if own:
        return {**old, **own}, "the recording's own settings"
    if int((meta or {}).get("started_wall_ns", 0)) >= NEW_HEAD_FROM_WALL_NS:
        text = open(os.path.join(REPO, "pi", "rover_conf.hpp")).read()
        shipped = dict(re.findall(r'\{"(slam_\w+)", "([^"]*)"\}', text))
        return {k: shipped[k] for k in old}, "the shipped defaults (the recording names no mount: is the rover's roverslam older than 2026-12-14?)"
    return old, "the old mast's, pi/mounts/mast-2026-12-06.conf: the recording names no mount"


def new_settings(res: Result, current: dict[str, str]) -> dict[str, str]:
    """The current mount settings with every determined key replaced, and the two that follow from them."""
    assert res.fit is not None
    out = dict(current)
    for key, (scale, _) in KEY_LIMITS.items():
        if key not in res.undetermined:
            out[key] = str(int(round(res.fit.g[KEY_PARAM[key]] * scale)))
    out["slam_cam_mount"] = "pan"
    if "slam_mount_lens_ahead_mm" not in res.undetermined:  # the pan axis's place ahead of the axle stays
        out["slam_cam_ahead_mm"] = str(int(current["slam_cam_ahead_mm"]) + int(out["slam_mount_lens_ahead_mm"]) - int(current["slam_mount_lens_ahead_mm"]))
    if "slam_mount_height_mm" not in res.undetermined:
        out["slam_cam_height_mm"] = out["slam_mount_height_mm"]
    return out


def g_of_settings(c: dict[str, str]) -> np.ndarray:
    g = np.zeros(NG)
    for key, (scale, _) in KEY_LIMITS.items():
        g[KEY_PARAM[key]] = int(c[key]) / scale
    return g


def attitude_sd(g: np.ndarray, cov: np.ndarray, pan: float) -> np.ndarray:
    j = np.array([(attitude_deg(g + e, pan) - attitude_deg(g - e, pan)) / 2e-5 for e in np.eye(NG) * 1e-5]).T
    return np.asarray(np.sqrt(np.diag(j @ cov @ j.T)))


def board_bearing_deg(fit: Fit, stand: int) -> float:
    """How far left of the board's normal the camera looks at State's pan 0."""
    n = (cv2.Rodrigues(fit.s[stand, :3])[0] @ fit.r0[stand])[:, 2]  # into the board: the way a square-on camera looks
    r, _ = camera_pose(fit.g, 0.0)
    a = math.atan2(r[1, 0], r[0, 0]) - math.atan2(n[1], n[0])
    return math.degrees(math.atan2(math.sin(a), math.cos(a)))


def report(res: Result, current: dict[str, str], where: str) -> list[str]:
    pans = [x.pan for x in res.stops]
    n_st = max(x.stand for x in res.stops) + 1
    out = ["views: %d stops of the head (%d different pans, %+.0f to %+.0f), %d stand%s of the rover, %d to %d corners a stop"
           % (len(pans), distinct_pans(pans), min(pans), max(pans), n_st, "" if n_st == 1 else "s", min(len(x.ids) for x in res.stops), max(len(x.ids) for x in res.stops)),
           "board: %.2f m from the lens, seen %.0f degrees off its normal" % (res.distance_m, res.oblique_deg)]
    fit = res.fit
    if fit is None or res.free is None:
        return out
    out.append("fit: corners %.2f px rms; from stop to stop the head is off the pan State reports by %.2f degrees, and in tilt by %.2f"
               % (fit.rms_px, fit.pan_slop_deg, fit.tilt_slop_deg))
    if res.moved is not None:
        out.append("did the board stand still: the sweep's second half has it %.1f mm nearer or further, %.1f degrees aside and turned by %.1f against the first"
                   % (1000 * res.moved[0], *res.moved[1:]))
    out += ["", "compared with %s:" % where, "%-31s %8s %9s %6s %9s" % ("key", "now", "measured", "sd", "change")]
    for key, (scale, _) in KEY_LIMITS.items():
        v, sd = fit.g[KEY_PARAM[key]] * scale, res.sd_g[KEY_PARAM[key]] * scale
        if key in res.undetermined:
            out.append("%-31s %8s  not determined: %s" % (key, current[key], res.undetermined[key]))
        else:
            out.append("%-31s %8s %9.1f %6.1f %+9.1f%s" % (key, current[key], v, sd, v - int(current[key]), "  (the ruler's)"
                       if KEY_PARAM[key] == G_H and not res.evidence.floor_tag else "  (given, not measured)" if KEY_PARAM[key] == G_AHEAD else ""))
    if not any(KEY_PARAM[k] in (G_AP, G_AR) for k in res.undetermined):
        cur = g_of_settings(current)
        out += ["", "the camera against the floor (degrees; pitch + is down, roll + is the right side down):", "   pan   pitch now  measured   sd     roll now  measured   sd"]
        for p in (-45.0, 0.0, 45.0):
            a, b, sd2 = attitude_deg(cur, p), attitude_deg(fit.g, p), attitude_sd(fit.g, res.cov_g, p)
            out.append("  %+4.0f   %+8.2f  %+8.2f  %4.2f    %+8.2f  %+8.2f  %4.2f%s" % (p, a[0], b[0], sd2[0], a[1], b[1], sd2[1],
                       "" if min(pans) - 5 <= p <= max(pans) + 5 else "   (beyond the pans seen: from the model)"))
    out += ["", "what this recording cannot say:"]
    turn = board_bearing_deg(fit, 0)
    out += ["- the pan's zero: the sweep does not show which way the body points. " + (
                "At pan 0 the camera looks %.1f degrees %s of the board's normal; if the rover stood square to the board, that is the zero's error (there is "
                "no setting for it: the horn's screws, docs/pan-head.md)." % (abs(turn), "left" if turn > 0 else "right") if n_st == 1 else "The rover stood %d ways." % n_st),
            "- the lens's place ahead of the pan axis: it was given. Left free the fit puts it at %d mm and the gain at %d, but a "
            "small error of the lens model moves that place by 2 cm." % (round(1000 * res.free.g[G_AHEAD]), round(1000 * res.free.g[G_GAIN])),
            "- the floor scale (slam_floor_scale_permille): that is a taped drive.",
            "- how the body sits from one stand to the next: 0.5 to 1.1 degrees of pitch between the runs of 2026-12-06" + (
                ", in none of the sds above. Roll the rover on and sweep once more to see it." if n_st == 1 else "; the sds above hold these %d stands' share." % n_st)]
    if not res.evidence.floor_tag and res.evidence.bottom_m is not None:
        out.append("- the lens's height: it is the ruler's, and the axis's pitch hangs on it (1 mm is %.2f degrees at this distance)." % math.degrees(0.001 / res.distance_m))
    return out


def conf_text(res: Result, settings: dict[str, str], name: str) -> str:
    assert res.fit is not None
    pans = [x.pan for x in res.stops]
    lines = ["# The head's mount measured by tools/head_calibration.py (make head-calibration; docs/head-calibration.md) from the recording %s:" % name,
             "# %d stops, pan %+.0f to %+.0f, the board at %.2f m, corners %.2f px rms." % (len(pans), min(pans), max(pans), res.distance_m, res.fit.rms_px)]
    for key, (scale, _) in KEY_LIMITS.items():
        lines.append("# %s: %s" % (key, "KEPT, not determined (%s)" % res.undetermined[key] if key in res.undetermined
                                   else "%.1f, sd %.1f" % (res.fit.g[KEY_PARAM[key]] * scale, res.sd_g[KEY_PARAM[key]] * scale)))
    lines.append("# slam_cam_height_mm and slam_cam_ahead_mm follow from these; the keys not named here are the ones the recording was made with.")
    return "\n".join(lines + ["%s = %s" % kv for kv in settings.items()]) + "\n"


def mm_list(text: str) -> tuple[float, float]:
    v = [float(x) / 1000 for x in text.split(",")]
    if len(v) not in (1, 2) or not all(0 <= x < 1 for x in v):
        raise argparse.ArgumentTypeError("one height in mm, or two (left,right)")
    return v[0], v[-1]


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("rec")
    ap.add_argument("--bottom", type=mm_list, metavar="MM[,MM]")
    ap.add_argument("--height", type=float, metavar="MM")
    ap.add_argument("--floor-tag", type=int, metavar="ID")
    ap.add_argument("--lens-ahead", type=float, metavar="MM")
    ap.add_argument("--out")
    args = ap.parse_args()
    path = args.rec.rstrip("/")
    name = os.path.basename(path)
    out = args.out or os.path.join(REPO, "build", "head-calibration", name + ".conf")
    if os.path.exists(out):
        os.remove(out)  # a refusal must not leave an earlier answer there
    print("head-calibration: %s" % path)
    try:
        if os.path.isfile(os.path.join(path, "sweep.json")):
            meta, stops = None, stops_of_stills(path, args.floor_tag)
        elif os.path.isfile(os.path.join(path, "frames.idx")):
            rec = bt.Recording(path)
            meta, stops = rec.meta, stops_of_recording(rec, args.floor_tag)
        else:
            print("head-calibration: %s is not a recording (no frames.idx)" % path, file=sys.stderr)
            return 2
        current, where = current_mount(meta)
        height = args.height / 1000 if args.height else None
        if height is None and args.floor_tag is None and args.bottom is None:  # with BOTTOM the ruler's is asked for, not assumed
            height = int(current["slam_mount_height_mm"]) / 1000
        ahead = args.lens_ahead / 1000 if args.lens_ahead is not None else None
        res = calibrate(stops, Evidence(args.bottom, height, args.floor_tag is not None, ahead), {k: int(current[k]) for k in KEYS})
    except Refused as e:
        print("REFUSED: %s\nNothing was written." % e)
        return 1
    print("\n".join(report(res, current, where)).replace("-0.0 ", "+0.0 ").replace("-0.00 ", "+0.00 "))
    if res.reasons:
        print("\nREFUSED:\n" + "\n".join("- " + r for r in res.reasons) + "\nNothing was written%s." % (
            "; the numbers above are for finding out why, not for the rover" if res.fit is not None else ""))
        return 1
    settings = new_settings(res, current)
    os.makedirs(os.path.dirname(os.path.abspath(out)), exist_ok=True)
    with open(out, "w") as f:
        f.write(conf_text(res, settings, name))
    print("\nfor /etc/rover.conf:")
    print("\n".join("%s = %s" % (k, v) for k, v in settings.items() if v != current.get(k)) or "(nothing changes)")
    print("\nOK: written to %s (nothing was changed on the rover)" % out)
    return 0


if __name__ == "__main__":
    sys.exit(main())
