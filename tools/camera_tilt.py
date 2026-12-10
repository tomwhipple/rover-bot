#!/usr/bin/env python3
"""The camera's pitch from recordings that already exist (rover-bot#39). The record is docs/2026-12-10-camera-tilt.md.

Pitch is reported UP positive here (pitch_up = -slam_cam_tilt_decideg / 10 degrees); the shipped setting is pitch DOWN, tenths of a
degree. Read-only on ~/rover-data; outputs go where --out says (default build/tilt/). Needs numpy and cv2 (robo-control's .venv):

    camera_tilt.py foe REC [REC...] [--gap N]      method 1: focus of expansion on straight drives (gyro-derotated, RANSAC-free grid fit)
    camera_tilt.py triangle REC [REC...]           method 2: the home triangle's outline against its known size (needs build/roverslam/slam-home-marker)
    camera_tilt.py wall                            method 3a: the wall-floor line at the tape drives' stops against the tape's distances
    camera_tilt.py tag [REC...]                    method 3b: the floor tag's plane (floor-02/03): pitch and roll against the floor
    camera_tilt.py verticals                       method 3c: the wall's panel seams' vanishing point (weak: see the record)
    camera_tilt.py imu REC [REC...]                method 4a: the IMU's body tilt standing and cruising
    camera_tilt.py scale                           method 4b: the floor fit's distance on the taped legs against the tilt, no scale factor
                                                   (needs build/roverslam/slam-replay)
    camera_tilt.py physical                        the nearest visible floor and the rows of the one-minute check at 0, 3, 4.7, 5, 6 degrees

REC is a name under ~/rover-data/recordings or a directory. Build the two binaries in a worktree with
    export PATH=/home/claw/.espressif/tools/cmake/3.30.2/bin:$PATH CMAKE_PREFIX_PATH=/home/claw/.local/opt/robo-native ROBO_CONTROL_DIR=/home/claw/code/robo-control
    make slam-replay REC=tape-leg5; cmake --build build/roverslam -j2 --target slam-home-marker

Sign and frame conventions: camera x right, y down, z forward; body x ahead, y left, z up. Every subcommand prints its numbers as
tables; `--json FILE` keeps them.
"""
from __future__ import annotations

import argparse
import json
import math
import os
import sys

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from board_truth import Recording  # noqa: E402

REC_DIR = os.path.expanduser("~/rover-data/recordings")
K = np.array([[631.8479080495063, 0, 324.0], [0, 631.8479080495063, 243.0], [0, 0, 1.0]])
DIST = np.array([-0.011254647590183547, 0, 0, 0, 0.0])
F = K[0, 0]
CX, CY = K[0, 2], K[1, 2]
H_LENS = 0.165
SHIPPED_UP_DEG = 4.7


def rec_path(name: str) -> str:
    return name if os.path.isdir(name) else os.path.join(REC_DIR, name)


def undist(pts: np.ndarray) -> np.ndarray:
    """pixels (N,2) -> normalized image coordinates (N,2) with the calibration's k1."""
    p = np.asarray(pts, np.float64).reshape(-1, 1, 2)
    return cv2.undistortPoints(p, K, DIST).reshape(-1, 2)


def pitch_up_from_row(v_row_norm: float) -> float:
    """normalized row y of the focus of expansion -> camera pitch up (degrees): atan(y). The direction of travel is horizontal, so a camera
    that looks up sees it BELOW the principal point (y > 0). (The brief's atan((cy - v_foe) / f) is pitch down positive.)"""
    return math.degrees(math.atan(v_row_norm))


def cam_axes_in_body(pitch_up_deg: float) -> np.ndarray:
    """rows: the camera's x, y, z axes in the IMU's coordinates, camera looking up by pitch_up, no roll. The IMU's axes are, as
    front_end.hpp reads them, x to the right (rotation about it = pitch, positive nose up), y ahead (roll), z up (yaw, positive left)."""
    th = math.radians(pitch_up_deg)
    return np.array([[1, 0, 0], [0, math.sin(th), -math.cos(th)], [0, math.cos(th), math.sin(th)]], float)


class Imu:
    def __init__(self, rec: Recording) -> None:
        _, _, imu = rec.events()
        self.tg, self.g = imu[2]
        self.ta, self.a = imu[1]
        self.tq, self.q = imu[8]

    def rotation(self, t0: float, t1: float, axes: np.ndarray) -> np.ndarray | None:
        """camera-frame rotation vector (rad) between t0 and t1 from the gyro (trapezoid), None when the gyro does not cover it."""
        if len(self.tg) < 2 or t0 < self.tg[0] or t1 > self.tg[-1]:
            return None
        m = (self.tg >= t0) & (self.tg <= t1)
        ts = np.concatenate([[t0], self.tg[m], [t1]])
        ws = np.vstack([[np.array([np.interp(t0, self.tg, self.g[:, k]) for k in range(3)])], self.g[m],
                        [np.array([np.interp(t1, self.tg, self.g[:, k]) for k in range(3)])]])
        wb = np.trapezoid(ws, ts, axis=0)  # about the IMU's x (right), y (ahead), z (up)
        return axes @ wb

    def angle_at(self, t: np.ndarray) -> np.ndarray:
        """the gyro's integrated rotation about the IMU's three axes (rad, from the first sample), at times t (N,) -> (N,3)."""
        if not hasattr(self, "_cum"):
            dt = np.diff(self.tg)
            self._cum = np.vstack([np.zeros(3), np.cumsum(0.5 * (self.g[1:] + self.g[:-1]) * dt[:, None], axis=0)])
        return np.stack([np.interp(t, self.tg, self._cum[:, k]) for k in range(3)], axis=1)

    def covers(self, t0: float, t1: float) -> bool:
        return len(self.tg) > 2 and t0 >= self.tg[0] and t1 <= self.tg[-1]


# the rolling shutter the front end fitted (front_end.hpp, docs/2026-12-07-floor-tracking-carpet.md): row y is exposed at
# stamp + SHUTTER_T0 + READOUT * y / height
SHUTTER_T0 = -0.014
READOUT = 0.016


def feature_rotation(imu: Imu, axes: np.ndarray, t_a: float, t_b: float, ya: np.ndarray, yb: np.ndarray, tau: float, height: int = 486):
    """per-feature camera rotation vector (N,3), rad, between each point's exposure in frame A (row ya) and in frame B (row yb);
    tau shifts the gyro's clock against the camera's (s)."""
    ta = t_a + SHUTTER_T0 + READOUT * ya / height + tau
    tb = t_b + SHUTTER_T0 + READOUT * yb / height + tau
    return (imu.angle_at(tb) - imu.angle_at(ta)) @ axes.T


def rot_flow(x: np.ndarray, y: np.ndarray, om) -> tuple[np.ndarray, np.ndarray]:
    """normalized image motion of static points for camera rotation vectors om (3,) or (N,3) (camera frame, rad), small angles."""
    om = np.broadcast_to(np.asarray(om, float), (len(x), 3))
    dx = -om[:, 1] * (1 + x * x) + om[:, 2] * y + om[:, 0] * x * y
    dy = om[:, 0] * (1 + y * y) - om[:, 2] * x - om[:, 1] * x * y
    return dx, dy


def track(g0: np.ndarray, g1: np.ndarray, max_pts: int = 700) -> tuple[np.ndarray, np.ndarray]:
    p0 = cv2.goodFeaturesToTrack(g0, max_pts, 0.004, 7)
    if p0 is None:
        return np.zeros((0, 2)), np.zeros((0, 2))
    lk = dict(winSize=(21, 21), maxLevel=3, criteria=(cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_COUNT, 30, 0.01))
    p1, s1, _ = cv2.calcOpticalFlowPyrLK(g0, g1, p0, None, **lk)
    pb, s2, _ = cv2.calcOpticalFlowPyrLK(g1, g0, p1, None, **lk)
    ok = (s1[:, 0] == 1) & (s2[:, 0] == 1) & (np.linalg.norm(pb - p0, axis=2)[:, 0] < 0.4)
    return p0[ok, 0], p1[ok, 0]


def fit_foe(p: np.ndarray, d: np.ndarray, rng: np.random.Generator, thr: float = 0.0016, iters: int = 400):
    """Point (normalized) every flow line d_i through p_i passes through; RANSAC then a weighted least squares on the inliers.
    Returns (foe, inlier mask, normal-equation pieces (A, b) for pooling) or None. Weights |d|^2 (the line's angle is known to ~1/|d|)."""
    n = len(p)
    if n < 12:
        return None
    mag = np.linalg.norm(d, axis=1)
    u = d / np.maximum(mag, 1e-12)[:, None]
    nrm = np.stack([-u[:, 1], u[:, 0]], axis=1)
    c = np.einsum("ij,ij->i", nrm, p)  # n . foe = c for a line through foe
    best = None
    for _ in range(iters):
        i, j = rng.choice(n, 2, replace=False)
        A = np.array([nrm[i], nrm[j]])
        if abs(np.linalg.det(A)) < 0.2:
            continue
        s = np.linalg.solve(A, [c[i], c[j]])
        if abs(s[0]) > 1.5 or abs(s[1]) > 1.5:
            continue
        r = nrm @ s - c
        # radial away from the foe: p + d points away: (p - foe) . d > 0
        away = np.einsum("ij,ij->i", p - s, d) > 0
        inl = (np.abs(r) < thr * np.maximum(1, mag / 0.004)) & away & (mag > 0.002)
        if best is None or inl.sum() > best[1].sum():
            best = (s, inl)
    if best is None or best[1].sum() < 10:
        return None
    inl = best[1]
    for _ in range(3):
        w = mag[inl] ** 2
        A = (nrm[inl] * w[:, None]).T @ nrm[inl]
        b = (nrm[inl] * w[:, None]).T @ c[inl]
        s = np.linalg.solve(A, b)
        r = nrm @ s - c
        away = np.einsum("ij,ij->i", p - s, d) > 0
        inl = (np.abs(r) < thr * np.maximum(1, mag / 0.004)) & away & (mag > 0.002)
    w = mag[inl] ** 2
    A = (nrm[inl] * w[:, None]).T @ nrm[inl]
    b = (nrm[inl] * w[:, None]).T @ c[inl]
    return s, inl, A, b


SIGMA_PX = 1.5  # the noise of one feature's flow after derotation (tracker, rolling shutter, the gyro's timing)


def foe_search(P: np.ndarray, D: np.ndarray, sigma: float):
    """FOE of flow vectors D at points P (normalized coordinates) by a coarse-to-fine grid search of
    sum min((sin(angle between D and the direction away from the FOE) * |D| / sigma)^2, 9), flows pointing towards it count 9.
    Returns (foe, inliers (cost < 4), n, mean cost)."""
    mag = np.linalg.norm(D, axis=1)
    U = D / mag[:, None]

    def cost(fu, fv):
        dx = P[None, :, 0] - fu[:, None]
        dy = P[None, :, 1] - fv[:, None]
        r = np.sqrt(dx * dx + dy * dy) + 1e-9
        cross = (U[None, :, 0] * dy - U[None, :, 1] * dx) / r
        dot = (U[None, :, 0] * dx + U[None, :, 1] * dy) / r
        e2 = np.where(dot > 0, np.minimum((cross * mag[None, :] / sigma) ** 2, 9.0), 9.0)
        return e2

    best = None
    for centre, half, step in ((None, None, None), ):
        pass
    gu, gv = np.meshgrid(np.arange(-0.30, 0.301, 0.02), np.arange(-0.30, 0.151, 0.01))
    c = cost(gu.ravel(), gv.ravel()).sum(1)
    k = int(np.argmin(c))
    fu, fv = gu.ravel()[k], gv.ravel()[k]
    for half, step in ((0.02, 0.002), (0.002, 0.0003), (0.0003, 0.00005)):
        gu, gv = np.meshgrid(np.arange(fu - half, fu + half + step / 2, step), np.arange(fv - half, fv + half + step / 2, step))
        c = cost(gu.ravel(), gv.ravel()).sum(1)
        k = int(np.argmin(c))
        fu, fv = gu.ravel()[k], gv.ravel()[k]
    e2 = cost(np.array([fu]), np.array([fv]))[0]
    return np.array([fu, fv]), int((e2 < 4).sum()), len(P), float(e2.mean())


def odom_table(rec: Recording) -> dict[str, np.ndarray]:
    od = np.genfromtxt(rec.path + "/odom.csv", delimiter=",", names=True)
    return {k: od[k] for k in od.dtype.names}


def steady_pairs(rec: Recording, gap: int, v_min: float, w_max: float, pan_max: float):
    """frame indices i such that frames i..i+gap are all in a driven stretch of odom.csv, the filter's mean speed over them is at least
    v_min, the gyro's yaw rate (body z) is within w_max deg/s over them and the head's pan within pan_max degrees."""
    od = odom_table(rec)
    t_od = od["t_ns"] / 1e9
    ts = np.array([rec.t(i) for i in range(len(rec))])
    v = np.interp(ts, t_od, od["v_mps"])
    drv = np.interp(ts, t_od, od["driven"]) > 0.99
    imu = Imu(rec)
    yaw = np.degrees(np.interp(ts, imu.tg, imu.g[:, 2]))
    pan = np.array([rec.pan_at(t) for t in ts])
    pairs = []
    for i in range(len(rec) - gap):
        sl = slice(i, i + gap + 1)
        if not drv[sl].all() or v[sl].mean() < v_min or np.abs(yaw[sl]).max() > w_max or np.abs(pan[sl]).max() > pan_max:
            continue
        pairs.append(i)
    return pairs, v, yaw, pan


def cmd_foe(args: argparse.Namespace) -> None:
    rng = np.random.default_rng(1)
    out = []
    for name in args.recs:
        rec = Recording(rec_path(name))
        imu = Imu(rec)
        axes = cam_axes_in_body(SHIPPED_UP_DEG)
        pairs, v, w, pan = steady_pairs(rec, args.gap, args.vmin, args.wmax, args.panmax)
        height = rec.gray(0).shape[0]
        tracks = []  # per pair: (t_a, t_b, pa, pb, ya, yb)
        if len(pairs) > args.maxpairs:  # evenly spread
            pairs = [pairs[k] for k in np.linspace(0, len(pairs) - 1, args.maxpairs).astype(int)]
        for i in pairs:
            ta, tb = rec.t(i), rec.t(i + args.gap)
            if not imu.covers(ta - 0.05, tb + 0.05):
                continue
            a, b = track(rec.gray(i), rec.gray(i + args.gap))
            if len(a) < 40:
                continue
            tracks.append((i, ta, tb, undist(a), undist(b), a[:, 1], b[:, 1]))
        if len(tracks) < 3:
            print("%-18s only %d usable pairs, skipped" % (name, len(tracks)))
            continue

        def derot(tr, tau, gyro=True):
            i, ta, tb, pa, pb, ya, yb = tr
            d = pb - pa
            if gyro:
                om = feature_rotation(imu, axes, ta, tb, ya, yb, tau, height)
                rx, ry = rot_flow(0.5 * (pa[:, 0] + pb[:, 0]), 0.5 * (pa[:, 1] + pb[:, 1]), om)
                d = d - np.stack([rx, ry], axis=1)
            return 0.5 * (pa + pb), d

        def pooled(tau, gyro=True, foe0=None):
            """one FOE over all the pairs: the point that the flow lines (after the gyro's rotation is taken out) point away from,
            by grid search on a truncated quadratic of the line's angle error in units of its noise (SIGMA_PX / |flow|);
            returns (foe, inliers, features used, mean robust cost)."""
            PD = [derot(t, tau, gyro) for t in tracks]
            P = np.vstack([a for a, _ in PD])
            D = np.vstack([b for _, b in PD])
            mag = np.linalg.norm(D, axis=1)
            use = mag > args.minflow / F
            P, D, mag = P[use], D[use], mag[use]
            if len(P) > args.maxfeat:  # a fixed random subset keeps the cost bounded
                k = np.random.default_rng(11).choice(len(P), args.maxfeat, replace=False)
                P, D = P[k], D[k]
            return foe_search(P, D, SIGMA_PX / F)

        taus = np.arange(-0.024, 0.0241, 0.006)
        scan = [(tau,) + pooled(tau)[1:] for tau in taus]
        best_tau = min(scan, key=lambda x: x[3])[0]
        fine = [(tau,) + pooled(tau)[1:] for tau in np.arange(best_tau - 0.004, best_tau + 0.0041, 0.002)]
        best_tau = min(fine, key=lambda x: x[3])[0]
        s, ninl, nuse, cost = pooled(best_tau)
        s_ng, ninl_ng, _, _ = pooled(0.0, gyro=False)
        # per-leg spread: bootstrap over pairs (the pairs of one stop are not independent, so the spread of single pairs is not the error)
        boots = []
        brng = np.random.default_rng(3)
        all_tracks = tracks
        for _ in range(args.boot):
            idx = brng.integers(0, len(all_tracks), len(all_tracks))
            tracks = [all_tracks[k] for k in idx]
            boots.append(pooled(best_tau, foe0=s)[0])
        tracks = all_tracks
        boots = np.array(boots)
        pit_boot = np.array([pitch_up_from_row(b[1]) for b in boots])
        # rocking: the gyro's pitch angle about its mean, over the frames of the steady pairs
        fr = sorted({k for t in tracks for k in (t[0], t[0] + args.gap)})
        ang = imu.angle_at(np.array([rec.t(k) for k in fr])) @ axes.T
        pitch_deg = np.degrees(ang[:, 0])
        # detrend by a 1.0 s moving mean (the body's slow pitch), the rest is the head's rock
        ts = np.array([rec.t(k) for k in fr])
        slow = np.array([pitch_deg[np.abs(ts - t) < 0.5].mean() for t in ts])
        rock = pitch_deg - slow
        step = np.abs(np.diff(pitch_deg)[np.diff(fr) == 1]) * math.radians(1) * F if len(fr) > 1 else np.array([0.0])
        res = dict(rec=name, pairs=len(tracks), features_used=nuse, inliers=ninl, tau_ms=best_tau * 1e3,
                   pitch_up=pitch_up_from_row(s[1]), azimuth_deg=math.degrees(math.atan(s[0])),
                   boot_sd=float(pit_boot.std()), boot_p16=float(np.percentile(pit_boot, 16)), boot_p84=float(np.percentile(pit_boot, 84)),
                   nogyro_pitch_up=pitch_up_from_row(s_ng[1]), rock_sd_deg=float(rock.std()), rock_p2p_deg=float(np.ptp(rock)),
                   rock_step_px_p95=float(np.percentile(step, 95)) if len(step) else 0.0)
        out.append(res)
        print("%-18s pairs %3d feats %5d inl %5d  tau %+4.0f ms  PITCH UP %+5.2f (boot sd %.2f, 68%% %+5.2f..%+5.2f)  az %+5.2f  no-gyro %+5.2f  "
              "rock sd %.2f deg p2p %.1f deg, 95%% frame step %.1f px" % (
                  name, len(tracks), nuse, ninl, best_tau * 1e3, res["pitch_up"], res["boot_sd"], res["boot_p16"], res["boot_p84"],
                  res["azimuth_deg"], res["nogyro_pitch_up"], res["rock_sd_deg"], res["rock_p2p_deg"], res["rock_step_px_p95"]))
        if args.verbose:
            for tau, ni, nu, co in scan:
                print("    tau %+4.0f ms: inliers %5d of %5d, cost %.3f" % (tau * 1e3, ni, nu, co))
    if args.json:
        json.dump(out, open(args.json, "w"), indent=1)


# ---- method 3a: the wall-floor line at known distances (the tape drives of 2026-12-07) ------------------------------------------------
# ~/rover-data/tape/2026-12-07/truth.md: the owner read the tape at the front face of the lens, in inches, before and after each leg; wall at 116".
WALL_IN = 116.0
# (recording, before reading, after reading), inches
TAPE_STOPS = [("tape-leg1", 4.25, None), ("tape-leg2", 8.5, 23.0), ("tape-leg3", 23.0, 37.0), ("tape-leg5", 11.0, 28.0),
              ("tape-leg6", 28.0, 59.5), ("tape-leg7", 59.5, 73.0)]
INCH = 0.0254


def baseboard_edge(gray: np.ndarray, expect_row: float, half: int = 45, cols=(150, 550)):
    """The row where the wall's baseboard meets the carpet (dark above, bright below), per column, then a robust line row = a + b (u - cx).
    Returns (row at the principal column, slope px/px, inlier columns, columns tried) or None."""
    g = cv2.GaussianBlur(gray.astype(np.float32), (0, 0), 1.2)
    rows, us = [], []
    lo, hi = int(expect_row - half), int(expect_row + half)
    for u in range(cols[0], cols[1], 3):
        col = g[:, u - 2:u + 3].mean(1)
        step = col[lo + 4:hi + 4] - col[lo - 4:hi - 4]
        k = int(np.argmax(step))
        if step[k] > 18:
            rows.append(lo + k)
            us.append(u)
    if len(rows) < 25:
        return None
    rows, us = np.array(rows, float), np.array(us, float)
    rng = np.random.default_rng(5)
    best = None
    for _ in range(300):
        i, j = rng.choice(len(us), 2, replace=False)
        if abs(us[i] - us[j]) < 60:
            continue
        b = (rows[j] - rows[i]) / (us[j] - us[i])
        a = rows[i] - b * (us[i] - CX)
        inl = np.abs(rows - (a + b * (us - CX))) < 1.2
        if best is None or inl.sum() > best.sum():
            best = inl
    if best is None or best.sum() < 20:
        return None
    A = np.stack([np.ones(best.sum()), us[best] - CX], 1)
    a, b = np.linalg.lstsq(A, rows[best], rcond=None)[0]
    return float(a), float(b), int(best.sum()), len(rows)


def wall_stops(dump: str | None = None):
    """-> list of dicts: recording, stop ('b'efore / 'a'fter), distance to the wall (m), edge row, slope, frames averaged."""
    out = []
    for name, rb, ra in TAPE_STOPS:
        rec = Recording(rec_path(name))
        od = odom_table(rec)
        imu = Imu(rec)
        t_od = od["t_ns"] / 1e9
        ts = np.array([rec.t(i) for i in range(len(rec))])
        drv = np.where(od["driven"] > 0)[0]
        if len(drv) == 0:
            continue
        ib = int(np.searchsorted(ts, t_od[drv[0]])) - 3
        ia = int(np.searchsorted(ts, t_od[drv[-1]])) + 12
        for stop, reading, frames in (("b", rb, range(max(ib - 12, 0), ib)), ("a", ra, range(ia, min(ia + 10, len(rec))))):
            if reading is None:
                continue
            d = (WALL_IN - reading) * INCH
            expect = CY + F * math.tan(math.radians(SHIPPED_UP_DEG) + math.atan(H_LENS / d))
            res = []
            for i in frames:
                r = baseboard_edge(rec.gray(i), expect)
                if r is not None:
                    res.append(r)
                    if dump and i == list(frames)[len(list(frames)) // 2]:
                        g = cv2.cvtColor(rec.gray(i), cv2.COLOR_GRAY2BGR)
                        for u in range(0, 648, 4):
                            cv2.circle(g, (u, int(round(r[0] + r[1] * (u - CX)))), 0, (0, 0, 255), -1)
                        cv2.imwrite(os.path.join(dump, "wall_%s_%s.png" % (name, stop)), g)
            if len(res) < 3:
                continue
            a = np.array(res)
            fl = list(frames)
            m = (imu.ta >= rec.t(fl[0])) & (imu.ta <= rec.t(fl[-1]))
            acc = imu.a[m].mean(0)
            acc = acc / np.linalg.norm(acc)
            out.append(dict(rec=name, stop=stop, reading_in=reading, d_m=d, row=float(np.median(a[:, 0])), row_sd=float(a[:, 0].std()),
                            imu_x_deg=math.degrees(math.asin(acc[0])), imu_y_deg=math.degrees(math.asin(acc[1])),
                            slope=float(np.median(a[:, 1])), frames=len(res), inl=float(np.median(a[:, 2] / a[:, 3]))))
    return out


def wall_pitch(row: float, d: float, h: float, cy: float = CY, f: float = F, u_norm: float = 0.0):
    """camera pitch up (deg) from the image row of a floor point at horizontal distance d (m) straight ahead, lens height h:
    y_n = tan(theta + atan(h / d)). The row is taken at the principal column (distortion: k1 moves a point 0.17 px at 190 px of radius)."""
    p = cv2.undistortPoints(np.array([[[CX, row]]], np.float64), K, DIST)[0, 0]
    y_n = (row - cy) / f if cy != CY else p[1]
    return math.degrees(math.atan(y_n) - math.atan(h / d))


def cmd_wall(args: argparse.Namespace) -> None:
    os.makedirs(args.out, exist_ok=True)
    stops = wall_stops(args.out if args.dump else None)
    print("%-10s %s %7s %8s %7s %7s %6s %5s | pitch up (deg) at h=0.165: shift wall by -1.5 cm (baseboard)" % ("rec", "s", "tape in", "D m", "row", "sd", "slope", "n"))
    th = []
    for s in stops:
        p0 = wall_pitch(s["row"], s["d_m"], H_LENS)
        p1 = wall_pitch(s["row"], s["d_m"] - 0.015, H_LENS)
        s["pitch_up"] = p0
        s["pitch_up_baseboard"] = p1
        th.append(p1)
        print("%-10s %s %7.2f %8.3f %7.1f %7.2f %+6.3f %5d | %+5.2f   %+5.2f" % (s["rec"], s["stop"], s["reading_in"], s["d_m"], s["row"], s["row_sd"],
                                                                         s["slope"], s["frames"], p0, p1))
    d = np.array([s["d_m"] for s in stops])
    y = np.array([math.atan((s["row"] - CY) / F) for s in stops])
    # pitch and height jointly: atan(y_n) = theta + atan(h / d)
    best = None
    for h in np.arange(0.10, 0.25, 0.0005):
        th_h = y - np.arctan(h / (d - 0.015))
        c = np.sum((th_h - th_h.mean()) ** 2)
        if best is None or c < best[0]:
            best = (c, h, th_h.mean())
    p_all = np.array([s["pitch_up_baseboard"] for s in stops])
    w = d ** 2  # an error in the wall distance moves the pitch by h dd / d^2: far stops are worth more
    pm = np.sum(w * p_all) / np.sum(w)
    print("stops %d: pitch up at h = 0.165: weighted mean %+.2f, plain mean %+.2f, sd of stops %.2f, range %+.2f..%+.2f" % (
        len(stops), pm, p_all.mean(), p_all.std(), p_all.min(), p_all.max()))
    print("both free (wall distances as read): h = %.3f m, pitch up %+.2f; residual sd %.2f deg (the stops span %.2f to %.2f m)" % (
        best[1], math.degrees(best[2]), math.degrees(math.sqrt(best[0] / len(stops))), d.min(), d.max()))
    # against the body's attitude at the same stops (the accelerometer's y, ahead; sign taken as nose up = positive, see the record)
    iy = np.array([s["imu_y_deg"] for s in stops])
    A = np.stack([np.ones(len(iy)), iy], 1)
    (c0, c1), *_ = np.linalg.lstsq(A, p_all, rcond=None)
    resid = p_all - A @ np.array([c0, c1])
    print("camera pitch up against the IMU's y tilt (deg) over the stops: slope %.2f, intercept (IMU y = 0) %+.2f, residual sd %.2f (plain sd %.2f);" % (
        c1, c0, resid.std(ddof=2), p_all.std(ddof=1)))
    print("   IMU y tilt at the stops: " + " ".join("%+.1f" % x for x in iy))
    print("   slope fixed at 1: camera - body = %+.2f, sd %.2f" % (np.mean(p_all - iy), np.std(p_all - iy, ddof=1)))
    print("line tilt (slope px/px -> degrees, + = right side lower): " + " ".join("%+.1f" % math.degrees(math.atan(s["slope"])) for s in stops)
          + "   IMU x (lateral) tilt: " + " ".join("%+.1f" % s["imu_x_deg"] for s in stops))
    for dh in (-0.01, 0.01):
        print("   h = %.3f: pitch up %+.2f" % (H_LENS + dh, np.mean([wall_pitch(s["row"], s["d_m"] - 0.015, H_LENS + dh) for s in stops])))
    for dcy in (-5, 5):
        print("   cy %+d px: pitch up %+.2f" % (dcy, np.mean([wall_pitch(s["row"], s["d_m"] - 0.015, H_LENS, cy=CY + dcy) for s in stops])))
    if args.json:
        json.dump(stops, open(args.json, "w"), indent=1)


# ---- method 3c: true verticals (wall panel seams) of the tape-drive scene -------------------------------------------------------------
def vertical_up(gray: np.ndarray, min_len: float, exclude_cols: list[tuple[int, int]], rows_max: float):
    """LSD segments near the image's vertical, at least min_len long, above rows_max (the wall, not the carpet), outside exclude_cols (the
    furniture: desk legs, the bin and its board, cables are curved and drop out by the RANSAC); their common vanishing point.
    Returns (up unit vector in the camera frame, segments, inliers, rms deg, inlier segments) or None."""
    res = cv2.createLineSegmentDetector(cv2.LSD_REFINE_STD).detect(gray)[0]
    if res is None:
        return None
    s = res.reshape(-1, 4)
    L = np.hypot(s[:, 2] - s[:, 0], s[:, 3] - s[:, 1])
    tilt = np.degrees(np.arctan2(np.abs(s[:, 2] - s[:, 0]), np.abs(s[:, 3] - s[:, 1])))
    mx = 0.5 * (s[:, 0] + s[:, 2])
    keep = (L >= min_len) & (tilt <= 10) & (np.maximum(s[:, 1], s[:, 3]) < rows_max)
    for a, b in exclude_cols:
        keep &= ~((mx > a) & (mx < b))
    s = s[keep]
    return s


def up_vector_from_segments(s: np.ndarray, tol_deg: float = 0.25, seed: int = 1, undistorted: bool = False):
    if undistorted:
        p0 = (s[:, :2] - [CX, CY]) / F
        p1 = (s[:, 2:4] - [CX, CY]) / F
        s = s[:, :4]
    else:
        p0 = undist(s[:, :2])
        p1 = undist(s[:, 2:4])
    N = np.cross(np.c_[p0, np.ones(len(p0))], np.c_[p1, np.ones(len(p1))])
    N /= np.linalg.norm(N, axis=1, keepdims=True)
    L = np.hypot(s[:, 2] - s[:, 0], s[:, 3] - s[:, 1])
    rng = np.random.default_rng(seed)
    tol = math.sin(math.radians(tol_deg))
    best, bs = None, 0.0
    for _ in range(3000):
        a, b = rng.choice(len(N), 2, replace=False)
        v = np.cross(N[a], N[b])
        if np.linalg.norm(v) < 1e-3:
            continue
        v /= np.linalg.norm(v)
        if abs(v[1]) < math.cos(math.radians(12.0)):
            continue
        inl = np.abs(N @ v) < tol
        sc = L[inl].sum()
        if sc > bs:
            bs, best = sc, inl
    if best is None or best.sum() < 4:
        return None
    for _ in range(4):
        v = np.linalg.svd(N[best] * L[best, None], full_matrices=False)[2][-1]
        inl = np.abs(N @ v) < tol
        if inl.sum() < 4:
            break
        best = inl
    if v[1] > 0:
        v = -v
    resid = np.degrees(np.arcsin(np.abs(N[best] @ v)))
    return v, int(best.sum()), float(np.sqrt(np.mean(resid ** 2))), best


def up_to_pitch_roll(u: np.ndarray) -> tuple[float, float]:
    """up vector (camera frame x right, y down, z forward) -> (pitch UP deg, roll deg right side down). The optical axis's elevation is
    asin(u_z); a camera rolled right side down sees up leaning to the left of the image, u_x < 0 (so roll = -asin(u_x))."""
    return math.degrees(math.asin(u[2])), -math.degrees(math.asin(u[0]))


# desk legs, the bin and its board are not references (the owner: furniture moves); in the tape-drive scene the wall's panel seams are
# what is left. Columns (full-size pixels) excluded per stop were read off the annotated images (--dump), so they are the scene's, not a rule.
def cmd_verticals(args: argparse.Namespace) -> None:
    os.makedirs(args.out, exist_ok=True)
    stops = {(s["rec"], s["stop"]): s for s in wall_stops()}
    rows_out = []
    for name, rb, ra in TAPE_STOPS:
        rec = Recording(rec_path(name))
        od = odom_table(rec)
        t_od = od["t_ns"] / 1e9
        ts = np.array([rec.t(i) for i in range(len(rec))])
        drv = np.where(od["driven"] > 0)[0]
        if len(drv) == 0:
            continue
        ib = int(np.searchsorted(ts, t_od[drv[0]])) - 3
        ia = int(np.searchsorted(ts, t_od[drv[-1]])) + 12
        for stop, reading, frames in (("b", rb, range(max(ib - 12, 0), ib, 3)), ("a", ra, range(ia, min(ia + 10, len(rec)), 3))):
            if reading is None or (name, stop) not in stops:
                continue
            y1 = int(stops[(name, stop)]["row"]) - 25  # above the baseboard
            ex = EXCLUDE.get((name, stop), []) + EXCLUDE_ALL
            per = [seam_lines(rec.gray(i), args.top, y1, ex, nmax=args.nmax) for i in frames]
            if not per or not any(len(p) for p in per):
                continue
            s = np.vstack(per)
            # the frames of one stop see one scene: merge lines of the same place and angle
            s = s[np.argsort(-s[:, 4])]
            merged = []
            for a in s:
                if not any(abs(a[0] - b[0]) < 5 and abs(a[2] - b[2]) < 5 for b in merged):
                    merged.append(a)
            s = np.array(merged)
            r = up_vector_from_segments(s, tol_deg=args.tol, undistorted=True)
            if r is None:
                continue
            u, n, rms, inl = r
            pit, rol = up_to_pitch_roll(u)
            rows_out.append(dict(rec=name, stop=stop, segments=len(s), inliers=n, rms_deg=rms, pitch_up=pit, roll_cw=rol))
            print("%-10s %s seams %2d inliers %2d rms %.2f deg  pitch up %+5.2f  roll (right side down) %+5.2f" % (name, stop, len(s), n, rms, pit, rol))
            if args.dump:
                g = cv2.cvtColor(cv2.undistort(rec.gray(list(frames)[0]), K, DIST), cv2.COLOR_GRAY2BGR)
                for k, a in enumerate(s):
                    cv2.line(g, (int(a[0]), int(a[1])), (int(a[2]), int(a[3])), (0, 255, 0) if inl[k] else (0, 0, 255), 1)
                cv2.imwrite(os.path.join(args.out, "vert_%s_%s.png" % (name, stop)), g)
    if rows_out:
        p = np.array([r["pitch_up"] for r in rows_out])
        ro = np.array([r["roll_cw"] for r in rows_out])
        print("stops %d: pitch up mean %+.2f sd %.2f (range %+.2f..%+.2f); roll mean %+.2f sd %.2f" % (len(p), p.mean(), p.std(ddof=1), p.min(), p.max(), ro.mean(), ro.std(ddof=1)))
    if args.json:
        json.dump(rows_out, open(args.json, "w"), indent=1)


def seam_lines(gray: np.ndarray, y0: int, y1: int, exclude_cols, max_deg: float = 8.0, step_deg: float = 0.1, nmax: int = 8):
    """Faint straight near-vertical edges (the wall's panel seams) by a shear-and-sum transform of the horizontal gradient over rows
    y0..y1 of the undistorted image: for each angle the image is sheared so that lines of that angle become columns, the column sums of
    |dI/dx| are the evidence. Returns segments (x_top, y0, x_bottom, y1) in the undistorted image's pixels, strongest first."""
    und = cv2.undistort(gray, K, DIST).astype(np.float32)
    gx = np.abs(cv2.Sobel(cv2.GaussianBlur(und, (0, 0), 1.0), cv2.CV_32F, 1, 0, ksize=3))
    sub = gx[y0:y1]
    h, w = sub.shape
    yc = h / 2.0
    cands = []
    for a in np.arange(-max_deg, max_deg + 1e-9, step_deg):
        t = math.tan(math.radians(a))
        M = np.float32([[1, -t, t * yc], [0, 1, 0]])  # x' = x - t (y - yc): a line x = x0 + t (y - yc) becomes the column x0
        sh = cv2.warpAffine(sub, M, (w, h), flags=cv2.INTER_LINEAR, borderValue=0)
        cs = sh.sum(0) / h
        cs = cv2.GaussianBlur(cs.reshape(1, -1), (0, 0), 0.8).ravel()
        for x in range(8, w - 8):
            if cs[x] > cs[x - 1] and cs[x] >= cs[x + 1] and cs[x] > 3.0:
                cands.append((float(cs[x]), x, a))
    cands.sort(reverse=True)
    out = []
    for sc, x, a in cands:
        if any(lo <= x <= hi for lo, hi in exclude_cols):
            continue
        if any(abs(x - o[0]) < 7 for o in out):
            continue
        out.append((x, a, sc))
        if len(out) >= nmax:
            break
    segs = []
    for x, a, sc in out:
        t = math.tan(math.radians(a))
        segs.append([x + t * (y0 - (y0 + yc)), y0, x + t * (y1 - (y0 + yc)), y1, sc])
    return np.array(segs).reshape(-1, 5)


def dedupe_segments_local(s: np.ndarray) -> np.ndarray:
    seen: dict[tuple[int, int, int], np.ndarray] = {}
    for a in s:
        k = (int((a[0] + a[2]) / 16), int((a[1] + a[3]) / 40), int(math.degrees(math.atan2(a[2] - a[0], a[3] - a[1])) / 1.0))
        if k not in seen or np.hypot(a[2] - a[0], a[3] - a[1]) > np.hypot(seen[k][2] - seen[k][0], seen[k][3] - seen[k][1]):
            seen[k] = a
    return np.array(list(seen.values())).reshape(-1, 4)


# ---- method 2: the home triangle's known outline ----------------------------------------------------------------------------------------
TRI_SIDE = 0.30        # the owner's tape measure: outer sides about 12 inches (docs/2026-12-09-home-marker.md)
TRI_TAPE_W = 0.02


def colour_frame(rec: Recording, i: int):
    off, size = rec.frames[i][2], rec.frames[i][3]
    rec._bin.seek(off)
    buf = np.frombuffer(rec._bin.read(size), np.uint8)
    if len(buf) < size:
        return None  # the recording's frames.bin is shorter than its index (a stopped writer)
    return cv2.imdecode(buf, cv2.IMREAD_COLOR)


def tape_mask(bgr: np.ndarray) -> np.ndarray:
    """home_marker.hpp's rule in the carpet's own chroma (Cb, Cr, luma against the median of the bottom 80 rows): delta Cb <= -60,
    delta Cr in [5, 34], luma >= 60 and >= 85 % of the carpet's."""
    b, g, r = (bgr[..., k].astype(np.int16) for k in range(3))
    yl = np.minimum(r, g) - b  # how yellow: about 150 on this tape, about 10 on the carpet whatever the white balance
    ref = slice(bgr.shape[0] - 80, bgr.shape[0])
    return (yl > np.median(yl[ref]) + 45) & (np.minimum(r, g) >= 60)


def triangle_mask(bgr: np.ndarray, guess_xy) -> np.ndarray:
    """The tape mask of the figure near where the detector put it (guess_xy: floor place ahead, left; other yellow things exist): the
    connected pieces whose centre lies within 0.35 m of the guess's pixel, floor rows only."""
    m = tape_mask(bgr)
    m[:300] = False
    g0 = tri_project((guess_xy[0], guess_xy[1], 0.0), [np.zeros((1, 2))], SHIPPED_UP_DEG, 2.0, H_LENS)[0][0]
    m = cv2.morphologyEx(m.astype(np.uint8), cv2.MORPH_OPEN, np.ones((2, 2), np.uint8))
    n, lab, stats, cen = cv2.connectedComponentsWithStats(m, connectivity=8)
    keep = np.zeros(m.shape, bool)
    for k in range(1, n):
        x, y, w, h, a = stats[k]
        if a >= 20 and abs(cen[k][0] - g0[0]) < 230 and y > g0[1] - 50 and y + h > g0[1] - 10:
            keep |= lab == k
    return keep


def tri_outline(side: float = TRI_SIDE, w: float = TRI_TAPE_W, n: int = 60):
    """Points along the tape's centre lines in the triangle's frame (x toward the point corner, y left): three sides one half tape width
    inside the outer edge, and the centre line from the point corner to the middle of the opposite side."""
    R = side / math.sqrt(3.0)
    A = np.array([R, 0.0])
    B = np.array([-R / 2, side / 2])
    C = np.array([-R / 2, -side / 2])
    k = (side / (2 * math.sqrt(3.0)) - w / 2) / (side / (2 * math.sqrt(3.0)))  # the inner triangle's scale about the centre
    A, B, C = A * k, B * k, C * k
    pts = []
    for p, q in ((A, B), (B, C), (C, A), (A, 0.5 * (B + C))):
        t = np.linspace(0, 1, n)[:, None]
        pts.append(p[None] * (1 - t) + q[None] * t)
    return pts


def camera_pose_world(theta_up_deg: float, roll_deg: float, h: float):
    """world: x ahead, y left, z up, the origin on the floor under the lens. Returns (rvec, tvec) for cv2.projectPoints (world -> camera:
    x right, y down, z forward) for a camera h above the floor looking up by theta, rolled right side down by roll."""
    th, ro = math.radians(theta_up_deg), math.radians(roll_deg)
    zc = np.array([math.cos(th), 0, math.sin(th)])
    xc = np.array([0.0, -1.0, 0.0])
    yc = np.cross(zc, xc)  # (sin th, 0, -cos th)
    xr = math.cos(ro) * xc + math.sin(ro) * yc
    yr = -math.sin(ro) * xc + math.cos(ro) * yc
    Rm = np.stack([xr, yr, zc])
    rvec, _ = cv2.Rodrigues(Rm)
    return rvec, -Rm @ np.array([0, 0, h])


def tri_project(q, pts, theta, roll, h, side=TRI_SIDE):
    x, y, psi = q
    c, s = math.cos(psi), math.sin(psi)
    out = []
    rvec, tvec = camera_pose_world(theta, roll, h)
    for p in pts:
        P = np.zeros((len(p), 3))
        P[:, 0] = x + c * p[:, 0] - s * p[:, 1]
        P[:, 1] = y + s * p[:, 0] + c * p[:, 1]
        # behind the lens or above the horizon cannot happen for floor points ahead of the camera
        uv, _ = cv2.projectPoints(P, rvec, tvec, K, DIST)
        out.append(uv.reshape(-1, 2))
    return out


def nelder_mead(f, x0, step, iters=120, tol=1e-6):
    n = len(x0)
    sim = [np.array(x0, float)] + [np.array(x0, float) + step[i] * np.eye(n)[i] for i in range(n)]
    fs = [f(p) for p in sim]
    for _ in range(iters):
        o = np.argsort(fs)
        sim = [sim[i] for i in o]
        fs = [fs[i] for i in o]
        if abs(fs[-1] - fs[0]) < tol:
            break
        cen = np.mean(sim[:-1], axis=0)
        xr = cen + (cen - sim[-1])
        fr = f(xr)
        if fr < fs[0]:
            xe = cen + 2 * (cen - sim[-1])
            fe = f(xe)
            sim[-1], fs[-1] = (xe, fe) if fe < fr else (xr, fr)
        elif fr < fs[-2]:
            sim[-1], fs[-1] = xr, fr
        else:
            xc = cen + 0.5 * (sim[-1] - cen)
            fc = f(xc)
            if fc < fs[-1]:
                sim[-1], fs[-1] = xc, fc
            else:
                for j in range(1, n + 1):
                    sim[j] = sim[0] + 0.5 * (sim[j] - sim[0])
                    fs[j] = f(sim[j])
    i = int(np.argmin(fs))
    return sim[i], fs[i]


class TriFrame:
    """One frame's tape mask near the triangle, as a pair of distance maps (the model's points against the mask, the mask against the model)."""

    def __init__(self, mask: np.ndarray, guess_px, pad: int = 60):
        ys, xs = np.nonzero(mask)
        self.x0 = max(int(xs.min()) - pad, 0)
        self.y0 = max(int(ys.min()) - pad, 0)
        self.x1 = min(int(xs.max()) + pad, mask.shape[1])
        self.y1 = min(int(ys.max()) + pad, mask.shape[0])
        m = mask[self.y0:self.y1, self.x0:self.x1].astype(np.uint8)
        self.m = m
        self.dt = cv2.distanceTransform(1 - m, cv2.DIST_L2, 3)  # distance to the nearest tape pixel
        self.px = np.stack(np.nonzero(m)[::-1], 1).astype(np.float32)  # tape pixels (x, y) in the box
        if len(self.px) > 400:
            self.px = self.px[np.random.default_rng(0).choice(len(self.px), 400, replace=False)]
        self.n = int(m.sum())

    def cost(self, uvs, cap: float = 10.0) -> float:
        h, w = self.dt.shape
        tot, cnt = 0.0, 0
        canvas = np.zeros((h, w), np.uint8)
        for uv in uvs:
            p = uv - [self.x0, self.y0]
            ok = (p[:, 0] >= 0) & (p[:, 0] < w - 1) & (p[:, 1] >= 0) & (p[:, 1] < h - 1)
            if ok.any():
                q = p[ok]
                d = self.dt[q[:, 1].astype(int), q[:, 0].astype(int)]
                tot += float(np.minimum(d, cap).__pow__(2).sum())
                cnt += int(ok.sum())
            cv2.polylines(canvas, [np.round(p * 16).astype(np.int32).reshape(-1, 1, 2)], False, 1, 1, cv2.LINE_8, 4)
        if cnt == 0:
            return 1e3
        dm = cv2.distanceTransform(1 - canvas, cv2.DIST_L2, 3)
        d2 = dm[self.px[:, 1].astype(int), self.px[:, 0].astype(int)]
        return tot / cnt + float(np.minimum(d2, cap).__pow__(2).mean())


def run_detector(rec_dir: str, out_csv: str) -> None:
    import subprocess
    binary = os.path.join(os.path.dirname(HERE), "build", "roverslam", "slam-home-marker")
    if not os.path.exists(binary):
        sys.exit("slam-home-marker is not built: make slam-home-marker REC=%s (see the header)" % os.path.basename(rec_dir))
    subprocess.run([binary, rec_dir, "--table", out_csv], check=True, stdout=subprocess.DEVNULL)


def cmd_triangle(args: argparse.Namespace) -> None:
    os.makedirs(args.out, exist_ok=True)
    frames_all = []  # (rec, index, TriFrame, initial (x, y))
    for name in args.recs:
        rec = Recording(rec_path(name))
        table = os.path.join(args.out, "hm-%s.csv" % name)
        if not os.path.exists(table):
            run_detector(rec.path, table)
        t = np.genfromtxt(table, delimiter=",", names=True, dtype=None, encoding=None, invalid_raise=False)
        # the detector's own table picks the frames: found, the centre line read too (the strongest evidence it is the triangle and not
        # some other yellow), its scale within 10 % of the tape measure, confident; its place is only the starting guess here
        sel = [r for r in t if r["found"] == 1 and r["point_known"] == 1 and 0.9 <= r["scale"] <= 1.1 and r["confidence"] >= 0.6
               and abs(r["pan_deg"]) <= args.panmax and 0.65 < r["det_range_m"] < 1.3]
        sel = sel[::args.every]
        print("%-18s detector found+near origin+pan ok: %d frames (taking every %dth: %d)" % (name, len([1 for r in t if r["found"] == 1]), args.every, len(sel)))
        for r in sel:
            img = colour_frame(rec, int(r["index"]))
            if img is None:
                continue
            m = triangle_mask(img, (float(r["det_fwd_m"]), float(r["det_left_m"])))
            if m.sum() < 120:
                continue
            ys, xs = np.nonzero(m)
            # only views that hold the figure whole: a triangle cut by the picture's edge leaves its place, turn and the camera's pitch
            # undetermined (the fit would slide it out of view)
            if ys.max() > 481 or xs.min() < 3 or xs.max() > 644 or xs.max() - xs.min() < args.minwidth:
                continue
            frames_all.append((name, int(r["index"]), TriFrame(m, None), (float(r["det_fwd_m"]), float(r["det_left_m"]), float(r["pan_deg"]))))
    if not frames_all:
        print("no frames")
        return
    print("frames used: %d" % len(frames_all))
    pts = tri_outline(side=args.side)
    roll = args.roll
    cache: dict[tuple, tuple] = {}

    def fit_frame(k: int, theta: float, h: float, start=None):
        name, idx, fr, (gx, gy, pan) = frames_all[k]
        best = None
        if start is not None:
            starts = [start]
        else:  # a grid around the detector's place and every turn, then the best few refined
            cand = []
            for dx in np.arange(-0.2, 0.201, 0.05):
                for dy in np.arange(-0.2, 0.201, 0.05):
                    for psi in np.radians(np.arange(-180, 180, 20)):
                        q0 = (gx + dx, gy + dy, psi)
                        cand.append((fr.cost(tri_project(q0, pts, theta, roll, h)), q0))
            cand.sort(key=lambda a: a[0])
            starts = [c[1] for c in cand[:4]]
        for s0 in starts:
            f = lambda q: fr.cost(tri_project(q, pts, theta, roll, h))
            q, c = nelder_mead(f, s0, [0.04, 0.04, 0.3], iters=args.nm)
            if best is None or c < best[1]:
                best = (q, c)
        return best

    thetas = np.arange(args.t0, args.t1 + 1e-9, args.dt)
    heights = [H_LENS] if not args.free_height else [round(H_LENS + d, 4) for d in (-0.03, -0.02, -0.01, 0.0, 0.01, 0.02, 0.03)]
    table = {}
    warm: dict[int, np.ndarray] = {}
    for k in range(len(frames_all)):  # the place and turn from a global search at the shipped tilt, then followed along the profile
        warm[k] = fit_frame(k, SHIPPED_UP_DEG, H_LENS)[0]
    for h in heights:
        for th in thetas:
            costs = []
            for k in range(len(frames_all)):
                q, c = fit_frame(k, th, h, warm.get(k))
                warm[k] = q
                costs.append(c)
            table[(h, round(float(th), 3))] = np.array(costs)
        print("h = %.3f: " % h + "  ".join("%+.1f:%.3f" % (th, table[(h, round(float(th), 3))].mean()) for th in thetas))
    # minimum by a parabola through the three lowest neighbouring points, per height
    res = {}
    for h in heights:
        ths = np.array([round(float(t), 3) for t in thetas])
        cs = np.array([table[(h, t)].mean() for t in ths])
        j = int(np.clip(np.argmin(cs), 1, len(cs) - 2))
        a, b, c = np.polyfit(ths[j - 1:j + 2], cs[j - 1:j + 2], 2)
        th_min = -b / (2 * a) if a > 0 else ths[j]
        res[h] = (float(th_min), float(np.polyval([a, b, c], th_min)), float(cs.min()))
    print("per height: minimum pitch up (deg), cost there, grid minimum cost")
    for h, (t, c, cm) in res.items():
        print("  h %.3f: pitch up %+5.2f  cost %.3f" % (h, t, c))
    # spread over frames: the per-frame minimum of the cost profile at the best height
    hb = min(res, key=lambda h: res[h][1])
    ths = np.array([round(float(t), 3) for t in thetas])
    per = []
    for k in range(len(frames_all)):
        cs = np.array([table[(hb, t)][k] for t in ths])
        j = int(np.clip(np.argmin(cs), 1, len(cs) - 2))
        a, b, c = np.polyfit(ths[j - 1:j + 2], cs[j - 1:j + 2], 2)
        per.append(-b / (2 * a) if a > 0 else ths[j])
    per = np.array(per)
    by_rec = {}
    for k, fr in enumerate(frames_all):
        by_rec.setdefault(fr[0], []).append(per[k])
    print("per-frame pitch up at h = %.3f: median %+.2f, sd %.2f (MAD %.2f), 16..84%% %+.2f..%+.2f, n %d" % (
        hb, np.median(per), per.std(), 1.4826 * np.median(np.abs(per - np.median(per))), np.percentile(per, 16), np.percentile(per, 84), len(per)))
    for n, v in by_rec.items():
        print("   %-18s n %3d  median %+.2f sd %.2f" % (n, len(v), np.median(v), np.std(v)))
    if args.dump:
        th_best = res[hb][0]
        for k in range(0, len(frames_all), max(1, len(frames_all) // 6)):
            name, idx, fr, _ = frames_all[k]
            q, c = fit_frame(k, th_best, hb)
            img = colour_frame(Recording(rec_path(name)), idx)
            vis = img.copy()
            vis[fr.y0:fr.y1, fr.x0:fr.x1][fr.m > 0] = (0, 0, 255)
            for uv in tri_project(q, pts, th_best, roll, hb):
                cv2.polylines(vis, [np.round(uv * 16).astype(np.int32).reshape(-1, 1, 2)], False, (0, 255, 0), 1, cv2.LINE_8, 4)
            cv2.imwrite(os.path.join(args.out, "tri_%s_%d.png" % (name, idx)), vis[300:486])
            print("   overlay %s frame %d cost %.2f at (%.3f, %.3f, %.0f deg)" % (name, idx, c, q[0], q[1], math.degrees(q[2])))
    if args.json:
        json.dump({"per_height": {str(h): v for h, v in res.items()}, "per_frame": per.tolist(), "recs": [f[0] for f in frames_all],
                   "idx": [f[1] for f in frames_all]}, open(args.json, "w"), indent=1)


# ---- method 4b: the floor fit's forward distance against the tape, as a function of the tilt, with NO scale factor -----------------------
TAPE_MM = {"tape-leg2": 368, "tape-leg3": 356, "tape-leg5": 432, "tape-leg6": 800, "tape-leg7": 343}


def replay_one(rec_name: str, tilt_up: float, model: str, out_dir: str, height_mm: int = 165):
    import subprocess
    binary = os.path.join(os.path.dirname(HERE), "build", "roverslam", "slam-replay")
    if not os.path.exists(binary):
        sys.exit("slam-replay is not built: make slam-replay REC=%s (see the header)" % rec_name)
    tag = "%s_%s_%+.1f_%d" % (rec_name, model, tilt_up, height_mm)
    csv_p, odom_p = os.path.join(out_dir, tag + ".csv"), os.path.join(out_dir, tag + ".odom")
    sets = ["slam_floor_scale_permille=1000", "slam_cam_height_mm=%d" % height_mm, "slam_mount_height_mm=%d" % height_mm]
    if model == "level":
        sets += ["slam_cam_mount=level", "slam_cam_tilt_decideg=%d" % round(-tilt_up * 10)]
    else:  # the pan mount: pitch at pan 0 is the axis's plus the camera's against the head (both pitch down, tenths); move the camera's
        sets += ["slam_cam_mount=pan", "slam_mount_pitch_decideg=%d" % round(-tilt_up * 10 + 20)]
    cmd = [binary, rec_path(rec_name), "--conf", os.path.join(HERE, "..", "build", "tilt", "empty.conf"), "--csv", csv_p, "--odom", odom_p]
    for s in sets:
        cmd += ["--set", s]
    subprocess.run(cmd, check=True, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    fe = np.genfromtxt(csv_p, delimiter=",", names=True)
    od = np.genfromtxt(odom_p, delimiter=",", names=True)
    drv = od["driven"] > 0
    ok = (fe["floor_valid"] > 0) & (fe["floor_inliers"] >= 12) & (fe["floor_quality"] >= 0.3)
    pass_ = ok & drv[:len(ok)]
    fe_est = float(fe["floor_fwd_mm"][pass_].mean() * drv.sum()) if pass_.sum() else float("nan")
    return dict(rec=rec_name, tilt_up=tilt_up, model=model, filter_end_mm=float(od["x_mm"][-1]), fe_mm=fe_est, passing=int(pass_.sum()), driven=int(drv.sum()),
                height_mm=height_mm)


def cmd_scale(args: argparse.Namespace) -> None:
    from concurrent.futures import ThreadPoolExecutor
    os.makedirs(args.out, exist_ok=True)
    tilts = [float(x) for x in args.tilts.split(",")]
    jobs = [(r, t, m, h) for m in args.models.split(",") for t in tilts for r in TAPE_MM for h in [args.height]]
    with ThreadPoolExecutor(3) as ex:
        res = list(ex.map(lambda j: replay_one(j[0], j[1], j[2], args.out, j[3]), jobs))
    print("ratio = estimate / tape, no scale factor (slam_floor_scale_permille = 1000); tape mm: " + " ".join("%s %d" % (k[-1], v) for k, v in TAPE_MM.items()))
    tot = sum(TAPE_MM.values())
    for m in args.models.split(","):
        print("model %s (tilt = camera pitch UP at pan 0, degrees)" % m)
        print("  tilt | filter end: legs 2 3 5 6 7 (ratio)      sum ratio | front end alone: legs 2 3 5 6 7      sum ratio | passing")
        for t in tilts:
            rs = [r for r in res if r["model"] == m and r["tilt_up"] == t]
            rs.sort(key=lambda r: r["rec"])
            fl = [r["filter_end_mm"] / TAPE_MM[r["rec"]] for r in rs]
            fe = [r["fe_mm"] / TAPE_MM[r["rec"]] for r in rs]
            print("  %4.1f | %s  %.2f | %s  %.2f | %s" % (t, " ".join("%.2f" % x for x in fl), sum(r["filter_end_mm"] for r in rs) / tot,
                                                         " ".join("%.2f" % x for x in fe), sum(r["fe_mm"] for r in rs) / tot,
                                                         " ".join("%d/%d" % (r["passing"], r["driven"]) for r in rs)))
    if args.json:
        json.dump(res, open(args.json, "w"), indent=1)


# ---- method 3b: the floor tag's plane (floor-02 / floor-03 of 2026-12-06): the floor's normal in the camera frame --------------------------
def cmd_tag(args: argparse.Namespace) -> None:
    from board_truth import Detector, tag_pose, TAG_ID, TAG_SIZE_M
    det = Detector()
    rows = []
    for name in args.recs:
        rec = Recording(rec_path(name))
        for i in range(0, len(rec), args.every):
            pan = rec.pan_at(rec.t(i))
            if abs(pan) > args.panmax:
                continue
            g = rec.gray(i)
            for tid, c in det.find_tags(g):
                if tid != TAG_ID:
                    continue
                _, _, err, sols = tag_pose(c, TAG_SIZE_M)
                best = None
                for rv, tv, e in sols:
                    R, _ = cv2.Rodrigues(rv)
                    up = -R[:, 2]  # the tag's z points into the floor
                    if up[1] < 0 and abs(math.degrees(math.asin(up[2]))) < 15:
                        if best is None or e < best[0]:
                            best = (e, up, tv)
                if best is None or best[0] > 1.0:
                    continue
                pit, rol = up_to_pitch_roll(best[1])
                rows.append((rec.t(i), pan, pit, rol, float(np.linalg.norm(best[2])), best[2][2] * 0 + (-best[2] @ (best[1])) * 1.0, best[0]))
    if not rows:
        print("no tag frames")
        return
    a = np.array(rows)
    print("tag 3 frames at pan within %.0f deg: %d (every %d)" % (args.panmax, len(a), args.every))
    for lab, k in (("pitch up", 2), ("roll (right side down)", 3)):
        v = a[:, k]
        print("  %-22s median %+5.2f  mean %+5.2f  sd %.2f  sem %.2f  16..84%% %+.2f..%+.2f" % (lab, np.median(v), v.mean(), v.std(), v.std() / math.sqrt(len(v)), np.percentile(v, 16), np.percentile(v, 84)))
    # lens height over the tag's plane = the camera centre's distance to the plane: -(R^T t) . up -> |t . n|
    print("  lens height over the tag's plane: median %.3f m (per frame sd %.3f); the mat's own thickness is not measured" % (np.median(a[:, 5]), a[:, 5].std()))
    # the pitch as a function of distance (the PnP of a small tag leans towards the camera when it is far: a systematic worth seeing)
    for lo, hi in ((0.0, 0.7), (0.7, 0.9), (0.9, 5.0)):
        m = (a[:, 4] >= lo) & (a[:, 4] < hi)
        if m.sum() > 5:
            print("  range %.1f..%.1f m: n %3d pitch up median %+5.2f roll %+5.2f" % (lo, hi, m.sum(), np.median(a[m, 2]), np.median(a[m, 3])))
    if args.json:
        json.dump(a.tolist(), open(args.json, "w"))


# ---- what follows: the nearest floor and the one-minute check -----------------------------------------------------------------------------
def cmd_physical(args: argparse.Namespace) -> None:
    tilts = [0.0, 3.0, 4.7, 5.0, 6.0]
    print("Nearest floor the picture shows (bottom row, 485.5 of 486, centre column), horizontal distance from the lens, m")
    print("  height m | " + "  ".join("up %.1f" % t for t in tilts))
    for h in (0.155, 0.165, 0.175):
        row = []
        for t in tilts:
            y = cv2.undistortPoints(np.array([[[CX, 485.5]]], np.float64), K, DIST)[0, 0, 1]
            dep = math.atan(y) - math.radians(t)
            row.append("%.3f" % (h / math.tan(dep)) if dep > 0 else "never")
        print("  %.3f    | " % h + "  ".join("%6s" % r for r in row))
    print("A mark at the lens's own height on a wall (a point at the horizon, whatever the distance) lands on full-size row cy + f tan(pitch):")
    print("  pitch up |  row (648 x 486) | row (324 x 243) |  per cm of height error: px at 1 m, at 2 m, at 3 m")
    for t in tilts + [7.0]:
        r = CY + F * math.tan(math.radians(t))
        print("  %5.1f    |  %7.1f         |  %6.1f         |  %.1f, %.1f, %.1f" % (t, r, r / 2, F * 0.01 / 1.0, F * 0.01 / 2.0, F * 0.01 / 3.0))
    print("(a mark z above or below the lens by dz at distance D moves the row by f dz / D; measure the lens's height at the mark's distance with a level, to 3 mm)")
    print("The wall-floor line at distance D (the method of `wall`): row = cy + f tan(pitch + atan(h / D)):")
    for D in (1.0, 2.0, 3.0):
        print("  D %.0f m: " % D + "  ".join("up %.1f: %.1f" % (t, CY + F * math.tan(math.radians(t) + math.atan(H_LENS / D))) for t in tilts))


# ---- method 4a: what the IMU says about the body's attitude, standing and cruising ---------------------------------------------------
def cmd_imu(args: argparse.Namespace) -> None:
    """tilt about the body's pitch axis from the accelerometer's y (ahead; positive = nose up, the sign the camera's pitch at the tape stops
    follows, see `wall`), tilt about the roll axis from x (right; positive = right side down). Rest = not driven and the gyro below 1 deg/s;
    cruise = driven, odometry speed over 0.1 m/s, the gyro's yaw within 6 deg/s."""
    rows = []
    for name in args.recs:
        rec = Recording(rec_path(name))
        imu = Imu(rec)
        od = odom_table(rec)
        t_od = od["t_ns"] / 1e9
        ta = imu.ta
        drv = np.interp(ta, t_od, od["driven"]) > 0.99
        notdrv = np.interp(ta, t_od, od["driven"]) < 0.01
        v = np.interp(ta, t_od, od["v_mps"])
        gn = np.linalg.norm(np.degrees(np.array([np.interp(ta, imu.tg, imu.g[:, k]) for k in range(3)]).T), axis=1)
        gn_s = np.convolve(gn, np.ones(25) / 25, mode="same")
        yaw = np.degrees(np.interp(ta, imu.tg, imu.g[:, 2]))
        acc = imu.a / np.linalg.norm(imu.a, axis=1, keepdims=True)
        ty = np.degrees(np.arcsin(acc[:, 1]))
        tx = np.degrees(np.arcsin(acc[:, 0]))
        rest = notdrv & (gn_s < 1.0)
        cruise = drv & (v > 0.1) & (np.abs(yaw) < 6)
        # settled rest: more than 1 s after the end of a drive
        end_t = t_od[np.where(od["driven"] > 0)[0][-1]] if (od["driven"] > 0).any() else np.inf
        after = rest & (ta > end_t + 1.0)
        before = rest & (ta < (t_od[np.where(od["driven"] > 0)[0][0]] if (od["driven"] > 0).any() else np.inf) - 0.3)
        r = dict(rec=name)
        for lab, m in (("before", before), ("cruise", cruise), ("after", after), ("rest_all", rest)):
            if m.sum() > 20:
                r[lab] = (float(np.median(ty[m])), float(ty[m].std()), float(np.median(tx[m])), int(m.sum()))
        rows.append(r)
        print("%-18s " % name + "  ".join("%s y %+5.2f (sd %.2f) x %+5.2f n %d" % ((lab,) + r[lab]) for lab in ("before", "cruise", "after") if lab in r))
    for lab in ("before", "cruise", "after"):
        a = np.array([r[lab][0] for r in rows if lab in r])
        if len(a):
            print("%-7s over %2d recordings: y tilt median %+5.2f, sd %.2f, range %+5.2f..%+5.2f" % (lab, len(a), np.median(a), a.std(ddof=1) if len(a) > 1 else 0, a.min(), a.max()))
    d = np.array([r["cruise"][0] - r["before"][0] for r in rows if "cruise" in r and "before" in r])
    if len(d):
        print("cruise minus the rest before: mean %+.2f deg, sd %.2f, n %d" % (d.mean(), d.std(ddof=1) if len(d) > 1 else 0, len(d)))
    if args.json:
        json.dump(rows, open(args.json, "w"), indent=1)


EXCLUDE_ALL: list[tuple[int, int]] = []
EXCLUDE: dict[tuple[str, str], list[tuple[int, int]]] = {}


def build_parser() -> argparse.ArgumentParser:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)
    p = sub.add_parser("foe")
    p.add_argument("recs", nargs="+")
    p.add_argument("--gap", type=int, default=3)
    p.add_argument("--vmin", type=float, default=0.10)
    p.add_argument("--wmax", type=float, default=6.0)
    p.add_argument("--panmax", type=float, default=2.0)
    p.add_argument("--out", default="build/tilt")
    p.add_argument("--boot", type=int, default=30)
    p.add_argument("--maxpairs", type=int, default=120)
    p.add_argument("--maxfeat", type=int, default=12000)
    p.add_argument("--minflow", type=float, default=4.0, help="smallest flow (px, after derotation) a feature must have to count")
    p.add_argument("-v", "--verbose", action="store_true")
    p.add_argument("--json")
    p.set_defaults(fn=cmd_foe)
    p = sub.add_parser("wall")
    p.add_argument("--out", default="build/tilt")
    p.add_argument("--dump", action="store_true", help="write the annotated stops")
    p.add_argument("--json")
    p.set_defaults(fn=cmd_wall)
    p = sub.add_parser("triangle")
    p.add_argument("recs", nargs="+")
    p.add_argument("--out", default="build/tilt")
    p.add_argument("--every", type=int, default=8, help="take every Nth detected frame (neighbours are the same view)")
    p.add_argument("--panmax", type=float, default=20.0)
    p.add_argument("--minwidth", type=int, default=70, help="the tape mask must be at least this wide (px) and clear of the picture's edges")
    p.add_argument("--roll", type=float, default=2.0, help="camera roll about the optical axis, right side down (deg), held fixed")
    p.add_argument("--t0", type=float, default=2.0)
    p.add_argument("--t1", type=float, default=8.0)
    p.add_argument("--dt", type=float, default=0.5)
    p.add_argument("--nm", type=int, default=80)
    p.add_argument("--side", type=float, default=TRI_SIDE, help="the triangle's outer side (m), 0.30 by the owner's tape measure")
    p.add_argument("--free-height", action="store_true")
    p.add_argument("--dump", action="store_true", help="write overlays of the best fit")
    p.add_argument("--json")
    p.set_defaults(fn=cmd_triangle)
    p = sub.add_parser("scale")
    p.add_argument("--out", default="build/tilt/scale")
    p.add_argument("--tilts", default="0,1.6,3,4,4.7,5.5,6.5,8", help="camera pitch up, degrees")
    p.add_argument("--models", default="level,pan")
    p.add_argument("--height", type=int, default=165)
    p.add_argument("--json")
    p.set_defaults(fn=cmd_scale)
    p = sub.add_parser("tag")
    p.add_argument("recs", nargs="*", default=["floor-02", "floor-03"])
    p.add_argument("--every", type=int, default=2)
    p.add_argument("--panmax", type=float, default=3.0)
    p.add_argument("--json")
    p.set_defaults(fn=cmd_tag)
    p = sub.add_parser("physical")
    p.set_defaults(fn=cmd_physical)
    p = sub.add_parser("imu")
    p.add_argument("recs", nargs="+")
    p.add_argument("--json")
    p.set_defaults(fn=cmd_imu)
    p = sub.add_parser("verticals")
    p.add_argument("--out", default="build/tilt")
    p.add_argument("--top", type=int, default=60, help="first image row of the seam search")
    p.add_argument("--nmax", type=int, default=8)
    p.add_argument("--tol", type=float, default=0.3)
    p.add_argument("--dump", action="store_true")
    p.add_argument("--json")
    p.set_defaults(fn=cmd_verticals)
    return ap


def main() -> int:
    args = build_parser().parse_args()
    args.fn(args)
    return 0


if __name__ == "__main__":
    sys.exit(main())
