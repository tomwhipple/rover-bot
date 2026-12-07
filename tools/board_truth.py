#!/usr/bin/env python3
"""Ground truth from the printed ChArUco board and the AprilTag in roverslam's recordings (rover-bot#39, #42).

The rover's real-floor recordings (`~/rover-data/recordings/floor-*`) have no ground truth, but the frames
show known targets: the calibration board (rover-bot#39: ChArUco 5 x 7, DICT_4X4_50, 36 mm squares, 27 mm
markers) leaning against a bin, and a tag36h11 tag (id 3, 80 mm) lying on the floor. A board of known geometry
gives the camera's full pose in every frame that sees it. The record is docs/2026-12-06-board-ground-truth.md.

    board_truth.py detect REC OUT.json [--annotate DIR [--every N]]
        every frame of REC: the board's corners and the camera's pose from solvePnP (reprojection error,
        sharpness), every tag36h11 tag's corners; the head's pan (State), the range and the wheels' PWM
        at the frame's time. OUT.json is the input of everything below.
    board_truth.py coverage OUT.json...        frames that see the board, corners, time spans, tags and ids
    board_truth.py pose OUT.json [--t0 S --t1 S]   per-frame camera pose in the board's frame (filtered)
    board_truth.py frame OUT.json... [--out F]   tag 3 against the board: its size (triangulated from the board's
        poses), centre and the floor's normal in the board's frame, the lens height over the tag's plane
    board_truth.py panaxis OUT.json...         the pan axis in the camera's frame from standstill frame pairs
    board_truth.py vertical REC OUT.json       the vertical in the camera's frame by pan bin, from the vertical lines
        of the scene (the camera's pitch and roll against gravity, independent of the board and the tag)
    board_truth.py station FRAME.json OUT.json:T0:T1 OUT.json:T0:T1   the body's pose in two time windows
        (seconds from the recording's first frame) and the move between them
    board_truth.py odom FRAME.json OUT.json ODOM.csv   the board's pose change between standstill views at pan 0
        against the odometry filter's (`slam-replay --odom`), per segment and cumulative
    board_truth.py fix FRAME.json OUT.json ODOM.csv --a T0 T1 --b T0 T1   a board fix in window A and a tag-3 fix in B
        (far apart in time, the head at the same pan) against the filter's pose change between them

Library use: `Recording(dir)` reads frames.bin/frames.idx/events.bin (pi/vision/recording.hpp,
pi/slam/messages.hpp); `Detector` finds the board and the tags; `board_pose`, `tag_pose` are solvePnP wrappers.
The reading of the IMU events is the logic of the matching work's tools/imu_attitude.py (not yet on main),
copied with a note, not imported. Needs numpy and cv2 with aruco (robo-control's .venv); read-only on recordings.

Frames: the camera's x right, y down, z forward (OpenCV's). The board's: origin at its top-left corner as
printed, x along the squares' columns (to the right), y down the rows, z INTO the board (away from a viewer
facing it). The board is 5 squares wide, 7 tall; the rover's camera sees it upright. Camera pitch is positive
DOWN (the sign of slam_cam_tilt_decideg), roll positive with the right side down (clockwise seen from behind);
pan is positive to the left (State's). The floor plane's frame: `ez` the board's normal projected on the floor
(forward when facing the board), `eL` to its left; headings are positive to the left from `ez`.
"""
from __future__ import annotations

import argparse
import json
import math
import os
import struct
import sys
from typing import Any

import cv2
import numpy as np

# ---- the board (docs/2026-12-04-slam-measurements.md; ~/rover-data/calibration/2026-12-04/board.py) ----
BOARD_COLS, BOARD_ROWS = 5, 7
SQUARE_M, MARKER_M = 0.036, 0.027
BOARD_W_M, BOARD_H_M = BOARD_COLS * SQUARE_M, BOARD_ROWS * SQUARE_M

# ---- the camera: rover-bot#39's first-pass calibration (23 head-sweep views of this board;
#      ~/rover-data/calibration/2026-12-04/intrinsics-provisional.json): f 631.85 px, centre at the image's,
#      one distortion term k1 -0.01125 ----
FOCAL_PX = 631.8479080495063
CX, CY = 324.0, 243.0
DIST = np.array([-0.011254647590183547, 0.0, 0.0, 0.0, 0.0])
K = np.array([[FOCAL_PX, 0.0, CX], [0.0, FOCAL_PX, CY], [0.0, 0.0, 1.0]])
IMAGE_SIZE = (648, 486)

PAN_LAG_S = 0.048  # slam_pan_lag_ms: the image shows the pan State reported this long before
TAG_ID = 3         # the tag lying on the floor
TAG_SIZE_M = 0.08  # its size: triangulated from the board's poses at 79.6 mm (`frame`); the lab's 0-5 are 80 mm
# The pan axis's place relative to the lens (camera frame, metres; the component along the axis is not determined):
# fitted on floor-02's first sweep (pans 0 to -47), +-15 mm. The body origin (midway between the drive wheels)
# is taken 0.096 m behind the pan axis: slam_cam_ahead_mm 130 less the 34 mm from lens to axis (not measured).
PIVOT_IN_CAMERA = np.array([-0.005, 0.0, 0.034])
AXLE_TO_PIVOT_M = 0.096

KIND_STATE, KIND_IMU = 1, 16


def make_board() -> Any:
    d = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    return cv2.aruco.CharucoBoard((BOARD_COLS, BOARD_ROWS), SQUARE_M, MARKER_M, d)


# ---------------------------------------------------------------- recordings

def _varint(b: bytes, i: int) -> tuple[int, int]:
    r = 0
    s = 0
    while True:
        c = b[i]
        i += 1
        r |= (c & 0x7F) << s
        if not c & 0x80:
            return r, i
        s += 7


def _fields(b: bytes) -> list[tuple[int, int, Any]]:
    out: list[tuple[int, int, Any]] = []
    i = 0
    while i < len(b):
        t, i = _varint(b, i)
        f, w = t >> 3, t & 7
        v: Any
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


def decode_state(b: bytes) -> dict[str, float]:
    """The State message (robo_v1.proto, as pi/slam/state_decode.hpp reads it): pan, wheels, range."""
    r: dict[str, float] = {}
    for f, w, v in _fields(b):
        if w != 2 or f not in (3, 4):
            continue
        name = ""
        a = c = 0.0
        valid = False
        for g, gw, gv in _fields(v):
            if g == 1 and gw == 2:
                name = gv.decode()
            elif g == 2 and gw == 5:
                a = gv
            elif g == 3 and gw == 5:
                c = gv
            elif g == 3 and gw == 0:
                valid = bool(gv)
        if f == 3 and name == "pan":
            r["pan_cmd"], r["pan"] = a, c
        elif f == 3 and name == "left_wheel":
            r["left"] = c
        elif f == 3 and name == "right_wheel":
            r["right"] = c
        elif f == 4 and name == "range" and valid:
            r["range_cm"] = a
    return r


class Recording:
    """frames.idx + frames.bin + events.bin + meta.txt of one recording directory."""

    def __init__(self, path: str) -> None:
        self.path = path.rstrip("/")
        self.name = os.path.basename(self.path)
        self.meta: dict[str, str] = {}
        for ln in open(self.path + "/meta.txt"):
            if "=" in ln:
                k, v = ln.rstrip("\n").split("=", 1)
                self.meta[k] = v
        idx = open(self.path + "/frames.idx", "rb").read()
        self.frames = [struct.unpack_from("<qqQII", idx, 32 * i) for i in range(len(idx) // 32)]
        self._bin = open(self.path + "/frames.bin", "rb")
        self.t0 = self.frames[0][0] / 1e9
        self._events: tuple[Any, ...] | None = None

    def __len__(self) -> int:
        return len(self.frames)

    def t(self, i: int) -> float:
        """Frame i's capture time, boot seconds."""
        return self.frames[i][0] / 1e9

    def gray(self, i: int) -> np.ndarray:
        _, _, off, size, _ = self.frames[i]
        self._bin.seek(off)
        buf = np.frombuffer(self._bin.read(size), np.uint8)
        img = cv2.imdecode(buf, cv2.IMREAD_GRAYSCALE)
        if img is None:
            raise ValueError("frame %d of %s does not decode" % (i, self.name))
        return np.asarray(img)

    def events(self) -> tuple[np.ndarray, np.ndarray, dict[int, tuple[np.ndarray, np.ndarray]]]:
        """-> (state_t, state_cols, imu): State times (boot s) and an array of columns
        pan, pan_cmd, left, right, range_cm (nan when absent), and the IMU reports {1: accel, 2: gyro,
        8: game rotation vector} -> (t, values). The IMU reading is tools/imu_attitude.py's (matching work)."""
        if self._events is not None:
            return self._events
        data = open(self.path + "/events.bin", "rb").read()
        i = 0
        st_t: list[float] = []
        st_v: list[list[float]] = []
        imu: dict[int, tuple[list[float], list[list[float]]]] = {1: ([], []), 2: ([], []), 8: ([], [])}
        last = [math.nan] * 5
        while i + 16 <= len(data):
            t, kind, _res, ln = struct.unpack_from("<qHHI", data, i)
            i += 16
            pl = data[i:i + ln]
            i += ln
            if kind == KIND_STATE:
                try:
                    s = decode_state(pl)
                except (ValueError, IndexError, struct.error):
                    continue
                cur = [s.get("pan", last[0]), s.get("pan_cmd", last[1]), s.get("left", last[2]),
                       s.get("right", last[3]), s.get("range_cm", math.nan)]
                last[:4] = cur[:4]
                st_t.append(t / 1e9)
                st_v.append(cur)
            elif kind == KIND_IMU and ln == 20:
                rid, _acc, _seq, _cnt = struct.unpack_from("<BBBB", pl, 0)
                raw = struct.unpack_from("<4h", pl, 4)
                if rid not in imu:
                    continue
                q = {1: 256.0, 2: 512.0, 8: 16384.0}[rid]
                v = [x / q for x in raw[: (4 if rid == 8 else 3)]]
                if rid == 1 and max(abs(x) for x in v) > 20.0:
                    continue
                if rid == 8 and abs(math.sqrt(sum(x * x for x in v)) - 1.0) > 0.01:
                    continue
                imu[rid][0].append(t / 1e9)
                imu[rid][1].append(v)
        self._events = (np.array(st_t), np.array(st_v).reshape(-1, 5), {k: (np.array(a), np.array(b)) for k, (a, b) in imu.items()})
        return self._events

    def pan_at(self, t: float) -> float:
        """The head's pan (degrees) that the image taken at t shows: State's applied pan, PAN_LAG_S before."""
        st_t, st_v, _ = self.events()
        ok = ~np.isnan(st_v[:, 0])
        if not ok.any():
            return 0.0
        return float(np.interp(t - PAN_LAG_S, st_t[ok], st_v[ok, 0]))


# ---------------------------------------------------------------- detection

class Detector:
    def __init__(self) -> None:
        self.board = make_board()
        self.charuco = cv2.aruco.CharucoDetector(self.board)
        p = cv2.aruco.DetectorParameters()
        p.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_APRILTAG
        self.tags = cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11), p)
        self.obj = self.board.getChessboardCorners()

    def board_corners(self, gray: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        """-> (ids (n,), corners (n, 2) px) of the board's interior chessboard corners found."""
        cc, ci, _mc, _mi = self.charuco.detectBoard(gray)
        if ci is None or len(ci) == 0:
            return np.zeros(0, int), np.zeros((0, 2))
        return ci.ravel().astype(int), cc.reshape(-1, 2).astype(float)

    def find_tags(self, gray: np.ndarray) -> list[tuple[int, np.ndarray]]:
        corners, ids, _rej = self.tags.detectMarkers(gray)
        if ids is None:
            return []
        return [(int(i), c.reshape(4, 2).astype(float)) for i, c in zip(ids.ravel(), corners)]


def board_pose(ids: np.ndarray, px: np.ndarray, obj: np.ndarray, min_corners: int = 6
               ) -> tuple[np.ndarray, np.ndarray, float] | None:
    """The board's pose in the camera: (rvec, tvec (3,), rms reprojection px) or None. IPPE for the planar
    start, then Levenberg-Marquardt over all the corners."""
    if len(ids) < min_corners:
        return None
    o = obj[ids].astype(np.float64).reshape(-1, 1, 3)
    p = px.astype(np.float64).reshape(-1, 1, 2)
    try:
        n, rv, tv, _ = cv2.solvePnPGeneric(o, p, K, DIST, flags=cv2.SOLVEPNP_IPPE)
    except cv2.error:
        return None
    if n == 0:
        return None
    rvec, tvec = cv2.solvePnPRefineLM(o, p, K, DIST, rv[0], tv[0])
    proj, _ = cv2.projectPoints(o, rvec, tvec, K, DIST)
    err = float(np.sqrt(np.mean(np.sum((proj.reshape(-1, 2) - p.reshape(-1, 2)) ** 2, axis=1))))
    return rvec.ravel(), tvec.ravel(), err


def tag_object_points(size_m: float) -> np.ndarray:
    """A tag's corners in its own frame, in the order OpenCV returns them (top-left, top-right, bottom-right,
    bottom-left as seen): z = 0, x right, y down, so z points into the tag; `size_m` the black square's edge."""
    h = size_m / 2
    return np.array([[-h, -h, 0], [h, -h, 0], [h, h, 0], [-h, h, 0]], float)


def tag_pose(corners: np.ndarray, size_m: float) -> tuple[np.ndarray, np.ndarray, float, list[tuple[np.ndarray, np.ndarray, float]]]:
    """A tag's pose in the camera from its four corners: (rvec, tvec, reprojection rms of the best, both IPPE
    solutions as (rvec, tvec, rms) best first). A single small tag has a two-fold ambiguity: use the first only when
    the second's error is much larger."""
    o = tag_object_points(size_m).reshape(-1, 1, 3)
    p = corners.astype(np.float64).reshape(-1, 1, 2)
    n, rvs, tvs, errs = cv2.solvePnPGeneric(o, p, K, DIST, flags=cv2.SOLVEPNP_IPPE)
    sols = [(rvs[k].ravel(), tvs[k].ravel(), float(np.ravel(errs[k])[0])) for k in range(n)]
    return sols[0][0], sols[0][1], sols[0][2], sols


def sharpness(gray: np.ndarray, px: np.ndarray) -> float:
    """Mean gradient magnitude (Sobel) inside the corners' bounding box: low when the frame is motion-blurred.
    Compared across frames of one recording, not an absolute number."""
    if len(px) == 0:
        return 0.0
    x0, y0 = np.maximum(px.min(axis=0).astype(int) - 2, 0)
    x1, y1 = np.minimum(px.max(axis=0).astype(int) + 3, [gray.shape[1], gray.shape[0]])
    roi = gray[y0:y1, x0:x1].astype(np.float32)
    if roi.size < 16:
        return 0.0
    gx = cv2.Sobel(roi, cv2.CV_32F, 1, 0)
    gy = cv2.Sobel(roi, cv2.CV_32F, 0, 1)
    return float(np.mean(np.hypot(gx, gy)))


def camera_in_board(rvec: np.ndarray, tvec: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """The camera's position (3,) and its rotation matrix (camera axes as columns) in board coordinates."""
    R, _ = cv2.Rodrigues(np.asarray(rvec, float))
    return -R.T @ np.asarray(tvec, float), R.T


def detect_recording(rec: Recording, annotate: str | None = None, every: int = 50, limit: int | None = None) -> dict[str, Any]:
    det = Detector()
    frames: list[dict[str, Any]] = []
    n = len(rec) if limit is None else min(limit, len(rec))
    st_t, st_v, _ = rec.events()
    for i in range(n):
        g = rec.gray(i)
        t = rec.t(i)
        ids, px = det.board_corners(g)
        row: dict[str, Any] = {"i": i, "t": t, "ts": round(t - rec.t0, 4), "n": int(len(ids))}
        row["pan"] = rec.pan_at(t)
        j = int(np.searchsorted(st_t, t)) - 1
        if j >= 0:
            row["range_cm"] = None if math.isnan(st_v[j, 4]) else float(st_v[j, 4])
            row["left"], row["right"] = float(st_v[j, 2]), float(st_v[j, 3])
        if len(ids):
            row["ids"] = ids.tolist()
            row["px"] = np.round(px, 2).tolist()
            row["sharp"] = round(sharpness(g, px), 2)
            pose = board_pose(ids, px, det.obj)
            if pose is not None:
                row["rvec"], row["tvec"], row["rms"] = np.round(pose[0], 6).tolist(), np.round(pose[1], 6).tolist(), round(pose[2], 4)
        tags = det.find_tags(g)
        if tags:
            row["tags"] = [{"id": k, "corners": np.round(c, 2).tolist()} for k, c in tags]
        frames.append(row)
        if annotate and (i % every == 0 or (tags and i % max(every // 5, 1) == 0)):
            os.makedirs(annotate, exist_ok=True)
            cv2.imwrite("%s/%s-%04d.jpg" % (annotate, rec.name, i), draw(g, row))
    return {"recording": rec.name, "path": rec.path, "frames": frames, "t0": rec.t0, "n_frames": len(rec)}


def draw(gray: np.ndarray, row: dict[str, Any]) -> np.ndarray:
    img = cv2.cvtColor(gray, cv2.COLOR_GRAY2BGR)
    if row.get("ids"):
        for (x, y) in row["px"]:
            cv2.circle(img, (int(round(x)), int(round(y))), 3, (0, 255, 0), 1)
        if "rvec" in row:
            cv2.drawFrameAxes(img, K, DIST, np.array(row["rvec"]), np.array(row["tvec"]), 0.05, 2)
    for tg in row.get("tags", []):
        c = np.array(tg["corners"], np.float32)
        cv2.polylines(img, [c.astype(np.int32)], True, (0, 0, 255), 1)
        cv2.putText(img, "tag %d" % tg["id"], (int(c[0, 0]), int(c[0, 1]) - 4), cv2.FONT_HERSHEY_SIMPLEX, 0.4, (0, 0, 255), 1)
    txt = "i %d t %.2f pan %+.1f n %d" % (row["i"], row["ts"], row["pan"], row["n"])
    if "rms" in row:
        txt += " rms %.2f z %.2f m" % (row["rms"], row["tvec"][2])
    cv2.putText(img, txt, (4, 14), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 255, 255), 1)
    return img


# ---------------------------------------------------------------- the sanity filter and the reports

def good_pose(row: dict[str, Any], min_corners: int = 8, max_rms: float = 1.0, min_sharp: float = 0.0) -> bool:
    """The sanity filter: enough corners, a low reprojection error, not motion-blurred."""
    return "rvec" in row and row["n"] >= min_corners and row["rms"] <= max_rms and row.get("sharp", 0.0) >= min_sharp


def spans(ts: list[float], gap: float = 0.5) -> list[tuple[float, float, int]]:
    out: list[list[float]] = []
    for t in ts:
        if out and t - out[-1][1] <= gap:
            out[-1][1] = t
            out[-1][2] += 1
        else:
            out.append([t, t, 1])
    return [(a, b, int(c)) for a, b, c in out]


def load(path: str) -> dict[str, Any]:
    return json.load(open(path))


def cmd_coverage(paths: list[str]) -> None:
    for p in paths:
        d = load(p)
        fr = d["frames"]
        t0 = fr[0]["t"]
        seen = [r for r in fr if r["n"] > 0]
        use = [r for r in fr if good_pose(r)]
        print("%s: %d frames; board seen (>=1 corner) in %d, with a pose (>=6 corners) %d, passing the filter (>=8 corners, rms<=1 px) %d"
              % (d["recording"], len(fr), len(seen), sum("rvec" in r for r in fr), len(use)))
        for a, b, c in spans([r["t"] for r in use]):
            sub = [r for r in use if a <= r["t"] <= b]
            print("   %6.1f..%6.1f s  %3d frames  corners %2d..%2d  distance %.2f..%.2f m  pan %+.0f..%+.0f"
                  % (a - t0, b - t0, c, min(r["n"] for r in sub), max(r["n"] for r in sub),
                     min(r["tvec"][2] for r in sub), max(r["tvec"][2] for r in sub),
                     min(r["pan"] for r in sub), max(r["pan"] for r in sub)))
        ids: dict[int, list[dict[str, Any]]] = {}
        for r in fr:
            for tg in r.get("tags", []):
                ids.setdefault(tg["id"], []).append(r)
        for k, rs in sorted(ids.items()):
            cs = np.array([np.mean(tg["corners"], axis=0) for r in rs for tg in r["tags"] if tg["id"] == k])
            sp = ", ".join("%.1f..%.1f s" % (a - t0, b - t0) for a, b, _ in spans([r["t"] for r in rs])[:8])
            print("   tag %d: %d frames, centre px x %.0f..%.0f y %.0f..%.0f; %s" % (k, len(rs), cs[:, 0].min(), cs[:, 0].max(), cs[:, 1].min(), cs[:, 1].max(), sp))


def board_yaw_deg(rvec: np.ndarray) -> float:
    """The optical axis's bearing in the board's x-z plane: 0 looking along the board's normal, positive toward +x."""
    _, Rc = camera_in_board(rvec, np.zeros(3))
    f = Rc[:, 2]
    return math.degrees(math.atan2(f[0], f[2]))


def cmd_pose(path: str, t0: float | None, t1: float | None) -> None:
    d = load(path)
    base = d["frames"][0]["t"]
    print("   t_s   pan  n  rms  sharp   cam x   y   z in board (m)   yaw_deg  dist_m")
    for r in d["frames"]:
        if not good_pose(r):
            continue
        t = r["t"] - base
        if (t0 is not None and t < t0) or (t1 is not None and t > t1):
            continue
        c, _ = camera_in_board(np.array(r["rvec"]), np.array(r["tvec"]))
        print("%7.2f %+5.1f %2d %5.2f %5.1f  %+.3f %+.3f %+.3f  %+7.2f  %.3f" % (t, r["pan"], r["n"], r["rms"], r.get("sharp", 0), c[0], c[1], c[2], board_yaw_deg(np.array(r["rvec"])), float(np.linalg.norm(c))))


# ---------------------------------------------------------------- tag 3 and the board: size, floor normal, height

def tag_rays(frames: list[dict[str, Any]], tag_id: int = TAG_ID) -> tuple[list[tuple[np.ndarray, np.ndarray]], list[float]]:
    """Rays (camera centre, direction) in board coordinates through the tag's centre, from frames with a board pose;
    and the tag's distance from the camera when the tag is taken as 1 m (its pose's scale)."""
    rays, unit = [], []
    for r in frames:
        if not good_pose(r):
            continue
        for tg in r.get("tags", []):
            if tg["id"] != tag_id:
                continue
            c = np.array(tg["corners"])
            p = cv2.undistortPoints(c.mean(axis=0).reshape(1, 1, 2), K, DIST).reshape(2)
            d = np.array([p[0], p[1], 1.0])
            d /= np.linalg.norm(d)
            C, Rc = camera_in_board(np.array(r["rvec"]), np.array(r["tvec"]))
            rays.append((C, Rc @ d))
            unit.append(float(np.linalg.norm(tag_pose(c, 1.0)[1])))
    return rays, unit


def triangulate(rays: list[tuple[np.ndarray, np.ndarray]]) -> np.ndarray:
    A = np.zeros((3, 3))
    b = np.zeros(3)
    for C, d in rays:
        M = np.eye(3) - np.outer(d, d)
        A += M
        b += M @ C
    return np.linalg.solve(A, b)


def tag_frame(dets: list[dict[str, Any]], tag_id: int = TAG_ID, size_m: float = TAG_SIZE_M) -> dict[str, Any]:
    """Tag `tag_id`'s size (from the triangulated centre), its centre, its normal and its rotation in the board's frame."""
    rays, unit = [], []
    for d in dets:
        r_, u_ = tag_rays(d["frames"], tag_id)
        rays += r_
        unit += u_
    X = triangulate(rays)
    miss = [float(np.linalg.norm((np.eye(3) - np.outer(d, d)) @ (X - C))) for C, d in rays]
    size = np.array([np.linalg.norm(X - C) / u for (C, _), u in zip(rays, unit)])
    Rs = []
    for d in dets:
        for r in d["frames"][::3]:
            if not good_pose(r, 10, 0.6):
                continue
            for tg in r.get("tags", []):
                if tg["id"] != tag_id:
                    continue
                rv, tv, err, sols = tag_pose(np.array(tg["corners"]), size_m)
                if len(sols) > 1 and sols[1][2] < 2.0 * max(err, 0.05):
                    continue  # the two IPPE solutions are not distinct enough: the normal is not trusted
                C, Rbc = camera_in_board(np.array(r["rvec"]), np.array(r["tvec"]))
                Rs.append(Rbc @ cv2.Rodrigues(rv)[0])
    U, _, Vt = np.linalg.svd(np.mean(Rs, axis=0))
    R = U @ Vt
    scatter = [math.degrees(np.linalg.norm(cv2.Rodrigues(R.T @ x)[0])) for x in Rs]
    up = -R[:, 2]  # the tag's z points into the plane; the normal toward the camera is up when the tag lies on the floor
    if up[1] > 0:
        up = -up
    return {"tag": tag_id, "rays": len(rays), "centre_board_m": X.tolist(), "ray_miss_rms_m": float(np.sqrt(np.mean(np.square(miss)))),
            "size_m_median": float(np.median(size)), "size_m_sd": float(size.std()), "size_m_p10_p90": [float(np.percentile(size, 10)), float(np.percentile(size, 90))],
            "up_board": up.tolist(), "rotation_board": R.tolist(), "normal_scatter_deg_median": float(np.median(scatter)),
            "normal_views": len(Rs), "camera_spread_m": np.ptp(np.array([c for c, _ in rays]), axis=0).tolist()}


def cmd_frame(paths: list[str], out: str | None) -> None:
    dets = [load(p) for p in paths]
    tf = tag_frame(dets)
    print("tag %d: %d rays, centre in the board's frame %s m (ray miss rms %.1f mm; camera positions spread %s m)"
          % (tf["tag"], tf["rays"], np.round(tf["centre_board_m"], 4), 1000 * tf["ray_miss_rms_m"], np.round(tf["camera_spread_m"], 3)))
    print("  size from the triangulated distance: median %.2f mm (sd %.2f, p10..p90 %.2f..%.2f mm)"
          % (1000 * tf["size_m_median"], 1000 * tf["size_m_sd"], 1000 * tf["size_m_p10_p90"][0], 1000 * tf["size_m_p10_p90"][1]))
    print("  floor normal (the tag's) in the board's frame %s from %d views, scatter %.2f deg; the board's own leaning: %.1f deg off vertical"
          % (np.round(tf["up_board"], 4), tf["normal_views"], tf["normal_scatter_deg_median"], math.degrees(math.acos(min(1.0, abs(tf["up_board"][1]))))))
    up = np.array(tf["up_board"])
    X = np.array(tf["centre_board_m"])
    for d in dets:
        rows = [r for r in d["frames"] if good_pose(r, 12, 0.6) and abs(r["pan"]) < 1.0]
        if len(rows) < 10:
            continue
        h = [up @ (camera_in_board(np.array(r["rvec"]), np.array(r["tvec"]))[0] - X) for r in rows[::4]]
        print("  %s: lens height over the tag's plane (pan 0, %d frames): %.1f mm (sd %.1f)" % (d["recording"], len(h), 1000 * np.mean(h), 1000 * np.std(h)))
    if out:
        json.dump(tf, open(out, "w"), indent=1)


# ---------------------------------------------------------------- the floor plane's frame, body pose, the pan axis

class Floor:
    """The floor plane's frame in board coordinates from the up vector: `ez` the board's normal projected on the floor
    (forward when facing the board), `eL` to its left, headings positive to the left from `ez`."""

    def __init__(self, up_board: Any) -> None:
        self.up = np.asarray(up_board, float) / np.linalg.norm(up_board)
        ez = np.array([0, 0, 1.0]) - self.up * self.up[2]
        self.ez = ez / np.linalg.norm(ez)
        self.eL = np.cross(self.up, self.ez)

    def heading_deg(self, direction_board: np.ndarray) -> float:
        h = direction_board - self.up * (direction_board @ self.up)
        return math.degrees(math.atan2(h @ self.eL, h @ self.ez))

    def xy(self, p: np.ndarray) -> np.ndarray:
        return np.array([p @ self.ez, p @ self.eL])


def tag_camera_pose(row: dict[str, Any], tf: dict[str, Any], tag_id: int = TAG_ID) -> tuple[np.ndarray, np.ndarray] | None:
    """The camera's pose in the board's frame from a tag seen in the frame (the tag's pose in the board's frame from
    `frame`): (position, camera-to-board rotation), or None. A small tag: about 1 cm and 1 to 2 degrees."""
    for tg in row.get("tags", []):
        if tg["id"] != tag_id:
            continue
        rv, tv, err, sols = tag_pose(np.array(tg["corners"]), TAG_SIZE_M)
        if len(sols) > 1 and sols[1][2] < 2.0 * max(err, 0.05):
            return None
        Rbc = np.array(tf["rotation_board"]) @ cv2.Rodrigues(rv)[0].T
        return np.array(tf["centre_board_m"]) - Rbc @ tv, Rbc
    return None


def body_pose(row: dict[str, Any], fl: Floor, pivot: np.ndarray = PIVOT_IN_CAMERA, tf: dict[str, Any] | None = None) -> dict[str, Any]:
    """From a frame with a board pose (or, with the tag's frame `tf`, a tag pose): the camera's position and heading, the pan
    axis's position and the body's heading (the camera's less the pan), the body origin's position (AXLE_TO_PIVOT_M behind
    the axis), all in the floor frame."""
    if tf is None:
        C, Rbc = camera_in_board(np.array(row["rvec"]), np.array(row["tvec"]))
    else:
        cp = tag_camera_pose(row, tf)
        assert cp is not None
        C, Rbc = cp
    P = C + Rbc @ pivot
    psi_cam = fl.heading_deg(Rbc[:, 2])
    psi_body = psi_cam - row["pan"]
    f = np.array([math.cos(math.radians(psi_body)), math.sin(math.radians(psi_body))])
    body_xy = fl.xy(P) - AXLE_TO_PIVOT_M * f
    return {"cam": fl.xy(C), "pivot": fl.xy(P), "body": body_xy, "psi_cam": psi_cam, "psi_body": psi_body}


def pan_axis(dets: list[dict[str, Any]], recs: list[Recording], min_dpan: float = 8.0, max_dt: float = 6.0) -> dict[str, Any]:
    """The pan axis in the camera's frame: for pairs of frames at a standstill (no wheel PWM between) with pans at least
    `min_dpan` apart, the axis of the rotation between the two board poses, weighted by the angle squared."""
    axes, weights, scales, who = [], [], [], []
    for d, rec in zip(dets, recs):
        st_t, st_v, _ = rec.events()
        wheels = np.abs(np.nan_to_num(st_v[:, 2])) + np.abs(np.nan_to_num(st_v[:, 3]))
        good = [r for r in d["frames"] if good_pose(r, 10, 0.6)][::2]
        for a in range(len(good)):
            ra = good[a]
            for b in range(a + 1, len(good)):
                rb = good[b]
                if rb["t"] - ra["t"] > max_dt:
                    break
                dp = rb["pan"] - ra["pan"]
                if abs(dp) < min_dpan:
                    continue
                m = (st_t >= ra["t"] - 0.3) & (st_t <= rb["t"] + 0.3)
                if m.sum() == 0 or wheels[m].max() > 1e-6:
                    continue
                Ra = cv2.Rodrigues(np.array(ra["rvec"]))[0]
                Rb = cv2.Rodrigues(np.array(rb["rvec"]))[0]
                rv = cv2.Rodrigues(Rb @ Ra.T)[0].ravel()
                ang = float(np.linalg.norm(rv))
                ax = rv / ang
                axes.append(ax if ax[1] < 0 else -ax)
                weights.append(ang ** 2)
                scales.append(math.degrees(ang) / abs(dp))
                who.append(d["recording"])
    A = np.array(axes)
    w = np.array(weights)
    m_ = (A * w[:, None]).sum(axis=0)
    m_ /= np.linalg.norm(m_)
    dev = np.degrees(np.arccos(np.clip(A @ m_, -1, 1)))
    per = {}
    for n in sorted(set(who)):
        sel = [k for k, x in enumerate(who) if x == n]
        mm = (A[sel] * w[sel, None]).sum(axis=0)
        mm /= np.linalg.norm(mm)
        per[n] = {"pairs": len(sel), "pitch_down_deg": -math.degrees(math.asin(mm[2])), "roll_cw_deg": -math.degrees(math.asin(mm[0]))}
    return {"pairs": len(A), "axis_camera": m_.tolist(), "pitch_down_deg": -math.degrees(math.asin(m_[2])), "roll_cw_deg": -math.degrees(math.asin(m_[0])),
            "pair_deviation_deg_median_p90": [float(np.median(dev)), float(np.percentile(dev, 90))],
            "rotation_per_pan_degree_median_p10_p90": [float(np.median(scales)), float(np.percentile(scales, 10)), float(np.percentile(scales, 90))],
            "per_recording": per}


def cmd_panaxis(paths: list[str]) -> None:
    dets = [load(p) for p in paths]
    recs = [Recording(d["path"]) for d in dets]
    r = pan_axis(dets, recs)
    print("%d pairs; the pan axis (pointing up) in the camera's frame (x right, y down, z forward): %s" % (r["pairs"], np.round(r["axis_camera"], 4)))
    print("  camera pitch against the pan axis: %+.2f deg (down +), roll %+.2f deg (right side down +)" % (r["pitch_down_deg"], r["roll_cw_deg"]))
    print("  each pair's axis is %.2f deg (median), %.2f (p90) from the mean; the camera turns %.3f (p10 %.3f, p90 %.3f) degrees per degree of State's pan"
          % (r["pair_deviation_deg_median_p90"][0], r["pair_deviation_deg_median_p90"][1], *r["rotation_per_pan_degree_median_p10_p90"]))
    for n, v in r["per_recording"].items():
        print("  %s: %d pairs, pitch %+.2f roll %+.2f" % (n, v["pairs"], v["pitch_down_deg"], v["roll_cw_deg"]))


# ---------------------------------------------------------------- the vertical, from the scene's vertical lines

PAN_BINS = [(-90, -45), (-45, -30), (-30, -15), (-15, -5), (-5, 5), (5, 15), (15, 30), (30, 45), (45, 90)]


def line_segments(gray: np.ndarray, boxes: list[tuple[float, float, float, float]], min_len: float = 35.0, max_tilt_deg: float = 12.0) -> np.ndarray:
    """LSD segments at least `min_len` px long within `max_tilt_deg` of the image's vertical, outside the `boxes`
    (the board and the bin it leans on, the tag: the board leans, so its edges are not vertical)."""
    res = cv2.createLineSegmentDetector(cv2.LSD_REFINE_STD).detect(gray)[0]
    if res is None:
        return np.zeros((0, 4))
    s = res.reshape(-1, 4)
    s = s[np.hypot(s[:, 2] - s[:, 0], s[:, 3] - s[:, 1]) >= min_len]
    s = s[np.degrees(np.arctan2(np.abs(s[:, 2] - s[:, 0]), np.abs(s[:, 3] - s[:, 1]))) <= max_tilt_deg]
    mx = 0.5 * (s[:, 0] + s[:, 2])
    my = 0.5 * (s[:, 1] + s[:, 3])
    keep = np.ones(len(s), bool)
    for (x0, y0, x1, y1) in boxes:
        keep &= ~((mx > x0) & (mx < x1) & (my > y0) & (my < y1))
    return s[keep]


def dedupe_segments(s: np.ndarray) -> np.ndarray:
    """One segment per place and direction: a still scene seen for a minute is one set of lines, not a thousand."""
    seen: dict[tuple[int, int, int], np.ndarray] = {}
    for a in s:
        k = (int((a[0] + a[2]) / 24), int((a[1] + a[3]) / 24), int(math.degrees(math.atan2(a[2] - a[0], a[3] - a[1])) / 1.5))
        if k not in seen or np.hypot(a[2] - a[0], a[3] - a[1]) > np.hypot(seen[k][2] - seen[k][0], seen[k][3] - seen[k][1]):
            seen[k] = a
    return np.array(list(seen.values())).reshape(-1, 4)


def vertical_vp(s: np.ndarray, tol_deg: float = 0.3, seed: int = 1) -> tuple[np.ndarray, int, float] | None:
    """The common direction of the segments (as 3D lines through the camera centre): (up unit vector in the camera's
    frame, inliers, rms residual deg) by RANSAC over pairs, then a length-weighted SVD. Hypotheses more than 9 degrees
    from the camera's vertical are not tried."""
    if len(s) < 8:
        return None
    p0 = cv2.undistortPoints(s[:, :2].reshape(-1, 1, 2).astype(np.float64), K, DIST).reshape(-1, 2)
    p1 = cv2.undistortPoints(s[:, 2:].reshape(-1, 1, 2).astype(np.float64), K, DIST).reshape(-1, 2)
    N = np.cross(np.c_[p0, np.ones(len(p0))], np.c_[p1, np.ones(len(p1))])
    N /= np.linalg.norm(N, axis=1, keepdims=True)
    L = np.hypot(s[:, 2] - s[:, 0], s[:, 3] - s[:, 1])
    rng = np.random.default_rng(seed)
    tol = math.sin(math.radians(tol_deg))
    best, bs = None, 0.0
    for _ in range(2000):
        a, b = rng.choice(len(N), 2, replace=False)
        v = np.cross(N[a], N[b])
        if np.linalg.norm(v) < 1e-3:
            continue
        v /= np.linalg.norm(v)
        if abs(v[1]) < math.cos(math.radians(9.0)):
            continue
        inl = np.abs(N @ v) < tol
        sc = L[inl].sum()
        if sc > bs:
            bs, best = sc, inl
    if best is None:
        return None
    v = np.zeros(3)
    for _ in range(4):
        v = np.linalg.svd(N[best] * L[best, None], full_matrices=False)[2][-1]
        inl = np.abs(N @ v) < tol
        if inl.sum() < 3:
            break
        best = inl
    if v[1] > 0:
        v = -v
    resid = np.degrees(np.arcsin(np.abs(N[best] @ v)))
    return v, int(best.sum()), float(np.sqrt(np.mean(resid ** 2)))


def pitch_roll_from_up(u: np.ndarray) -> tuple[float, float]:
    """(pitch down deg, roll deg right side down) of a camera whose up vector (in its own frame) is `u`."""
    return -math.degrees(math.asin(u[2])), -math.degrees(math.asin(u[0]))


def vertical_by_pan(rec: Recording, det: dict[str, Any], step: int = 6) -> list[dict[str, Any]]:
    idx = list(range(0, len(rec), step))
    gray = {i: rec.gray(i) for i in idx}
    lap = {i: float(cv2.Laplacian(gray[i], cv2.CV_32F).var()) for i in idx}
    thr = float(np.percentile(list(lap.values()), 35))
    pools: dict[tuple[int, int], list[np.ndarray]] = {b: [] for b in PAN_BINS}
    for i in idx:
        if lap[i] < thr:
            continue
        r = det["frames"][i]
        b = next((b for b in PAN_BINS if b[0] <= r["pan"] < b[1]), None)
        if b is None:
            continue
        boxes = []
        if r["n"] > 0:
            px = np.array(r["px"])
            boxes.append((px[:, 0].min() - 120, px[:, 1].min() - 60, px[:, 0].max() + 120, px[:, 1].max() + 120))
        for tg in r.get("tags", []):
            c = np.array(tg["corners"])
            boxes.append((c[:, 0].min() - 25, c[:, 1].min() - 25, c[:, 0].max() + 25, c[:, 1].max() + 25))
        pools[b].append(line_segments(gray[i], boxes))
    out = []
    for b, lst in pools.items():
        if not lst:
            continue
        s = dedupe_segments(np.vstack(lst))
        res = vertical_vp(s)
        if res is None:
            continue
        u, n, rms = res
        pitch, roll = pitch_roll_from_up(u)
        out.append({"bin": list(b), "frames": len(lst), "segments": len(s), "inliers": n, "rms_deg": rms, "up_camera": u.tolist(), "pitch_down_deg": pitch, "roll_cw_deg": roll})
    return out


def cmd_vertical(rec_dir: str, det_path: str) -> None:
    rec = Recording(rec_dir)
    for v in vertical_by_pan(rec, load(det_path)):
        print("%-18s pan %+3d..%+3d frames %3d segments %4d inliers %3d rms %.2f deg  pitch_down %+5.2f roll_cw %+5.2f"
              % (rec.name, v["bin"][0], v["bin"][1], v["frames"], v["segments"], v["inliers"], v["rms_deg"], v["pitch_down_deg"], v["roll_cw_deg"]))


# ---------------------------------------------------------------- stations and the filter

def window(det: dict[str, Any], t0: float, t1: float, min_corners: int = 8, max_rms: float = 1.0) -> list[dict[str, Any]]:
    return [r for r in det["frames"] if t0 <= r["ts"] <= t1 and good_pose(r, min_corners, max_rms)]


def station_pose(rows: list[dict[str, Any]], fl: Floor, pan_tol: float = 1.0) -> dict[str, Any] | None:
    s = [body_pose(r, fl) for r in rows if abs(r["pan"]) < pan_tol]
    if len(s) < 3:
        return None
    return {"n": len(s), "pivot": np.mean([x["pivot"] for x in s], axis=0), "cam": np.mean([x["cam"] for x in s], axis=0), "body": np.mean([x["body"] for x in s], axis=0),
            "psi_body": float(np.mean([x["psi_body"] for x in s])), "psi_cam": float(np.mean([x["psi_cam"] for x in s])),
            "psi_sd": float(np.std([x["psi_body"] for x in s])), "pivot_sd_mm": (1000 * np.std([x["pivot"] for x in s], axis=0)).tolist()}


def relative(a: dict[str, Any], b: dict[str, Any], key: str, psi: str) -> dict[str, float]:
    """b's `key` point in a's frame (a's heading `psi`): along (forward), side (left), length, direction (left +), heading change."""
    d = b[key] - a[key]
    th = math.radians(a[psi])
    along = float(d @ np.array([math.cos(th), math.sin(th)]))
    side = float(d @ np.array([-math.sin(th), math.cos(th)]))
    return {"along_m": along, "side_m": side, "length_m": float(np.hypot(*d)), "direction_deg": math.degrees(math.atan2(side, along)), "dpsi_deg": b[psi] - a[psi]}


def cmd_station(frame_path: str, wa: str, wb: str) -> None:
    fl = Floor(load(frame_path)["up_board"])
    poses = []
    for w in (wa, wb):
        path, t0, t1 = w.rsplit(":", 2)
        d = load(path)
        p = station_pose(window(d, float(t0), float(t1)), fl)
        if p is None:
            print("%s: too few frames at pan 0" % w)
            return
        poses.append(p)
        print("%s: %d frames at pan 0; camera (forward, left) %s m, pan axis %s m (sd %s mm), body heading %+.2f deg (sd %.2f), camera heading %+.2f"
              % (w, p["n"], np.round(p["cam"], 4), np.round(p["pivot"], 4), np.round(p["pivot_sd_mm"], 1), p["psi_body"], p["psi_sd"], p["psi_cam"]))
    for key, psi, label in (("cam", "psi_cam", "camera"), ("pivot", "psi_body", "pan axis (body)"), ("body", "psi_body", "body origin")):
        r = relative(poses[0], poses[1], key, psi)
        print("move A -> B, %-16s length %.3f m, direction %+.1f deg in A's frame (along %+.3f m, side %+.3f m), heading change %+.2f deg"
              % (label, r["length_m"], r["direction_deg"], r["along_m"], r["side_m"], r["dpsi_deg"]))


def views(det: dict[str, Any], rec: Recording, fl: Floor, pan_tol: float = 1.5, gap: float = 1.0, min_frames: int = 4, strict: bool = True) -> list[dict[str, Any]]:
    """Standstill-or-not views at pan ~0 (the head still): runs of frames with a board pose, one body pose each."""
    st_t, st_v, _ = rec.events()

    def still_pan(r: dict[str, Any]) -> bool:
        m = (st_t >= r["t"] - 0.25) & (st_t <= r["t"] + 0.1)
        p = st_v[m, 0]
        return len(p) > 0 and float(np.nanmax(p) - np.nanmin(p)) < 0.8

    wheels = np.abs(np.nan_to_num(st_v[:, 2])) + np.abs(np.nan_to_num(st_v[:, 3]))

    def still_wheels(r: dict[str, Any]) -> bool:
        m = (st_t >= r["t"] - 0.3) & (st_t <= r["t"])
        return bool(m.sum() > 0 and wheels[m].max() < 1e-6)

    rows = [r for r in det["frames"] if good_pose(r, 8, 1.0) and abs(r["pan"]) < pan_tol and still_pan(r) and (still_wheels(r) or not strict)]
    runs: list[list[dict[str, Any]]] = []
    for r in rows:
        if runs and r["ts"] - runs[-1][-1]["ts"] <= gap:
            runs[-1].append(r)
        else:
            runs.append([r])
    out = []
    for v in runs:
        if len(v) < min_frames:
            continue
        s = [body_pose(r, fl) for r in v]
        if strict and float(np.std([p["psi_body"] for p in s])) > 1.0:
            continue  # the body or the head was still moving: not a standstill view
        out.append({"t0": v[0]["ts"], "t1": v[-1]["ts"], "tm": float(np.mean([r["ts"] for r in v])), "n": len(v), "x": float(np.mean([p["body"][0] for p in s])),
                    "y": float(np.mean([p["body"][1] for p in s])), "h": float(np.mean([p["psi_body"] for p in s])), "sd_mm_deg": [1000 * float(np.std([p["body"][0] for p in s])),
                    1000 * float(np.std([p["body"][1] for p in s])), float(np.std([p["psi_body"] for p in s]))]})
    return out


def odom_delta(od: np.ndarray, t: np.ndarray, ta: float, tb: float) -> tuple[float, float, float, float, float, float]:
    """The filter's move between two times in its own frame at the first: along, side (mm), heading change (deg), path, turned, driven seconds."""
    ia, ib = int(np.searchsorted(t, ta)), int(np.searchsorted(t, tb))
    th = math.radians(od["heading_deg"][ia])
    d = np.array([od["x_mm"][ib] - od["x_mm"][ia], od["y_mm"][ib] - od["y_mm"][ia]])
    dt = np.diff(t[ia:ib + 1])
    path = float(np.sum(np.abs(od["v_mps"][ia + 1:ib + 1]) * dt) * 1000)
    turned = float(np.sum(np.abs(od["w_dps"][ia + 1:ib + 1]) * dt))
    driven = float(np.sum(od["driven"][ia + 1:ib + 1] * dt))
    return (float(d @ np.array([math.cos(th), math.sin(th)])), float(d @ np.array([-math.sin(th), math.cos(th)])),
            float(od["heading_deg"][ib] - od["heading_deg"][ia]), path, turned, driven)


def cmd_odom(frame_path: str, det_path: str, odom_path: str, strict: bool = True) -> None:
    fl = Floor(load(frame_path)["up_board"])
    det = load(det_path)
    rec = Recording(det["path"])
    od = np.genfromtxt(odom_path, delimiter=",", names=True)
    t = (od["t_ns"] - od["t_ns"][0]) / 1e9
    vs = views(det, rec, fl, strict=strict)
    print("%s: %d standstill views at pan 0 (the body origin is AXLE_TO_PIVOT_M behind the pan axis, an assumption)" % (det["recording"], len(vs)))
    for k, v in enumerate(vs):
        print("  view %d: %.1f..%.1f s, %d frames, body (fwd, left) (%+.4f, %+.4f) m, heading %+.2f deg, within-view sd %.1f mm %.1f mm %.2f deg"
              % (k, v["t0"], v["t1"], v["n"], v["x"], v["y"], v["h"], *v["sd_mm_deg"]))
    print("segment            | truth along side(mm) dpsi(deg) | filter along side(mm) dpsi(deg) | filter path(mm) turned(deg) driven(s) | error along side dpsi")
    for label, pairs in (("consecutive", list(zip(vs[:-1], vs[1:]))), ("from view 0", [(vs[0], b) for b in vs[2:]] if len(vs) > 2 else [])):
        for a, b in pairs:
            th = math.radians(a["h"])
            d = np.array([b["x"] - a["x"], b["y"] - a["y"]])
            tr = (1000 * float(d @ np.array([math.cos(th), math.sin(th)])), 1000 * float(d @ np.array([-math.sin(th), math.cos(th)])), b["h"] - a["h"])
            fl_ = odom_delta(od, t, a["tm"], b["tm"])
            print("%-11s %5.1f->%5.1f | %+7.1f %+7.1f %+7.2f | %+7.1f %+7.1f %+7.2f | %6.0f %6.1f %5.1f | %+7.1f %+7.1f %+6.2f"
                  % (label, a["tm"], b["tm"], *tr, *fl_, fl_[0] - tr[0], fl_[1] - tr[1], fl_[2] - tr[2]))


def cmd_fix(frame_path: str, det_path: str, odom_path: str, a0: float, a1: float, b0: float, b1: float) -> None:
    """Two fixes far apart in time: the board's at A, tag 3's at B (the head at the same pan at both, so the heading change does not
    depend on the pan's scale), against the filter's pose change between them. Body origin, in A's body frame."""
    tf = load(frame_path)
    fl = Floor(tf["up_board"])
    det = load(det_path)
    od = np.genfromtxt(odom_path, delimiter=",", names=True)
    t = (od["t_ns"] - od["t_ns"][0]) / 1e9
    ra = window(det, a0, a1, 8, 1.0)
    rb = [r for r in det["frames"] if b0 <= r["ts"] <= b1 and tag_camera_pose(r, tf) is not None]
    if not ra or not rb:
        print("no fix: board frames %d, tag frames %d" % (len(ra), len(rb)))
        return
    pa = [body_pose(r, fl) for r in ra]
    pb = [body_pose(r, fl, tf=tf) for r in rb]
    A: dict[str, Any] = {"body": np.mean([p["body"] for p in pa], axis=0), "psi": float(np.mean([p["psi_body"] for p in pa]))}
    B: dict[str, Any] = {"body": np.mean([p["body"] for p in pb], axis=0), "psi": float(np.mean([p["psi_body"] for p in pb]))}
    sdb = 1000 * np.std([p["body"] for p in pb], axis=0)
    th = math.radians(A["psi"])
    d = B["body"] - A["body"]
    tr = (float(d @ np.array([math.cos(th), math.sin(th)])), float(d @ np.array([-math.sin(th), math.cos(th)])), B["psi"] - A["psi"])
    fa = odom_delta(od, t, float(np.mean([r["ts"] for r in ra])), float(np.mean([r["ts"] for r in rb])))
    print("fix A (board, %d frames, pan %+.0f): body origin (forward, left) %s m, body heading %+.2f deg" % (len(ra), np.mean([r["pan"] for r in ra]), np.round(A["body"], 3), A["psi"]))
    print("fix B (tag %d, %d frames, pan %+.0f): body origin %s m (frame-to-frame sd %s mm), body heading %+.2f deg" % (TAG_ID, len(rb), np.mean([r["pan"] for r in rb]), np.round(B["body"], 3), np.round(sdb, 1), B["psi"]))
    print("truth A -> B in A's body frame: along %+.3f m, side %+.3f m (distance %.3f m), heading change %+.2f deg" % (tr[0], tr[1], math.hypot(tr[0], tr[1]), tr[2]))
    print("filter                        : along %+.3f m, side %+.3f m (distance %.3f m), heading change %+.2f deg; its path %.2f m, turned %.0f deg, driven %.0f s"
          % (fa[0] / 1000, fa[1] / 1000, math.hypot(fa[0], fa[1]) / 1000, fa[2], fa[3] / 1000, fa[4], fa[5]))
    print("error (filter - truth)        : along %+.3f m, side %+.3f m (%.3f m = %.0f %% of the path), heading %+.2f deg (%.1f %% of the %.0f deg turned)"
          % (fa[0] / 1000 - tr[0], fa[1] / 1000 - tr[1], math.hypot(fa[0] / 1000 - tr[0], fa[1] / 1000 - tr[1]), 100 * math.hypot(fa[0] / 1000 - tr[0], fa[1] / 1000 - tr[1]) / (fa[3] / 1000),
             fa[2] - tr[2], 100 * abs(fa[2] - tr[2]) / fa[4], fa[4]))


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)
    a = sub.add_parser("detect")
    a.add_argument("rec")
    a.add_argument("out")
    a.add_argument("--annotate")
    a.add_argument("--every", type=int, default=50)
    a.add_argument("--limit", type=int)
    c = sub.add_parser("coverage")
    c.add_argument("files", nargs="+")
    p = sub.add_parser("pose")
    p.add_argument("file")
    p.add_argument("--t0", type=float)
    p.add_argument("--t1", type=float)
    f = sub.add_parser("frame")
    f.add_argument("files", nargs="+")
    f.add_argument("--out")
    pa = sub.add_parser("panaxis")
    pa.add_argument("files", nargs="+")
    v = sub.add_parser("vertical")
    v.add_argument("rec")
    v.add_argument("det")
    s = sub.add_parser("station")
    s.add_argument("frame")
    s.add_argument("a")
    s.add_argument("b")
    o = sub.add_parser("odom")
    o.add_argument("frame")
    o.add_argument("det")
    o.add_argument("odom")
    o.add_argument("--loose", action="store_true", help="also views taken while the wheels were still driving or the heading moved more than 1 degree within the view (noisy)")
    x = sub.add_parser("fix")
    x.add_argument("frame")
    x.add_argument("det")
    x.add_argument("odom")
    x.add_argument("--a", nargs=2, type=float, required=True, metavar=("T0", "T1"))
    x.add_argument("--b", nargs=2, type=float, required=True, metavar=("T0", "T1"))
    args = ap.parse_args()
    if args.cmd == "fix":
        cmd_fix(args.frame, args.det, args.odom, *args.a, *args.b)
    elif args.cmd == "detect":
        res = detect_recording(Recording(args.rec), args.annotate, args.every, args.limit)
        json.dump(res, open(args.out, "w"))
        print("%s: %d frames written to %s" % (res["recording"], len(res["frames"]), args.out))
    elif args.cmd == "coverage":
        cmd_coverage(args.files)
    elif args.cmd == "pose":
        cmd_pose(args.file, args.t0, args.t1)
    elif args.cmd == "frame":
        cmd_frame(args.files, args.out)
    elif args.cmd == "panaxis":
        cmd_panaxis(args.files)
    elif args.cmd == "vertical":
        cmd_vertical(args.rec, args.det)
    elif args.cmd == "station":
        cmd_station(args.frame, args.a, args.b)
    elif args.cmd == "odom":
        cmd_odom(args.frame, args.det, args.odom, not args.loose)
    return 0


if __name__ == "__main__":
    sys.exit(main())
