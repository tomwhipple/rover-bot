"""tools/board_truth.py on synthetic renders of the board and the tag (no recordings are needed, none is small enough to commit).

The scene is the one the tool reads: the ChArUco board (5 x 7, 36 mm squares) and tag36h11 id 3 (80 mm) on the floor in front of
it, seen by the rover's 648 x 486 pinhole camera. The render has no lens distortion, so the tool's distortion term is zeroed.
"""
import json
import math
import pathlib
import struct
import sys
from typing import Any

import numpy as np
import pytest

cv2 = pytest.importorskip("cv2")
if not hasattr(cv2, "aruco"):
    pytest.skip("cv2 without aruco", allow_module_level=True)

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent.parent / "tools"))
import board_truth as bt  # noqa: E402

PX_PER_M = 10000.0  # the rendered board: 10 px per mm


@pytest.fixture(autouse=True)
def pinhole(monkeypatch):
    monkeypatch.setattr(bt, "DIST", np.zeros(5))


def rot(axis, deg):
    return cv2.Rodrigues(np.array(axis, float) * math.radians(deg))[0]


def warp(canvas, plane_to_px, R_cb, t_cb, out, mask):
    """Paints `canvas` (the plane's picture at PX_PER_M, origin its top-left, x right, y down) into `out` for a plane whose
    frame has rotation R_cb and origin t_cb in the camera."""
    H = bt.K @ np.c_[R_cb[:, 0], R_cb[:, 1], t_cb] @ np.diag([1 / PX_PER_M, 1 / PX_PER_M, 1.0]) @ plane_to_px
    img = cv2.warpPerspective(canvas, H, bt.IMAGE_SIZE, flags=cv2.INTER_AREA, borderValue=0)
    m = cv2.warpPerspective(np.full(canvas.shape, 255, np.uint8), H, bt.IMAGE_SIZE, flags=cv2.INTER_NEAREST, borderValue=0)
    out[m > 0] = img[m > 0]
    mask[m > 0] = 255


def board_canvas():
    b = bt.make_board()
    w, h = int(bt.BOARD_W_M * PX_PER_M), int(bt.BOARD_H_M * PX_PER_M)
    img = b.generateImage((w, h), marginSize=0, borderBits=1)
    pad = 400  # a white margin the paper has; the plane's origin stays the board's corner
    return cv2.copyMakeBorder(img, pad, pad, pad, pad, cv2.BORDER_CONSTANT, value=255), pad


def tag_canvas(tag_id=bt.TAG_ID, size_m=bt.TAG_SIZE_M):
    n = int(size_m * PX_PER_M)
    m = cv2.aruco.generateImageMarker(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11), tag_id, n, borderBits=1)
    pad = n // 8  # the white border one module wide
    return cv2.copyMakeBorder(m, pad, pad, pad, pad, cv2.BORDER_CONSTANT, value=255), pad


# the scene in the board's frame (x right, y down, z into the board): the floor's normal is nearly -y, the board leans a little
UP_B = np.array([-0.03, -0.9987, 0.04])
UP_B /= np.linalg.norm(UP_B)
TAG_X = np.array([-0.004, 0.326, -0.035])


def tag_rotation_in_board():
    z = -UP_B  # into the floor
    x = np.array([1.0, 0.0, 0.0])
    x -= z * (x @ z)
    x /= np.linalg.norm(x)
    return np.c_[x, np.cross(z, x), z]


def render(R_cb, C_b):
    """A frame from a camera at C_b (board frame) with camera-to-board rotation R_bc = R_cb.T: the board, the tag."""
    R_bc = R_cb.T
    t_board = -R_cb @ C_b  # the board's origin in the camera
    out = np.full((bt.IMAGE_SIZE[1], bt.IMAGE_SIZE[0]), 128, np.uint8)
    mask = np.zeros_like(out)
    bc, pad = board_canvas()
    warp(bc, np.array([[1, 0, -pad], [0, 1, -pad], [0, 0, 1.0]]), R_cb, t_board, out, mask)
    tc, tpad = tag_canvas()
    Rt = tag_rotation_in_board()
    t_tag = R_cb @ (TAG_X - C_b)
    R_ct = R_cb @ Rt
    half = bt.TAG_SIZE_M / 2 * PX_PER_M
    # the tag canvas's pixel (u, v) is at ((u - pad) / PX_PER_M - size/2, ...) from the tag's centre
    to_px = np.array([[1, 0, -(tpad + half)], [0, 1, -(tpad + half)], [0, 0, 1.0]])
    warp(tc, to_px, R_ct, t_tag, out, mask)
    return out


def camera(yaw_deg, x, z, pitch_deg=0.0):
    """Camera 0.162 m below the board's top edge at (x, z) in board coordinates, turned yaw about the vertical."""
    R_bc = rot([0, 1, 0], yaw_deg) @ rot([1, 0, 0], -pitch_deg)
    return R_bc.T, np.array([x, 0.162, z])


def detect_rows(views):
    det = bt.Detector()
    rows = []
    for i, (R_cb, C_b) in enumerate(views):
        g = render(R_cb, C_b)
        ids, px = det.board_corners(g)
        row: dict[str, Any] = {"i": i, "t": float(i), "ts": float(i), "n": int(len(ids)), "pan": 0.0}
        pose = bt.board_pose(ids, px, det.obj)
        if pose is not None:
            row["ids"] = ids.tolist()
            row["rvec"], row["tvec"], row["rms"] = pose[0].tolist(), pose[1].tolist(), pose[2]
        tags = det.find_tags(g)
        row["tags"] = [{"id": k, "corners": c.tolist()} for k, c in tags]
        rows.append(row)
    return rows


# the camera to the board's left, looking across at it (as the rover's is), so that the planar pose is well determined
VIEWS = [camera(25.0, -0.42, -0.50), camera(28.0, -0.40, -0.46), camera(22.0, -0.44, -0.52), camera(26.0, -0.38, -0.48, 3.0), camera(24.0, -0.41, -0.55)]


def test_board_pose_is_recovered():
    rows = detect_rows(VIEWS)
    for (R_cb, C_b), r in zip(VIEWS, rows):
        assert r["n"] >= 12 and "rvec" in r
        C, Rbc = bt.camera_in_board(np.array(r["rvec"]), np.array(r["tvec"]))
        assert np.linalg.norm(C - C_b) < 0.015  # 0.3 px of corner noise at 0.5 m
        assert np.degrees(np.linalg.norm(cv2.Rodrigues(Rbc.T @ R_cb.T)[0])) < 1.0
        assert r["rms"] < 1.0
        assert bt.good_pose(r)


def test_tag_is_found_and_sized_by_triangulation():
    rows = detect_rows(VIEWS)
    assert all(any(t["id"] == bt.TAG_ID for t in r["tags"]) for r in rows)
    tf = bt.tag_frame([{"frames": rows, "recording": "synthetic"}])
    assert abs(tf["size_m_median"] - bt.TAG_SIZE_M) < 0.002
    assert np.linalg.norm(np.array(tf["centre_board_m"]) - TAG_X) < 0.02
    up = np.array(tf["up_board"])
    assert math.degrees(math.acos(min(1.0, up @ UP_B))) < 2.0


def test_pan_axis_from_rotating_poses():
    a = np.array([-0.035, -0.998, 0.05])
    a /= np.linalg.norm(a)
    rows = []
    for i, pan in enumerate([0, 0, -10, -20, -23, -10, 0, -20]):
        R_cb = rot(a, -pan * 1.02)  # board->camera rotation turned about the axis: the camera pans
        rv = cv2.Rodrigues(R_cb)[0].ravel()
        rows.append({"i": i, "t": float(i), "ts": float(i), "n": 24, "pan": float(pan), "rvec": rv.tolist(), "tvec": [0, 0, 0.7], "rms": 0.2})

    class Rec:
        def events(self):
            return np.array([0.0, 100.0]), np.zeros((2, 5)), {}

    r = bt.pan_axis([{"frames": rows, "recording": "synthetic"}], [Rec()])  # type: ignore[list-item]
    got = np.array(r["axis_camera"])
    assert math.degrees(math.acos(min(1.0, abs(got @ a)))) < 0.2
    assert abs(r["rotation_per_pan_degree_median_p10_p90"][0] - 1.02) < 0.01
    pitch, roll = bt.pitch_roll_from_up(a)
    assert abs(r["pitch_down_deg"] - pitch) < 0.2 and abs(r["roll_cw_deg"] - roll) < 0.2


def test_vertical_from_lines():
    up = np.array([-0.04, -0.9965, 0.0698])  # the camera looks up 4 degrees and is rolled 2.3 degrees right side down
    up /= np.linalg.norm(up)
    # a camera frame whose second axis is -up: world vertical lines project to segments converging on the vanishing point
    segs = []
    rng = np.random.default_rng(3)
    side = np.cross(up, [0, 0, 1.0])
    side /= np.linalg.norm(side)
    fwd = np.cross(side, up)
    for _ in range(30):
        base = side * rng.uniform(-1.0, 1.0) + fwd * rng.uniform(1.5, 4.0) - up * rng.uniform(0.0, 0.2)
        p = [bt.K @ (base + up * h) for h in (0.0, rng.uniform(0.4, 1.2))]
        segs.append([p[0][0] / p[0][2], p[0][1] / p[0][2], p[1][0] / p[1][2], p[1][1] / p[1][2]])
    s = np.array(segs)
    s = s[np.hypot(s[:, 2] - s[:, 0], s[:, 3] - s[:, 1]) > 30]
    # clutter: horizontal and oblique lines that must not vote
    clutter = np.array([[100, 100, 300, 130], [50, 300, 400, 250], [200, 50, 230, 400]], float)
    res = bt.vertical_vp(np.vstack([s, clutter]))
    assert res is not None
    assert math.degrees(math.acos(min(1.0, res[0] @ up))) < 0.3


def test_relative_move_and_floor_frame():
    fl = bt.Floor(UP_B)
    assert abs(fl.heading_deg(np.array([0, 0, 1.0]))) < 1e-6
    a = {"cam": np.array([-0.74, 0.22]), "psi_cam": 1.0}
    b = {"cam": np.array([-0.66, 0.215]), "psi_cam": -5.4}
    r = bt.relative(a, b, "cam", "psi_cam")
    assert abs(r["length_m"] - 0.0802) < 0.001 and abs(r["dpsi_deg"] + 6.4) < 1e-9
    assert abs(r["direction_deg"] - (-3.6 - 1.0)) < 0.5  # (-0.005 m side over 0.08 along: -3.6 deg) seen from heading +1


def state_message(pan_cmd, pan, rng_cm):
    def varint(n):
        out = b""
        while True:
            c = n & 0x7F
            n >>= 7
            out += bytes([c | (0x80 if n else 0)])
            if not n:
                return out

    def field(num, wire, payload):
        return varint(num << 3 | wire) + payload

    def ld(num, payload):
        return field(num, 2, varint(len(payload)) + payload)

    act = ld(1, b"pan") + field(2, 5, struct.pack("<f", pan_cmd)) + field(3, 5, struct.pack("<f", pan))
    sen = ld(1, b"range") + field(2, 5, struct.pack("<f", rng_cm)) + field(3, 0, varint(1))
    return ld(3, act) + ld(4, sen)


def test_recording_reader(tmp_path):
    frames = b""
    idx = b""
    for k in range(3):
        img = np.full((486, 648), 40 * k + 20, np.uint8)
        jpg = cv2.imencode(".jpg", img)[1].tobytes()
        idx += struct.pack("<qqQII", 1_000_000_000 + k * 66_666_667, 1_050_000_000 + k * 66_666_667, len(frames), len(jpg), 0)
        frames += jpg
    ev = b""
    for k, pan in enumerate([0.0, 10.0, 20.0]):
        pl = state_message(pan, pan, 100.0 + k)
        ev += struct.pack("<qHHI", 1_000_000_000 + k * 100_000_000, bt.KIND_STATE, 0, len(pl)) + pl
    (tmp_path / "frames.bin").write_bytes(frames)
    (tmp_path / "frames.idx").write_bytes(idx)
    (tmp_path / "events.bin").write_bytes(ev)
    (tmp_path / "meta.txt").write_text("format=1\nroverslam=0.1.0\n")
    rec = bt.Recording(str(tmp_path))
    assert len(rec) == 3 and rec.gray(2).shape == (486, 648) and abs(int(rec.gray(2)[0, 0]) - 100) < 3
    st_t, st_v, _ = rec.events()
    assert list(st_v[:, 0]) == [0.0, 10.0, 20.0] and list(st_v[:, 4]) == [100.0, 101.0, 102.0]
    # the image at 1.15 s shows the pan reported 48 ms before: between 10 (1.1 s) and 20 (1.2 s) at 1.102 s
    assert abs(rec.pan_at(1.15) - 10.2) < 0.05
    json.dumps(st_t.tolist())
