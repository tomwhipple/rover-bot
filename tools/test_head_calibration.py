#!/usr/bin/env python3
"""tools/head_calibration.py against a known mount at the NEW head's geometry (the lens 119 mm up, about level; rover-bot#39, #226):

 * pictures drawn through the mount, in roverslam's recording format, read by the tool as `make head-calibration` does: the printed board standing on
   the floor 0.6 m from the lens is found at 119 mm and level (and 3 degrees up or down), the mount comes back within its sds, the file is written;
 * the fit over many draws of the errors: the errors are as large as the sds say;
 * the refusals, each with its reason and no file.

Runs in pi-test (tools/test_head_calibration.sh) with robo-control's Python. The pictures are drawn, in a temporary directory.
"""
from __future__ import annotations

import contextlib
import functools
import io
import math
import os
import struct
import sys
import tempfile
from dataclasses import replace

import cv2
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import board_truth as bt  # noqa: E402
import head_calibration as hc  # noqa: E402

D2R = math.pi / 180
NOW = {"slam_mount_axis_pitch_decideg": 0, "slam_mount_axis_roll_decideg": 0, "slam_mount_pitch_decideg": 0, "slam_mount_roll_decideg": 0,
       "slam_mount_gain_permille": 1016, "slam_mount_lens_ahead_mm": 27, "slam_mount_height_mm": 119}
PAGE_FOOT_M = 0.0154  # the page standing on the floor: its white margin under the lowest squares (board.py of 2026-12-04)
CHECKS = 0


def check(ok: bool, what: str) -> None:
    global CHECKS
    CHECKS += 1
    if not ok:
        raise SystemExit("test_head_calibration: FAILED: " + what)


def mount(axis_pitch: float = 0.8, axis_roll: float = -0.5, pitch: float = -0.9, roll: float = 1.1, gain: float = 1.01, height: float = 0.1195) -> np.ndarray:
    g = np.zeros(hc.NG)
    g[[hc.G_AP, hc.G_AR, hc.G_MP, hc.G_MR]] = np.array([axis_pitch, axis_roll, pitch, roll]) * D2R
    g[hc.G_GAIN], g[hc.G_AHEAD], g[hc.G_H] = gain, 0.027, height
    return g


def board_in_body(g: np.ndarray, distance: float, lean_deg: float = 5.0, yaw_deg: float = 4.0, foot: float = PAGE_FOOT_M, side: float = 0.01) -> tuple[np.ndarray, np.ndarray]:
    """The board's rotation and origin in the body frame: `distance` ahead of the lens, its lower edge level, leaning back."""
    face = np.array([[0, 0, 1.0], [-1, 0, 0], [0, -1, 0]])  # x to the right, y down, z ahead, seen from the rover
    r = hc._rz(yaw_deg * D2R) @ hc._ry(lean_deg * D2R) @ face
    low_mid = np.array([g[hc.G_AHEAD] + distance, side, -g[hc.G_H] + foot])
    return r, low_mid - r @ np.array([bt.BOARD_W_M / 2, bt.BOARD_H_M, 0])


def draw(g: np.ndarray, pan: float, w: np.ndarray, board: tuple[np.ndarray, np.ndarray], page: np.ndarray) -> np.ndarray:
    """The printed page through the camera at this pan, grey around it."""
    m = 0.012
    quad = np.array([[-m, -m, 0], [bt.BOARD_W_M + m, -m, 0], [bt.BOARD_W_M + m, bt.BOARD_H_M + m, 0], [-m, bt.BOARD_H_M + m, 0]])
    return draw_flat(g, pan, w, quad @ board[0].T + board[1], page)


@functools.lru_cache(maxsize=1)
def lens_map() -> np.ndarray:
    """For each pixel of the double-size picture, where it is in one with no distortion."""
    h, w = 2 * bt.IMAGE_SIZE[1], 2 * bt.IMAGE_SIZE[0]
    px = np.stack(np.meshgrid(np.arange(w), np.arange(h)), axis=-1).reshape(-1, 1, 2).astype(np.float64)
    und = cv2.undistortPoints((px - 0.5) / 2, bt.K, bt.DIST, P=bt.K)
    return np.asarray(2 * und + 0.5).reshape(h, w, 2).astype(np.float32)


def draw_flat(g: np.ndarray, pan: float, w: np.ndarray, quad: np.ndarray, page: np.ndarray) -> np.ndarray:
    """A flat picture with its corners (top-left, clockwise) at `quad` in the body frame, drawn at twice the size, bent by the lens and brought down."""
    r, lens = hc.camera_pose(g, pan, w)
    keep, bt.DIST[0] = bt.DIST[0], 0.0
    px = hc.project(quad, r, lens, bt.FOCAL_PX)
    bt.DIST[0] = keep
    src = np.array([[0, 0], [page.shape[1], 0], [page.shape[1], page.shape[0]], [0, page.shape[0]]], np.float32)
    h = cv2.getPerspectiveTransform(src, (2 * px + 0.5).astype(np.float32))
    img = np.full((2 * bt.IMAGE_SIZE[1], 2 * bt.IMAGE_SIZE[0]), 110, np.uint8)
    cv2.warpPerspective(page, h, (img.shape[1], img.shape[0]), dst=img, flags=cv2.INTER_AREA, borderMode=cv2.BORDER_TRANSPARENT)
    bent = cv2.remap(img, lens_map(), None, cv2.INTER_LINEAR)
    return np.asarray(cv2.resize(bent, bt.IMAGE_SIZE, interpolation=cv2.INTER_AREA))


def page_image() -> np.ndarray:
    s = 2000  # px per metre: the board is 360 x 504, the squares 72
    b = bt.make_board().generateImage((int(bt.BOARD_W_M * s), int(bt.BOARD_H_M * s)), marginSize=0, borderBits=1)
    return np.asarray(cv2.copyMakeBorder(b, 24, 24, 24, 24, cv2.BORDER_CONSTANT, value=255))


def _v(n: int) -> bytes:
    out = b""
    while n > 0x7F:
        out += bytes([n & 0x7F | 0x80])
        n >>= 7
    return out + bytes([n])


def _field(f: int, payload: bytes) -> bytes:
    return _v(f << 3 | 2) + _v(len(payload)) + payload


def state(pan: float, left: float) -> bytes:
    def act(name: str, v: float) -> bytes:
        return _field(3, _field(1, name.encode()) + _v(2 << 3 | 5) + struct.pack("<f", v) + _v(3 << 3 | 5) + struct.pack("<f", v))
    return act("pan", pan) + act("left_wheel", left) + act("right_wheel", left)


def write_recording(d: str, g: np.ndarray, board: tuple[np.ndarray, np.ndarray], pans: list[float], rng: np.random.Generator, hold_s: float = 1.0, mount_lines: bool = True,
                    drive: bool = False) -> None:
    """frames.bin, frames.idx, events.bin and meta.txt of a sweep that holds `hold_s` at each pan; State at 20 Hz, frames at 15."""
    page = page_image()
    os.makedirs(d)
    t = 100.0
    ev, idx, blob = b"", b"", b""
    fps = 15.0
    for pan in pans:
        w = np.array([rng.normal(0, 0.2), rng.normal(0, 0.03), rng.normal(0, 0.03)]) * D2R
        img = np.clip(draw(g, pan, w, board, page) + rng.normal(0, 2.0, (bt.IMAGE_SIZE[1], bt.IMAGE_SIZE[0])), 0, 255).astype(np.uint8)
        jpg = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, 80])[1].tobytes()
        for k in range(int(hold_s * 20)):
            p = state(pan, 0.3 if drive else 0.0)
            ev += struct.pack("<qHHI", int((t + k / 20) * 1e9), bt.KIND_STATE, 0, len(p)) + p
        for k in range(int(hold_s * fps)):
            tf = int((t + k / fps) * 1e9)
            idx += struct.pack("<qqQII", tf, tf, len(blob), len(jpg), 0)
            blob += jpg
        t += hold_s
    for name, data in (("frames.bin", blob), ("frames.idx", idx), ("events.bin", ev)):
        with open(os.path.join(d, name), "wb") as f:
            f.write(data)
    with open(os.path.join(d, "meta.txt"), "w") as f:
        f.write("format=1\nstarted_wall_ns=1797600000000000000\n" + ("".join("mount_%s=%d\n" % kv for kv in NOW.items()) + "mount_slam_cam_ahead_mm=107\nmount_slam_cam_height_mm=119\n" if mount_lines else ""))


def run(args: list[str]) -> tuple[int, str]:
    out, keep = io.StringIO(), sys.argv
    sys.argv = ["head_calibration.py", *args]
    try:
        with contextlib.redirect_stdout(out):
            rc = hc.main()
    finally:
        sys.argv = keep
    return rc, out.getvalue()


SHORT = [0.0, 10.0, 20.0, 30.0, 20.0, 10.0, 0.0, -10.0, -20.0, -30.0, -20.0, -10.0, 0.0]
SWEEP = [0.0] + [float(p) for p in range(5, 31, 5)] + [float(p) for p in range(25, -31, -5)] + [float(p) for p in range(-25, 1, 5)]


def test_visible() -> None:
    """What the operator is told: the page on the floor, 0.6 m from the lens. Every inside corner is found at pan 0 with the camera 3 degrees up or down, and
    enough of them over the pan range the tool asks for."""
    det, page, none = bt.Detector(), page_image(), np.zeros(3)
    for up in (-3.0, 0.0, 3.0):
        for distance in (0.5, 0.6, 0.7):
            g = mount(0, 0, up, 0)
            board = board_in_body(g, distance)
            check(len(det.board_corners(draw(g, 0.0, none, board, page))[0]) == 24, "the whole board is seen at %.1f m, pitch %+.0f" % (distance, up))
            seen = [p for p in range(-40, 41, 10) if len(det.board_corners(draw(g, float(p), none, board, page))[0]) >= hc.MIN_CORNERS]
            check(max(seen) - min(seen) >= hc.MIN_PAN_RANGE, "%.1f m: the board is usable over only %s" % (distance, seen))
    # The 80 mm tag flat on the floor 0.45 m ahead of the lens: found, and where the fit's tag_on_floor puts its corners.
    s = np.zeros(hc.NS)
    s[6:9] = (0.477, 0.0, 0.1)
    g = mount()
    tag = cv2.copyMakeBorder(cv2.aruco.generateImageMarker(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11), 3, 160), 20, 20, 20, 20,
                             cv2.BORDER_CONSTANT, value=255)
    want = hc.tag_on_floor(s, g[hc.G_H])
    found = det.find_tags(draw_flat(g, 0.0, none, want.mean(axis=0) + (want - want.mean(axis=0)) * 200 / 160, np.asarray(tag)))
    check([k for k, _ in found] == [3], "the floor tag is found at 119 mm: %s" % found)
    off = found[0][1] - hc.project(want, *hc.camera_pose(g, 0.0), bt.FOCAL_PX)
    check(float(np.abs(off).max()) < 1.0, "the floor tag's corners are in OpenCV's order and place: %s" % np.round(off, 2))


def test_recording(tmp: str) -> None:
    rng = np.random.default_rng(3)
    g = mount()
    rec, conf = os.path.join(tmp, "sweep"), os.path.join(tmp, "out.conf")
    write_recording(rec, g, board_in_body(g, 0.6), SWEEP, rng)
    rc, text = run([rec, "--bottom", "15.4", "--height", "119", "--out", conf])
    check(rc == 0, "the sweep is accepted:\n" + text)
    got = hc.read_conf(conf)
    old = hc.read_conf(os.path.join(hc.REPO, "pi", "mounts", "mast-2026-12-06.conf"))
    check(set(got) == set(old), "the file has the mount files' keys")
    want = {k: g[hc.KEY_PARAM[k]] * scale for k, (scale, _) in hc.KEY_LIMITS.items()}
    for k, tol in (("slam_mount_axis_pitch_decideg", 8), ("slam_mount_axis_roll_decideg", 8), ("slam_mount_pitch_decideg", 5), ("slam_mount_roll_decideg", 5),
                   ("slam_mount_gain_permille", 25), ("slam_mount_height_mm", 2)):
        check(abs(int(got[k]) - want[k]) <= tol, "%s = %s, the truth %.1f\n%s" % (k, got[k], want[k], text))
    check(got["slam_mount_lens_ahead_mm"] == "27" and got["slam_cam_ahead_mm"] == "107" and got["slam_cam_height_mm"] == got["slam_mount_height_mm"], "the keys that follow: " + str(got))
    check("gain_permille                1016  not" not in text, "the gain is measured:\n" + text)
    check("the pan's zero" in text and "/etc/rover.conf" in text, "the report says what it cannot say")

    # Refusals, through the program: no floor, a narrow sweep, wheels turning; and no answer of an earlier run is left.
    rc, text = run([rec, "--out", conf])
    check(rc == 1 and "ties the board to the floor" in text and not os.path.exists(conf), "no floor reference is refused:\n" + text)
    narrow, driven = os.path.join(tmp, "narrow"), os.path.join(tmp, "driven")
    write_recording(narrow, g, board_in_body(g, 0.6), [0.0, 4.0, 8.0, 4.0, 0.0, -4.0, -8.0, -4.0, 0.0], rng, mount_lines=False)
    rc, text = run([rec, "--bottom", "15.4", "--out", conf])
    check(rc == 1 and "HEIGHT=mm" in text and not os.path.exists(conf), "BOTTOM without the lens's height is refused:\n" + text)
    rc, text = run([narrow, "--bottom", "15.4", "--height", "119", "--out", conf])
    check(rc == 1 and "too narrow a pan range" in text and not os.path.exists(conf), "a narrow sweep is refused:\n" + text)
    check("the shipped defaults" in text and "slam_mount_height_mm                 119" in text, "a recording of 2026-12-18 without mount lines is the new head's:\n" + text)
    write_recording(driven, g, board_in_body(g, 0.6), [0.0, 10.0], rng, drive=True)
    rc, text = run([driven, "--bottom", "15.4", "--height", "119", "--out", conf])
    check(rc == 1 and "at rest" in text, "a driven recording is refused:\n" + text)


def made_stops(g: np.ndarray, board: tuple[np.ndarray, np.ndarray], pans: list[float], rng: np.random.Generator, px: float = 0.2, pan_sd: float = 0.3, tilt_sd: float = 0.05,
               tag: np.ndarray | None = None, focal: float = bt.FOCAL_PX) -> list[hc.Stop]:
    """Corners projected, with the errors of a servo, a mast and a detector; a corner near the picture's edge is not seen."""
    obj = bt.make_board().getChessboardCorners()
    out = []
    for pan in pans:
        r, lens = hc.camera_pose(g, pan, np.array([rng.normal(0, pan_sd), rng.normal(0, tilt_sd), rng.normal(0, tilt_sd)]) * D2R)
        p = hc.project(obj @ board[0].T + board[1], r, lens, focal) + rng.normal(0, px, (len(obj), 2))
        ids = np.flatnonzero((p > 15).all(axis=1) & (p[:, 0] < bt.IMAGE_SIZE[0] - 15) & (p[:, 1] < bt.IMAGE_SIZE[1] - 15))
        c = None
        if tag is not None:
            s = np.zeros(hc.NS)
            s[6:9] = tag
            c = hc.project(hc.tag_on_floor(s, g[hc.G_H]), r, lens, focal) + rng.normal(0, px, (4, 2))
            if not ((c > 5).all() and (c[:, 0] < bt.IMAGE_SIZE[0] - 5).all() and (c[:, 1] < bt.IMAGE_SIZE[1] - 5).all()):
                c = None
        out.append(hc.Stop(pan, 0, ids, p[ids], 8, c))
    return out


def test_sds() -> None:
    """The ruler's and the servo's errors drawn anew each time: the answer's error over its sd is near 1 (not far above), for both floor references, and the
    sds are small enough to be of use: half a degree on the camera's pitch and roll at pan 0."""
    for how in ("ruler", "tag"):
        z = []
        for seed in range(6):
            rng = np.random.default_rng(100 + seed)
            a = rng.normal(0, 1.5, 4)
            g = mount(a[0], a[1], a[2], a[3], 1 + rng.normal(0, 0.02), 0.119 + rng.normal(0, 0.002))
            board = board_in_body(g, 0.6, rng.uniform(0, 10), rng.normal(0, 5))
            focal = bt.FOCAL_PX + rng.normal(0, hc.FOCAL_SD_PX)
            stops = made_stops(g, board, SHORT, rng, tag=np.array([0.47, 0.0, 0.1]) if how == "tag" else None, focal=focal)
            ev = hc.Evidence((PAGE_FOOT_M + rng.normal(0, hc.RULER_BOTTOM_SD_M), PAGE_FOOT_M + rng.normal(0, hc.RULER_BOTTOM_SD_M)), 0.119) if how == "ruler" else hc.Evidence(floor_tag=True)
            res = hc.calibrate(stops, ev, NOW)
            check(not res.reasons and res.fit is not None, "%s %d: %s" % (how, seed, res.reasons))
            assert res.fit is not None
            e = [(res.fit.g[i] - g[i]) / res.sd_g[i] for i in (hc.G_AP, hc.G_AR, hc.G_MP, hc.G_MR, hc.G_GAIN, hc.G_H)]
            sd0 = hc.attitude_sd(res.fit.g, res.cov_g, 0.0)
            e += list((hc.attitude_deg(res.fit.g, 0.0) - hc.attitude_deg(g, 0.0)) / sd0)
            check(bool((sd0 < 0.5).all()), "%s: the sd of pitch and roll at pan 0: %s" % (how, sd0))
            z.append(e)
        rms = np.sqrt(np.mean(np.square(z), axis=0))
        print("%-5s error over sd, rms of 6: axis pitch %.2f roll %.2f, mount pitch %.2f roll %.2f, gain %.2f, height %.2f, at pan 0 pitch %.2f roll %.2f; the last sds at pan 0 %s deg"
              % (how, *rms, np.round(sd0, 2)))
        check(bool((rms < 1.6).all()) and np.abs(z).max() < 4, "%s: the errors are larger than the sds say: %s" % (how, np.round(rms, 2)))


def test_refusals() -> None:
    rng = np.random.default_rng(7)
    g = mount()
    ruler = hc.Evidence((PAGE_FOOT_M, PAGE_FOOT_M), 0.119)

    def reasons(stops: list[hc.Stop]) -> str:
        try:
            return "; ".join(hc.calibrate(stops, ruler, NOW).reasons)
        except hc.Refused as e:
            return str(e)

    good = made_stops(g, board_in_body(g, 0.6), SHORT, rng)
    check(reasons(good) == "", "the good sweep is accepted: " + reasons(good))
    check("in no view" in reasons([]), "no board")
    check("too few views" in reasons([x for x in good if x.pan in (-20.0, 0.0, 20.0)]), "three pans are too few")
    check("too far" in reasons(made_stops(g, board_in_body(g, 1.3), SHORT, rng)), "1.3 m is too far")
    check("too oblique" in reasons(made_stops(g, board_in_body(g, 0.6, yaw_deg=55.0), SHORT, rng)), "55 degrees is too oblique")
    # The board slid 2 cm and tipped 4 degrees half-way.
    half = len(SHORT) // 2 + 1
    moved = made_stops(g, board_in_body(g, 0.6), SHORT[:half], rng) + made_stops(g, board_in_body(g, 0.58, lean_deg=9.0), SHORT[half:], rng)
    check("moved during the sweep" in reasons(moved), "a board that moved is refused: " + reasons(moved))
    # The camera wags on its screws, 1.2 degrees.
    check("does not fit" in reasons(made_stops(g, board_in_body(g, 0.6), SHORT, rng, tilt_sd=1.2)), "a loose camera is refused")
    # A lens that is not where it is said to be keeps the gain from being written, not the angles.
    far = mount()
    far[hc.G_AHEAD] = 0.095
    res = hc.calibrate(made_stops(far, board_in_body(far, 0.6), SHORT, rng, px=0.05, pan_sd=0.1), replace(ruler), NOW)
    check("slam_mount_gain_permille" in res.undetermined and not res.reasons, "the gain is kept when the lens's place is wrong: %s %s" % (res.undetermined, res.reasons))


def main() -> None:
    cv2.setNumThreads(1)
    test_visible()
    with tempfile.TemporaryDirectory(prefix="head-calibration-") as tmp:
        test_recording(tmp)
    test_sds()
    test_refusals()
    print("test_head_calibration: ok (%d checks)" % CHECKS)


if __name__ == "__main__":
    main()
