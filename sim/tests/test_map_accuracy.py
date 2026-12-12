"""The map-accuracy scorer (sim/map_accuracy.py) on a run made up by hand, so that what it reports is known: a straight drive of 2 m along the
doorway world's start heading in which the "filter" is 5 % short and a "map" whose occupied cells lie on the west wall, a known 0.10 m off, then
the same cells after the scorer's rigid alignment. No simulator runs here (the benchmark's real runs are `make map-accuracy`)."""
import csv
import math
import pathlib
import struct
import sys

import numpy as np
import pytest

SIM = pathlib.Path(__file__).resolve().parent.parent
sys.path.insert(0, str(SIM))

pytest.importorskip("mujoco")
import map_accuracy as ma  # noqa: E402

START = (-2.5, 0.0, 0.0)   # the doorway_home world's start; the west wall's inner face is at x = -3.0, that is -0.5 in the start frame


def _make_run(tmp_path, scale=0.95, wall_offset=0.10):
    run = tmp_path / "run"
    (run / "rec").mkdir(parents=True)
    n, dt_ns = 300, 66_666_667
    with open(run / "truth.csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["boot_ns", "sim_t", "x", "y", "yaw", "left_pwm", "right_pwm"])
        for i in range(n):
            w.writerow([1_000_000_000 + i * dt_ns, i * dt_ns / 1e9, START[0] + 2.0 * i / (n - 1), 0.0, 0.0, 100, 100])
    with open(run / "rec" / "odom.csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["t_ns", "x_mm", "y_mm", "heading_deg", "sd_x_mm", "sd_y_mm", "sd_heading_deg", "driven"])
        for i in range(n):
            w.writerow([1_000_000_000 + i * dt_ns, 1000 * scale * 2.0 * i / (n - 1), 0.0, 0.0, 20.0, 20.0, 1.0, 1])
    # the west wall's face, 1.6 m of it, as occupied cells (log-odds 40) at x = -0.5 + wall_offset in the start frame, in tile (-1, ty)
    tiles = run / "map" / "tiles"
    tiles.mkdir(parents=True)
    cells: dict = {}
    for k in range(32):
        y = -0.8 + 0.05 * k
        cx, cy = math.floor((-0.5 + wall_offset) / ma.CELL), math.floor(y / ma.CELL)
        cells.setdefault((cx // 64, cy // 64), np.zeros((64, 64), dtype=np.int8))[cy % 64, cx % 64] = 40
    for (tx, ty), c in cells.items():
        rec = struct.pack("<iiQ", tx, ty, 1) + c.tobytes() + struct.pack("<I", 0)
        assert len(rec) == ma.TILE_BYTES
        (tiles / ("t_%d_%d.bin" % (tx, ty))).write_bytes(rec)
    return run


def test_pose_error_is_the_scale_error(tmp_path):
    run = _make_run(tmp_path, scale=0.95)
    res = ma.score_run(run, "doorway_home", START)
    p = res["pose"]
    assert p["path_m"] == pytest.approx(2.0, abs=0.01)
    assert p["end_mm"] == pytest.approx(100.0, abs=3.0)       # 5 % of 2 m
    assert p["max_mm_per_m"] == pytest.approx(50.0, abs=2.0)
    assert p["by_phase"]["drive"]["along_mm"] == pytest.approx(-100.0, abs=5.0)
    assert abs(p["end_deg"]) < 0.01
    # the stated sd (20 mm) is five times too small at the end: the late third's error is 70 to 100 mm
    assert p["sd"]["late"]["ratio_pos"] > 2.5
    assert p["sd"]["late"]["within2_pos"] < 0.7     # the error over the last third runs 67 to 100 mm against an sd of 20 mm: about half are inside 2 sd


def test_map_error_raw_and_aligned(tmp_path):
    run = _make_run(tmp_path, wall_offset=0.10)
    res = ma.score_run(run, "doorway_home", START)
    m = res["map"]
    assert m["raw_median_mm"] == pytest.approx(100.0, abs=30.0)    # the wall's cells are 0.10 m off (and a cell's centre is up to 25 mm from its corner)
    assert m["aligned_median_mm"] < 30.0                           # a rigid move of the whole map puts them on it
    assert m["align_shift_mm"] == pytest.approx(100.0, abs=30.0)


def test_visible_sees_a_wall_and_not_through_one():
    shapes, sdf = ma.world_in_start_frame("doorway_home", START)
    frm = np.array([0.5, 0.0])                                      # in room A, 1.0 m from the partition (x = 0 in the world is 2.5 here)
    through_door_wall = np.array([[2.5 - 0.05, 1.5]])               # a point on the partition's face, north of the doorway: seen
    behind = np.array([[2.5 + 3.0, 1.5]])                           # in room B, behind the partition: not seen, and too far
    assert ma.visible(sdf, frm, through_door_wall, reach=4.0)[0]
    assert not ma.visible(sdf, frm, behind, reach=6.0)[0]
