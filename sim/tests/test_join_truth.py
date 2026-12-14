"""The scorer of slam-join against the twin's truth (sim/join_truth.py), on values made up by hand: the saved map's tile file read back, a camera
carried from a saved station to its true pose, and a match's heading error with the maps' own heading errors taken out. No simulator and no
slam-join run here (the real pairs: docs/2026-12-14-join-twin.md)."""
import math
import pathlib
import struct
import sys

import numpy as np
import pytest

SIM = pathlib.Path(__file__).resolve().parent.parent
sys.path.insert(0, str(SIM))

pytest.importorskip("mujoco")
import join_truth as jt  # noqa: E402


def test_rvmap_read_back(tmp_path):
    cells = np.zeros((64, 64), dtype=np.int8)
    cells[3, 5] = 100
    head = b"RVMAP\0\0\1" + struct.pack("<IfIIQ", 1, 0.05, 64, 1, 7)
    rec = struct.pack("<iiQ", -1, 2, 7) + cells.tobytes() + b"\0\0\0\0"
    p = tmp_path / "tiles.rvmap"
    p.write_bytes(head + rec + b"RVEND\0\0\0" + b"\0\0\0\0")
    tiles = jt.load_rvmap(p)
    assert list(tiles) == [(-1, 2)]
    assert tiles[(-1, 2)][3, 5] == 100 and int(tiles[(-1, 2)].sum()) == 100


def test_camera_carried_to_the_true_pose():
    # a station saved at (1, 0) heading 0 with its camera 0.08 m ahead; truly at (0, 1) heading 90 degrees: the camera is 0.08 m along +y
    x, y = jt.camera_truth(1.0, 0.0, 0.0, 1.08, 0.0, 0.0, 1.0, math.pi / 2)
    assert x == pytest.approx(0.0, abs=1e-9) and y == pytest.approx(1.08, abs=1e-9)


def test_match_heading_error_takes_out_the_maps_own(tmp_path):
    # A's station saved 2 degrees left of its truth, B's 1 degree right: a perfect match says T's heading is 3 degrees; this one says 4
    truth = dict(t=np.array([0, 10], dtype=np.int64), x=np.array([0.0, 0.0]), y=np.array([0.0, 0.0]), h=np.array([0.0, 0.0]))
    sta = [(0, 0.0, 0.0, math.radians(2.0), 5)]
    stb = [(0, 0.0, 0.0, math.radians(-1.0), 5)]
    csv = tmp_path / "m.csv"
    ca, cb = (0.08 * math.cos(math.radians(2.0)), 0.08 * math.sin(math.radians(2.0))), (0.08 * math.cos(math.radians(-1.0)), 0.08 * math.sin(math.radians(-1.0)))
    csv.write_text("a_station,b_station,kind,agrees,place_dev_m,th_deg,ax,ay,bx,by\n0,0,place,1,0.0,4.0,%r,%r,%r,%r\n" % (ca + cb))
    (m,) = jt.match_truth(csv, sta, stb, truth, truth)
    assert m["head_err_deg"] == pytest.approx(1.0, abs=1e-6)
    assert m["true_apart_m"] == pytest.approx(0.0, abs=1e-6) and m["kind"] == "place" and m["agrees"]
