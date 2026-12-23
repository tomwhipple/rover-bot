"""The wall-thickness measure (sim/wall_thickness.py) on grids and frames made up by hand, so that what it reports is known. No simulator and no
recording: the doorway world's footprints, a grid whose west wall is drawn a known way, and one frame facing that wall through the layer's copy."""
import math
import pathlib
import sys

import numpy as np
import pytest

SIM = pathlib.Path(__file__).resolve().parent.parent
sys.path.insert(0, str(SIM))

pytest.importorskip("mujoco")
import wall_thickness as wt  # noqa: E402

# The map's frame, facing the west wall (inner face at x = -3.0) from 1 m: the face is at map x = 1.0, on a cell's edge.
START = (-2.0, 0.0, math.pi)


@pytest.fixture(scope="module")
def world():
    shapes = wt.footprints("doorway_home")
    rooms = wt.Rooms(shapes, START[0], START[1])
    assert rooms.holds(np.array([-2.9, 3.0, -3.2, 0.0]), np.array([0.0, 0.0, 0.0, 1.0])).tolist() == [True, True, False, False]
    return shapes, wt.faces(shapes, rooms), wt.Frame(*START), rooms


def _grid(cols, j0=-8, j1=8):
    g = np.zeros((2 * wt.HALF, 2 * wt.HALF), np.int16)
    for c in cols:
        g[wt.HALF + j0:wt.HALF + j1, wt.HALF + c] = 12
    return g


def test_footprints(world):
    names = [s[0] for s in world[0]]
    assert "part_n" in names and "table_leg1" in names
    assert "table_top" not in names and not any(n.startswith("home_tape") for n in names)
    d = wt.cast(world[0], -2.0, 0.0, np.array([-1.0, 1.0]), np.array([0.0, 0.0]))
    assert d[0] == pytest.approx(1.0)
    assert d[1] == pytest.approx(2.0 + 3.5)  # through the doorway to the far wall


@pytest.mark.parametrize("cols, excess, far, behind", [((20,), 0, 0, 5), ((19,), 5, 0, 0), ((17, 18, 19), 15, 10, 0),
                                                       ((20, 22), 0, 0, 10)])
def test_wall_drawn_a_known_way(world, cols, excess, far, behind):
    shapes, fc, frame, rooms = world
    m = wt.measure(shapes, rooms, fc, np.zeros(len(fc), bool), frame, _grid(cols))["walls"]
    assert m["drawn"] == pytest.approx(0.80, abs=0.011)
    for key, want in (("excess", excess), ("far", far), ("behind", behind)):
        assert 100 * m[key] / m["drawn"] == pytest.approx(want, abs=0.25), key


def test_freed_and_missed(world):
    shapes, fc, frame, rooms = world
    seen = (np.abs(fc[:, 0] + 3.0) < 1e-6) & (np.abs(fc[:, 1]) < 0.3)
    g = _grid((20,))
    base = wt.solid_cells(shapes, frame, g)
    assert len(base[0]) == 16
    same = wt.measure(shapes, rooms, fc, seen, frame, g, base)
    assert same["walls"]["missed"] == 0 and same["freed"] == 0 and same["true_cells"] == 16
    g[wt.HALF - 8:wt.HALF, wt.HALF + 20] = -8
    half = wt.measure(shapes, rooms, fc, seen, frame, g, base)
    assert half["freed"] == 8
    assert 0.35 < half["walls"]["missed"] / half["walls"]["seen"] < 0.55


def test_one_frame_drawn(world):
    """A frame whose bands all end at the wall: today's drawing puts the foot the lens's reach nearer than the drawing with the lens at its place."""
    geo, lens = wt.Geometry(0.119, 0.0), 0.027
    assert geo.near[0] == pytest.approx(0.3095, abs=1e-3)
    x = 0.45  # the axle: the lens is 0.443 m from the face
    row = int(np.searchsorted(geo.far, 1.0 - x - wt.HEAD_AHEAD - lens, side="right"))
    bands = np.array([(0.0, b, 2, row, row, geo.near[row], -(2 + 8 * b + 4 - 162) / 316 * geo.near[row]) for b in range(40)])
    frames = np.tile([0.0, 1.0, 0.0, x, 0.0, 0.0], (5, 1))
    bands = np.concatenate([np.concatenate([np.full((40, 1), k), bands[:, 1:]], 1) for k in range(5)])
    for ahead in (0.0, lens):
        g = wt.draw(frames, bands, geo, lens=ahead)
        cols = np.nonzero(g[wt.HALF, :] >= wt.OCCUPIED)[0] - wt.HALF
        foot = x + wt.HEAD_AHEAD + ahead + geo.near[row]
        assert len(cols) == 1 and foot <= (cols[0] + 0.5) * wt.CELL < foot + wt.CELL
        assert (g[wt.HALF, wt.HALF + 13:wt.HALF + 17] <= wt.FREE).all()
    exact = wt.causes(world[0], frames, bands, {0: (START[0] - x, 0.0, math.pi)}, geo, lens, None)["lens, exact range"]
    dist, _row, state, _reach = exact["feet"](0, bands[:40])
    assert (state == 2).all() and np.allclose(dist, 1.0 - x - wt.HEAD_AHEAD - lens)
