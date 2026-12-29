"""Off-limits rectangles and loading a saved map over the bus, on the simulated twin (robo-control#98 step 2).

roverslam started the way the console's chain starts it (sim/console_run.py: no --explore, a maps' directory); a console's side sends raw
MapCommands on the bus and reads MapStatus and MapTiles:

  * SET_OFF_LIMITS with one rectangle: accepted; MapStatus.off_limits holds it; the off_limits layer on the bus is 1 in exactly the cells
    whose centre the rectangle covers (OffLimits::for_each_cell at the map's cell size), over the tiles the occupancy layer has;
  * a rectangle with a side under 0.02 m: refused (REFUSAL_BAD_OFF_LIMITS, "rectangle 1: ..."), the list in force unchanged;
  * SAVE_MAP names the map, and MapStatus.saved_maps lists the name;
  * LOAD_MAP of a name no map has: REFUSAL_NO_SUCH_MAP, "no saved map called '...'"; of the saved map's name: accepted, roverslam ends
    with code 75 and leaves the .start-load marker with the map's id;
  * started again on the same maps' directory, roverslam continues that map: the same map id and name, the off-limits list restored from
    the saved revision (it wins over the configured none), its poses MAP_UNVERIFIED and a start from the console refused as for any
    continued map.

Real time on the CPU: about ten seconds. Skipped, saying why, when roverslam is built without OpenCV or robo-control's schema has
no MapRect.
"""
import math
import os
import pathlib
import subprocess
import sys
import threading
import time
import typing

import numpy as np
import pytest

HERE = pathlib.Path(__file__).resolve().parent
SIM = HERE.parent
REPO = SIM.parent
sys.path.insert(0, str(SIM))

if sys.platform != "linux":
    pytest.skip("roverslam is a Linux program: its tests run on Linux", allow_module_level=True)

import keep_failed  # noqa: E402

pytestmark = pytest.mark.xdist_group("slam_live")

ROVERD = pathlib.Path(os.environ.get("ROVERD_BIN", REPO / "build/roverd/roverd"))
ROVERSLAM = pathlib.Path(os.environ.get("ROVERSLAM_BIN", REPO / "build/roverslam/roverslam"))
CORE_LIB = pathlib.Path(os.environ.get("ROVER_CORE_LIB", REPO / "build/librover_core.so"))

ROBOT = "rover"
RECT = (0.3, -0.25, 0.6, 0.15)   # map frame (the start's: x ahead): ahead of the rover, across tiles (0, -1) and (0, 0)


class Tiles:
    """The off_limits and occupancy layers as the MapTiles stream has them: the newest tile of each (a full map replaces the lot)."""

    def __init__(self):
        self.lock = threading.Lock()
        self.layers: dict[str, dict] = {}
        self.cell_m = 0.05

    def on_tiles(self, key, m):
        with self.lock:
            if m.full and (m.part or 1) == 1:
                self.layers = {}
            self.cell_m = m.cell_m or self.cell_m
            for t in m.tiles:
                self.layers.setdefault(t.layer, {})[(t.tx, t.ty)] = np.frombuffer(t.cells, dtype=np.uint8).reshape(64, 64)

    def cells(self, layer, value=1):
        """The global cells (cx, cy) of a layer that hold `value`."""
        with self.lock:
            out = set()
            for (tx, ty), a in self.layers.get(layer, {}).items():
                for iy, ix in np.argwhere(a == value):
                    out.add((tx * 64 + int(ix), ty * 64 + int(iy)))
            return out

    def tiles(self, layer):
        with self.lock:
            return set(self.layers.get(layer, {}))


def covered(rect, cell_m, tiles):
    """The cells whose centre the rectangle covers (OffLimits::for_each_cell's rule), on the given tiles only."""
    x0, y0, x1, y1 = rect
    fx, lx = math.ceil(x0 / cell_m - 0.5), math.floor(x1 / cell_m - 0.5)
    fy, ly = math.ceil(y0 / cell_m - 0.5), math.floor(y1 / cell_m - 0.5)
    return {(cx, cy) for cx in range(fx, lx + 1) for cy in range(fy, ly + 1) if (cx // 64, cy // 64) in tiles}


def send(ch, cmd):
    c = ch.client
    cmd.requester = "test_off_limits_bus"
    cmd.request_id = time.time_ns() // 1000
    c.bus.publish(c.robo_bus.map_command_key(ROBOT), cmd)
    ch.wait(lambda: c.reply(cmd) is not None, 15, "the answer to %s" % c.pb.MapCommandKind.Name(cmd.kind))
    ok, refusal, text = c.reply(cmd)
    return ok, c.pb.MapRefusal.Name(refusal), text


def rects_of(status):
    return [(r.min_x_m, r.min_y_m, r.max_x_m, r.max_y_m) for r in status.off_limits]


@pytest.fixture(scope="module")
def result(request, tmp_path_factory):
    # (A failed module keeps its run: sim/keep_failed.py.)
    with keep_failed.on_failure(request, "test_off_limits_bus") as runs:
        yield _run(tmp_path_factory, runs)


def _run(tmp_path_factory, runs):
    for p in (ROVERD, ROVERSLAM, CORE_LIB):
        if not p.exists():
            pytest.fail("%s is not built (make sim-test builds roverd, roverslam and the firmware library)" % p)
    version = subprocess.run([str(ROVERSLAM), "--version"], check=True, capture_output=True, text=True).stdout
    if "opencv yes" not in version:
        pytest.skip("roverslam is built without OpenCV, so it has no camera front end: make opencv, then make roverslam")
    if "bus yes" not in version:
        pytest.fail("roverslam is built without the bus: %s" % version)
    pytest.importorskip("robo.bus", reason="robo-control's Python on PYTHONPATH (make sim-test sets it)")
    pytest.importorskip("mujoco")
    pytest.importorskip("PIL")
    import robo_v1_pb2 as pb
    if not hasattr(pb, "MapRect"):
        pytest.skip("robo-control without MapRect (off-limits rectangles and loading a saved map, robo-control#98): ROBO_CONTROL_DIR must have that schema")
    pytest.importorskip("robo.mapcontrol", reason="robo-control without the console's MapControl (robo-control#98)")
    import console_run
    import explore_run

    root = tmp_path_factory.mktemp("off_limits_bus")
    runs.add(root)
    maps = root / "maps"
    maps.mkdir()
    start = explore_run.STARTS["east"]
    res: dict[str, typing.Any] = {}

    def chain(name):
        return console_run.Chain(root / name, world="doorway", start=start, roverd=str(ROVERD), roverslam=str(ROVERSLAM), lib=str(CORE_LIB),
                                 maps_dir=maps)

    # 1. the first start: set, refuse, save, load
    ch = chain("first")
    try:
        c = ch.client
        tiles = Tiles()
        c.bus.subscribe(c.robo_bus.robot_key(console_run.ROBOT, "map/tiles"), tiles.on_tiles)
        ch.wait(lambda: c.control.present() and c.last_pose() is not None and tiles.tiles("occupancy"), 90,
                "the mapper's status, a pose and the map's first tiles")
        res["status0"] = rects_of(c.status)
        res["set"] = send(ch, pb.MapCommand(kind=pb.MAP_COMMAND_SET_OFF_LIMITS, off_limits=[pb.MapRect(
            min_x_m=RECT[0], min_y_m=RECT[1], max_x_m=RECT[2], max_y_m=RECT[3])]))
        ch.wait(lambda: rects_of(c.status) and tiles.cells("off_limits"), 20, "the list in the status and the layer on the bus")
        time.sleep(1.5)  # (the next batch: tiles the occupancy layer gained are drawn too)
        occ_tiles = tiles.tiles("occupancy")
        res["status1"] = rects_of(c.status)
        res["layer"] = tiles.cells("off_limits")
        res["layer_tiles"] = tiles.tiles("off_limits")
        res["covered"] = covered(RECT, float(np.float32(tiles.cell_m)), occ_tiles)
        res["occ_tiles"] = occ_tiles
        res["bad"] = send(ch, pb.MapCommand(kind=pb.MAP_COMMAND_SET_OFF_LIMITS, off_limits=[pb.MapRect(
            min_x_m=1.0, min_y_m=1.0, max_x_m=1.01, max_y_m=2.0)]))
        res["status_after_bad"] = rects_of(c.status)
        res["save"] = send(ch, pb.MapCommand(kind=pb.MAP_COMMAND_SAVE_MAP, name="fenced room"))
        ch.wait(lambda: "fenced room" in list(c.status.saved_maps), 10, "the saved map's name in saved_maps")
        res["saved_maps"] = list(c.status.saved_maps)
        res["map_id"] = c.status.map_id
        res["no_such"] = send(ch, pb.MapCommand(kind=pb.MAP_COMMAND_LOAD_MAP, name="attic"))
        res["load"] = send(ch, pb.MapCommand(kind=pb.MAP_COMMAND_LOAD_MAP, name="fenced room"))
        try:
            ch.slam.wait(30)
        except subprocess.TimeoutExpired:
            pass
        res["slam_exit"] = ch.slam.returncode
        marker = maps / ".start-load"
        res["marker"] = marker.read_text() if marker.exists() else None
    finally:
        ch.close()

    # 2. the next start: the saved map, continued
    ch = chain("second")
    try:
        c = ch.client
        tiles = Tiles()
        c.bus.subscribe(c.robo_bus.robot_key(console_run.ROBOT, "map/tiles"), tiles.on_tiles)
        ch.wait(lambda: c.control.present() and c.holder() is not None and c.last_pose() is not None and ch.sim_t() > 0.5 and
                tiles.cells("off_limits"), 90, "the continued map's status, the control state, a pose and its off_limits layer")
        time.sleep(1.0)  # (roverslam has heard the control state and the State too)
        st = c.status
        res["second"] = dict(map_id=st.map_id, map_name=st.map_name, rects=rects_of(st), saved_maps=list(st.saved_maps),
                             layer=tiles.cells("off_limits"), occ_tiles=tiles.tiles("occupancy"), cell_m=float(np.float32(tiles.cell_m)))
        res["second"]["marker_gone"] = not (maps / ".start-load").exists()
        res["second"]["explore"] = send(ch, pb.MapCommand(kind=pb.MAP_COMMAND_EXPLORE))
        res["second"]["log"] = (root / "second" / "roverslam.log").read_text(errors="replace")
    finally:
        ch.close()
    return res


def test_set_off_limits_is_in_force_and_on_the_bus(result):
    assert result["status0"] == [], "no list configured: none in the status at the start"
    assert result["set"] == (True, "REFUSAL_NONE", "1 off-limits rectangle in force"), result["set"]
    assert result["status1"] == [pytest.approx(RECT)], result["status1"]
    want = result["covered"]
    assert want, "the rectangle covers no cell of the map's tiles %s" % sorted(result["occ_tiles"])
    assert result["layer"] == want, "the off_limits layer has %d cells at 1, the rectangle covers %d (%s)" % (
        len(result["layer"]), len(want), sorted(result["layer"] ^ want)[:10])
    assert result["layer_tiles"] <= result["occ_tiles"], "an off_limits tile where the occupancy layer has none"


def test_a_bad_rectangle_is_refused_and_changes_nothing(result):
    ok, refusal, text = result["bad"]
    assert not ok and refusal == "REFUSAL_BAD_OFF_LIMITS" and text == "rectangle 1: a side is shorter than 0.02 m", result["bad"]
    assert result["status_after_bad"] == [pytest.approx(RECT)]


def test_load_map_by_name(result):
    assert result["save"][0], result["save"]
    assert result["saved_maps"][0] == "fenced room", result["saved_maps"]
    assert result["no_such"] == (False, "REFUSAL_NO_SUCH_MAP", "no saved map called 'attic'"), result["no_such"]
    ok, refusal, text = result["load"]
    assert ok and "loading 'fenced room'" in text, result["load"]
    assert result["slam_exit"] == 75, "roverslam exited with %s, not 75 (a restart for the saved map)" % result["slam_exit"]
    assert result["marker"] == result["map_id"] + "\n", "the .start-load marker holds %r, not the map's id %s" % (result["marker"], result["map_id"])


def test_the_next_start_continues_the_saved_map_with_its_list(result):
    s = result["second"]
    assert s["marker_gone"], "the next start leaves the .start-load marker behind"
    assert s["map_id"] == result["map_id"] and s["map_name"] == "fenced room", (s["map_id"], s["map_name"], result["map_id"])
    assert "the console asked to load the saved map %s" % result["map_id"] in s["log"], s["log"][-3000:]
    assert "as the continued map %s saved them" % result["map_id"] in s["log"], s["log"][-3000:]
    assert s["rects"] == [pytest.approx(RECT)], "the off-limits list was not restored: %s" % s["rects"]
    assert s["layer"] == covered(RECT, s["cell_m"], s["occ_tiles"]), "the continued map's off_limits layer is not the rectangle's cells"
    assert "fenced room" in s["saved_maps"], s["saved_maps"]
    ok, refusal, _ = s["explore"]
    assert not ok and refusal == "REFUSAL_MAP_UNVERIFIED", "a start on the continued map: %s (as for any continued map: unverified)" % (s["explore"],)
