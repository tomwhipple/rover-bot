"""The surface and stuck layers on the bus, on the simulated twin (rover-bot#44, docs/2026-12-07-layers-on-the-bus.md).

The explorer drives `surfaces_lived` (a stiff lane, a deep patch and a 3 cm board: sim/worlds/surfaces_lived.xml) with the twin's
gyro, its first leg scripted (carpet, then into the deep patch, where it ends blocked: surface cells and a stuck mark are certain, no
retries), and a console-side client listens from before roverslam's first message and feeds every map message to the console's
`MapModel` (robo/console/mapmodel.py, no Qt), as test_map_bus.py does. Held to:

  * the model has `surface_gain` tiles along the driven path and `stuck` marks, and its cells are the mapper's own (`--map-dump`,
    written at the end from the mapper's layers): a surface cell is the saved byte as gain / 0.01 (the schema's unit), a stuck cell is 1
    where the saved byte is above 0;
  * occupancy is untouched by the new traffic: the model's occupancy tiles are the mapper's, cell for cell, as in test_map_bus.py;
  * the rules of the schema over the three layers together: the first message is full and describes the three layers, each
    incremental's base is the revision before it (one counter for the whole map), at most one revision a second, every message under
    32 KiB, tiles of every layer in messages that use them;
  * a message dropped from the stream (each incremental message in turn, replayed offline) is seen as a gap and healed by the next
    full message, for the layers too: the model ends equal to the stream's, all three layers;
  * a late client that asks for the whole map gets every layer, equal to the listener's model at that revision, and one that asks
    for the two layers alone gets those tiles alone.

Real time and rendered (CPU EGL): a few minutes. It shares the pytest-xdist group of the other live twin tests so that they run one at
a time. Skipped, saying why, when roverslam was built without OpenCV.
"""
import os
import pathlib
import struct
import subprocess
import sys
import threading
import time
import zlib
from typing import Any

import numpy as np
import pytest

import robo_v1_pb2 as pb

HERE = pathlib.Path(__file__).resolve().parent
SIM = HERE.parent
REPO = SIM.parent
sys.path.insert(0, str(SIM))
from keep_failed import kept_run  # noqa: E402,F401

if sys.platform != "linux":
    pytest.skip("roverslam is a Linux program (boot clock, flock): its tests run on Linux", allow_module_level=True)

pytestmark = pytest.mark.xdist_group("slam_live")

ROVERD = pathlib.Path(os.environ.get("ROVERD_BIN", REPO / "build/roverd/roverd"))
ROVERSLAM = pathlib.Path(os.environ.get("ROVERSLAM_BIN", REPO / "build/roverslam/roverslam"))
CORE_LIB = pathlib.Path(os.environ.get("ROVER_CORE_LIB", REPO / "build/librover_core.so"))
ROBOT = "rover"
LAYERS = ("occupancy", "surface_gain", "stuck")
DESCRIBED = LAYERS + ("off_limits",)  # a full map describes every layer there is: off_limits too (no rectangles here: no tiles of it)
START = (-0.3, 0.9, 180.0)   # facing west, 0.9 m of carpet east of the deep patch (x -2.0..-1.2, y 0.6..1.4); inside room A, where the scorer wants it
FIRST_LEG = "0,1.5"          # the first leg: 1.5 m ahead (the map's frame has x ahead of the start): carpet, then the patch, where it stalls
SIM_LIMIT_S = 40.0           # simulated seconds; the scripted leg has stalled and marked well before (about 15 s)
GAIN_LO, GAIN_HI = 0.02, 0.20


@pytest.fixture(scope="module")
def tools():
    for p in (ROVERD, ROVERSLAM, CORE_LIB):
        if not p.exists():
            pytest.fail("%s is not built (make sim-test builds roverd, roverslam and the firmware library)" % p)
    version = subprocess.run([str(ROVERSLAM), "--version"], check=True, capture_output=True, text=True).stdout
    if "opencv yes" not in version:
        pytest.skip("roverslam is built without OpenCV, so it has no camera front end: make opencv, then make roverslam")
    if "bus yes" not in version:
        pytest.fail("roverslam is built without the bus: %s" % version)
    pytest.importorskip("robo.bus", reason="robo-control's Python on PYTHONPATH (make sim-test sets it)")
    pytest.importorskip("robo.console.mapmodel", reason="robo-control's console model on PYTHONPATH")
    pytest.importorskip("mujoco")
    pytest.importorskip("PIL")
    import explore_run
    return explore_run


class LayersTap:
    """A console-side client: every map message, in arrival order, fed to the console's model; and a late client that asks."""

    def __init__(self):
        from robo.console.mapmodel import MapModel
        self.lock = threading.Lock()
        self.msgs = []
        self.model = MapModel()
        self.bus = None
        self.late = None
        self._thread = None
        self.endpoints = None

    def start(self, ns, endpoints):
        os.environ["ROBO_NS"] = ns
        from robo import bus as robo_bus
        self.endpoints = list(endpoints)
        self.bus = robo_bus.Bus(connect=self.endpoints, scouting=False, listen=[])
        self.bus.subscribe(robo_bus.map_tiles_key(ROBOT), self._on_tiles)
        self._thread = threading.Thread(target=self._ask_late, name="late-asker", daemon=True)
        self._thread.start()

    def _on_tiles(self, key, msg):
        with self.lock:
            self.msgs.append(msg)
            self.model.apply_tiles(msg)

    def _ask_late(self):
        """Once the stuck layer has a tile on the stream and the run has gone on for 1.5 s more, ask as a client that was not there
        (the run is short: the explorer has nowhere to go from the deep patch and ends a few seconds after its first mark)."""
        from robo import bus as robo_bus
        t0 = None
        while t0 is None or time.monotonic() - t0 < 0.3:
            time.sleep(0.2)
            with self.lock:
                if t0 is None and any(t.layer == "stuck" for m in self.msgs for t in m.tiles):
                    t0 = time.monotonic()
            if self.bus is None or getattr(self.bus, "_closed", False):
                return
        try:
            late = robo_bus.Bus(connect=self.endpoints, scouting=False, listen=[])
        except Exception as exc:
            self.late = ("error", repr(exc))
            return
        try:
            key = robo_bus.map_tiles_key(ROBOT)
            # A session that has only just opened has not discovered roverslam's queryable yet, and a query sent at once goes nowhere (seen:
            # roverslam counted one request of two). It has met roverslam when a map message reaches it: wait for that (the full map comes
            # every few seconds), then ask.
            heard = threading.Event()
            late.subscribe(key, lambda k, m: heard.set())
            assert heard.wait(20.0), "the late client heard no map message in 20 s"
            everything = late.request_all(key, pb.MapRequest(), pb.MapTiles, 3.0)
            time.sleep(1.1)   # (one answer a second)
            both = late.request_all(key, pb.MapRequest(layers=["surface_gain", "stuck"]), pb.MapTiles, 3.0)
            self.late = dict(both=both, everything=everything)
        finally:
            late.close()

    def close(self):
        if self._thread is not None:
            self._thread.join(timeout=40)
        if self.bus is not None:
            self.bus.close()


def read_layer_files(directory):
    """slam-replay's tile files of one layer (pi/slam/map_files.hpp): {(tx, ty): (revision, 64 x 64 int8)}."""
    out = {}
    for p in sorted(pathlib.Path(directory, "tiles").glob("t_*_*.bin")):
        raw = p.read_bytes()
        assert len(raw) == 4116, p
        tx, ty, rev = struct.unpack("<iiQ", raw[:16])
        assert struct.unpack("<I", raw[-4:])[0] == zlib.crc32(raw[:-4]), "bad CRC in %s" % p
        out[(tx, ty)] = (rev, np.frombuffer(raw[16:-4], dtype=np.int8).reshape(64, 64).copy())
    return out


def gain_to_wire(saved):
    """The saved byte (1..127 from gain_lo to gain_hi, 0 unknown) as the schema's surface_gain raw value: gain / 0.01, rounded."""
    out = np.zeros(saved.shape, dtype=np.uint8)
    pos = saved > 0
    gain = GAIN_LO + (saved[pos].astype(np.float64) - 1.0) / 126.0 * (GAIN_HI - GAIN_LO)
    out[pos] = np.floor(gain / 0.01 + 0.5).astype(np.uint8)
    return out


def layer_cells(model, layer):
    return {(tx, ty): cells for (lay, tx, ty), (_, cells) in model.tiles.items() if lay == layer}


def replay(msgs, drop=None):
    from robo.console.mapmodel import MapModel
    m = MapModel()
    saw_gap = False
    for x in msgs:
        if drop is not None and id(x) in drop:
            continue
        m.apply_tiles(x)
        saw_gap = saw_gap or m.needs_full
    return m, saw_gap


def same_layers(a, b):
    for layer in LAYERS:
        ca, cb = layer_cells(a, layer), layer_cells(b, layer)
        if ca.keys() != cb.keys() or not all(np.array_equal(ca[k], cb[k]) for k in ca):
            return False
    return True


def sets_of(msgs):
    out: list[Any] = []
    for m in msgs:
        key = (m.revision, m.base_revision, m.full)
        if out and out[-1][0] == key and (m.part or 1) > (out[-1][1][-1].part or 1):
            out[-1][1].append(m)
        else:
            out.append((key, [m]))
    return [(k[0], k[1], k[2], parts) for k, parts in out]


def test_layers_on_the_bus(tools, tmp_path, kept_run):
    kept_run.add(tmp_path)
    from robo import slam
    # One run, no retries: the explorer's FIRST leg is scripted (--explore-first-leg: west, from 0.7 m of carpet into the deep patch), so the
    # rover drives carpet (surface cells) and then stalls on the patch at the cap (the leg ends blocked, through the explorer's own give-up
    # code: a stuck mark). Where the planner goes after that is not asserted.
    tap = LayersTap()
    name = "layers"
    res = tools.run_explore(name, tmp_path, world="surfaces_lived", start=START, roverd=str(ROVERD), roverslam=str(ROVERSLAM), lib=str(CORE_LIB),
                            sim_limit_s=SIM_LIMIT_S, wall_limit_s=1500.0, sensors="gyro", tap=tap, quiet=True,
                            slam_extra=("--explore-first-leg", FIRST_LEG))
    out = tmp_path / name
    log = (out / "roverslam.log").read_text()
    assert res["slam_exit"] == 0, log[-3000:]
    msgs = tap.msgs
    assert msgs, "no map message reached the console's client"

    # -- the rules of the schema over the three layers together
    sets = sets_of(msgs)
    assert len(sets) >= 5, "only %d map revisions reached the bus" % len(sets)
    assert msgs[0].full and msgs[0].base_revision == 0
    assert [s.name for s in msgs[0].layers] == list(DESCRIBED), "a full map describes occupancy, surface_gain, stuck and off_limits"
    for name in LAYERS:
        assert slam.layer_spec(name) in list(msgs[0].layers), "the %s spec is not robo-control's" % name
    off_spec = pb.LayerSpec(name="off_limits", type=pb.CELL_UINT8, scale=1.0, unit="")
    assert off_spec in list(msgs[0].layers), "the off_limits spec is not the schema's"
    try:
        assert slam.layer_spec("off_limits") == off_spec, "the off_limits spec is not robo-control's"
    except KeyError:
        pass  # (a robo-control from before the off-limits layer, robo-control#98: the schema's comment is the reference)
    held = 0
    for rev, base, full, parts in sets:
        n = parts[0].parts or 1
        assert [p.part for p in parts] == list(range(1, n + 1))
        for p in parts:
            assert p.ByteSize() <= slam.MAX_MESSAGE_BYTES and len(p.tiles) <= 7 and p.compression == pb.TILE_NONE
            used = {t.layer for t in p.tiles}
            described = {s.name for s in p.layers}
            assert used <= described, "a tile of a layer the message does not describe: %s" % (used - described)
            assert described == set(DESCRIBED) if full else described == used
            for t in p.tiles:
                assert len(t.cells) == 4096
        assert base == 0 if full else base == held, "revision %d has base %d, the consumer holds %d" % (rev, base, held)
        held = rev
    inc = [(p[0].header.source_time_ns, rev) for rev, base, full, p in sets if not full]
    gaps = [(b - a) / 1e9 for (a, _), (b, _) in zip(inc, inc[1:])][:-1]
    assert not gaps or min(gaps) >= 0.9, "incremental revisions %.2f s apart" % min(gaps)
    assert "map_tile_drops = 0" in log and "map_put_failures = 0" in log and "map_batches_deferred = 0" in log, log[-3000:]

    # -- the layers the stream carried
    kinds = {name: sum(1 for m in msgs for t in m.tiles if t.layer == name) for name in LAYERS}
    inc_kinds = {name: sum(1 for m in msgs if not m.full for t in m.tiles if t.layer == name) for name in LAYERS}
    print("\ntiles sent by layer (all messages): %s; in incremental ones: %s" % (kinds, inc_kinds))
    assert all(v > 0 for v in kinds.values()) and inc_kinds["surface_gain"] > 0, "a layer never reached the bus: %s" % kinds

    # -- the model's cells are the mapper's own (the dump at the end)
    dump = out / "map"
    live = {"occupancy": read_layer_files(dump), "surface_gain": read_layer_files(dump / "surface"), "stuck": read_layer_files(dump / "stuck")}
    model = tap.model
    occ = layer_cells(model, "occupancy")
    assert occ.keys() == live["occupancy"].keys(), "occupancy tiles: the mapper has %s, the console %s" % (sorted(live["occupancy"]), sorted(occ))
    assert all(np.array_equal(occ[k], live["occupancy"][k][1]) for k in occ), "occupancy: the console's cells differ from the mapper's"
    surf = layer_cells(model, "surface_gain")
    assert surf.keys() == live["surface_gain"].keys(), "surface tiles: the mapper has %s, the console %s" % (sorted(live["surface_gain"]), sorted(surf))
    assert all(surf[k].dtype == np.uint8 and np.array_equal(surf[k], gain_to_wire(live["surface_gain"][k][1])) for k in surf), \
        "surface: the console's cells are not the saved bytes as gain / 0.01"
    stuck = layer_cells(model, "stuck")
    assert stuck.keys() == live["stuck"].keys(), "stuck tiles: the mapper has %s, the console %s" % (sorted(live["stuck"]), sorted(stuck))
    assert all(np.array_equal(stuck[k], (live["stuck"][k][1] > 0).astype(np.uint8)) for k in stuck), "stuck: the console's marks are not the mapper's"
    known = sum(int((c > 0).sum()) for c in surf.values())
    marks = sum(int((c > 0).sum()) for c in stuck.values())
    values = np.concatenate([c[c > 0] for c in surf.values()]) if known else np.zeros(0, dtype=np.uint8)
    lo, hi = (int(np.min(values)), int(np.max(values))) if known else (0, 0)
    print("the console's model: %d occupancy tiles, %d surface tiles (%d known cells, gain %.2f to %.2f m/s/V), %d stuck tiles (%d cells marked); revision %d"
          % (len(occ), len(surf), known, lo * 0.01, hi * 0.01, len(stuck), marks, model.revision))
    assert known > 20,"the surface layer has %d known cells along the driven path" % known
    assert marks > 0, "no stuck mark reached the console (the run saw no stuck leg: %s)" % log[-1500:]
    assert model.revision == sets[-1][0]

    # -- a dropped message is a gap for every layer, and the next full message heals it
    first_full = next(i for i, s in enumerate(sets) if s[2])
    tested = healed = 0
    for idx in range(first_full + 1, len(sets) - 1):
        rev, base, full, parts = sets[idx]
        if full or not any(s[2] for s in sets[idx + 1:]):
            continue
        dropped = {id(p) for p in parts}
        ref, _ = replay(msgs)
        got, saw_gap = replay(msgs, dropped)
        if not sets[idx + 1][2]:
            assert saw_gap, "dropping revision %d was not seen as a gap" % rev
        assert same_layers(got, ref), "after dropping revision %d the model never matched the stream's again (all three layers)" % rev
        tested += 1
        # did the drop touch a layer other than occupancy? then the full map healed that layer
        healed += any(t.layer != "occupancy" for p in parts for t in p.tiles)
    print("dropped messages: %d incremental revisions dropped in turn, %d of them with a surface or stuck tile; every one healed, all three layers" % (tested, healed))
    assert tested >= 3 and healed >= 1

    # -- a client that was not there
    late = tap.late
    assert isinstance(late, dict), "the late client did not run: %r" % (late,)
    both, everything = late["both"], late["everything"]
    assert both and everything, "a request was not answered (everything %d messages, the two layers %d; roverslam counted: %s)" % (
        len(everything), len(both), [ln.strip() for ln in log.splitlines() if ln.strip().startswith(("map_request", "map_answer"))])
    assert all(m.full for m in both + everything)
    from robo.console.mapmodel import MapModel
    only = MapModel()
    for m in both:
        only.apply_tiles(m)
    assert {k[0] for k in only.tiles} <= {"surface_gain", "stuck"} and only.tiles, "a request for two layers brought %s" % {k[0] for k in only.tiles}
    assert all({s.name for s in m.layers} == {"surface_gain", "stuck"} for m in both)
    ref, _ = replay([m for m in msgs if m.revision <= both[0].revision])
    for layer in ("surface_gain", "stuck"):
        a, b = layer_cells(only, layer), layer_cells(ref, layer)
        assert a.keys() == b.keys() and all(np.array_equal(a[k], b[k]) for k in a), "the %s layer answer is not the listener's at revision %d" % (layer, both[0].revision)
    allm = MapModel()
    for m in everything:
        allm.apply_tiles(m)
    ref2, _ = replay([m for m in msgs if m.revision <= everything[0].revision])
    assert same_layers(allm, ref2), "the whole-map answer is not the listener's at revision %d" % everything[0].revision
    print("late client: the two layers alone at revision %d (%d message(s)), the whole map at revision %d (%d message(s), %d bytes)"
          % (both[0].revision, len(both), everything[0].revision, len(everything), sum(m.ByteSize() for m in everything)))

    # -- what it cost on the wire
    span = (msgs[-1].header.source_time_ns - msgs[0].header.source_time_ns) / 1e9
    nbytes = sum(m.ByteSize() for m in msgs)
    by_layer = {name: sum(len(t.cells) for m in msgs for t in m.tiles if t.layer == name) for name in LAYERS}
    print("bytes on the bus: %d messages, %d bytes over %.1f s = %.1f KB/s (cells by layer: %s)" % (len(msgs), nbytes, span, nbytes / span / 1024, by_layer))
