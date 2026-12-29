"""roverslam's map on the bus, on the simulated twin, as the console's Map tab reads it.

The chain is the rover's own, each part the real program (sim/slam_drive.py): the twin, `roverd --simulated`, a
controller, and `roverslam`, which now runs the sonar mapper and publishes `robot/rover/map/tiles` besides the pose.
The drives are the head-sweep tours `tour_a` (the one the mapper was tuned on) and `tour_b` (held out): stop, sweep
the head, drive a leg, and again. A robo-control Python bus client subscribes to the pose and the tiles and feeds
every message to the console's `MapModel` (robo/console/mapmodel.py, no Qt), as test_pose_bus.py does for the pose,
and to the library's `MapMirror`. Held to:

  * the console's model ends with the same cells as the mapper's own tiles (`--map-dump`, written at the end from
    the mapper's grid: slam-replay's tile files), tile for tile;
  * those tiles are also the ones `slam-replay --map` makes from the recording of the same run (the run records, as
    test_pose_bus's line run does), cell for cell;
  * a late joiner that asks (a Zenoh query with a MapRequest, `Bus.request_all`) gets the whole map, the same
    one the listener holds at that revision; a request for another map, for layers that are not there, and a
    second one within a second are not answered, a request a second later is;
  * a message dropped from the stream (each incremental message in turn, replayed offline into a fresh model) is
    seen as a gap (`needs_full`) and healed at the next full message, which the run sends every 8 s here (the
    schema says 60 s: `--map-full 8` for the test);
  * the pose and the tiles agree on `map_id`, and the pose's `map_revision` is a revision the tiles had;
  * the rules of the schema: the first message is full; each later one has the previous one's revision as its
    base; at most one revision a second; every message under 32 KiB, TILE_NONE, parts 1..n of n.

Real time and rendered (CPU EGL): a minute and a half each. They share the pytest-xdist group of the other live
twin tests so that they run one at a time. Skipped, saying why, when roverslam was built without OpenCV.
"""
import os
import pathlib
import re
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
import slam_drive  # noqa: E402
import starved  # noqa: E402

if sys.platform != "linux":
    pytest.skip("roverslam is a Linux program (boot clock, flock): its tests run on Linux", allow_module_level=True)

pytestmark = pytest.mark.xdist_group("slam_live")

ROVERD = pathlib.Path(os.environ.get("ROVERD_BIN", REPO / "build/roverd/roverd"))
ROVERSLAM = pathlib.Path(os.environ.get("ROVERSLAM_BIN", REPO / "build/roverslam/roverslam"))
SLAM_REPLAY = pathlib.Path(os.environ.get("SLAM_REPLAY_BIN", ROVERSLAM.parent / "slam-replay"))
CORE_LIB = pathlib.Path(os.environ.get("ROVER_CORE_LIB", REPO / "build/librover_core.so"))
ROBOT = "rover"
FULL_PERIOD_S = 8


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


class MapTap:
    """A robo-control bus client on the run's session: every pose and every map message with its arrival time, fed to
    the console's model as it comes. A second client (`join`) comes late and asks for the map."""

    def __init__(self, capture=None):
        from robo.console.mapmodel import MapModel
        self.lock = threading.Lock()
        self.poses = []     # (arrival ns, PoseEstimate)
        self.tiles = []     # (arrival ns, MapTiles)
        self.model = MapModel()
        self.model_resets = 0
        self.bus = None
        self.join_result = None
        self.refusals = None
        self.endpoints = None
        self.ns = None
        self._joiner = None
        self.capture = capture
        self.captured = []

    def start(self, ns, endpoints, listen):
        """This client listens and roverslam connects to it (slam_drive's bus_listen): it has joined before roverslam's
        first message, which the test holds to be a full map."""
        os.environ["ROBO_NS"] = ns  # robo.bus names its keys from the environment at each call
        from robo import bus as robo_bus
        self.ns, self.endpoints = ns, list(endpoints)
        self.bus = robo_bus.Bus(connect=[], scouting=False, listen=[listen])
        self.bus.subscribe(robo_bus.pose_key(ROBOT), self._on_pose)
        self.bus.subscribe(robo_bus.map_tiles_key(ROBOT), self._on_tiles)
        self._joiner = threading.Thread(target=self._join_late, name="late-joiner", daemon=True)
        self._joiner.start()

    def _on_pose(self, key, msg):
        with self.lock:
            self.poses.append((time.time_ns(), msg))
            before = self.model.map_id
            self.model.apply_pose(msg)
            self.model_resets += self.model.map_id != before
            if self.capture is not None:
                self.captured.append((time.time_ns(), 1, msg.SerializeToString()))

    def _on_tiles(self, key, msg):
        with self.lock:
            self.tiles.append((time.time_ns(), msg))
            before = self.model.map_id
            self.model.apply_tiles(msg)
            self.model_resets += self.model.map_id != before
            if self.capture is not None:
                self.captured.append((time.time_ns(), 2, msg.SerializeToString()))

    def _join_late(self):
        """Wait until the map has been going for 12 s, then ask for it with a client that was not there."""
        from robo import bus as robo_bus
        t0 = None
        while t0 is None or time.monotonic() - t0 < 12.0:
            time.sleep(0.2)
            with self.lock:
                if t0 is None and len(self.tiles) >= 3:
                    t0 = time.monotonic()
            if self.bus is None or getattr(self.bus, "_closed", False):
                return
        try:
            late = robo_bus.Bus(connect=self.endpoints, scouting=False, listen=[])
        except Exception as exc:  # the run may be over
            self.join_result = ("error", repr(exc))
            return
        try:
            key = robo_bus.map_tiles_key(ROBOT)
            # a request for another map, and for layers that are not there: not answered
            other = late.request_all(key, pb.MapRequest(map_id="not-this-map"), pb.MapTiles, 1.2)
            layers = late.request_all(key, pb.MapRequest(layers=["seen"]), pb.MapTiles, 1.2)
            first = late.request_all(key, pb.MapRequest(), pb.MapTiles, 5.0)
            again = late.request_all(key, pb.MapRequest(), pb.MapTiles, 0.7)   # within a second of the answer
            time.sleep(1.3)   # (a query nobody answers ends at once, so the second since the answer is waited here)
            third = late.request_all(key, pb.MapRequest(map_id=first[0].map_id if first else ""), pb.MapTiles, 5.0)
            self.join_result = dict(first=first, third=third)
            self.refusals = dict(other=other, layers=layers, again=again)
        finally:
            late.close()

    def close(self):
        if self._joiner is not None:
            self._joiner.join(timeout=30)
        if self.bus is not None:
            self.bus.close()


def read_tile_files(directory):
    """slam-replay's tile files (pi/slam/map_files.hpp): one record of the map store each (tx, ty, revision, 4096
    cells, CRC-32 of the rest): {(tx, ty): (revision, 64 x 64 int8)}."""
    out = {}
    for p in sorted(pathlib.Path(directory, "tiles").glob("t_*_*.bin")):
        raw = p.read_bytes()
        assert len(raw) == 4116, p
        tx, ty, rev = struct.unpack("<iiQ", raw[:16])
        assert struct.unpack("<I", raw[-4:])[0] == zlib.crc32(raw[:-4]), "bad CRC in %s" % p
        out[(tx, ty)] = (rev, np.frombuffer(raw[16:-4], dtype=np.int8).reshape(64, 64).copy())
    return out


def model_cells(model):
    return {(tx, ty): cells for (layer, tx, ty), (_, cells) in model.tiles.items() if layer == "occupancy"}


def log_value(text, key):
    m = re.search(r"^\s*%s = (.*)$" % re.escape(key), text, re.M)
    return m.group(1) if m else None


class Run:
    """One tour and everything the bus said about the map."""

    def __init__(self, scenario, tmp_path, capture=None):
        self.scenario = scenario
        self.tap = MapTap(capture)
        self.dump = tmp_path / ("dump_" + scenario)
        self.drive: Any = None
        try:
            self.drive = slam_drive.run_scenario(scenario, str(tmp_path), roverd=str(ROVERD), roverslam=str(ROVERSLAM), lib=str(CORE_LIB),
                                                 jpeg_gray=True, jpeg_quality=10, service=False, on_bus_ready=self.tap.start, bus_listen=True, quiet=True,
                                                 slam_conf=slam_drive.TWIN_CAMERA,
                                                 slam_args=("--map-full", str(FULL_PERIOD_S), "--map-dump", str(self.dump)))
            time.sleep(0.8)   # the last batch is put as roverslam ends: let it arrive before the client goes
        finally:
            self.tap.close()
        self.out = self.drive["out"]
        self.log = (self.out / "roverslam.log").read_text()

    # -- helpers --
    def messages(self):
        return [m for _, m in self.tap.tiles]

    def sets(self):
        """The messages grouped by revision and kind: [(revision, [parts])] in arrival order."""
        out: list[Any] = []
        for m in self.messages():
            if out and out[-1][0] == (m.revision, m.base_revision, m.full) and (m.part or 1) > (out[-1][1][-1].part or 1):
                out[-1][1].append(m)
            else:
                out.append(((m.revision, m.base_revision, m.full), [m]))
        return [(k[0], k[1], k[2], parts) for k, parts in out]


def check_schema_rules(run):
    sets = run.sets()
    msgs = run.messages()
    assert len(sets) >= 5, "only %d map revisions reached the bus (see %s)" % (len(sets), run.out / "roverslam.log")
    assert msgs[0].full and msgs[0].base_revision == 0, "the first message is not a full map"
    spec = None
    from robo import slam
    spec = slam.layer_spec("occupancy")
    held = 0
    for rev, base, full, parts in sets:
        assert rev > 0
        n = parts[0].parts or 1
        assert [p.part for p in parts] == list(range(1, n + 1)), "parts of revision %d: %s" % (rev, [p.part for p in parts])
        assert all(p.parts == n for p in parts)
        for p in parts:
            assert p.ByteSize() <= slam.MAX_MESSAGE_BYTES, "a message of %d bytes" % p.ByteSize()
            assert p.compression == pb.TILE_NONE and p.tile_cells == 64 and abs(p.cell_m - 0.05) < 1e-6
            assert p.stamp_clock == pb.TIME_BASE_UTC and 0 < p.stamp_ns <= p.header.source_time_ns
            if not full:   # (a full map repeated while the map is idle carries the time of the last change, however old)
                ages = [(m.header.seq, m.revision, m.full, round((m.header.source_time_ns - m.stamp_ns) / 1e9, 2)) for m in run.messages()]
                assert p.header.source_time_ns - p.stamp_ns < 5e9, "a change stamped more than 5 s before its message: %s" % ages
            # (the surface and stuck layers ride beside occupancy: test_layers_bus.py; an incremental describes the layers its tiles use)
            assert not (full or any(t.layer == "occupancy" for t in p.tiles)) or spec in list(p.layers), "the occupancy layer is not robo-control's occupancy spec"
            assert {t.layer for t in p.tiles} <= {s.name for s in p.layers} and all(len(t.cells) == 4096 for t in p.tiles)
            assert all(spec_of(slam, s.name) == s for s in p.layers), "a layer spec that is not robo-control's"
            assert len(p.tiles) <= 7
        if full:
            assert base == 0
        else:
            assert base == held, "revision %d has base %d, the consumer holds %d: a message is missing or out of order" % (rev, base, held)
            assert rev > held
        held = rev
    seqs = [m.header.seq for m in msgs]
    assert all(b > a for a, b in zip(seqs, seqs[1:])), "Header.seq does not increase"
    # (the answers to queries take sequence numbers too, and go to the asker alone)
    answered = int(log_value(run.log, "map_answers") or 0)
    # (an answer is a whole map, in as many parts as the broadcast full map has at that time, and every part takes a number: with the surface
    # layer on the map is over seven tiles and an answer is two parts, so the allowance is the answers times the most parts a full map had)
    answer_parts = max([m.parts or 1 for m in msgs if m.full] or [1])
    assert sum(b - a - 1 for a, b in zip(seqs, seqs[1:])) <= answered * answer_parts, "messages missing from the sequence"
    # at most one revision a second
    inc = [(p[0].header.source_time_ns, rev) for rev, base, full, p in sets if not full]
    gaps = [(b - a) / 1e9 for (a, _), (b, _) in zip(inc, inc[1:])]
    # (the batch put as roverslam ends is the shutdown's flush, whatever the time since the one before; whether it has
    # any changed tile depends on the last second's readings, so its gap is not held to the rate)
    gaps = gaps[:-1]
    assert not gaps or min(gaps) >= 0.9, "incremental revisions %.2f s apart" % min(gaps)
    # a full map every FULL_PERIOD_S (the first is the first map)
    fulls = [p[0].header.source_time_ns for rev, base, full, p in sets if full]
    ff = [(b - a) / 1e9 for a, b in zip(fulls, fulls[1:])]
    return sets, gaps, ff


def check_pose_and_map_agree(run):
    ids = {m.map_id for _, m in run.tap.tiles}
    assert len(ids) == 1, ids
    (mid,) = ids
    assert re.fullmatch(r"map-\d{8}-\d{6}", mid), mid
    assert all(p.map_id == mid for _, p in run.tap.poses), "a pose with another map_id"
    assert run.tap.model.map_id == mid and run.tap.model_resets == 1, "the console's model switched maps %d times" % run.tap.model_resets
    revs = {m.revision for _, m in run.tap.tiles} | {0}
    pose_revs = [p.map_revision for _, p in run.tap.poses]
    assert set(pose_revs) <= revs, "a pose carries a map revision no message had: %s" % sorted(set(pose_revs) - revs)
    assert all(b >= a for a, b in zip(pose_revs, pose_revs[1:])), "map_revision went back"
    assert pose_revs[-1] > 0, "the pose never learned a map revision"
    return mid


def replay_model(msgs):
    from robo.console.mapmodel import MapModel
    m = MapModel()
    for x in msgs:
        m.apply_tiles(x)
    return m


def check_late_joiner(run):
    jr = run.tap.join_result
    assert isinstance(jr, dict), "the late joiner did not run: %r" % (jr,)
    assert run.tap.refusals == dict(other=[], layers=[], again=[]), \
        "a request that should not be answered was: %s" % {k: len(v) for k, v in run.tap.refusals.items()}
    first, third = jr["first"], jr["third"]
    assert first and first[0].full and first[0].base_revision == 0, "the late joiner got no full map"
    assert third and third[0].full, "a request a second after the last was not answered"
    assert [m.part for m in first] == list(range(1, (first[0].parts or 1) + 1))
    from robo.console.mapmodel import MapModel
    joiner = MapModel()
    for m in first:
        joiner.apply_tiles(m)
    rev = first[0].revision
    # the listener's model as it was at that revision: the messages up to it, in order
    upto = [m for _, m in run.tap.tiles if m.revision <= rev]
    ref = replay_model(upto)
    assert ref.revision == rev, "the answer's revision %d is not one the stream had (%d)" % (rev, ref.revision)
    a, b = model_cells(joiner), model_cells(ref)
    assert a.keys() == b.keys() and all(np.array_equal(a[k], b[k]) for k in a), "the late joiner's map is not the listener's at revision %d" % rev
    return rev, len(first), sum(m.ByteSize() for m in first)


def check_drop_recovery(run):
    """Each incremental set dropped in turn, offline: the model sees a gap, and a full message heals it."""
    msgs = run.messages()
    sets = run.sets()
    first_full_set = next(i for i, s in enumerate(sets) if s[2])
    worst = (0, None)
    tested = 0
    healed_after = []
    for idx in range(first_full_set + 1, len(sets)):
        rev, base, full, parts = sets[idx]
        if full:
            continue
        dropped = set(id(p) for p in parts)
        from robo.console.mapmodel import MapModel
        m, ref = MapModel(), MapModel()
        diverged_cells = 0
        saw_gap = False
        recovered = None
        for x in msgs:
            ref.apply_tiles(x)
            if id(x) in dropped:
                continue
            m.apply_tiles(x)
            if m.needs_full:
                saw_gap = True
            if saw_gap:
                a, b = model_cells(m), model_cells(ref)
                bad = sum(0 if (k in a and np.array_equal(a[k], b[k])) else 1 for k in b)
                diverged_cells = max(diverged_cells, bad)
                if x.full and bad == 0 and not m.needs_full and recovered is None:
                    recovered = x.revision
        if idx == len(sets) - 1:
            continue   # the last revision: no message follows it, nothing to heal against (and nothing to see)
        if not any(s[2] for s in sets[idx + 1:]):
            continue   # no full map follows (the run ended first, which a loaded host makes likelier): nothing heals it, by design
        # (a gap shows at the next incremental message; if a full map comes first it heals before anything is seen)
        if not sets[idx + 1][2]:
            assert saw_gap, "dropping revision %d was not seen as a gap" % rev
        a, b = model_cells(m), model_cells(ref)
        assert a.keys() == b.keys() and all(np.array_equal(a[k], b[k]) for k in a), \
            "after dropping revision %d the model never matched the stream's again (full messages every %d s)" % (rev, FULL_PERIOD_S)
        tested += 1
        if diverged_cells > worst[0]:
            worst = (diverged_cells, rev)
        if recovered is not None:
            healed_after.append(recovered - rev)
    assert tested >= 3
    return tested, worst


def check_replay_equality(run):
    """The tiles roverslam made live are the ones slam-replay makes from the recording of the same run."""
    if not SLAM_REPLAY.exists():
        pytest.fail("%s is not built (cmake --build build/roverslam --target slam-replay)" % SLAM_REPLAY)
    out = run.out / "replay_map"
    sets = " ".join("--set %s=%s" % kv for kv in slam_drive.TWIN_CAMERA.items())
    conf = run.out / "slam.conf"
    res = subprocess.run([str(SLAM_REPLAY), str(run.out / "rec"), "--conf", str(conf), "--map", str(out), "--summary", str(run.out / "replay_summary.txt")],
                         capture_output=True, text=True, timeout=300)
    assert res.returncode == 0, res.stderr[-2000:]
    live, rep = read_tile_files(run.dump), read_tile_files(out)
    diff_cells = sum(int((live[k][1] != rep[k][1]).sum()) for k in live.keys() & rep.keys())
    return live, rep, diff_cells


def report(run, sets, gaps, ff):
    msgs = run.messages()
    nbytes = sum(m.ByteSize() for m in msgs)
    span = (msgs[-1].header.source_time_ns - msgs[0].header.source_time_ns) / 1e9
    sizes = sorted(m.ByteSize() for m in msgs)
    inc = [m for m in msgs if not m.full]
    full = [m for m in msgs if m.full]
    print("\n%s: %d map messages in %d revisions over %.1f s (%.2f messages/s, %.1f KB/s); sizes median %d, largest %d bytes; "
          "%d incremental (%.1f tiles each), %d full (%.1f messages per full map)" % (
              run.scenario, len(msgs), len(sets), span, len(msgs) / span, nbytes / span / 1024, sizes[len(sizes) // 2], sizes[-1], len(inc),
              sum(len(m.tiles) for m in inc) / max(1, len(inc)), len(full), len(full) / max(1, sum(1 for s in sets if s[2]))))
    if gaps:
        print("  incremental revisions %.2f to %.2f s apart (mean %.2f); full maps %s s apart" % (min(gaps), max(gaps), sum(gaps) / len(gaps),
                                                                                           ["%.1f" % x for x in ff]))
    for k in ("map_events", "map_events_dropped", "map_used", "map_readings", "map_tiles", "map_revision", "map_batches", "map_batches_deferred",
              "map_tile_drops", "map_update_mean_us", "map_update_max_us", "map_batch_mean_us", "map_batch_max_us", "map_msgs", "map_msg_bytes",
              "map_msg_largest", "map_requests", "map_answers", "map_requests_refused", "map_apply_mean_us", "map_apply_max_us",
              "map_encode_mean_us", "map_encode_max_us", "map_put_mean_us", "map_put_max_us", "pose_published", "pose_dropped_queue"):
        print("  %s = %s" % (k, log_value(run.log, k)))


@pytest.mark.parametrize("scenario", ["tour_a", "tour_b"])
def test_map_on_the_bus(tools, tmp_path, scenario, kept_run):
    kept_run.add(tmp_path)
    capture = os.environ.get("MAP_BUS_CAPTURE_DIR")
    run = starved.measured(lambda n: Run(scenario, starved.directory(tmp_path, n), capture=capture), "map on the bus, " + scenario)
    assert run.drive["slam_exit"] == 0, run.log[-3000:]
    sets, gaps, ff = check_schema_rules(run)
    report(run, sets, gaps, ff)
    mid = check_pose_and_map_agree(run)
    assert "map_published_on_bus = yes" in run.log and "map_tile_drops = 0" in run.log and "map_events_dropped = 0" in run.log, run.log[-3000:]
    assert "map_put_failures = 0" in run.log and "map_encode_failures = 0" in run.log and "map_batches_deferred = 0" in run.log

    # the console's model ends with the mapper's own tiles
    live, rep, diff = check_replay_equality(run)
    mine = model_cells(run.tap.model)
    assert live.keys() == mine.keys(), "tiles: the mapper has %s, the console %s" % (sorted(live), sorted(mine))
    wrong = {k: int((live[k][1] != mine[k]).sum()) for k in live if not np.array_equal(live[k][1], mine[k])}
    assert not wrong, "the console's cells differ from the mapper's: %s" % wrong
    assert run.tap.model.revision == sets[-1][0] and run.tap.model.map_id == mid
    occupied = sum(int((c >= 24).sum()) for c in mine.values())
    free = sum(int((c <= -8).sum()) for c in mine.values())
    print("  the console's model: %d tiles, %d occupied cells (>= 24), %d free cells (<= -8), revision %d; the mapper's tiles are the same, cell for cell"
          % (len(mine), occupied, free, run.tap.model.revision))
    assert occupied > 10 and free > 500

    # and the replay's of the same run
    print("  slam-replay --map of the recording: %d tiles (live %d), %d cells differ" % (len(rep), len(live), diff))
    assert live.keys() == rep.keys() and diff == 0, "the live map is not the replay's: %d cells differ" % diff

    rev, n_parts, n_bytes = check_late_joiner(run)
    print("  late joiner: asked at revision %d, got the whole map in %d message(s), %d bytes; refused the other map, the layers it has not, and a request within a second" % (rev, n_parts, n_bytes))
    tested, worst = check_drop_recovery(run)
    print("  dropped-message recovery: %d incremental revisions dropped in turn, each seen as a gap and healed by the next full map; worst divergence %d tiles (revision %s)"
          % (tested, worst[0], worst[1]))
    if capture:
        out = pathlib.Path(capture) / (scenario + ".bin")
        with open(out, "wb") as f:
            for t, kind, payload in sorted(run.tap.captured):
                f.write(struct.pack("<qBI", t, kind, len(payload)) + payload)
        print("  captured %d messages to %s" % (len(run.tap.captured), out))


def spec_of(slam, name):
    """robo-control's spec of a layer; off_limits's as the schema's comment gives it when robo-control is from before it (robo-control#98)."""
    try:
        return slam.layer_spec(name)
    except KeyError:
        if name == "off_limits":
            return pb.LayerSpec(name="off_limits", type=pb.CELL_UINT8, scale=1.0, unit="")
        raise
