"""roverslam's record on the bus (rec/*, pi/slam/rec_publish.hpp, rover-bot#163), against the recording it writes beside it.

The chain is the rover's own (sim/slam_drive.py): the twin and its MJPEG camera (numbered as rovercam numbers its frames:
X-Frame-Seq, X-Stream-Id), `roverd --simulated`, a controller, and `roverslam --record DIR`, which writes the whole
process's recording and publishes its record. A robo-control bus client listens before roverslam starts (it has joined
before the first message) and keeps every rec/ message. Then

  * the rec/events batches in seq order, their records concatenated, are DIR/events.bin byte for byte;
  * the rec/frames rows are DIR/frames.idx row for row (times, size), each CRC the frame's in frames.bin, each seq the
    camera's (rising, from the twin's stream), and the pan the fusion used is there for nearly every frame;
  * the rec/table/odom rows are DIR/odom.csv line for line, its header line as `columns`;
  * Header.stream is one value on every topic and Header.seq has no gap;
  * the client drops a gap of rec/events, rec/table/odom and pose (GAP) and gets it back from roverslam's ring with rec/replay,
    robo-control's logger catch-up (robo/logger/catchup.py) keeping the books: no hole; rec/status says what the ring holds;
    a stream the ring does not know is answered with known_stream false (pi/slam/rec_ring.hpp).

It prints what the record cost (roverslam's own line: bytes a second per topic and the publishing thread's CPU), to be
compared with the design's 24 KB/s (robo-control docs/recording.md). Real time and rendered: about 15 s.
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

import pytest

HERE = pathlib.Path(__file__).resolve().parent
SIM = HERE.parent
REPO = SIM.parent
sys.path.insert(0, str(SIM))
import keep_failed  # noqa: E402
import slam_drive  # noqa: E402

if sys.platform != "linux":
    pytest.skip("roverslam is a Linux program (boot clock, flock): its tests run on Linux", allow_module_level=True)

pytestmark = pytest.mark.xdist_group("slam_live")

ROVERD = pathlib.Path(os.environ.get("ROVERD_BIN", REPO / "build/roverd/roverd"))
ROVERSLAM = pathlib.Path(os.environ.get("ROVERSLAM_BIN", REPO / "build/roverslam/roverslam"))
CORE_LIB = pathlib.Path(os.environ.get("ROVER_CORE_LIB", REPO / "build/librover_core.so"))
ROBOT = "rover"
TABLES = ("odom", "explore-trace", "explore-decisions", "home", "home-fixes", "corrections")


# The gap the tap makes (as a Wi-Fi drop would): these messages are dropped as they arrive, and robo-control's logger catch-up
# (robo/logger/catchup.py) must get every one of them back from roverslam's ring with rec/replay (rec_ring.hpp), with no hole.
GAP = {"rec/events": (21, 45), "rec/table/odom": (3, 4), "pose": (40, 75)}


class RecTap:
    """A robo-control bus client that listens (roverslam connects to it) and keeps every rec/ message and the pose. It drops the
    GAP's messages and catches up on them as the lab's logger does: robo-control's CatchUp keeps the books (holes from seq jumps
    and rec/status), and its queries go to rec/replay on a thread of the tap's own, one at a time."""

    def __init__(self):
        self.rx = []
        self.lock = threading.Lock()
        self.bus: Any = None
        self.catchup: Any = None
        self.dropped = 0
        self.statuses = []
        self.replies = []
        self.other_stream: Any = None
        self._stop = threading.Event()
        self._thread = None

    def start(self, ns, endpoints, listen):
        os.environ["ROBO_NS"] = ns  # robo.bus names its keys from the environment at each call
        from robo import bus as robo_bus
        from robo.logger.catchup import CatchUp
        self.catchup = CatchUp(requester="rover-bot test_rec_bus")
        self.bus = robo_bus.Bus(connect=[], scouting=False, listen=[listen])
        keys = [robo_bus.rec_events_key(ROBOT), robo_bus.rec_frames_key(ROBOT), robo_bus.rec_run_key(ROBOT)]
        keys += [robo_bus.rec_table_key(ROBOT, t) for t in TABLES]
        keys += [robo_bus.rec_status_key(ROBOT), robo_bus.robot_key(ROBOT, "pose")]
        for k in keys:
            self.bus.subscribe(k, self._on)
        self._thread = threading.Thread(target=self._chase, name="rec-tap-chase", daemon=True)
        self._thread.start()

    @staticmethod
    def _topic(key):
        return str(key).split("/robot/" + ROBOT + "/", 1)[1]

    def _on(self, key, msg):
        topic = self._topic(key)
        now = time.time_ns()
        with self.lock:
            if topic == "rec/status":
                self.statuses.append(msg)
                self.catchup.on_status(ROBOT, msg, now)
                return
            lo, hi = GAP.get(topic, (0, -1))
            if lo <= msg.header.seq <= hi:
                self.dropped += 1
                return
            if self.catchup.accept(str(key), msg.header, now):
                self.rx.append((topic, msg))

    def _chase(self):
        """What the logger's recorder does (robo/logger/recorder.py _chase, _ask, _on_reply), synchronously."""
        import robo_v1_pb2 as pb
        from robo import bus as robo_bus
        while not self._stop.wait(0.05):
            now = time.time_ns()
            with self.lock:
                self.catchup.check_tails(now)
                asks = self.catchup.due(now)
                stream = self.statuses[-1].header.stream if self.statuses else 0
            if stream and self.other_stream is None:  # a stream the ring does not know (a restarted publisher's old one)
                self.other_stream = self.bus.request(robo_bus.rec_replay_key(ROBOT), pb.RecordRequest(
                    topic="rec/events", stream=stream - 1, from_seq=1), pb.RecordReply, 3.0)
            for ask in asks:
                reply = self.bus.request(robo_bus.rec_replay_key(ROBOT), ask.request, pb.RecordReply, 3.0)
                now = time.time_ns()
                with self.lock:
                    if reply is not None:
                        self.replies.append((ask.request, reply))
                    if reply is not None and reply.known_stream:
                        typ: Any = robo_bus.message_type(ask.key)
                        for data in reply.messages:
                            msg = typ.FromString(data)
                            if self.catchup.accept(ask.key, msg.header, now, recovered=True):
                                self.rx.append((self._topic(ask.key), msg))
                    self.catchup.on_reply(ask, reply, now)

    def close(self):
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=10)
        if self.bus is not None:
            self.bus.close()

    def messages(self):
        with self.lock:
            return list(self.rx)


@pytest.fixture(scope="module")
def run(request, tmp_path_factory):
    # (A failed module keeps its run: sim/keep_failed.py.)
    with keep_failed.on_failure(request, "test_rec_bus") as runs:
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
    tmp = tmp_path_factory.mktemp("recbus")
    runs.add(tmp)
    tap = RecTap()
    try:
        drive = slam_drive.run_scenario("line_bare_sweep", str(tmp), roverd=str(ROVERD), roverslam=str(ROVERSLAM), lib=str(CORE_LIB),
                                        on_bus_ready=tap.start, bus_listen=True, quiet=True, slam_conf=slam_drive.TWIN_CAMERA)
        time.sleep(0.8)  # the last batches are put as roverslam ends: let them arrive before the client goes
    finally:
        tap.close()
    assert drive["slam_exit"] == 0, "roverslam ended with %s" % drive["slam_exit"]
    out = pathlib.Path(drive["out"])
    log = (out / "roverslam.log").read_text()
    m = re.search(r"roverslam: record: .*", log)
    assert m, "roverslam said nothing of its record"
    ring = re.search(r"roverslam: ring: .*", log)
    assert ring, "roverslam said nothing of its ring"
    print("\n" + m.group(0) + "\n" + ring.group(0))
    by_topic: dict[str, list] = {}
    for topic, msg in tap.messages():
        by_topic.setdefault(topic, []).append(msg)
    for msgs in by_topic.values():
        msgs.sort(key=lambda x: x.header.seq)
    return out, by_topic, m.group(0), tap


def test_header_stream_and_seq(run):
    _, by_topic, _ = run[:3]
    assert {"rec/events", "rec/frames", "rec/table/odom"} <= set(by_topic)
    streams = {m.header.stream for msgs in by_topic.values() for m in msgs}
    assert len(streams) == 1 and 0 not in streams
    for topic, msgs in by_topic.items():
        assert [m.header.seq for m in msgs] == list(range(1, len(msgs) + 1)), topic


def test_events_are_events_bin(run):
    out, by_topic, _ = run[:3]
    records = b"".join(m.records for m in by_topic["rec/events"])
    assert records == (out / "rec" / "events.bin").read_bytes()
    assert sum(m.count for m in by_topic["rec/events"]) > 100


def test_frames_are_the_index(run):
    out, by_topic, _ = run[:3]
    rows = []
    for m in by_topic["rec/frames"]:
        rows += list(zip(m.seq, m.sensor_boot_ns, m.arrival_boot_ns, m.size, m.crc32, m.pan_mrad, m.flags))
    idx = (out / "rec" / "frames.idx").read_bytes()
    frames = (out / "rec" / "frames.bin").read_bytes()
    assert len(rows) == len(idx) // 32 > 50
    for i, (_seq, sensor, arrival, size, crc, _pan, _flags) in enumerate(rows):
        s, a, off, sz, _ = struct.unpack_from("<qqQII", idx, 32 * i)
        assert (sensor, arrival, size) == (s, a, sz), i
        assert crc == zlib.crc32(frames[off:off + sz]), i
    seqs = [r[0] for r in rows]
    assert seqs[0] > 0 and all(b > a for a, b in zip(seqs, seqs[1:])), "the camera's numbers, rising"
    assert all(m.camera_stream > 0 and m.camera == "mast" for m in by_topic["rec/frames"])
    no_pan = sum(1 for r in rows if r[6] & 2)
    assert no_pan <= len(rows) // 10, "%d of %d frames without the fusion's pan" % (no_pan, len(rows))
    assert any(r[5] != 0 for r in rows), "the head swept: some pan"


def test_odom_is_odom_csv(run):
    out, by_topic, _ = run[:3]
    lines = (out / "rec" / "odom.csv").read_text().splitlines()
    got = []
    for m in by_topic["rec/table/odom"]:
        assert m.columns == lines[0] and m.table == "odom"
        got += list(m.rows)
    assert got == lines[1:]
    assert len(got) > 50


def test_catch_up_has_no_hole(run):
    """robo-control's logger catch-up got every message of the gap back from roverslam's ring: no hole marked, none open in it."""
    _, by_topic, _, tap = run
    assert tap.dropped > 30, "the gap dropped %d messages" % tap.dropped
    assert tap.catchup.marked == [], tap.catchup.marked
    assert tap.catchup.recovered.get(ROBOT, 0) == tap.dropped, (tap.catchup.recovered, tap.dropped)
    for topic, (lo, hi) in GAP.items():
        have = {m.header.seq for m in by_topic[topic]}
        assert set(range(lo, hi + 1)) <= have, topic
    print("\ncatch-up: %d dropped, %d recovered in %d replies, no hole" % (tap.dropped, tap.catchup.recovered[ROBOT], len(tap.replies)))
    for req, reply in tap.replies:
        assert reply.known_stream and sum(len(d) for d in reply.messages) <= 256 * 1024


def test_status_says_what_the_ring_holds(run):
    _, by_topic, _, tap = run
    assert len(tap.statuses) >= 5, "rec/status every second"
    st = tap.statuses[-1]
    stream = by_topic["rec/events"][0].header.stream
    assert st.header.stream == stream and st.ring_capacity == 16 * 1024 * 1024 and 0 < st.ring_bytes < st.ring_capacity
    held = {t.topic: t for t in st.topics}
    assert {"pose", "rec/events", "rec/frames", "rec/table/odom", "rec/status"} <= set(held)
    for topic in ("pose", "rec/events", "rec/table/odom"):
        assert held[topic].oldest_seq == 1 and held[topic].oldest_ns > 0, topic  # (the whole run is shorter than the ring)
        assert held[topic].newest_seq >= max(m.header.seq for m in by_topic[topic]) - 15, topic
    assert [t.topic for t in st.topics] == sorted(held)
    assert st.replies >= len(tap.replies) - 1


def test_another_stream_is_not_known(run):
    *_, tap = run
    r = tap.other_stream
    assert r is not None, "rec/replay did not answer"
    assert not r.known_stream and not r.messages and r.oldest_seq == 0 and r.newest_seq == 0
