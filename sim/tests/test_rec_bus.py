"""roverslam's record on the bus (rec/*, pi/slam/rec_publish.hpp, rover-bot#163), against the recording it writes beside it.

The chain is the rover's own (sim/slam_drive.py): the twin and its MJPEG camera (numbered as rovercam numbers its frames:
X-Frame-Seq, X-Stream-Id), `roverd --simulated`, a controller, and `roverslam --record DIR`, which writes the whole
process's recording and publishes its record. A robo-control bus client listens before roverslam starts (it has joined
before the first message) and keeps every rec/ message. Then

  * the rec/events batches in seq order, their records concatenated, are DIR/events.bin byte for byte;
  * the rec/frames rows are DIR/frames.idx row for row (times, size), each CRC the frame's in frames.bin, each seq the
    camera's (rising, from the twin's stream), and the pan the fusion used is there for nearly every frame;
  * the rec/table/odom rows are DIR/odom.csv line for line, its header line as `columns`;
  * Header.stream is one value on every topic and Header.seq has no gap.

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

import pytest

HERE = pathlib.Path(__file__).resolve().parent
SIM = HERE.parent
REPO = SIM.parent
sys.path.insert(0, str(SIM))
import slam_drive  # noqa: E402

if sys.platform != "linux":
    pytest.skip("roverslam is a Linux program (boot clock, flock): its tests run on Linux", allow_module_level=True)

pytestmark = pytest.mark.xdist_group("slam_live")

ROVERD = pathlib.Path(os.environ.get("ROVERD_BIN", REPO / "build/roverd/roverd"))
ROVERSLAM = pathlib.Path(os.environ.get("ROVERSLAM_BIN", REPO / "build/roverslam/roverslam"))
CORE_LIB = pathlib.Path(os.environ.get("ROVER_CORE_LIB", REPO / "build/librover_core.so"))
ROBOT = "rover"
TABLES = ("odom", "explore-trace", "explore-decisions", "home", "home-fixes", "corrections")


class RecTap:
    """A robo-control bus client that listens (roverslam connects to it) and keeps every rec/ message."""

    def __init__(self):
        self.rx = []
        self.lock = threading.Lock()
        self.bus = None

    def start(self, ns, endpoints, listen):
        os.environ["ROBO_NS"] = ns  # robo.bus names its keys from the environment at each call
        from robo import bus as robo_bus
        self.bus = robo_bus.Bus(connect=[], scouting=False, listen=[listen])
        keys = [robo_bus.rec_events_key(ROBOT), robo_bus.rec_frames_key(ROBOT), robo_bus.rec_run_key(ROBOT)]
        keys += [robo_bus.rec_table_key(ROBOT, t) for t in TABLES]
        for k in keys:
            self.bus.subscribe(k, self._on)

    def _on(self, key, msg):
        with self.lock:
            self.rx.append((str(key).split("/robot/" + ROBOT + "/", 1)[1], msg))

    def close(self):
        if self.bus is not None:
            self.bus.close()

    def messages(self):
        with self.lock:
            return list(self.rx)


@pytest.fixture(scope="module")
def run(tmp_path_factory):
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
    print("\n" + m.group(0))
    by_topic: dict[str, list] = {}
    for topic, msg in tap.messages():
        by_topic.setdefault(topic, []).append(msg)
    for msgs in by_topic.values():
        msgs.sort(key=lambda x: x.header.seq)
    return out, by_topic, m.group(0)


def test_header_stream_and_seq(run):
    _, by_topic, _ = run
    assert {"rec/events", "rec/frames", "rec/table/odom"} <= set(by_topic)
    streams = {m.header.stream for msgs in by_topic.values() for m in msgs}
    assert len(streams) == 1 and 0 not in streams
    for topic, msgs in by_topic.items():
        assert [m.header.seq for m in msgs] == list(range(1, len(msgs) + 1)), topic


def test_events_are_events_bin(run):
    out, by_topic, _ = run
    records = b"".join(m.records for m in by_topic["rec/events"])
    assert records == (out / "rec" / "events.bin").read_bytes()
    assert sum(m.count for m in by_topic["rec/events"]) > 100


def test_frames_are_the_index(run):
    out, by_topic, _ = run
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
    out, by_topic, _ = run
    lines = (out / "rec" / "odom.csv").read_text().splitlines()
    got = []
    for m in by_topic["rec/table/odom"]:
        assert m.columns == lines[0] and m.table == "odom"
        got += list(m.rows)
    assert got == lines[1:]
    assert len(got) > 50
