"""The run's record roverslam publishes (rec/*, pi/slam/rec_publish.hpp), read with robo-control's generated classes.

`test_rec_publish --emit DIR` records a synthetic run the way roverslam does (the recorder thread into frames.bin,
frames.idx and events.bin; odom.csv and a run's explore-trace.csv) and writes every message it published to
DIR/<n>-<topic>.pb. Here each message is parsed with the library and

  * serialises back to the same bytes (the hand-written encoder's field order, packing and defaults are the library's);
  * Header.stream is set and Header.seq counts 1, 2, 3... on each topic;
  * the rec/events batches, their records concatenated, are events.bin byte for byte;
  * the rec/frames rows are frames.idx row for row, each CRC the zlib CRC-32 of the frame's bytes in frames.bin;
  * the rec/table rows are the files' lines, the header line as `columns`;
  * rec/run is a RUN_START and a RUN_END of the same run.

What the extraction of a run from a lab session (robo-control's robo.logger.runs) will do, in small.
"""
import os
import pathlib
import struct
import subprocess
import sys
import zlib

import pytest

import robo_v1_pb2 as pb

if sys.platform != "linux":
    pytest.skip("roverslam is a Linux program: its tests run on Linux", allow_module_level=True)

REPO = pathlib.Path(__file__).resolve().parents[2]
BIN = pathlib.Path(os.environ.get("REC_PUBLISH_BIN", REPO / "build/test/test_rec_publish"))

TYPES = {
    "rec_events": pb.RecordEvents,
    "rec_frames": pb.FrameIndex,
    "rec_run": pb.RunRecord,
}


def message_type(topic):
    if topic.startswith("rec_table_"):
        return pb.RecordRows
    return TYPES[topic]


@pytest.fixture(scope="module")
def emitted(tmp_path_factory):
    if not BIN.exists():
        pytest.fail(f"{BIN} is not built (make build/test/test_rec_publish)")
    out = tmp_path_factory.mktemp("rec")
    subprocess.run([str(BIN), "--emit", str(out)], check=True, capture_output=True, timeout=120)
    msgs = []
    for p in sorted(out.glob("*.pb")):
        topic = p.stem.split("-", 1)[1]
        data = p.read_bytes()
        m = message_type(topic)()
        m.ParseFromString(data)
        msgs.append((topic, data, m))
    assert msgs, "nothing was published"
    return out, msgs


def test_bytes_are_the_librarys(emitted):
    _, msgs = emitted
    for topic, data, m in msgs:
        assert m.SerializeToString(deterministic=True) == data, topic


def test_stream_and_seq(emitted):
    _, msgs = emitted
    seen: dict[str, int] = {}
    streams = set()
    for topic, _, m in msgs:
        streams.add(m.header.stream)
        assert m.header.seq == seen.get(topic, 0) + 1, topic
        seen[topic] = m.header.seq
        assert m.header.source_time_ns > 0
    assert len(streams) == 1 and 0 not in streams
    assert {"rec_events", "rec_frames", "rec_run", "rec_table_odom", "rec_table_explore-trace"} <= set(seen)


def test_events_rebuild_events_bin(emitted):
    out, msgs = emitted
    records = b""
    count = 0
    for topic, _, m in msgs:
        if topic != "rec_events":
            continue
        assert m.format == "rover-events-1"
        at, n, times = 0, 0, []
        while at < len(m.records):
            t, _kind, _zero, ln = struct.unpack_from("<qHHI", m.records, at)
            times.append(t)
            at += 16 + ln
            n += 1
        assert at == len(m.records) and n == m.count
        assert (m.first_boot_ns, m.last_boot_ns) == (times[0], times[-1])
        assert len(m.SerializeToString()) < 32 * 1024
        records += m.records
        count += m.count
    assert records == (out / "rec" / "events.bin").read_bytes()
    assert count > 1000


def test_frames_match_the_index(emitted):
    out, msgs = emitted
    rows = []
    for topic, _, m in msgs:
        if topic != "rec_frames":
            continue
        assert m.camera == "mast" and m.camera_stream > 0
        n = len(m.seq)
        assert all(len(f) == n for f in (m.sensor_boot_ns, m.arrival_boot_ns, m.size, m.crc32, m.pan_mrad, m.flags))
        rows += list(zip(m.seq, m.sensor_boot_ns, m.arrival_boot_ns, m.size, m.crc32, m.pan_mrad, m.flags))
    idx = (out / "rec" / "frames.idx").read_bytes()
    frames = (out / "rec" / "frames.bin").read_bytes()
    assert len(rows) == len(idx) // 32 > 0
    for i, (seq, sensor, arrival, size, crc, pan, flags) in enumerate(rows):
        s, a, off, sz, _ = struct.unpack_from("<qqQII", idx, 32 * i)
        assert (sensor, arrival, size) == (s, a, sz)
        assert crc == zlib.crc32(frames[off:off + sz])
        assert seq == 1000 + i
        assert bool(flags & 1) == (i % 17 == 4)  # the stream gave no sensor time
        assert bool(flags & 2) == (i % 3 == 2)  # the fusion gave no pan for it
        if flags & 2:
            assert pan == 0


def test_tables_line_for_line(emitted):
    out, msgs = emitted
    for name, file in (("odom", "odom.csv"), ("explore-trace", "explore-trace.csv")):
        lines = (out / file).read_text().splitlines()
        got = []
        for topic, _, m in msgs:
            if topic == f"rec_table_{name}":
                assert m.table == name and m.columns == lines[0]
                got += list(m.rows)
        assert got == lines[1:], name


def test_run_start_and_end(emitted):
    _, msgs = emitted
    runs = [m for topic, _, m in msgs if topic == "rec_run"]
    assert [r.phase for r in runs] == [pb.RUN_START, pb.RUN_END]
    assert runs[0].run_id == runs[1].run_id == "20261213-031500"
    assert runs[1].end_reason == pb.END_TIME_LIMIT
    assert [(kv.key, kv.value) for kv in runs[1].run][-1] == ("end_reason", "TIME_LIMIT")
    assert runs[0].pre_ns == 4_000_000_000
