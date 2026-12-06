"""The pose message roverslam publishes, byte for byte against robo-control's generated Python classes.

roverslam writes `PoseEstimate` with a small hand-written encoder (pi/slam/pb_encode.hpp, pose_encode.hpp),
not the protobuf library. `test_pose_encode --emit` prints, for 309 cases (an all-zero frame, a typical one,
every flag and source with the largest numbers, each flag alone, 300 random frames), the inputs and the
bytes the encoder made. Here each case is built again as a Python `PoseEstimate` and

  * the C++ bytes parse with the library and give the same message (C++ encodes, Python decodes), and
  * they are identical to what the library serialises for it (deterministic: map keys in order), so
    neither side differs in field order, packing or the omission of defaults.

The reverse (Python encodes, C++ decodes) is not needed for this message: roverslam only publishes it.
(The messages it reads, State and Intent, are decoded by state_decode.hpp, tested in test_inputs.cpp.)

The expected message restates the mapping documented in pi/slam/pose_encode.hpp rather than reading it
back from the C++: state is the worst flag, sources come from the measurement bits.
"""
import os
import pathlib
import subprocess
import sys

import pytest

import robo_v1_pb2 as pb

if sys.platform != "linux":
    pytest.skip("roverslam is a Linux program: its tests run on Linux", allow_module_level=True)

REPO = pathlib.Path(__file__).resolve().parents[2]
BIN = pathlib.Path(os.environ.get("POSE_ENCODE_BIN", REPO / "build/test/test_pose_encode"))

FLAG_STUCK, FLAG_SLIP, FLAG_VISION_LOST, FLAG_LOST = 1, 2, 4, 8
MEAS_FLOOR_FWD, MEAS_FLOOR_LEFT, MEAS_FLOOR_TURN, MEAS_FAR_TURN, MEAS_GYRO, MEAS_SONAR, MEAS_NO_MOTION = 1, 2, 4, 8, 16, 32, 64
CAMERA = MEAS_FLOOR_FWD | MEAS_FLOOR_LEFT | MEAS_FLOOR_TURN | MEAS_FAR_TURN | MEAS_NO_MOTION


def expected(tokens):
    t = iter(tokens)
    source_time, synced, seq, stamp = int(next(t)), int(next(t)), int(next(t)), int(next(t))
    map_id, map_rev = next(t), int(next(t))
    x, y, yaw, v, w, gl, gr, db = (float.fromhex(next(t)) for _ in range(8))
    cov = [float.fromhex(next(t)) for _ in range(9)]
    flags, used, driven = int(next(t)), int(next(t)), int(next(t))
    names = [n for bit, n in ((FLAG_STUCK, "STUCK"), (FLAG_SLIP, "SLIP"), (FLAG_VISION_LOST, "VISION_LOST"), (FLAG_LOST, "LOST")) if flags & bit]
    if flags & FLAG_LOST:
        state = pb.POSE_LOST
    elif flags & FLAG_STUCK:
        state = pb.POSE_STUCK
    elif flags & FLAG_SLIP:
        state = pb.POSE_SLIPPING
    else:
        state = pb.POSE_TRACKING
    sources = []
    if used & CAMERA:
        sources.append("camera")
    if used & MEAS_GYRO:
        sources.append("imu")
    if used & MEAS_SONAR:
        sources.append("sonar")
    if driven:
        sources.append("wheels")
    return pb.PoseEstimate(
        header=pb.Header(source_time_ns=source_time, synced=bool(synced), seq=seq),
        map_id="" if map_id == "-" else map_id, map_revision=map_rev, stamp_ns=stamp, stamp_clock=pb.TIME_BASE_UTC,
        map_pose=pb.Pose2D(x_m=x, y_m=y, yaw_rad=yaw), odom_pose=pb.Pose2D(x_m=x, y_m=y, yaw_rad=yaw),
        covariance=cov, forward_mps=v, turn_radps=w,
        surface_gains={"gain_left": gl, "gain_right": gr, "deadband_v": db},
        state=state, flags=names, sources=sources)


@pytest.fixture(scope="module")
def cases():
    if not BIN.exists():
        pytest.fail("%s is not built: make build/test/test_pose_encode (make sim-test does)" % BIN)
    out = subprocess.run([str(BIN), "--emit"], check=True, capture_output=True, text=True, timeout=60).stdout
    rows = [line.split() for line in out.splitlines() if line.strip()]
    assert len(rows) >= 300
    return rows


def test_cpp_bytes_are_the_librarys(cases):
    for row in cases:
        *tokens, hexbytes = row
        want = expected(tokens)
        got = pb.PoseEstimate()
        got.ParseFromString(bytes.fromhex(hexbytes))
        assert got == want, "C++ bytes decode to a different message for %s" % " ".join(tokens)
        assert bytes.fromhex(hexbytes) == want.SerializeToString(deterministic=True), \
            "C++ bytes differ from the library's serialisation for %s" % " ".join(tokens)


def test_fields_a_console_reads(cases):
    # one case spelled out, so a mapping that the two sides share by mistake still shows
    row = next(r for r in cases if r[-1] and int(r[-4]) == FLAG_STUCK | FLAG_SLIP | FLAG_VISION_LOST | FLAG_LOST)
    m = pb.PoseEstimate()
    m.ParseFromString(bytes.fromhex(row[-1]))
    assert list(m.flags) == ["STUCK", "SLIP", "VISION_LOST", "LOST"]
    assert m.state == pb.POSE_LOST
    assert sorted(m.sources) == ["camera", "imu", "sonar", "wheels"]
    assert m.stamp_clock == pb.TIME_BASE_UTC
    assert len(m.covariance) == 9
    assert sorted(m.surface_gains) == ["deadband_v", "gain_left", "gain_right"]
    assert m.map_pose == m.odom_pose
