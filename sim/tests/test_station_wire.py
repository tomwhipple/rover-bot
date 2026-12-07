"""The station graph and keyframe messages roverslam publishes, byte for byte against robo-control's generated classes.

roverslam writes `MapStations` and `Keyframe` with a small hand-written encoder (pi/slam/station_encode.hpp, on
pb_encode.hpp), not the protobuf library. `test_station_publish --emit` prints, for 40 graphs (no station, one, all
default values, a map with no id, parts of four stations, random poses and keyframe lists of 0 to 8 ids) and 30
keyframes, the inputs (floats as hexadecimal, so no digit is lost) and the bytes the encoder made. Here each case is
built again with the library's classes and

  * the C++ bytes parse with the library and give the same message (C++ encodes, Python decodes), and
  * they are identical to what the library serialises for it (deterministic), so neither side differs in field order,
    in the omission of default values, in the packing of the keyframe ids or in a nested message's length.

The edges are what the encoder computed (the chain: each station in the frame of the one before); their geometry is
checked in test_station_publish itself.
"""
import os
import pathlib
import subprocess
import sys

import pytest

import robo_v1_pb2 as pb

if sys.platform != "linux":
    pytest.skip("roverslam is a Linux program: its tests run on Linux", allow_module_level=True)

pytest.importorskip("robo.slam", reason="robo-control's Python on PYTHONPATH (make sim-test sets it)")

REPO = pathlib.Path(__file__).resolve().parents[2]
BIN = pathlib.Path(os.environ.get("STATION_PUBLISH_BIN", REPO / "build/test/test_station_publish"))


def emitted():
    if not BIN.exists():
        pytest.fail("%s is not built (make build/test/test_station_publish)" % BIN)
    res = subprocess.run([str(BIN), "--emit"], check=True, capture_output=True, text=True)
    return [line.split() for line in res.stdout.splitlines() if line]


def f(x):
    return float.fromhex(x)


def station_case(t):
    it = iter(t[1:])
    source_time, synced, seq = int(next(it)), int(next(it)), int(next(it))
    map_id = next(it)
    revision, part, parts, n = int(next(it)), int(next(it)), int(next(it)), int(next(it))
    stations, edges = [], []
    for _ in range(n):
        sid, x, y, yaw, stamp, nk = int(next(it)), f(next(it)), f(next(it)), f(next(it)), int(next(it)), int(next(it))
        ids = [int(next(it)) for _ in range(nk)]
        stations.append(pb.Station(id=sid, pose=pb.Pose2D(x_m=x, y_m=y, yaw_rad=yaw), stamp_ns=stamp, keyframe_ids=ids))
        if int(next(it)):
            a, b = int(next(it)), int(next(it))
            ex, ey, eyaw, sigma = f(next(it)), f(next(it)), f(next(it)), f(next(it))
            edges.append(pb.StationEdge(**{"from_id": a, "to_id": b}, kind="odometry",
                                        relative=pb.Pose2D(x_m=ex, y_m=ey, yaw_rad=eyaw), sigma_m=sigma))
    assert next(it) == "bytes"
    data = bytes.fromhex(next(it, ""))
    msg = pb.MapStations(header=pb.Header(source_time_ns=source_time, synced=bool(synced), seq=seq),
                         map_id="" if map_id == "-" else map_id, revision=revision, stations=stations, edges=edges,
                         part=part, parts=parts, stamp_clock=pb.TIME_BASE_UTC)
    return msg, data


def keyframe_case(t, url):
    it = iter(t[1:])
    source_time, synced, seq = int(next(it)), int(next(it)), int(next(it))
    map_id = next(it)
    kid, sid = int(next(it)), int(next(it))
    x, y, yaw, pan = f(next(it)), f(next(it)), f(next(it)), f(next(it))
    capture = int(next(it))
    name, w, h = next(it), int(next(it)), int(next(it))
    fx, fy, cx, cy, mx, mh, mp = (f(next(it)) for _ in range(7))
    revision = int(next(it))
    assert next(it) == "bytes"
    data = bytes.fromhex(next(it, ""))
    msg = pb.Keyframe(header=pb.Header(source_time_ns=source_time, synced=bool(synced), seq=seq),
                      map_id="" if map_id == "-" else map_id, id=kid, station_id=sid,
                      pose=pb.Pose2D(x_m=x, y_m=y, yaw_rad=yaw), pan_rad=pan, capture_ns=capture, capture_clock=pb.TIME_BASE_UTC,
                      camera=pb.CameraModel(name=name, width=w, height=h, fx=fx, fy=fy, cx=cx, cy=cy, mount_x_m=mx,
                                            mount_height_m=mh, mount_pitch_rad=mp),
                      image_url=url, map_revision=revision)
    return msg, data


def test_station_and_keyframe_messages_match_the_library():
    lines = emitted()
    n_st = n_kf = 0
    i = 0
    while i < len(lines):
        t = lines[i]
        if t[0] == "S":
            want, data = station_case(t)
            got = pb.MapStations()
            got.ParseFromString(data)
            assert got == want, "case %d: %s != %s" % (i, got, want)
            assert want.SerializeToString(deterministic=True) == data, "case %d: the bytes are not the library's" % i
            n_st += 1
            i += 1
        else:
            assert t[0] == "K" and lines[i + 1][0] == "U"
            want, data = keyframe_case(t, lines[i + 1][1])
            got = pb.Keyframe()
            got.ParseFromString(data)
            assert got == want, "case %d: %s != %s" % (i, got, want)
            assert want.SerializeToString(deterministic=True) == data, "case %d: the bytes are not the library's" % i
            n_kf += 1
            i += 2
    assert n_st >= 40 and n_kf == 30
