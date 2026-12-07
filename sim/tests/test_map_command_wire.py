"""The console's map requests and the mapper's status, byte for byte against robo-control's classes (rover-bot#46).

roverslam's explore service (pi/slam/explore_service.hpp) reads MapCommand and writes MapStatus with a small hand-written codec
(pi/slam/map_command_wire.hpp), not the protobuf library. `test_map_command_wire --emit` prints MapStatus messages for several
states (idle, exploring with limits, ended, refused, a save answered, every string at its limit); each must decode to the message
the library builds from the same fields, and be the library's own deterministic bytes. `--decode` runs the other way: MapCommand
messages the library serialised go to the C++ reader, which must say what they hold.

Needs the robo-control that has MapCommand and MapStatus (ROBO_CONTROL_DIR: robo-control's pull request for #98).
"""
import os
import pathlib
import subprocess

import pytest

import robo_v1_pb2 as pb

if not hasattr(pb, "MapStatus"):
    pytest.skip("robo-control without MapStatus/MapCommand (robo-control #98): ROBO_CONTROL_DIR must have its pull request", allow_module_level=True)

HERE = pathlib.Path(__file__).resolve().parent
REPO = HERE.parent.parent
BIN = pathlib.Path(os.environ.get("MAP_COMMAND_WIRE_BIN", REPO / "build/test/test_map_command_wire"))


@pytest.fixture(scope="module")
def emitted():
    if not BIN.exists():
        pytest.fail("%s is not built: make build/test/test_map_command_wire (make sim-test does)" % BIN)
    out = subprocess.run([str(BIN), "--emit"], check=True, capture_output=True, text=True, timeout=60).stdout
    return [line.split() for line in out.splitlines() if line.strip()]


def s(tok):
    """A string the C++ side printed as hex ("-": empty)."""
    return "" if tok == "-" else bytes.fromhex(tok).decode()


def f(tok):
    return float.fromhex(tok)


def test_cpp_status_bytes_are_the_librarys(emitted):
    assert len(emitted) >= 6
    for r in emitted:
        assert r[0] == "st" and len(r) == 29, r
        (_, map_id, name, saved, state, act, end, end_text, refusal, fk, fl, t, path, has_box, minx, miny, maxx, maxy, tl, cap,
         reply_to, rkind, racc, rref, rtext, seq, time_ns, synced, hexb) = r
        want = pb.MapStatus(
            header=pb.Header(source_time_ns=int(time_ns), synced=bool(int(synced)), seq=int(seq)),
            map_id=s(map_id)[:64], map_name=s(name)[:256], saved_revision=int(saved), explore_state=int(state), activity=int(act),
            end_reason=int(end), end_text=s(end_text)[:120], refusal=int(refusal), frontiers_known=bool(int(fk)),
            frontiers_left=int(fl), explore_time_s=f(t), path_m=f(path),
            limits=pb.ExploreLimits(has_box=bool(int(has_box)), box_min_x_m=f(minx), box_min_y_m=f(miny), box_max_x_m=f(maxx),
                                    box_max_y_m=f(maxy), time_limit_s=f(tl), speed_cap_mps=f(cap)),
            reply_to=int(reply_to), reply_kind=int(rkind), reply_accepted=bool(int(racc)), reply_refusal=int(rref),
            reply_text=s(rtext)[:120])
        want.limits.SetInParent()                                   # the C++ side always writes the limits in force
        got = pb.MapStatus()
        got.ParseFromString(bytes.fromhex(hexb))
        assert got == want, "C++ bytes decode to a different message: %s" % " ".join(r[:-1])
        assert bytes.fromhex(hexb) == want.SerializeToString(deterministic=True), "C++ bytes differ from the library's: %s" % " ".join(r[:-1])


def commands():
    hdr = pb.Header(source_time_ns=1765000000123456789, synced=True, seq=4)
    box = pb.ExploreLimits(has_box=True, box_min_x_m=-1.5, box_min_y_m=-1.0, box_max_x_m=2.0, box_max_y_m=3.0, time_limit_s=120, speed_cap_mps=0.1)
    return [
        pb.MapCommand(header=hdr, requester="tom@mira console", request_id=1765000000001, kind=pb.MAP_COMMAND_EXPLORE, limits=box),
        pb.MapCommand(header=hdr, requester="c", request_id=5, kind=pb.MAP_COMMAND_EXPLORE),
        pb.MapCommand(request_id=6, kind=pb.MAP_COMMAND_STOP_EXPLORING),
        pb.MapCommand(request_id=16384, kind=pb.MAP_COMMAND_NEW_MAP),
        pb.MapCommand(request_id=7, kind=pb.MAP_COMMAND_SAVE_MAP, name="kitchen"),
        pb.MapCommand(request_id=8, kind=pb.MAP_COMMAND_SAVE_MAP, name="käche ☃"),
        pb.MapCommand(request_id=9, kind=pb.MAP_COMMAND_SAVE_MAP, name="x" * 300),
    ]


def test_cpp_reads_what_the_library_writes():
    if not BIN.exists():
        pytest.fail("%s is not built: make build/test/test_map_command_wire (make sim-test does)" % BIN)
    cmds = commands()
    inp = "".join(c.SerializeToString().hex() + "\n" for c in cmds)
    out = subprocess.run([str(BIN), "--decode"], input=inp, check=True, capture_output=True, text=True, timeout=60).stdout
    rows = [line.split() for line in out.splitlines() if line.strip()]
    assert len(rows) == len(cmds)
    for c, r in zip(cmds, rows):
        assert r[0] == "cmd" and r[1] == "1", r
        assert int(r[2]) == c.request_id and int(r[3]) == c.kind
        lim = c.limits
        assert int(r[4]) == int(lim.has_box)
        assert [f(v) for v in r[5:11]] == pytest.approx([lim.box_min_x_m, lim.box_min_y_m, lim.box_max_x_m, lim.box_max_y_m,
                                                       lim.time_limit_s, lim.speed_cap_mps])
        raw = c.name.encode()
        got_name = b"" if r[11] == "-" else bytes.fromhex(r[11])
        assert got_name == raw[:256]
        assert r[13] == ("1" if len(raw) > 256 else "0")
        assert (b"" if r[12] == "-" else bytes.fromhex(r[12])) == c.requester.encode()
