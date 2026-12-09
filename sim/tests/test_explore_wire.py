"""The control messages roverslam's explorer writes and reads, byte for byte against robo-control's classes.

The explorer (pi/slam/explorer.hpp) takes control of the rover over the bus with a small hand-written encoder
(pi/slam/explore_wire.hpp), not the protobuf library. `test_explore_wire --emit` prints ControlRequest (take and
release, long ids and labels that the encoder cuts), Intent (the three channels and own_trim, exact floats, every varint
length of the header's numbers), Home and Stop; each must decode to the message the library builds from the same
inputs, and be the library's own deterministic bytes. `--decode` runs the other way: ControlState, Event and State
messages the library serialised go to the C++ readers, which must say what they hold.
"""
import os
import pathlib
import subprocess

import pytest

import robo_v1_pb2 as pb

HERE = pathlib.Path(__file__).resolve().parent
REPO = HERE.parent.parent
BIN = pathlib.Path(os.environ.get("EXPLORE_WIRE_BIN", REPO / "build/test/test_explore_wire"))


@pytest.fixture(scope="module")
def emitted():
    if not BIN.exists():
        pytest.fail("%s is not built: make build/test/test_explore_wire (make sim-test does)" % BIN)
    out = subprocess.run([str(BIN), "--emit"], check=True, capture_output=True, text=True, timeout=60).stdout
    return [line.split() for line in out.splitlines() if line.strip()]


def s(tok, limit):
    return ("" if tok == "-" else tok)[:limit]


def header(seq, t, synced):
    return pb.Header(source_time_ns=int(t), synced=bool(int(synced)), seq=int(seq))


def check(row, want):
    got = type(want)()
    got.ParseFromString(bytes.fromhex(row[-1]))
    assert got == want, "C++ bytes decode to a different message for %s" % " ".join(row[:-1])
    assert bytes.fromhex(row[-1]) == want.SerializeToString(deterministic=True), \
        "C++ bytes differ from the library's serialisation for %s" % " ".join(row[:-1])


def test_cpp_bytes_are_the_librarys(emitted):
    kinds = {r[0] for r in emitted}
    assert kinds == {"req", "int", "home", "stop"}
    assert len(emitted) >= 48
    for r in emitted:
        if r[0] == "req":
            _, cid, act, label, seq, t, syn, _hex = r
            check(r, pb.ControlRequest(header=header(seq, t, syn), controller_id=s(cid, 32), role=pb.ROLE_AGENT, action=int(act),
                                       label=s(label, 32)))
        elif r[0] == "int":
            _, cid, lin, ang, pan, seq, t, syn, _hex = r
            check(r, pb.Intent(header=header(seq, t, syn), controller_id=s(cid, 32),
                               channels={"linear": float.fromhex(lin), "angular": float.fromhex(ang), "pan": float.fromhex(pan),
                                         "own_trim": 1.0}))
        elif r[0] == "home":
            _, cid, seq, t, syn, _hex = r
            check(r, pb.Home(header=header(seq, t, syn), controller_id=s(cid, 32)))
        else:
            _, cid, reason, seq, t, syn, _hex = r
            check(r, pb.Stop(header=header(seq, t, syn), sender_id=s(cid, 32), reason=s(reason, 64)))


def test_requests_are_agent_role_and_the_right_action(emitted):
    row = next(r for r in emitted if r[0] == "req" and r[1] == "roverslam-explore" and r[2] == "1")
    m = pb.ControlRequest()
    m.ParseFromString(bytes.fromhex(row[-1]))
    assert m.role == pb.ROLE_AGENT and m.action == pb.ControlRequest.ACTION_TAKE and m.controller_id == "roverslam-explore"
    row = next(r for r in emitted if r[0] == "req" and r[2] == "2")
    m.ParseFromString(bytes.fromhex(row[-1]))
    assert m.action == pb.ControlRequest.ACTION_RELEASE


def test_every_intent_says_the_explorer_trims_the_wheels_itself(emitted):
    """rover-bot#29: roverd's drive_trim must not stack on the explorer's own learned trim. Every Intent roverslam writes
    carries own_trim = 1, which tells roverd to relay the mix untrimmed (pi/roverd/tests/test_roverd.py holds roverd to it)."""
    rows = [r for r in emitted if r[0] == "int"]
    assert rows
    for r in rows:
        m = pb.Intent()
        m.ParseFromString(bytes.fromhex(r[-1]))
        assert m.channels["own_trim"] == 1.0, " ".join(r[:-1])
        assert set(m.channels) == {"linear", "angular", "pan", "own_trim"}


def run_decode(lines):
    out = subprocess.run([str(BIN), "--decode"], input="\n".join(lines) + "\n", check=True, capture_output=True, text=True,
                         timeout=60).stdout
    return [line.split() for line in out.splitlines()]


def test_readers_read_what_the_library_wrote():
    h = pb.Header(source_time_ns=1765000000123456789, synced=True, seq=5)
    cases = [
        ("cs", pb.ControlState(header=h, holder_id="console-1", holder_role=pb.ROLE_HUMAN, holder_label="tom", held_since_ns=77, stopped=False),
         ["cs", "1", "console-1", str(pb.ROLE_HUMAN), "0"]),
        ("cs", pb.ControlState(header=h, holder_id="", holder_role=pb.ROLE_UNSPECIFIED, stopped=True), ["cs", "1", "-", "0", "1"]),
        ("cs", pb.ControlState(header=h, holder_id="roverslam-explore", holder_role=pb.ROLE_AGENT), ["cs", "1", "roverslam-explore", str(pb.ROLE_AGENT), "0"]),
        ("ev", pb.Event(header=h, severity=pb.SEVERITY_WARNING, code="STOP", text="x"), ["ev", "1", "STOP", str(pb.SEVERITY_WARNING)]),
        ("ev", pb.Event(header=h, severity=pb.SEVERITY_INFO, code="CONTROL_TAKEN"), ["ev", "1", "CONTROL_TAKEN", str(pb.SEVERITY_INFO)]),
    ]
    st = pb.State(header=h, mode="MOVING", pack_v=11.5, flags=["SLOWED", "CMD_TIMEOUT"], firmware_link_age_ms=12.5, at_home=True)
    st.actuators.add()
    lines = ["%s %s" % (k, m.SerializeToString(deterministic=True).hex()) for k, m, _ in cases]
    lines.append("st %s" % st.SerializeToString(deterministic=True).hex())
    got = run_decode(lines)
    for g, (_, _, want) in zip(got, cases):
        assert g == want
    g = got[-1]
    assert g[:3] == ["st", "1", "MOVING"]
    assert [int(v) for v in g[3:8]] == [0, 0, 1, 1, 1]     # no_link, low_pack, slowed, cmd_timeout, at_home
    assert float.fromhex(g[8]) == 11.5 and float.fromhex(g[9]) == 12.5


def test_readers_refuse_truncated_messages():
    m = pb.ControlState(header=pb.Header(seq=1), holder_id="console-1", holder_role=pb.ROLE_HUMAN, stopped=True)
    raw = m.SerializeToString(deterministic=True)
    refused = 0
    for cut in range(1, len(raw)):
        g = run_decode(["cs %s" % raw[:cut].hex()])[0]
        if g[1] == "0":
            refused += 1
    assert refused > 0
    assert run_decode(["cs %s" % raw.hex()])[0][1] == "1"
