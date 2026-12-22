"""The console's map requests and the mapper's status, byte for byte against robo-control's classes (rover-bot#46).

roverslam's explore service (pi/slam/explore_service.hpp) reads MapCommand and writes MapStatus with a small hand-written codec
(pi/slam/map_command_wire.hpp), not the protobuf library. `test_map_command_wire --emit` prints MapStatus messages for several
states (idle, exploring with limits, ended, refused, a save answered, every string at its limit); each must decode to the message
the library builds from the same fields, and be the library's own deterministic bytes. `--decode` runs the other way: MapCommand
messages the library serialised go to the C++ reader, which must say what they hold.

Needs the robo-control that has MapCommand and MapStatus (ROBO_CONTROL_DIR: robo-control's pull request for #98). The fields added for
off-limits rectangles and loading a saved map (MapRect, MapCommand.off_limits, MapStatus.off_limits and saved_maps) are checked when its
schema has MapRect, and those tests are skipped, saying so, when it does not.
"""
import os
import pathlib
import subprocess
import typing

import pytest

import robo_v1_pb2 as pb

if not hasattr(pb, "MapStatus"):
    pytest.skip("robo-control without MapStatus/MapCommand (robo-control #98): ROBO_CONTROL_DIR must have its pull request", allow_module_level=True)

HAS_RECT = hasattr(pb, "MapRect")
needs_rect = pytest.mark.skipif(not HAS_RECT, reason="robo-control without MapRect (off-limits rectangles and saved maps in MapCommand and "
                                "MapStatus, robo-control#98): ROBO_CONTROL_DIR must have that schema")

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


def status_of(r):
    """The MapStatus the library builds from the first 28 fields of an st or sx line."""
    (_, map_id, name, saved, state, act, end, end_text, refusal, fk, fl, t, path, has_box, minx, miny, maxx, maxy, tl, cap,
     reply_to, rkind, racc, rref, rtext, seq, time_ns, synced) = r[:28]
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
    return want


def test_cpp_status_bytes_are_the_librarys(emitted):
    rows = [r for r in emitted if r[0] == "st"]
    assert len(rows) >= 6
    for r in rows:
        assert len(r) == 29, r
        hexb = r[-1]
        want = status_of(r)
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


def rects(tok):
    """(min_x, min_y, max_x, max_y) tuples from the comma-joined hex floats ("-": none)."""
    if tok == "-":
        return []
    v = [f(x) for x in tok.split(",")]
    assert len(v) % 4 == 0
    return [tuple(v[i:i + 4]) for i in range(0, len(v), 4)]


@needs_rect
def test_cpp_status_lists_are_the_librarys(emitted):
    """MapStatus.off_limits (20) and saved_maps (21): the C++ bytes are the library's, the largest status included."""
    rows = [r for r in emitted if r[0] == "sx"]
    assert len(rows) >= 3
    for r in rows:
        assert len(r) == 33, r
        n_off, rect_tok, n_saved, names_tok, hexb = r[28:]
        want = status_of(r)
        for q in rects(rect_tok):
            want.off_limits.add(min_x_m=q[0], min_y_m=q[1], max_x_m=q[2], max_y_m=q[3])
        names = [] if names_tok == "-" else [bytes.fromhex(n).decode() for n in names_tok.split(",")]
        want.saved_maps.extend(names)
        assert len(want.off_limits) == int(n_off) and len(want.saved_maps) == int(n_saved)
        got = pb.MapStatus()
        got.ParseFromString(bytes.fromhex(hexb))
        assert got == want, "C++ bytes decode to a different message: %s" % " ".join(r[:-1])
        assert bytes.fromhex(hexb) == want.SerializeToString(deterministic=True), "C++ bytes differ from the library's: %s" % " ".join(r[:-1])
    assert max(int(r[28]) for r in rows) == 64 and max(int(r[30]) for r in rows) == 16  # the largest status was among them


def rect_commands():
    R: typing.Any = getattr(pb, "MapRect", None)  # (a schema without it: the tests that use these are skipped)
    return [
        pb.MapCommand(request_id=20, kind=pb.MAP_COMMAND_SET_OFF_LIMITS),  # the empty list: none
        pb.MapCommand(request_id=21, kind=pb.MAP_COMMAND_SET_OFF_LIMITS,
                      off_limits=[R(min_x_m=0.5, min_y_m=-1.25, max_x_m=1.5, max_y_m=0.0), R(min_x_m=-3, min_y_m=2, max_x_m=-2.98, max_y_m=2.5)]),
        pb.MapCommand(request_id=22, kind=pb.MAP_COMMAND_SET_OFF_LIMITS,
                      off_limits=[R(min_x_m=i, min_y_m=0, max_x_m=i + 0.5, max_y_m=1) for i in range(64)]),
        pb.MapCommand(request_id=23, kind=pb.MAP_COMMAND_SET_OFF_LIMITS,
                      off_limits=[R(min_x_m=i, min_y_m=0, max_x_m=i + 0.5, max_y_m=1) for i in range(65)]),
        pb.MapCommand(request_id=24, kind=pb.MAP_COMMAND_LOAD_MAP, name="kitchen"),
    ]


@needs_rect
def test_cpp_reads_rectangles_the_library_writes():
    """MapCommand.off_limits (7): every rectangle read as sent, 64 at most kept, more flagged; LOAD_MAP's name."""
    if not BIN.exists():
        pytest.fail("%s is not built: make build/test/test_map_command_wire (make sim-test does)" % BIN)
    cmds = rect_commands()
    inp = "".join(c.SerializeToString().hex() + "\n" for c in cmds)
    out = subprocess.run([str(BIN), "--decode"], input=inp, check=True, capture_output=True, text=True, timeout=60).stdout
    rows = [line.split() for line in out.splitlines() if line.strip()]
    assert len(rows) == len(cmds)
    for c, r in zip(cmds, rows):
        assert r[0] == "cmd" and r[1] == "1" and len(r) == 17, r
        assert int(r[2]) == c.request_id and int(r[3]) == c.kind
        sent = [(q.min_x_m, q.min_y_m, q.max_x_m, q.max_y_m) for q in c.off_limits]
        assert int(r[14]) == min(len(sent), 64)
        assert r[15] == ("1" if len(sent) > 64 else "0")
        assert rects(r[16]) == sent[:64]                          # floats both ways: exact
        assert (b"" if r[11] == "-" else bytes.fromhex(r[11])) == c.name.encode()


HAS_DIRECTOR = hasattr(pb, "DIRECTOR_EXTERNAL")
needs_director = pytest.mark.skipif(not HAS_DIRECTOR, reason="robo-control without the explore director (robo-control#122)")


@needs_director
def test_the_commands_director_is_read():
    """ExploreLimits.director (8) of a MapCommand: 0 unspecified, 1 on-board, 2 external."""
    cmds = [pb.MapCommand(requester="c", request_id=i + 1, kind=pb.MAP_COMMAND_EXPLORE,
                          limits=pb.ExploreLimits(has_box=True, time_limit_s=60, director=d))
            for i, d in enumerate([pb.DIRECTOR_UNSPECIFIED, pb.DIRECTOR_ONBOARD, pb.DIRECTOR_EXTERNAL])]
    inp = "".join(c.SerializeToString().hex() + "\n" for c in cmds)
    out = subprocess.run([str(BIN), "--decode-director"], input=inp, check=True, capture_output=True, text=True, timeout=60).stdout
    assert [line.split() for line in out.splitlines()] == [["dir", "1", str(c.limits.director)] for c in cmds]


@needs_director
def test_the_status_carries_the_directors_fields():
    """MapStatus.limits.director and fields 22 to 26: the C++ bytes are the library's, a fallback's words included."""
    out = subprocess.run([str(BIN), "--emit-director"], check=True, capture_output=True, text=True, timeout=60).stdout
    rows = [line.split() for line in out.splitlines() if line.startswith("sd ")]
    assert len(rows) == 6
    for r in rows:
        _, map_id, director, source, reason, dec, cand, hexb = r
        got = pb.MapStatus()
        got.ParseFromString(bytes.fromhex(hexb))
        assert got.director == int(director) and got.last_choice_source == int(source)
        assert got.last_choice_reason == ("" if reason == "-" else bytes.fromhex(reason).decode())
        assert got.last_choice_decision_id == int(dec) and got.last_choice_candidate_id == int(cand)
        assert got.map_id == bytes.fromhex(map_id).decode()
        # the library re-serialises to the same bytes (a decoded message with these fields set)
        assert bytes.fromhex(hexb) == got.SerializeToString(deterministic=True)


HAS_HOME_MAP = "home_stage_valid" in pb.MapStatus.DESCRIPTOR.fields_by_name
needs_home_map = pytest.mark.skipif(not HAS_HOME_MAP, reason="robo-control without MapStatus.home_stage_* (robo-control#148, #151): ROBO_CONTROL_DIR must have it")
HAS_TRAIL = hasattr(pb, "MapTrail")
needs_trail = pytest.mark.skipif(not HAS_TRAIL, reason="robo-control without MapTrail (robo-control#148, #151): ROBO_CONTROL_DIR must have it")


@needs_home_map
def test_the_status_carries_the_home_map_fields():
    """MapStatus 31 to 37 (home_map, home_fixes, home_fix_age_s, home_fix_shift_m, home_stage_x_m, _y_m, home_stage_valid): the C++ bytes are the
    library's for a message built here from the same values and the fields the C++ side always sends (the header, the map id, the phase, the limits)."""
    out = subprocess.run([str(BIN), "--emit-homemap"], check=True, capture_output=True, text=True, timeout=60).stdout
    rows = [line.split() for line in out.splitlines() if line.startswith("hm ")]
    assert len(rows) == 8
    for seq, r in enumerate(rows, start=1):
        _, home_map, fixes, age, shift, sx, sy, valid, phase, hexb = r
        want = pb.MapStatus(header=pb.Header(source_time_ns=1765000000123456789, synced=True, seq=seq), map_id="map-20261211-090000",
                            home_phase=s(phase), home_map=bool(int(home_map)), home_fixes=int(fixes), home_fix_age_s=f(age),
                            home_fix_shift_m=f(shift), home_stage_x_m=f(sx), home_stage_y_m=f(sy), home_stage_valid=bool(int(valid)))
        want.explore_state = pb.EXPLORE_IDLE                     # (the C++ side always writes the state, what it does and why the last run ended)
        want.activity = pb.ACTIVITY_NONE
        want.end_reason = pb.END_NONE
        want.limits.SetInParent()
        assert bytes.fromhex(hexb) == want.SerializeToString(deterministic=True), r
        got = pb.MapStatus()
        got.ParseFromString(bytes.fromhex(hexb))
        assert (got.home_map, got.home_fixes, got.home_stage_valid) == (bool(int(home_map)), int(fixes), bool(int(valid)))


HAS_SENSORS = "sensors" in pb.MapStatus.DESCRIPTOR.fields_by_name
needs_sensors = pytest.mark.skipif(not HAS_SENSORS, reason="robo-control without MapStatus.sensors (robo-control#205): ROBO_CONTROL_DIR must have it")


@needs_sensors
def test_the_status_carries_the_sensors_state():
    """MapStatus 38 (sensors) and 39 (no_gyro_run): the C++ bytes are the library's for a message built here from the same values."""
    out = subprocess.run([str(BIN), "--emit-sensors"], check=True, capture_output=True, text=True, timeout=60).stdout
    rows = [line.split() for line in out.splitlines() if line.startswith("se ")]
    assert len(rows) == 4
    for seq, r in enumerate(rows, start=1):
        _, no_gyro, n, desc, hexb = r
        want = pb.MapStatus(header=pb.Header(source_time_ns=1765000000123456789, synced=True, seq=seq), map_id="map-20261215-090000",
                            no_gyro_run=bool(int(no_gyro)))
        for item in ([] if desc == "-" else desc.split(",")):
            kind, state, reason = item.split(":")
            want.sensors.add(kind=int(kind), state=int(state), reason=s(reason))
        want.explore_state = pb.EXPLORE_IDLE
        want.activity = pb.ACTIVITY_NONE
        want.end_reason = pb.END_NONE
        want.limits.SetInParent()
        assert bytes.fromhex(hexb) == want.SerializeToString(deterministic=True), r
        got = pb.MapStatus()
        got.ParseFromString(bytes.fromhex(hexb))
        assert len(got.sensors) == int(n) and got.no_gyro_run == bool(int(no_gyro))
    assert pb.MapStatus.FromString(bytes.fromhex(rows[2][4])).sensors[0].state == pb.SENSOR_ABSENT


TRAIL_BIN = pathlib.Path(os.environ.get("TRAIL_WIRE_BIN", REPO / "build/test/test_trail_wire"))


@needs_trail
def test_the_trail_message_is_the_librarys():
    """MapTrail: header, map_id, revision, spacing_m, packed x_mm / y_mm (sint32) and flags (uint32), first and last stamp and the clock:
    built here from the values on each line, the bytes are the C++ side's (the publisher's own, with its stamps, for the first line)."""
    if not TRAIL_BIN.exists():
        pytest.fail("%s is not built: make build/test/test_trail_wire (make sim-test does)" % TRAIL_BIN)
    out = subprocess.run([str(TRAIL_BIN), "--emit"], check=True, capture_output=True, text=True, timeout=60).stdout
    rows = [line.split() for line in out.splitlines() if line.startswith("tr ")]
    assert len(rows) == 4

    def ints(tok):
        return [] if tok == "-" else [int(v) for v in tok.split(",")]
    sizes = []
    for r in rows:
        _, map_id, rev, spacing, first, last, clock, seq, time_ns, synced, xs, ys, fs, hexb = r
        want = pb.MapTrail(header=pb.Header(source_time_ns=int(time_ns), synced=bool(int(synced)), seq=int(seq)), map_id=s(map_id), revision=int(rev),
                           spacing_m=f(spacing), x_mm=ints(xs), y_mm=ints(ys), flags=ints(fs), first_stamp_ns=int(first), last_stamp_ns=int(last),
                           stamp_clock=int(clock))
        assert bytes.fromhex(hexb) == want.SerializeToString(deterministic=True), r[:10]
        got = pb.MapTrail()
        got.ParseFromString(bytes.fromhex(hexb))
        assert list(got.x_mm) == ints(xs) and list(got.flags) == ints(fs)
        sizes.append(len(hexb) // 2)
    assert rows[0][1] == "726f6f6d2d31" and int(rows[0][6]) == pb.TIME_BASE_UTC and int(rows[1][6]) == pb.TIME_BASE_BOOT
    first = pb.MapTrail()
    first.ParseFromString(bytes.fromhex(rows[0][-1]))
    assert len(first.x_mm) == 20 and first.flags[0] == pb.TRAIL_SEGMENT_START and first.flags[8] == pb.TRAIL_BY_HAND and first.flags[15] == pb.TRAIL_SEGMENT_START
    assert 10000 < sizes[3] < 24576                              # a full trail of ordinary coordinates: about 14 KB (the limit is kMaxTrailBytes)


HAS_GO_HOME = hasattr(pb, "MAP_COMMAND_GO_HOME")
needs_go_home = pytest.mark.skipif(not HAS_GO_HOME, reason="robo-control without MAP_COMMAND_GO_HOME (robo-control#131, rover-bot#149)")


@needs_go_home
def test_cpp_reads_a_go_home_command():
    """MAP_COMMAND_GO_HOME (7): the kind and the limits' time limit and speed cap are read as the library wrote them."""
    cmds = [pb.MapCommand(requester="console", request_id=31, kind=pb.MAP_COMMAND_GO_HOME),
            pb.MapCommand(requester="console", request_id=32, kind=pb.MAP_COMMAND_GO_HOME,
                          limits=pb.ExploreLimits(time_limit_s=120, speed_cap_mps=0.1)),
            pb.MapCommand(requester="console", request_id=33, kind=pb.MAP_COMMAND_GO_HOME,
                          limits=pb.ExploreLimits(has_box=True, box_min_x_m=-1, box_max_x_m=2, box_min_y_m=-1, box_max_y_m=2, time_limit_s=60))]
    inp = "".join(c.SerializeToString().hex() + "\n" for c in cmds)
    out = subprocess.run([str(BIN), "--decode"], input=inp, check=True, capture_output=True, text=True, timeout=60).stdout
    rows = [line.split() for line in out.splitlines() if line.strip()]
    assert len(rows) == len(cmds)
    for c, r in zip(cmds, rows):
        assert r[0] == "cmd" and r[1] == "1", r
        assert int(r[2]) == c.request_id and int(r[3]) == c.kind == 7
        assert f(r[9]) == pytest.approx(c.limits.time_limit_s) and f(r[10]) == pytest.approx(c.limits.speed_cap_mps)


HAS_AT_HOME = hasattr(pb, "MapStatus") and "map_unverified" in pb.MapStatus.DESCRIPTOR.fields_by_name
needs_at_home = pytest.mark.skipif(not HAS_AT_HOME, reason="robo-control without MapStatus.map_unverified and MapCommand.at_home "
                                   "(robo-control's rover-bot#46 pull request for the confirm-position button)")


@needs_at_home
def test_the_status_carries_map_unverified():
    """MapStatus.map_unverified (30): the C++ bytes are the library's, set and not."""
    out = subprocess.run([str(BIN), "--emit-unverified"], check=True, capture_output=True, text=True, timeout=60).stdout
    rows = [line.split() for line in out.splitlines() if line.startswith("su ")]
    assert len(rows) == 2
    for _, flag, hexb in rows:
        got = pb.MapStatus()
        got.ParseFromString(bytes.fromhex(hexb))
        assert got.map_unverified == bool(int(flag))
        # a freshly started mapper's status: IDLE, no activity, no run ended (the schema's value 1 of each: fields 5 to 7), an empty limits (14)
        want = pb.MapStatus(header=got.header, map_id=got.map_id, explore_state=pb.EXPLORE_IDLE, activity=pb.ACTIVITY_NONE,
                            end_reason=pb.END_NONE, map_unverified=bool(int(flag)))
        want.limits.SetInParent()
        assert bytes.fromhex(hexb) == want.SerializeToString(deterministic=True)
        assert hexb.endswith("f00101") == bool(int(flag)), "field 30 (tag f0 01) is on the wire exactly when set"


@needs_at_home
def test_cpp_reads_a_load_at_home():
    """MapCommand.at_home (8) on LOAD_MAP: read as the library wrote it, and false when it is not set."""
    cmds = [pb.MapCommand(requester="tom@desk console", request_id=51, kind=pb.MAP_COMMAND_LOAD_MAP, name="hall", at_home=True),
            pb.MapCommand(requester="tom@desk console", request_id=52, kind=pb.MAP_COMMAND_LOAD_MAP, name="hall")]
    inp = "".join(c.SerializeToString().hex() + "\n" for c in cmds)
    out = subprocess.run([str(BIN), "--decode-at-home"], input=inp, check=True, capture_output=True, text=True, timeout=60).stdout
    rows = [line.split(None, 4) for line in out.splitlines() if line.strip()]
    assert [r[:4] for r in rows] == [["ah", "1", str(pb.MAP_COMMAND_LOAD_MAP), "1"], ["ah", "1", str(pb.MAP_COMMAND_LOAD_MAP), "0"]]


@needs_go_home
def test_the_status_carries_the_go_home_fields():
    """MapStatus.home_phase (27), home_park_error_m (28), home_seen (29): the C++ bytes are the library's."""
    out = subprocess.run([str(BIN), "--emit-home"], check=True, capture_output=True, text=True, timeout=60).stdout
    rows = [line.split() for line in out.splitlines() if line.startswith("sg ")]
    assert len(rows) == 7
    for r in rows:
        _, phase, err, seen, state, end, text, hexb = r
        got = pb.MapStatus()
        got.ParseFromString(bytes.fromhex(hexb))
        assert got.home_phase == ("" if phase == "-" else bytes.fromhex(phase).decode())
        assert got.home_park_error_m == pytest.approx(float.fromhex(err)) and got.home_seen == bool(int(seen))
        assert got.explore_state == int(state) and got.end_reason == int(end)
        assert got.end_text == ("" if text == "-" else bytes.fromhex(text).decode())
        assert got.reply_kind == pb.MAP_COMMAND_GO_HOME
        assert got.activity == pb.ACTIVITY_NONE
        want = pb.MapStatus(header=got.header, map_id=got.map_id, explore_state=got.explore_state, activity=got.activity, end_reason=got.end_reason,
                            end_text=got.end_text, home_phase=got.home_phase, home_park_error_m=got.home_park_error_m,
                            home_seen=got.home_seen, reply_kind=got.reply_kind)
        want.limits.SetInParent()
        assert bytes.fromhex(hexb) == want.SerializeToString(deterministic=True)


HAS_JOIN = hasattr(pb, "MapJoinReport")
needs_join = pytest.mark.skipif(not HAS_JOIN, reason="robo-control without MAP_COMMAND_JOIN_MAPS and MapStatus.join (rover-bot#164): ROBO_CONTROL_DIR "
                                "must have that schema")


@needs_join
def test_the_status_carries_the_join_report():
    """MapStatus.join (40, MapJoinReport) and a reply_text of up to 400 bytes (a join's refusal carries slam-join's numbers): the C++ bytes
    are the library's, for a join running, a dry run that would join and a refusal."""
    out = subprocess.run([str(BIN), "--emit-join"], check=True, capture_output=True, text=True, timeout=60).stdout
    rows = [line.split()[1] for line in out.splitlines() if line.startswith("sj ")]
    assert len(rows) == 3
    base = dict(map_a="lab", map_b="lab later", result_name="join-lab-lab later")
    reports = [pb.MapJoinReport(request_id=900, running=True, dry_run=True, **base),
               pb.MapJoinReport(request_id=901, dry_run=True, joined=True, has_transform=True, t_x_m=0.125, t_y_m=-0.0625, t_heading_rad=0.05,
                                t_sd_m=0.0707, t_sd_heading_rad=0.0496, matches_used=56, matches_left_out=7, home_used=True, frame_is_b=True,
                                stations_a=132, stations_b=74, seconds=11.5, **base),
               pb.MapJoinReport(request_id=902, matches_used=34, matches_left_out=37, seconds=9.75, **base)]
    replies = [(False, pb.REFUSAL_NONE, ""), (True, pb.REFUSAL_NONE, "would join"), (False, pb.REFUSAL_JOIN_REFUSED, "w" * 400)]
    for k, (hexb, report, (acc, ref, text)) in enumerate(zip(rows, reports, replies)):
        got = pb.MapStatus.FromString(bytes.fromhex(hexb))
        want = pb.MapStatus(header=got.header, map_id="map-20261216-010000", explore_state=pb.EXPLORE_IDLE, activity=pb.ACTIVITY_NONE,
                            end_reason=pb.END_NONE, reply_to=900 + k, reply_kind=pb.MAP_COMMAND_JOIN_MAPS, reply_accepted=acc, reply_refusal=ref,
                            reply_text=text, join=report)
        want.limits.SetInParent()
        assert got.header.seq == 40 + k
        assert bytes.fromhex(hexb) == want.SerializeToString(deterministic=True), k
    assert pb.MapStatus.FromString(bytes.fromhex(rows[1])).join.t_x_m == pytest.approx(0.125)


HAS_SOLVED_ORIGIN = HAS_JOIN and "has_solved_origin" in pb.MapJoinReport.DESCRIPTOR.fields_by_name


@pytest.mark.skipif(not HAS_SOLVED_ORIGIN, reason="robo-control without MapJoinReport.has_solved_origin (rover-bot#164, the join preview): "
                    "ROBO_CONTROL_DIR must have that schema")
def test_the_join_report_carries_bs_origin_after_the_solve():
    """MapJoinReport 21 to 24: B's origin in A's frame after the joined graph's solve, for the console's preview; the C++ bytes are the library's."""
    out = subprocess.run([str(BIN), "--emit-join"], check=True, capture_output=True, text=True, timeout=60).stdout
    rows = [line.split()[1] for line in out.splitlines() if line.startswith("so ")]
    assert len(rows) == 1
    got = pb.MapStatus.FromString(bytes.fromhex(rows[0]))
    report = pb.MapJoinReport(request_id=903, dry_run=True, joined=True, has_transform=True, matches_used=8, matches_left_out=1, home_used=True,
                              map_a="lab", map_b="lab later", result_name="join-lab-lab later", has_solved_origin=True, b_origin_x_m=-0.003,
                              b_origin_y_m=0.033, b_origin_heading_rad=-0.0089)
    want = pb.MapStatus(header=got.header, map_id="map-20261216-010000", explore_state=pb.EXPLORE_IDLE, activity=pb.ACTIVITY_NONE,
                        end_reason=pb.END_NONE, reply_to=903, reply_kind=pb.MAP_COMMAND_JOIN_MAPS, reply_accepted=True, join=report)
    want.limits.SetInParent()
    assert got.header.seq == 43
    assert bytes.fromhex(rows[0]) == want.SerializeToString(deterministic=True)
    assert got.join.b_origin_y_m == pytest.approx(0.033) and got.join.has_solved_origin


@needs_join
def test_cpp_reads_a_join_command():
    """MapCommand JOIN_MAPS with join_a (9), join_b (10), dry_run (11), load_joined (12) and the name (6): read as the library wrote them."""
    cmds = [pb.MapCommand(requester="tom@mac console", request_id=61, kind=pb.MAP_COMMAND_JOIN_MAPS, join_a="lab", join_b="lab later",
                          name="both", dry_run=True),
            pb.MapCommand(request_id=62, kind=pb.MAP_COMMAND_JOIN_MAPS, join_a="lab", join_b="hall", load_joined=True),
            pb.MapCommand(request_id=63, kind=pb.MAP_COMMAND_JOIN_MAPS, join_a="ł" * 100, join_b="b")]
    inp = "".join(c.SerializeToString().hex() + "\n" for c in cmds)
    out = subprocess.run([str(BIN), "--decode-join"], input=inp, check=True, capture_output=True, text=True, timeout=60).stdout
    rows = [line.split() for line in out.splitlines() if line.strip()]
    assert rows[0][:8] == ["jn", "1", str(pb.MAP_COMMAND_JOIN_MAPS), "lab".encode().hex(), "lab later".encode().hex(), "both".encode().hex(), "1", "0"]
    assert rows[1][:8] == ["jn", "1", str(pb.MAP_COMMAND_JOIN_MAPS), "lab".encode().hex(), "hall".encode().hex(), "-", "0", "1"]
    assert s(rows[2][3]) == "ł" * 100 and s(rows[2][4]) == "b"
    for r in rows:  # no alignment sent (a sender from before it writes the same bytes): none read
        assert r[8] == "0" and [float.fromhex(v) for v in r[9:]] == [0, 0, 0]


HAS_ALIGN = HAS_JOIN and "has_align" in pb.MapCommand.DESCRIPTOR.fields_by_name
needs_align = pytest.mark.skipif(not HAS_ALIGN, reason="robo-control without MapCommand.has_align (rover-bot#164, an operator's alignment): "
                                 "ROBO_CONTROL_DIR must have that schema")


@needs_align
def test_cpp_reads_an_operators_alignment():
    """MapCommand 13 to 16 as the library writes them; zeros with the flag are an alignment, the numbers alone are not."""
    join = dict(kind=pb.MAP_COMMAND_JOIN_MAPS, join_a="lab", join_b="hall")
    cmds = [pb.MapCommand(request_id=71, has_align=True, align_x_m=1.3, align_y_m=-0.7, align_heading_rad=0.436, **join),
            pb.MapCommand(request_id=72, has_align=True, **join),
            pb.MapCommand(request_id=73, align_x_m=1.5, **join)]
    inp = "".join(c.SerializeToString().hex() + "\n" for c in cmds)
    out = subprocess.run([str(BIN), "--decode-join"], input=inp, check=True, capture_output=True, text=True, timeout=60).stdout
    rows = [line.split() for line in out.splitlines() if line.strip()]
    assert [(r[1], r[8]) for r in rows] == [("1", "1"), ("1", "1"), ("1", "0")]
    for r, c in zip(rows, cmds):
        assert [float.fromhex(v) for v in r[9:]] == [c.align_x_m, c.align_y_m, c.align_heading_rad]
    assert pb.REFUSAL_BAD_ALIGNMENT == 16  # map_command_wire.hpp kRefBadAlignment


HAS_CONTINUE = HAS_JOIN and hasattr(pb, "MAP_COMMAND_JOIN_AND_CONTINUE") and "continued" in pb.MapJoinReport.DESCRIPTOR.fields_by_name
needs_continue = pytest.mark.skipif(not HAS_CONTINUE, reason="robo-control without MAP_COMMAND_JOIN_AND_CONTINUE and MapJoinReport 33 to 40 "
                                    "(rover-bot#164, continue map A from here): ROBO_CONTROL_DIR must have that schema")


@needs_continue
def test_cpp_reads_a_join_and_continue_command():
    """MAP_COMMAND_JOIN_AND_CONTINUE (10) with A, an optional B (the name the map being built is saved under), the name and a dry run."""
    cmds = [pb.MapCommand(requester="tom@mac console", request_id=81, kind=pb.MAP_COMMAND_JOIN_AND_CONTINUE, join_a="lab"),
            pb.MapCommand(request_id=82, kind=pb.MAP_COMMAND_JOIN_AND_CONTINUE, join_a="lab", join_b="corner", name="house", dry_run=True,
                          has_align=True, align_x_m=0.5)]
    inp = "".join(c.SerializeToString().hex() + "\n" for c in cmds)
    out = subprocess.run([str(BIN), "--decode-join"], input=inp, check=True, capture_output=True, text=True, timeout=60).stdout
    rows = [line.split() for line in out.splitlines() if line.strip()]
    assert pb.MAP_COMMAND_JOIN_AND_CONTINUE == 10  # map_command_wire.hpp kCmdJoinAndContinue
    assert rows[0][:8] == ["jn", "1", "10", "lab".encode().hex(), "-", "-", "0", "0"]
    assert rows[1][:9] == ["jn", "1", "10", "lab".encode().hex(), "corner".encode().hex(), "house".encode().hex(), "1", "0", "1"]
    assert float.fromhex(rows[1][9]) == 0.5


@needs_continue
def test_the_join_report_carries_the_rovers_pose_for_continue():
    """MapJoinReport 33 to 40 (JOIN_AND_CONTINUE): the C++ bytes are the library's."""
    out = subprocess.run([str(BIN), "--emit-join"], check=True, capture_output=True, text=True, timeout=60).stdout
    rows = [line.split()[1] for line in out.splitlines() if line.startswith("sc ")]
    assert len(rows) == 1
    got = pb.MapStatus.FromString(bytes.fromhex(rows[0]))
    want = pb.MapStatus.FromString(bytes.fromhex([line.split()[1] for line in out.splitlines() if line.startswith("sa ")][0]))
    want.reply_kind = pb.MAP_COMMAND_JOIN_AND_CONTINUE
    j = want.join
    j.dry_run = False
    j.continue_here = j.has_carried_pose = j.continued = True
    j.carried_x_m, j.carried_y_m, j.carried_heading_rad, j.carried_sd_m, j.carried_sd_heading_rad = 1.25, -0.5, 0.3, 0.0625, 0.04
    assert got == want and bytes.fromhex(rows[0]) == want.SerializeToString(deterministic=True)
    assert got.join.carried_x_m == 1.25 and got.join.continued


@pytest.mark.skipif(not hasattr(pb, "REFUSAL_NOT_CONTINUED"), reason="robo-control without REFUSAL_NOT_CONTINUED (rover-bot#164): "
                    "ROBO_CONTROL_DIR must have that schema")
def test_a_join_held_and_not_gone_on_with_is_not_continued():
    """A JOIN_AND_CONTINUE whose joined map is saved and not gone on with: the code C++ answers is the library's."""
    out = subprocess.run([str(BIN), "--emit-join"], check=True, capture_output=True, text=True, timeout=60).stdout
    rows = [line.split()[1] for line in out.splitlines() if line.startswith("sn ")]
    assert len(rows) == 1
    got = pb.MapStatus.FromString(bytes.fromhex(rows[0]))
    want = pb.MapStatus.FromString(bytes.fromhex([line.split()[1] for line in out.splitlines() if line.startswith("sc ")][0]))
    want.reply_accepted, want.reply_refusal, want.join.continued = False, pb.REFUSAL_NOT_CONTINUED, False
    assert got == want and bytes.fromhex(rows[0]) == want.SerializeToString(deterministic=True)
    assert got.join.joined and not got.reply_accepted


@needs_align
def test_the_join_report_carries_the_alignment_and_how_far_b_ended_from_it():
    """MapJoinReport 25 to 32: the C++ bytes are the library's."""
    out = subprocess.run([str(BIN), "--emit-join"], check=True, capture_output=True, text=True, timeout=60).stdout
    rows = [line.split()[1] for line in out.splitlines() if line.startswith("sa ")]
    assert len(rows) == 1
    got = pb.MapStatus.FromString(bytes.fromhex(rows[0]))
    want = pb.MapStatus.FromString(bytes.fromhex([line.split()[1] for line in out.splitlines() if line.startswith("so ")][0]))
    j = want.join
    j.has_align = j.align_decided = j.has_align_off = True
    j.align_x_m, j.align_y_m, j.align_heading_rad, j.align_off_m, j.align_off_heading_rad = 0.25, -0.125, 0.1, 0.3, -0.1089
    assert got == want and bytes.fromhex(rows[0]) == want.SerializeToString(deterministic=True)
