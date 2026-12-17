"""The map messages roverslam publishes and reads, byte for byte against robo-control's generated Python classes.

roverslam writes `MapTiles` with a small hand-written encoder (pi/slam/map_encode.hpp, on pb_encode.hpp) and reads
`MapRequest` with the reader of state_decode.hpp, not the protobuf library. `test_map_publish --emit` prints, for
126 cases (an empty full map, an empty delta, one tile at the origin, negative and extreme coordinates, the largest
message, parts left at zero, 120 random messages), the inputs (a tile's 4096 cells as the pattern
`cell[i] = (i * a + b) mod 256`) and the bytes the encoder made. Here each case is built again as a Python
`MapTiles` and

  * the C++ bytes parse with the library and give the same message (C++ encodes, Python decodes), and
  * they are identical to what the library serialises for it (deterministic), so neither side differs in field
    order, in the omission of default values, or in the zigzag of a tile's coordinates.

The layer spec the cases carry is robo-control's own (`robo.slam.layer_spec("occupancy")`), so a change to what the
rover's layer is called or how it is scaled in robo-control fails here. The other direction, for `MapRequest`: the
requests the Python client sends (`Bus.request_all(map_tiles_key, MapRequest(...))`) are read by the C++ reader the
way they say, and junk is refused.
"""
import os
import pathlib
import subprocess
import sys
from typing import Any

import pytest

import robo_v1_pb2 as pb

if sys.platform != "linux":
    pytest.skip("roverslam is a Linux program: its tests run on Linux", allow_module_level=True)

slam = pytest.importorskip("robo.slam", reason="robo-control's Python on PYTHONPATH (make sim-test sets it)")

REPO = pathlib.Path(__file__).resolve().parents[2]
BIN = pathlib.Path(os.environ.get("MAP_PUBLISH_BIN", REPO / "build/test/test_map_publish"))


LAYER_NAMES = ("occupancy", "surface_gain", "stuck", "off_limits")


def spec_of(name):
    """robo-control's spec of a layer; off_limits's as the schema's comment gives it when robo-control is from before it (robo-control#98)."""
    try:
        return slam.layer_spec(name)
    except KeyError:
        if name == "off_limits":
            return pb.LayerSpec(name="off_limits", type=pb.CELL_UINT8, scale=1.0, unit="")
        raise


def pattern(a, b):
    return bytes(((i * a + b) & 0xFF) for i in range(4096))


def expected(tokens):
    t = iter(tokens)
    source_time, synced, seq, stamp = int(next(t)), int(next(t)), int(next(t)), int(next(t))
    map_id = next(t)
    revision, base, full = int(next(t)), int(next(t)), int(next(t))
    cell_m = float.fromhex(next(t))
    part, parts, n = int(next(t)), int(next(t)), int(next(t))
    tiles = []
    used = set()
    for _ in range(n):
        tx, ty, a, b, layer = (int(x) for x in next(t).split(":"))
        tiles.append(pb.MapTile(tx=tx, ty=ty, layer=LAYER_NAMES[layer], cells=pattern(a, b)))
        used.add(layer)
    mask = int(next(t).split(":")[1])
    # a full message describes every layer there is (the mask), an incremental one the layers its tiles use
    described = used | ({k for k in range(len(LAYER_NAMES)) if mask >> k & 1} if full else set())
    layers = [spec_of(LAYER_NAMES[k]) for k in sorted(described)]
    return pb.MapTiles(header=pb.Header(source_time_ns=source_time, synced=bool(synced), seq=seq),
                       map_id="" if map_id == "-" else map_id, revision=revision, base_revision=base, full=bool(full),
                       cell_m=cell_m, tile_cells=64, compression=pb.TILE_NONE, layers=layers, tiles=tiles,
                       part=part, parts=parts, stamp_ns=stamp, stamp_clock=pb.TIME_BASE_UTC)


def run(*args, stdin=None):
    if not BIN.exists():
        pytest.fail("%s is not built: make build/test/test_map_publish (make sim-test does)" % BIN)
    return subprocess.run([str(BIN), *args], check=True, capture_output=True, text=True, input=stdin, timeout=120).stdout


@pytest.fixture(scope="module")
def cases():
    rows = [line.split() for line in run("--emit").splitlines() if line.strip()]
    assert len(rows) >= 120
    return rows


def test_cpp_bytes_are_the_librarys(cases):
    for row in cases:
        *tokens, hexbytes = row
        want = expected(tokens)
        raw = bytes.fromhex(hexbytes)
        got = pb.MapTiles()
        got.ParseFromString(raw)
        assert got == want, "C++ bytes decode to a different message for %s" % " ".join(tokens[:14])
        assert raw == want.SerializeToString(deterministic=True), "C++ bytes differ from the library's serialisation for %s" % " ".join(tokens[:14])
        assert len(raw) <= slam.MAX_MESSAGE_BYTES


def test_a_message_of_every_kind_is_in_the_cases(cases):
    parsed = []
    for row in cases:
        m = pb.MapTiles()
        m.ParseFromString(bytes.fromhex(row[-1]))
        parsed.append(m)
    assert any(m.full and not m.tiles for m in parsed)
    assert any(not m.full and not m.tiles and not m.layers for m in parsed)
    assert any(len(m.tiles) == 7 for m in parsed)
    assert any(t.tx < 0 and t.ty > 0 for m in parsed for t in m.tiles)
    assert any(t.tx == 2147483647 and t.ty == -2147483648 for m in parsed for t in m.tiles)
    assert all(m.compression == pb.TILE_NONE and m.tile_cells == 64 for m in parsed)
    assert max(len(bytes.fromhex(r[-1])) for r in cases) < 32 * 1024
    spec = slam.layer_spec("occupancy")
    assert all(list(m.layers) == [spec] for m in parsed if (m.full or m.tiles) and all(t.layer == "occupancy" for t in m.tiles)
               and len(m.layers) == 1 and m.layers[0].name == "occupancy")
    # the layers: a full map of all four, one of two, an incremental of the surface only, one of stuck and occupancy
    names = [[s.name for s in m.layers] for m in parsed]
    assert ["occupancy", "surface_gain", "stuck", "off_limits"] in names
    assert ["surface_gain", "stuck"] in names
    assert any(m.layers and [s.name for s in m.layers] == ["surface_gain"] and not m.full for m in parsed)
    assert any([s.name for s in m.layers] == ["occupancy", "stuck"] and not m.full for m in parsed)
    assert all({t.layer for t in m.tiles} <= {s.name for s in m.layers} for m in parsed)


def test_the_tiles_decode_with_the_librarys_own_decoder(cases):
    row = next(r for r in cases if any(t.startswith("-64:63:7:7:") for t in r))
    m = pb.MapTiles()
    m.ParseFromString(bytes.fromhex(row[-1]))
    for t in m.tiles:
        arr = slam.decode_cells(t.cells, m.layers[0], m.compression, m.tile_cells)
        assert arr.shape == (64, 64) and arr.dtype.str == "|i1"


def test_the_layers_tiles_decode_by_their_own_spec(cases):
    seen = set()
    for row in cases:
        m = pb.MapTiles()
        m.ParseFromString(bytes.fromhex(row[-1]))
        specs = {s.name: s for s in m.layers}
        for t in m.tiles:
            arr = slam.decode_cells(t.cells, specs[t.layer], m.compression, m.tile_cells)
            assert arr.shape == (64, 64) and arr.dtype.str == ("|i1" if t.layer == "occupancy" else "|u1")
            seen.add(t.layer)
    assert seen == {"occupancy", "surface_gain", "stuck", "off_limits"}


def test_requests_are_read_as_the_client_means_them():
    reqs = [
        pb.MapRequest(),
        pb.MapRequest(header=pb.Header(source_time_ns=5, seq=9)),
        pb.MapRequest(map_id="map-20261206-134501"),
        pb.MapRequest(layers=["occupancy"]),
        pb.MapRequest(layers=["seen", "stuck"]),
        pb.MapRequest(layers=["surface_gain", "occupancy", "seen"], map_id="x"),
        pb.MapRequest(layers=["off_limits"]),
        pb.MapRequest(map_id="m" * 64),
        pb.MapRequest(map_id="m" * 65),
    ]
    out = run("--decode-requests", stdin="\n".join(r.SerializeToString().hex() for r in reqs) + "\n").splitlines()
    assert len(out) == len(reqs)
    for r, line in zip(reqs, out):
        fields = line.split()
        assert fields[0] == "ok", (r, line)
        mid = "-" if not r.map_id or len(r.map_id) > 64 else r.map_id
        assert fields[1] == mid
        assert fields[2] == str(int(bool(r.layers)))
        assert fields[3] == str(int(not r.layers or "occupancy" in r.layers))
        assert fields[4] == str(int(len(r.map_id) > 64))
        bits = {"occupancy": 1, "surface_gain": 2, "stuck": 4, "off_limits": 8}
        assert fields[5] == str(sum(bits.get(n, 0) for n in set(r.layers)) if r.layers else 15)
        assert fields[6:] == ["-", "0"]                         # no saved map named


HAS_SAVED_MAP = "saved_map" in pb.MapRequest.DESCRIPTOR.fields_by_name


@pytest.mark.skipif(not HAS_SAVED_MAP, reason="robo-control without MapRequest.saved_map (rover-bot#164): ROBO_CONTROL_DIR must have that schema")
def test_a_request_for_a_saved_map_is_read_with_its_name():
    """MapRequest.saved_map (4): the name as the console sends it (any characters, up to a name's 256 bytes); a longer one is flagged, not cut."""
    reqs = [pb.MapRequest(saved_map="lab", layers=["occupancy"]), pb.MapRequest(saved_map="kök 2 ł" * 3),
            pb.MapRequest(saved_map="n" * 256), pb.MapRequest(saved_map="n" * 257, map_id="x")]
    out = run("--decode-requests", stdin="\n".join(r.SerializeToString().hex() for r in reqs) + "\n").splitlines()
    assert len(out) == len(reqs)
    for r, line in zip(reqs, out):
        fields = line.split()
        assert fields[0] == "ok", (r, line)
        name = r.saved_map.encode()
        if len(name) > 256:
            assert fields[6:] == ["-", "1"]
        else:
            assert fields[6:] == [name.hex(), "0"]
    assert out[0].split()[3] == "1"                             # occupancy asked for


@pytest.mark.skipif(not HAS_SAVED_MAP, reason="robo-control without MapTiles.saved_map (rover-bot#164): ROBO_CONTROL_DIR must have that schema")
def test_a_saved_maps_answer_is_the_librarys_and_carries_its_name():
    """The answer to a request for a saved map (saved_map_answer.hpp): MapTiles.saved_map (15) is the name asked for, the parts are `full`, and
    the bytes are what the library serialises for the message they parse to; robo-control's MapMirror puts the parts together."""
    rows = [line.split() for line in run("--emit-saved").splitlines() if line.startswith("sm ")]
    by_name: dict[str, list[Any]] = {}
    for _, name_hex, hexb in rows:
        raw = bytes.fromhex(hexb)
        m = pb.MapTiles.FromString(raw)
        assert raw == m.SerializeToString(deterministic=True)
        assert m.saved_map == bytes.fromhex(name_hex).decode() and m.full and m.base_revision == 0
        assert [s.name for s in m.layers] == ["occupancy"] and m.layers[0] == spec_of("occupancy")
        by_name.setdefault(m.saved_map, []).append(m)
    assert sorted(by_name) == ["empty", "kök lab"]
    lab = by_name["kök lab"]
    assert [(m.part, m.parts) for m in lab] == [(1, 2), (2, 2)] and sum(len(m.tiles) for m in lab) == 9
    mirror = slam.MapMirror()
    assert all(mirror.apply(m) for m in lab)
    assert mirror.map_id == "map-20261217-010000" and len(mirror.tiles) == 9
    assert len(by_name["empty"]) == 1 and not by_name["empty"][0].tiles


def test_junk_is_not_a_request():
    # a tag with no length, a cut varint, a cut field, a varint that never ends, a cut string, field number 0
    junk = ["12", "8001", "0a05", "ffff", "1a096f63", "07"]
    out = run("--decode-requests", stdin="\n".join(junk) + "\n").splitlines()
    assert out == ["bad"] * len(junk)
