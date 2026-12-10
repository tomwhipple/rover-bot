"""The camera view message roverslam publishes, byte for byte against robo-control's generated Python classes.

roverslam writes `CameraView` (what it believes it sees, for the console's overlay: robo-control#125, docs/interfaces.md section 14)
with the hand-written encoder in pi/slam/camera_view.hpp, not the protobuf library. `test_camera_view --emit` prints one line per
case (an empty message, a typical far-rule stop, the near rule with a remembered foot at a panned head, the largest message, a frame
that was not followed, and 120 random ones): the message's fields as the encoder took them (hex floats, exact), and the bytes it made.
Here each case is built again as a Python `CameraView` and

  * the C++ bytes parse with the library and give the same message (C++ encodes, Python decodes), and
  * they are identical to what the library serialises for it (deterministic), so neither side differs in field order, packing or
    the omission of defaults.

The reverse is not needed: roverslam only publishes it. The mapping restated here is the one documented in camera_view.hpp and the
proto: band_state is a byte per band, the rows, ranges and lateral places are packed sint32, the corridor's edges are (u, v) pairs,
the stop line and a remembered foot's line are four numbers each and only when they are in the picture.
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
BIN = pathlib.Path(os.environ.get("CAMERA_VIEW_BIN", REPO / "build/test/test_camera_view"))


def parse(row):
    """(message, the bytes) for one --emit line."""
    *tokens, hexbytes = row
    t = iter(tokens)
    source_time, synced, seq, frame_ns = int(next(t)), int(next(t)), int(next(t)), int(next(t))
    bseq, iw, ih = int(next(t)), int(next(t)), int(next(t))
    pan = float.fromhex(next(t))
    used = int(next(t))
    hx = lambda s: b"" if s == "-" else bytes.fromhex(s)  # noqa: E731
    status = hx(next(t)).decode()
    bands, x0, bw, protos, gain256, _spare = (int(next(t)) for _ in range(6))
    state, rows, ranges, lats, flags = bytearray(), [], [], [], bytearray()
    for _ in range(bands):
        state.append(int(next(t)))
        rows.append(int(next(t)))
        ranges.append(int(next(t)))
        lats.append(int(next(t)))
        flags.append(int(next(t)))
    horizon, blind_row = float.fromhex(next(t)), float.fromhex(next(t))
    blind_range, half, lens, cn = (int(next(t)) for _ in range(4))
    cr, cl, cright = [], [], []
    for _ in range(cn):
        cr.append(int(next(t)))
        cl += [int(next(t)), int(next(t))]
        cright += [int(next(t)), int(next(t))]
    rule, stop_range, rest_gap, has_line = (int(next(t)) for _ in range(4))
    line = [int(next(t)) for _ in range(4)]
    foot, trusted, frange, fbearing, fband, fframes, nrem = (int(next(t)) for _ in range(7))
    rems = []
    for _ in range(nrem):
        rems.append([int(next(t)) for _ in range(6)])
    stopping, vage = int(next(t)), int(next(t))
    verdict, model, camera = hx(next(t)).decode(), hx(next(t)).decode(), hx(next(t)).decode()

    m = pb.CameraView(
        header=pb.Header(source_time_ns=source_time, synced=bool(synced), seq=seq), camera=camera, frame_ns=frame_ns,
        frame_clock=pb.TIME_BASE_UTC, frame_seq=bseq, image_width=iw, image_height=ih, pan_rad=pan, status=status,
        used=bool(used), horizon_row=horizon, blind_row=blind_row, blind_range_mm=blind_range, band_x0=x0, band_width=bw,
        bands=bands, band_state=bytes(state), band_row=rows, band_range_mm=ranges, band_lateral_mm=lats,
        band_flags=bytes(flags), corridor_half_mm=half, corridor_range_mm=cr, corridor_left=cl, corridor_right=cright,
        lens_ahead_of_front_mm=lens, floor_model=model, model_protos=protos, exposure_gain=gain256 / 256)
    s = m.stop
    s.rule = rule
    s.stop_range_mm = stop_range
    s.rest_gap_mm = rest_gap
    if has_line:
        s.stop_line.extend(line)
    s.foot = bool(foot)
    s.foot_range_mm = frange
    s.foot_bearing_mrad = fbearing
    s.foot_band = fband
    s.foot_trusted = bool(trusted)
    s.foot_frames = fframes
    for r in rems:
        f = s.remembered.add(range_mm=r[0], visible=bool(r[1]))
        if r[1]:
            f.line.extend(r[2:6])
    s.stopping = bool(stopping)
    s.verdict = verdict
    s.verdict_age_ms = vage
    return m, bytes.fromhex(hexbytes)


@pytest.fixture(scope="module")
def cases():
    if not BIN.exists():
        pytest.fail("%s is not built: make build/test/test_camera_view (make sim-test does)" % BIN)
    out = subprocess.run([str(BIN), "--emit"], check=True, capture_output=True, text=True, timeout=60).stdout
    rows = [line.split() for line in out.splitlines() if line.strip()]
    assert len(rows) >= 120
    return rows


def test_cpp_bytes_are_the_librarys(cases):
    for row in cases:
        want, raw = parse(row)
        got = pb.CameraView()
        got.ParseFromString(raw)
        assert got == want, "C++ bytes decode to a different message for %s" % " ".join(row[:12])
        assert raw == want.SerializeToString(deterministic=True), \
            "C++ bytes differ from the library's serialisation for %s" % " ".join(row[:12])


def test_fields_a_console_reads(cases):
    # the typical case spelled out, so a mapping the two sides share by mistake still shows
    row = cases[1]
    m = pb.CameraView.FromString(parse(row)[1])
    assert m.camera == "mast" and m.frame_clock == pb.TIME_BASE_UTC and m.frame_seq == 7
    assert (m.image_width, m.image_height, m.bands, m.band_width, m.band_x0) == (648, 486, 40, 16, 4)
    assert len(m.band_state) == len(m.band_row) == len(m.band_range_mm) == len(m.band_lateral_mm) == len(m.band_flags) == 40
    assert m.band_state[0] == pb.CAMERA_BAND_UNKNOWN and m.band_state[2] == pb.CAMERA_BAND_FOOT and m.band_state[34] == pb.CAMERA_BAND_CLEAR
    assert m.used and m.status == "used"
    assert list(m.corridor_range_mm) == [400, 500, 600, 800, 1000, 1250, 1500, 1750, 2000, 2400]
    assert len(m.corridor_left) == len(m.corridor_right) == 20
    s = m.stop
    assert s.rule == pb.CAMERA_STOP_FAR and s.stop_range_mm == 720 and len(s.stop_line) == 4
    assert s.foot and s.foot_trusted and 500 < s.foot_range_mm < 600 and s.foot_frames == 2
    assert s.stopping and s.verdict == "camera stop: nearest floor end 56 cm at bearing -15 deg, stop distance 72 cm"
    assert m.floor_model == "6 prototypes, exposure gain x1.00" and m.model_protos == 6 and m.exposure_gain == 1.0


def test_sizes_are_small(cases):
    sizes = [len(bytes.fromhex(r[-1])) for r in cases]
    assert max(sizes) < 2048
    assert len(bytes.fromhex(cases[1][-1])) < 800        # the typical message
