"""The explore director's messages (rover-bot#148), byte for byte against robo-control's generated classes.

`test_explore_wire --emit-director` prints ExploreCandidates (the offer the explorer publishes before a choice) with
the candidates that went into each; every one must decode to the message the library builds from the same numbers and
be the library's own deterministic bytes. `--decode` reads ExploreChoice messages the library serialised (the director's
answer) and prints what the C++ reader made of each.

`unknown_m2` (ExploreCandidate field 10, robo-control#122's candidate-gain change) may be missing from an older
generated copy: the rows that carry a gain are then checked without it, and the gain's own test is skipped.
"""
import os
import pathlib
import subprocess

import pytest

import robo_v1_pb2 as pb

HERE = pathlib.Path(__file__).resolve().parent
REPO = HERE.parent.parent
BIN = pathlib.Path(os.environ.get("EXPLORE_WIRE_BIN", REPO / "build/test/test_explore_wire"))
HAS_GAIN = "unknown_m2" in pb.ExploreCandidate.DESCRIPTOR.fields_by_name
HAS_INFO = "for_information" in pb.ExploreCandidates.DESCRIPTOR.fields_by_name     # robo-control#124


def run(arg, stdin=None):
    if not BIN.exists():
        pytest.fail("%s is not built: make build/test/test_explore_wire (make sim-test does)" % BIN)
    return subprocess.run([str(BIN), arg], input=stdin, check=True, capture_output=True, text=True, timeout=60).stdout


@pytest.fixture(scope="module")
def offers():
    out = [line.split() for line in run("--emit-director").splitlines() if line.strip()]
    cases: list = []
    for r in out:
        if r[0] == "cand":
            cases.append({"row": r, "cands": []})
        else:
            cases[-1]["cands"].append(r)
    return cases


def f(tok):
    return float.fromhex(tok)


def build(case, with_gain):
    r = case["row"]
    (_, map_id, dec, wait, x, y, yaw, t, path, has_box, bx0, by0, bx1, by1, tl, sp, director, seq, t_ns, syn, n, _variant, info,
     _hex) = r
    m = pb.ExploreCandidates(header=pb.Header(source_time_ns=int(t_ns), synced=bool(int(syn)), seq=int(seq)),
                             map_id="" if map_id == "-" else map_id, decision_id=int(dec), wait_s=f(wait),
                             pose=pb.Pose2D(x_m=f(x), y_m=f(y), yaw_rad=f(yaw)), explore_time_s=f(t), path_m=f(path),
                             limits=pb.ExploreLimits(has_box=bool(int(has_box)), box_min_x_m=f(bx0), box_min_y_m=f(by0), box_max_x_m=f(bx1),
                                                     box_max_y_m=f(by1), time_limit_s=f(tl), speed_cap_mps=f(sp), director=int(director)))
    if int(info):
        m.for_information = True                 # (ExploreCandidates field 10; HAS_INFO says the generated copy has it)
    assert len(case["cands"]) == int(n)
    for c in case["cands"]:
        _, cid, cx, cy, size, cpath, reach, tries, stops, own, gain = c
        cand = m.candidates.add(id=int(cid), x_m=f(cx), y_m=f(cy), size_m=f(size), path_m=f(cpath), reachable=bool(int(reach)),
                                tries=int(tries), stops=int(stops), own_choice=bool(int(own)))
        if with_gain:
            cand.unknown_m2 = f(gain)
    return m


def test_the_offer_is_the_librarys(offers):
    assert len(offers) >= 5
    for case in offers:
        has_gain = any(f(c[-1]) != 0 for c in case["cands"])
        if (has_gain and not HAS_GAIN) or (int(case["row"][-2]) and not HAS_INFO):
            continue
        want = build(case, with_gain=HAS_GAIN)
        raw = bytes.fromhex(case["row"][-1])
        got = pb.ExploreCandidates()
        got.ParseFromString(raw)
        assert got == want, "C++ bytes decode to a different offer: %s" % " ".join(case["row"][:-1])
        assert raw == want.SerializeToString(deterministic=True), "bytes differ from the library's: %s" % " ".join(case["row"][:-1])


def test_the_offer_without_gain_decodes_in_an_older_copy(offers):
    """A candidate with no gain writes no field 10: the same bytes as before the field existed."""
    case = next(c for c in offers if not any(f(x[-1]) != 0 for x in c["cands"]) and c["cands"])
    got = pb.ExploreCandidates()
    got.ParseFromString(bytes.fromhex(case["row"][-1]))
    assert len(got.candidates) == len(case["cands"])
    assert got.limits.director == pb.DIRECTOR_EXTERNAL or got.limits.director == pb.DIRECTOR_ONBOARD or got.limits.director == 0
    assert sum(1 for c in got.candidates if c.own_choice) >= 1


@pytest.mark.skipif(not HAS_GAIN, reason="the generated copy has no ExploreCandidate.unknown_m2 yet")
def test_the_gain_is_field_10(offers):
    case = next(c for c in offers if any(f(x[-1]) != 0 for x in c["cands"]))
    got = pb.ExploreCandidates()
    got.ParseFromString(bytes.fromhex(case["row"][-1]))
    assert [round(c.unknown_m2, 4) for c in got.candidates] == [round(f(x[-1]), 4) for x in case["cands"]]
    assert pb.ExploreCandidate.DESCRIPTOR.fields_by_name["unknown_m2"].number == 10


def decode_choices(msgs):
    lines = ["ch %s" % m.SerializeToString(deterministic=True).hex() for m in msgs]
    return [line.split() for line in run("--decode", "\n".join(lines) + "\n").splitlines()]


def test_the_choice_is_read():
    h = pb.Header(source_time_ns=1765000000123456789, synced=True, seq=5)
    msgs = [
        pb.ExploreChoice(header=h, director="qwen4:35b-a3b-nvfp4@100.122.143.78", decision_id=12, candidate_id=4,
                         reason="the_nearest_looks_like_a_doorway_it_has_already_tried", took_s=2.5, map_id="map-1"),
        pb.ExploreChoice(header=h, director="stub", decision_id=1, end=True, reason="nothing_left_worth_a_look"),
        pb.ExploreChoice(header=h, director="stub", decision_id=2 ** 40, candidate_id=0, reason="no_opinion"),
        pb.ExploreChoice(header=h, decision_id=3, candidate_id=4294967295),
    ]
    got = decode_choices(msgs)
    for g, m in zip(got, msgs):
        assert g[0] == "ch" and g[1] == "1"
        assert int(g[2]) == m.decision_id and int(g[3]) == m.candidate_id and int(g[4]) == int(m.end)
        assert f(g[5]) == m.took_s
        assert g[6] == (m.director or "-")
        assert g[7] == (m.reason or "-")
        assert g[8] == (m.map_id or "-")


def test_a_truncated_choice_is_refused():
    m = pb.ExploreChoice(header=pb.Header(seq=1), director="stub", decision_id=300, candidate_id=2, reason="x" * 40, map_id="map-1")
    raw = m.SerializeToString(deterministic=True)
    refused = 0
    for cut in range(1, len(raw)):
        g = [line.split() for line in run("--decode", "ch %s\n" % raw[:cut].hex()).splitlines()][0]
        refused += g[1] == "0"
    assert refused > 0
    assert [line.split() for line in run("--decode", "ch %s\n" % raw.hex()).splitlines()][0][1] == "1"
