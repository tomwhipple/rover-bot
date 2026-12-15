"""The twin's time-of-flight sensor (sim/tof_model.py, rover-bot#143): the rule on its own (seeded, so each run draws the same numbers) and the
sampler on the lab world, where the geometry decides every reading: the lowest row meets the carpet at 0.165 / sin(19.7 degrees) = 0.49 m."""
import math
import pathlib
import random
import sys

import pytest

HERE = pathlib.Path(__file__).resolve().parent
SIM = HERE.parent
sys.path.insert(0, str(SIM))

import tof_model  # noqa: E402

N = tof_model.SUB * tof_model.SUB


def zone(gid, dist, rho, share=1.0, ok=True):
    return [(gid, dist, rho, ok)] * int(round(share * N))


def test_the_twins_frames_are_the_scenes_orientation():
    """rover-bot#240 gap 3: the twin's frame has column 0 on the LEFT (+y in the head's frame) and row 0 on top (+z), as seen from behind the sensor.
    That is the orientation the real sensor's frames have once the new head's mount setting (slam_tof_flip_cols = 1) is applied where they enter
    roverslam, so roverslam applies no flip to the twin's frames (main.cpp)."""
    d = tof_model.zone_directions(8, sub=1)
    assert d[3, 0, 0, 1] > 0 > d[3, 7, 0, 1], "column 0 looks to the left (+y), column 7 to the right"
    assert d[0, 3, 0, 2] > 0 > d[7, 3, 0, 2], "row 0 looks up (+z), row 7 down"


def test_max_range_follows_table_19():
    assert tof_model.max_range_m(0.88, 0.0) == pytest.approx(4.0)
    assert tof_model.max_range_m(0.88, 5.0) == pytest.approx(1.32)
    assert tof_model.max_range_m(0.17, 0.0) == pytest.approx(1.95)
    assert tof_model.max_range_m(0.17, 5.0) < tof_model.max_range_m(0.17, 0.0), "daylight shortens the range"
    assert tof_model.max_range_m(0.03, 0.0) < 0.9, "a black target is seen only close"
    assert tof_model.max_range_m(0.54, 0.0) < tof_model.max_range_m(0.88, 0.0)


def test_detection_edge_and_dark_targets():
    par = tof_model.TofParams(noise_scale=0.0)
    rng = random.Random(1)
    assert tof_model.zone_reading(zone(1, 2.0, 0.88), par, rng)[3] == 1
    assert tof_model.zone_reading(zone(1, 2.0, 0.03), par, rng) == (0, 0, 255, 0), "a 3 % target at 2 m answers nothing"
    assert tof_model.zone_reading(zone(1, 0.5, 0.03), par, rng)[3] == 1, "... and answers near"
    assert tof_model.zone_reading(zone(1, 3.0, 0.54), par, rng)[3] == 0, "a 54 % target is out of range at 3 m, dark"
    assert tof_model.zone_reading(zone(1, 4.5, 0.88), par, rng)[3] == 0, "nothing answers beyond 4 m"
    assert tof_model.zone_reading(zone(1, 2.0, 0.88, ok=False), par, rng)[3] == 0, "a shiny target at a slant answers nothing"
    assert tof_model.zone_reading(zone(1, 1.5, 0.17) , tof_model.TofParams(noise_scale=0.0, ambient_klux=5.0), rng)[3] == 0, "17 % at 1.5 m in 5 kLux is out"
    assert tof_model.zone_reading(zone(1, 1.5, 0.17), par, rng)[3] == 1, "... and in the dark it is in"


def test_a_thin_target_is_a_part_of_the_zone():
    par = tof_model.TofParams(noise_scale=0.0)
    rng = random.Random(1)
    leg = zone(2, 1.0, 0.6, share=0.3) + zone(-1, 1.5, 0.3, share=0.7)
    r, _, status, valid = tof_model.zone_reading(leg, par, rng)
    assert valid == 1 and status == 9 and abs(r - 1000) <= 1, "a leg a third of the zone's width is its range, flagged as a merged target"
    far = zone(2, 3.0, 0.6, share=0.3)
    assert tof_model.zone_reading(far, par, rng)[3] == 0, "a thin target answers less far than a full one"


def test_noise_is_the_datasheets():
    par = tof_model.TofParams()
    rng = random.Random(3)
    xs = [tof_model.zone_reading(zone(1, 2.0, 0.88), par, rng)[0] for _ in range(4000)]
    xs = [x for x in xs if x > 0]
    mean = sum(xs) / len(xs)
    sd = math.sqrt(sum((x - mean) ** 2 for x in xs) / len(xs))
    assert abs(mean - 2000) < 5
    assert 30 < sd < 45, "1.85 % of 2 m is 37 mm"
    assert tof_model.zone_reading(zone(1, 2.0, 0.88), par, rng)[1] == 37


def test_record_round_trips():
    r = list(range(64))
    rec = tof_model.pack_record(12345, r, [x + 1 for x in r], [5] * 64, [1] * 64)
    assert len(rec) == 400
    t, r2, s2, st, v = tof_model.unpack_record(rec)
    assert t == 12345 and r2 == r and s2 == [x + 1 for x in r] and st == [5] * 64 and v == [1] * 64


def test_4x4_record_is_padded_and_round_trips():
    r = list(range(16))
    rec = tof_model.pack_record(9, r, r, [5] * 16, [1] * 16, side=4)
    assert len(rec) == tof_model.RECORD_BYTES and rec[8] == 4
    t, r2, s2, st, v = tof_model.unpack_record(rec)
    assert t == 9 and r2 == r and st == [5] * 16


def test_sampler_on_the_lab_world():
    mujoco = pytest.importorskip("mujoco")
    model = mujoco.MjModel.from_xml_path(str(SIM / "worlds" / "lab_2026_12_07.xml"))
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    s = tof_model.TofSampler(model, data, model.site("range").id, model.body("rover").id, "/dev/null", tof_model.TofParams(noise_scale=0.0), 1)
    t, r, sg, st, v = tof_model.unpack_record(s.frame(7))
    assert t == 7
    assert all(v[56:64]), "the lowest row sees the carpet"
    assert all(abs(x - 489) < 12 for x in r[56:64]), "at 0.165 / sin(19.7 degrees)"
    assert r[3 * 8 + 3] > 600, "a level row sees the east wall 0.7 m ahead"
    s.close()
