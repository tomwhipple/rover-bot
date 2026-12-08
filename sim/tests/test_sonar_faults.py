"""The twin's sonar faults (sim/sonar_faults.py, rover_twin.py --sonar-faults; rover-bot#46, docs/2026-12-07-sonar-no-echo.md).

The model's rules and rates are tested on their own (seeded, so each run draws the same numbers: nothing here depends on luck), and the
twin's use of them on a stationary rover in sim/tests/models/soft_walls.xml, where every reading is a function of the geometry (one object
answers at most, so there is no jump to draw): a soft wall gives the firmware's 999, a surface at a grazing angle gives it too, and with the
faults off the twin reads the nearest hit as it always did."""
import math
import pathlib
import random
import sys

import pytest

HERE = pathlib.Path(__file__).resolve().parent
SIM = HERE.parent
sys.path.insert(0, str(SIM))

import sonar_faults  # noqa: E402
from test_worlds import make_twin  # noqa: E402,F401  (a fixture)
from test_twin import lib  # noqa: E402,F401  (a fixture)

MODELS = HERE / "models"
NO_ECHO = 999


def test_soft_names_and_grazing_do_not_answer():
    f = sonar_faults.SonarFaults()
    assert not f.ray_answers("soft_desk", 0.0), "a soft geom never answers, head-on too"
    assert f.ray_answers("wall_w", 59.0)
    assert not f.ray_answers("wall_w", 61.0), "a surface seen at more than 60 degrees off its normal does not answer"
    assert sonar_faults.SonarFaults(graze_deg=None).ray_answers("wall_w", 89.0), "grazing can be switched off"
    assert sonar_faults.SonarFaults(soft_prefix=None, graze_deg=None).ray_answers("soft_desk", 0.0), "and so can the soft zone"


def test_jump_share_and_burst_length_match_the_recording():
    """tape-leg1 at rest: 27 of 215 readings (12.6 %) flipped to the wall behind, in runs of about two."""
    f = sonar_faults.SonarFaults()
    rng = random.Random(1)
    n = 1000000
    reads = [f.choose([1.51, 2.55], rng) for _ in range(n)]
    share = sum(1 for r in reads if r == 2.55) / n
    assert share == pytest.approx(sonar_faults.JUMP_P, abs=0.006)
    runs = []
    run = 0
    for r in reads:
        if r == 2.55:
            run += 1
        elif run:
            runs.append(run)
            run = 0
    assert 1.9 <= sum(runs) / len(runs) <= 2.3, "runs of about two (back-to-back bursts read as one run: 2.14 for bursts of mean length 2)"


def test_one_object_never_jumps_and_nothing_is_no_echo():
    f = sonar_faults.SonarFaults()
    rng = random.Random(2)
    assert all(f.choose([1.2], rng) == 1.2 for _ in range(2000)), "a jump needs a second object"
    assert f.choose([], rng) is None


def test_incidence_of_a_box_and_a_cylinder():
    ident = [[1, 0, 0], [0, 1, 0], [0, 0, 1]]
    # a ray along +x onto the -x face of a box: head-on; onto the same face turned 52 degrees: 52 off
    assert sonar_faults.incidence_deg("box", (1, 0, 0), (-0.02, 0.0, 0.0), (0.02, 0.3, 0.2), ident) == pytest.approx(0.0, abs=1e-6)
    d = (math.cos(math.radians(52)), math.sin(math.radians(52)), 0.0)
    assert sonar_faults.incidence_deg("box", d, (-0.02, -0.1, 0.0), (0.02, 0.3, 0.2), ident) == pytest.approx(52.0, abs=1e-6)
    # a cylinder is hit on its side: a ray through its axis point of the surface is head-on
    assert sonar_faults.incidence_deg("cylinder", (1, 0, 0), (-0.1, 0.0, 0.0), (0.1, 0.2, 0.0), ident) == pytest.approx(0.0, abs=1e-6)
    assert sonar_faults.incidence_deg("plane", (1, 0, 0), (0, 0, 0), (1, 1, 1), ident) == 0.0


def _range(twin):
    twin.sim_sleep(0.6)
    return twin.pose()["range_cm"]


def test_twin_reads_the_soft_wall_only_without_the_faults(make_twin):
    plain = _range(make_twin("--model", str(MODELS / "soft_walls.xml"), "--range-model", "nearest"))
    assert 125 <= plain <= 145, "faults off: the soft wall, 1.35 m from the sensor, is read like any wall (%s)" % plain
    faulty = _range(make_twin("--model", str(MODELS / "soft_walls.xml"), "--range-model", "nearest", "--sonar-faults", "floor-2026-12-07"))
    assert faulty == NO_ECHO, "faults on: the soft wall gives no echo, the firmware's 999 (%s)" % faulty


def test_twin_grazing_wall_answers_only_within_the_angle(make_twin):
    args = ("--model", str(MODELS / "soft_walls.xml"), "--range-model", "nearest", "--start", "3.5", "0", "0")
    plain = _range(make_twin(*args))
    on = _range(make_twin(*args, "--sonar-faults", "floor-2026-12-07"))
    off45 = _range(make_twin(*args, "--sonar-faults", "floor-2026-12-07", "--sonar-graze", "45"))
    assert 85 <= plain <= 100, plain
    assert on == plain, "the widest left ray meets the wall 52 degrees off its normal: inside the preset's 60, it answers"
    assert off45 == NO_ECHO, "with 45 degrees nothing meets the wall that squarely: no echo"
