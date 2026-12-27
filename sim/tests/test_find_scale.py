"""sim/find_scale.py on made-up legs whose answer is known: a rover driven straight at the marker, its finds closing a set share of the pose's travel."""
import math
import pathlib
import sys

import numpy as np
import pytest

SIM = pathlib.Path(__file__).resolve().parent.parent
sys.path.insert(0, str(SIM))

import find_scale as fs  # noqa: E402


def write(tmp_path, share, heading=0.7, speed=0.1, seconds=4.0, start=1.0, outlier=False):
    """odom.csv and slam-home-marker's table of a drive toward a marker `start` metres ahead, the point straight away from the rover."""
    c, s = math.cos(heading), math.sin(heading)
    t = np.arange(0.0, seconds, 1 / 15.0) + 100.0
    d = speed * (t - t[0])
    with open(tmp_path / "odom.csv", "w") as f:
        f.write("t_ns,x_mm,y_mm,heading_deg\n")
        for a, b in zip(t, d):
            f.write("%d,%.3f,%.3f,%.4f\n" % (round(a * 1e9), 1000 * b * c, 1000 * b * s, math.degrees(heading)))
    with open(tmp_path / "table.csv", "w") as f:
        f.write("t_s,pan_deg,found,det_fwd_m,det_left_m,scale,point_known,point_dir_deg\n")
        for i, (a, b) in enumerate(zip(t, d)):
            fwd = start - share * b + (1.0 if outlier and i == 20 else 0.0)
            f.write("%.3f,0.0,%d,%.4f,0.0000,1.0,1,0.0\n" % (a, i % 7 != 3, fwd))
    return fs.load_finds(tmp_path / "table.csv", fs.load_odom(tmp_path / "odom.csv"))


@pytest.mark.parametrize("share", [1.0, 0.75])
def test_the_share_closed_is_the_slope(tmp_path, share):
    (leg,) = fs.legs(write(tmp_path, share), 0.613)
    assert fs.slope(leg) == pytest.approx(share, abs=0.01)


def test_a_find_of_something_else_is_dropped(tmp_path):
    (leg,) = fs.legs(write(tmp_path, 1.0, outlier=True), 0.613)
    assert fs.slope(leg) == pytest.approx(1.0, abs=0.01)


def test_a_standing_or_short_drive_is_no_leg(tmp_path):
    assert fs.legs(write(tmp_path, 1.0, speed=0.0), 0.613) == []
    assert fs.legs(write(tmp_path, 1.0, seconds=0.8), 0.613) == []


def test_the_cut_is_the_near_side_below_the_picture(tmp_path):
    (leg,) = fs.legs(write(tmp_path, 1.0), 0.613)
    # the base is near, half a corner's distance before the centre; the floor in view begins 0.08 + 0.613 m ahead of the reference point
    for q in leg:
        assert q["cut"] == pytest.approx(0.693 - (q["r"] - fs.CORNER_M / 2), abs=1e-3)


def test_the_interval_is_over_recordings_not_legs():
    one = fs.summary([0.5] * 50 + [1.0], ["a"] * 50 + ["b"])
    assert one["recs"] == 2 and one["median"] == 0.5 and one["hi"] == 1.0  # fifty legs of one recording do not make it certain
