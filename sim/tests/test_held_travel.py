"""What a trail longer than the distance driven is made of (rover-bot#324), on made-up logs: explore_run.held_travel and the facts test_home_trail_twin
keeps of a run. No twin, no simulator."""
import math
import pathlib
import sys
import types
import typing

import numpy as np
import pytest

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
sys.path.insert(0, str(HERE))

pytest.importorskip("mujoco")   # (explore_run's own imports)
import explore_run  # noqa: E402

BOOT0 = 4_847_275_595_290_700   # a boot clock of eight weeks, as the lab server's
DT = 1 / 15.0


def _logs(parts):
    """(truth, poses) of parts [(seconds, true speed, the pose's speed, left PWM, right PWM)] driven along x."""
    rows, poses, t, x, px = [], [], 0.0, 0.0, 0.0
    for seconds, v, pv, lp, rp in parts:
        for _ in range(round(seconds / DT)):
            t, x, px = t + DT, x + v * DT, px + pv * DT
            boot = BOOT0 + int(t * 1e9)
            rows.append((boot, t, -1.1 + x, 0.0, 0.0, lp, rp))
            poses.append((boot + 20_000_000, px, 0.0, 0.0))   # (published 20 ms after the frame)
    cols = list(zip(*rows))
    truth = dict(zip(("sim", "x", "y", "yaw", "lpwm", "rpwm"), (np.array(c) for c in cols[1:])), boot=np.array(cols[0], dtype=np.int64))
    return truth, poses


def test_a_held_body_whose_pose_runs_on_is_measured():
    truth, poses = _logs([(5, 0.15, 0.14, 70, 70), (6, 0.0, 0.10, 66, 74), (3, 0.0, 0.0, 0, 0)])
    held_s, pose_m = explore_run.held_travel(truth, poses)
    assert held_s == pytest.approx(5.5, abs=0.3) and pose_m == pytest.approx(0.55, abs=0.03)   # (the second around the row: half of it still drove)


def test_driving_standing_pivoting_and_a_scale_are_not_a_hold():
    truth, poses = _logs([(5, 0.10, 0.20, 70, 70), (4, 0.0, 0.0, 0, 0), (4, 0.0, 0.0, -60, 60), (4, -0.10, -0.10, -70, -70)])
    assert explore_run.held_travel(truth, poses)[1] == pytest.approx(0.0, abs=0.01)
    assert explore_run.held_travel(truth, poses[:1]) == (0.0, 0.0)


@pytest.mark.skipif(sys.platform != "linux", reason="test_home_trail_twin is a Linux module")
def test_the_facts_of_a_run_tell_a_hold_from_late_frames():
    import test_home_trail_twin as home_trail
    truth, poses = _logs([(8, 0.15, 0.15, 70, 70), (8, 0.0, 0.10, 66, 74), (2, 0.0, 0.0, 0, 0)])
    del poses[30:45]   # a second of poses that never came
    asked = poses[-1][0]
    xs = [round(1000 * p[1]) for p in poses[::5]]
    m = types.SimpleNamespace(x_mm=xs, y_mm=[0] * len(xs), flags=[1] + [0] * (len(xs) - 1))
    res: "dict[str, typing.Any]" = dict(answers=[m], pb=types.SimpleNamespace(TRAIL_SEGMENT_START=1), truth_len=1.2)
    home_trail._length_facts(res, truth, poses, asked)
    assert res["ratio"] == pytest.approx(2.0 / 1.2, abs=0.03) and res["held_pose_m"] == pytest.approx(0.75, abs=0.05)
    assert (res["trail_len"] - res["held_pose_m"]) / res["truth_len"] <= 1.0 + home_trail.LENGTH_TOLERANCE
    assert res["longest_pose_gap_s"] == pytest.approx(16 * DT, abs=0.01) and abs(res["twin_dropped_s"]) < 0.01
    assert math.dist(res["truth_end_from_start"], (1.19, 0.0)) < 0.02 and res["pose_end"][0] == pytest.approx(2.0, abs=0.03)
