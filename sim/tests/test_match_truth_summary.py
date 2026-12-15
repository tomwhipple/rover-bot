"""The truth table's re-judging by the odometry gate (sim/match_truth_summary.py odo_gate_refuses), which must do the matcher's own arithmetic
(pi/slam/station_match.hpp odometry_disagrees; the C++ side is pi/slam/test_station_match.cpp). Rows made up by hand: no slam-match run here
(the numbers: docs/2026-12-15-remaining-accepts.md)."""
import pathlib
import sys

SIM = pathlib.Path(__file__).resolve().parent.parent
sys.path.insert(0, str(SIM))

import match_truth_summary as mts  # noqa: E402

DEFAULTS = (4.5, 0.4, 3.0, 2.0, 2.5)  # station_match.hpp: odo_head_floor_deg, odo_place_floor_m, odo_k, odo_head_k, odo_head_leg_gain
FIRST = (8.0, 0.4, 3.0)  # the gate's first form (PR #213)


def row(est_delta, odo_delta, sd_h_leg, verdict="heading", sd_delta=2.0, est_alpha=0.0, odo_dx=1.0, odo_dy=0.0, sd_p_leg=0.0):
    return {"verdict": verdict, "est_delta": str(est_delta), "odo_delta": str(odo_delta), "sd_delta": str(sd_delta), "est_alpha": str(est_alpha),
            "odo_dx": str(odo_dx), "odo_dy": str(odo_dy), "odo_sd_h_leg": str(sd_h_leg), "odo_sd_p_leg": str(sd_p_leg)}


def test_six_degrees_on_a_certain_leg_is_refused_now_and_was_not_before():
    r = row(36.0, 30.0, 0.2)  # 2 x hypot(2, 2.5 x 0.2) = 4.1, the floor 4.5
    assert mts.odo_gate_refuses(r, *DEFAULTS) == "heading disagrees with the estimate's"
    assert mts.odo_gate_refuses(r, *FIRST) == ""


def test_a_spins_leg_allows_the_estimates_own_error():
    assert mts.odo_gate_refuses(row(36.0, 30.0, 1.7), *DEFAULTS) == ""  # 2 x hypot(2, 4.25) = 9.4


def test_the_floor_holds_under_the_k_term():
    assert mts.odo_gate_refuses(row(34.4, 30.0, 0.0), *DEFAULTS) == ""
    assert mts.odo_gate_refuses(row(34.6, 30.0, 0.0), *DEFAULTS) != ""


def test_a_table_without_leg_columns_gets_no_leg_sd():
    r = row(36.0, 30.0, 0.0)
    del r["odo_sd_h_leg"], r["odo_sd_p_leg"]
    assert mts.odo_gate_refuses(r, *DEFAULTS) != ""


def test_the_place_keeps_its_own_k():
    r = row(30.0, 30.0, 0.0, verdict="full", odo_dy=0.8)  # b 0.8 m off the claimed ray along +x
    assert mts.odo_gate_refuses(r, 4.5, 0.4, 3.0, 10.0, 2.5) == "direction misses the estimate's place"
    assert mts.odo_gate_refuses(row(30.0, 30.0, 0.0, verdict="full", odo_dy=0.3), *DEFAULTS) == ""
