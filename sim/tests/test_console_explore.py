"""A console's side starts and stops roverslam's exploring on the simulated twin (rover-bot#46, robo-control#98).

The chain is the rover's own, roverslam started WITHOUT --explore (sim/console_run.py): its explore service is idle until the console
asks. The console's side is robo-control's own MapControl and MapModel, with no window, sending MapCommands on the bus. In one run:

  * a person holds control: a start is refused, with the reason, in the answer and the status, and the explorer took nothing;
  * a start: the status goes exploring, the pose moves and the map grows; a stop request ends it (HOME, RELEASE: control is free) and
    the body is at rest within STOP_S of the request, from the twin's truth log;
  * a person's TAKE while it drives: it ends at once (END_STOPPED_BY_PERSON), the body is at rest within STOP_S, and it does not resume
    when the person lets go;
  * the console's ordinary Stop: the same, and the latched Stop refuses the next start until a person takes control;
  * save (named, on disk) and new map (roverslam ends with code 75 and leaves the marker for its next start).

The limits are in the twin's simulated seconds (the wall-clock timeouts are generous: rover-bot#77). Real time, rendered on the CPU:
about three minutes. Skipped, saying why, when roverslam was built without OpenCV or robo-control has no MapStatus.
"""
import os
import pathlib
import subprocess
import sys

import pytest

HERE = pathlib.Path(__file__).resolve().parent
SIM = HERE.parent
REPO = SIM.parent
sys.path.insert(0, str(SIM))

if sys.platform != "linux":
    pytest.skip("roverslam is a Linux program: its tests run on Linux", allow_module_level=True)

import keep_failed  # noqa: E402

pytestmark = pytest.mark.xdist_group("slam_live")

ROVERD = pathlib.Path(os.environ.get("ROVERD_BIN", REPO / "build/roverd/roverd"))
ROVERSLAM = pathlib.Path(os.environ.get("ROVERSLAM_BIN", REPO / "build/roverslam/roverslam"))
CORE_LIB = pathlib.Path(os.environ.get("ROVER_CORE_LIB", REPO / "build/librover_core.so"))

# Twin seconds from a request (a stop, a person's TAKE, the console's Stop) to a body at rest: the explorer sends nothing once it has
# seen the new state, the firmware's own command timeout is 0.3 s and the coasting is the twin's. Measured: docs/2026-12-07-explore-control.md.
STOP_S = 1.5
LAST_INTENT_S = 0.6     # wall seconds: no Intent of the explorer later than this after a person's TAKE


@pytest.fixture(scope="module")
def result(request, tmp_path_factory):
    # (A failed module keeps its run: sim/keep_failed.py.)
    with keep_failed.on_failure(request, "test_console_explore") as runs:
        yield _run(tmp_path_factory, runs)


def _run(tmp_path_factory, runs):
    for p in (ROVERD, ROVERSLAM, CORE_LIB):
        if not p.exists():
            pytest.fail("%s is not built (make sim-test builds roverd, roverslam and the firmware library)" % p)
    version = subprocess.run([str(ROVERSLAM), "--version"], check=True, capture_output=True, text=True).stdout
    if "opencv yes" not in version:
        pytest.skip("roverslam is built without OpenCV, so it has no camera front end: make opencv, then make roverslam")
    if "bus yes" not in version:
        pytest.fail("roverslam is built without the bus: %s" % version)
    pytest.importorskip("robo.bus", reason="robo-control's Python on PYTHONPATH (make sim-test sets it)")
    pytest.importorskip("mujoco")
    pytest.importorskip("PIL")
    import robo_v1_pb2 as pb
    if not hasattr(pb, "MapCommand"):
        pytest.skip("robo-control without MapCommand/MapStatus (robo-control#98): ROBO_CONTROL_DIR must have its pull request")
    pytest.importorskip("robo.mapcontrol", reason="robo-control without the console's MapControl (robo-control#98): ROBO_CONTROL_DIR must have its pull request")
    import console_run
    root = tmp_path_factory.mktemp("console")
    runs.add(root)
    return console_run.run_short(root, str(ROVERD), str(ROVERSLAM), str(CORE_LIB))


def test_the_mapper_is_there_idle(result):
    assert result["idle_status"], "the status was not IDLE before the first request"


def test_a_start_is_refused_while_a_person_holds_control(result):
    r = result["refused"]
    assert r["accepted"] is False and r["refusal"] == "REFUSAL_CONTROL_HELD", r
    assert "person" in r["text"], r
    assert r["state"] == "EXPLORE_ENDED" and r["end"] == "END_REFUSED", r
    assert r["holder"] == "person" and r["explorer_takes"] == 0, "the explorer asked for control although a person held it: %s" % r


def test_start_shows_exploring_the_map_grows_and_the_pose_moves(result):
    assert result["start"]["accepted"] is True, result["start"]
    assert result["seen_exploring"]
    assert result["pose_moved_m"] > 0.10, "the console saw the pose move only %.2f m" % result["pose_moved_m"]
    r0, r1 = result["map_revisions"]
    assert r1 > r0 + 1, "the map did not grow: revisions %s" % result["map_revisions"]
    assert result["limits_in_force"]["has_box"] and result["limits_in_force"]["time_limit_s"] == 600


def test_a_stop_request_ends_it_and_the_wheels_stop(result):
    assert result["stop_request_end"] == "END_STOPPED_BY_REQUEST"
    assert result["stop_request_answer"][0] is True
    assert result["released_after_stop"]
    m = result["marks"]["stop_request"]
    assert m["moving_before"], "the body was not moving when the stop came: it proves nothing"
    assert m["sim_s_to_zero_pwm"] is not None and m["sim_s_to_zero_pwm"] <= STOP_S, "wheels at rest %.2f s after the stop request" % m["sim_s_to_zero_pwm"]


def test_a_persons_take_ends_it_and_it_does_not_resume(result):
    assert result["take_end"]["end"] == "END_STOPPED_BY_PERSON", result["take_end"]
    m = result["marks"]["person_take"]
    assert m["moving_before"], "the body was not moving when the person took control"
    assert m["sim_s_to_zero_pwm"] is not None and m["sim_s_to_zero_pwm"] <= STOP_S, "wheels at rest %.2f s after the TAKE" % m["sim_s_to_zero_pwm"]
    r = result["resumed"]
    assert r["takes"] == 0, "the explorer asked for control again: %s" % r
    assert r["state"] == "EXPLORE_ENDED" and r["holder"] == "", r
    assert r["intents_after_600ms"] == 0, "the explorer sent an Intent after a person had taken control: %s" % r
    assert r["free_for_s"] >= 6.0


def test_the_consoles_stop_ends_it_and_latches(result):
    assert result["stop_end"]["end"] == "END_STOPPED_BY_PERSON", result["stop_end"]
    m = result["marks"]["stop_button"]
    assert m["moving_before"], "the body was not moving when the Stop came"
    assert m["sim_s_to_zero_pwm"] is not None and m["sim_s_to_zero_pwm"] <= STOP_S, "wheels at rest %.2f s after the Stop" % m["sim_s_to_zero_pwm"]
    assert result["latched"]["accepted"] is False and result["latched"]["refusal"] == "REFUSAL_STOP_LATCHED", result["latched"]


def test_save_and_new_map(result):
    assert result["save"]["accepted"] is True, result["save"]
    assert result["saved_revision"] >= 1
    assert result["name_file"] == "twin room"
    assert result["new_map"]["accepted"] is True, result["new_map"]
    assert result["slam_exit"] == 75, "roverslam exited with %s, not 75 (a restart for a new map)" % result["slam_exit"]
    assert result["marker"], "no .start-new marker in the maps' directory"


def test_only_the_explorer_and_nobody_else_drove(result):
    assert set(result["intents_controllers"]) <= {"roverslam-explore"}, result["intents_controllers"]
