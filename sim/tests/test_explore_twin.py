"""roverslam's explorer on the simulated twin: control handed over, and a Stop (rover-bot#46).

The chain is the rover's own (sim/explore_run.py): the twin, `roverd --simulated`, `roverslam --explore` taking control of
roverd as an agent and driving the twin. A second controller (a person's console, here a Python bus client) then

  * takes control (a human's TAKE preempts an agent): the explorer must send no Intent after it has seen the new holder,
    send no RELEASE and no HOME (the robot is not its to release), and the body must be still within STOP_S;
  * presses Stop: the same, and the explorer must not take control again.

An agent asking for control while the explorer holds it is refused by roverd (an agent cannot take from an agent): the
run goes on and no second holder appears. That is in the opt-in runs (`make explore-twin`), with the exploring runs that
take minutes (coverage of two worlds from three starts, the 8 % wheel mismatch, the kerb): docs/2026-12-06-explorer-twin.md.

The limits are in the twin's simulated seconds, so a loaded machine slows the run and does not change what it is held to
(the wall-clock timeouts are generous: rover-bot#77). The request is sent at the first moment the twin's truth log shows the
body driving a leg (explore_run.driving_in_leg), so "the body was moving at the request" is true by construction, not by
the luck of a clock: the explorer also stands in sweeps and at a breakaway ramp. Real time, rendered on the CPU: about a minute each. Skipped,
saying why, when roverslam was built without OpenCV.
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
from keep_failed import kept_run  # noqa: E402,F401

if sys.platform != "linux":
    pytest.skip("roverslam is a Linux program: its tests run on Linux", allow_module_level=True)

pytestmark = pytest.mark.xdist_group("slam_live")

ROVERD = pathlib.Path(os.environ.get("ROVERD_BIN", REPO / "build/roverd/roverd"))
ROVERSLAM = pathlib.Path(os.environ.get("ROVERSLAM_BIN", REPO / "build/roverslam/roverslam"))
CORE_LIB = pathlib.Path(os.environ.get("ROVER_CORE_LIB", REPO / "build/librover_core.so"))

# What the stop is held to, simulated seconds from the other controller's message to a body at rest: the explorer sends
# nothing once it has seen the message (one State/ControlState period of the bus is under 0.1 s), the firmware's own command
# timeout is 0.3 s, and the body's coasting is the twin's. The measured times are in the dated record.
STOP_S = 1.5
LAST_INTENT_S = 0.6     # wall seconds: no Intent of the explorer later than this after the message
WALL_S = 900.0


@pytest.fixture(scope="module")
def tools():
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
    import explore_run
    return explore_run


def run(tools, tmp_path, kind):
    return tools.run_explore(kind, tmp_path, world="doorway", start=tools.STARTS["east"], roverd=str(ROVERD), roverslam=str(ROVERSLAM),
                             lib=str(CORE_LIB), sim_limit_s=120.0, wall_limit_s=WALL_S,
                             intervene=dict(kind=kind, at=("moving", 8.0), end_s=12.0), quiet=True)


def check_stopped(res, kind):
    assert res["request"] is not None, "the %s was never sent (the run ended: %s)" % (kind, res["ended"])
    assert res["moving_at_request"], "the body was not moving when the %s came: it proves nothing" % kind
    stop = res["stop_after_request"]
    assert stop["sim_s_to_zero_pwm"] is not None, "the body never came to rest"
    assert stop["sim_s_to_zero_pwm"] <= STOP_S, "body at rest %.2f s after the %s" % (stop["sim_s_to_zero_pwm"], kind)
    last = stop["last_explorer_intent_s"]
    assert last is None or last <= LAST_INTENT_S, "the explorer sent an Intent %.2f s after the %s" % (last, kind)
    # it neither released nor sent HOME after being preempted, and it did not ask for control again
    after = [r for r in res["requests"] if r["boot"] >= res["request"]["boot"] and r["controller"] == "roverslam-explore"]
    assert after == [], "the explorer sent %s after the %s" % (after, kind)
    assert res["explorer"]["state"] == "ended"


def test_a_person_taking_control_stops_it(tools, tmp_path, kept_run):
    kept_run.add(tmp_path)
    res = run(tools, tmp_path, "human")
    check_stopped(res, "take")
    assert "control lost" in res["explorer"]["reason"]
    holders = [c["holder"] for c in res["control"]]
    assert "explore_run_human" in holders
    assert res["contacts"] == []


def test_stop_stops_it(tools, tmp_path, kept_run):
    kept_run.add(tmp_path)
    res = run(tools, tmp_path, "stop")
    check_stopped(res, "Stop")
    assert "Stop" in res["explorer"]["reason"] or "stopped" in res["explorer"]["reason"]
    assert res["contacts"] == []
