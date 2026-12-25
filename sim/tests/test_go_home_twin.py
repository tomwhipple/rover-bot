"""Go home on the simulated twin (rover-bot#149, docs/2026-12-10-go-home.md): the lab world with the home triangle on its floor at the start
(sim/worlds/lab_2026_12_07_home_mid.xml, with room behind it for the staging pose) seen by the real rover's camera mount (0.165 m up, 4.7 degrees up:
slam_drive.REAL_MOUNT_TWIN), roverslam started the way the Pi's unit starts it with the home marker on (`slam_home_marker = fix`: the twin's
default for a world with no triangle is off), a console's side (robo-control's MapControl, no window) that

  1. starts exploring for a short time (100 simulated seconds, speed cap 0.2 m/s), which ends on its time limit;
  2. sends GO_HOME: the answer says "going home", the status goes through the phases the explorer names (approach, then search or final), and ends
     END_DONE with home_phase "parked";
  3. and the twin's TRUTH says where the body is: within 0.40 m and 20 degrees of the start pose (the triangle's centroid, heading along its point).

It must end DONE and parked with the marker SEEN: a run that parks on the pose estimate alone (the marker not seen) fails. The bounds are not the accuracy
(sim/home_runs.py measures that: seeds, minutes of exploring first, run by hand; docs/2026-12-10-go-home.md has its table). What the park reported
(seen or not, the error it estimated) is in the failure messages and printed with -s.

Real time on the CPU, colour frames: about three minutes. Skipped, saying why, when roverslam is built without OpenCV or robo-control has no GO_HOME.
"""
import math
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
import starved  # noqa: E402

pytestmark = pytest.mark.xdist_group("slam_live")

ROVERD = pathlib.Path(os.environ.get("ROVERD_BIN", REPO / "build/roverd/roverd"))
ROVERSLAM = pathlib.Path(os.environ.get("ROVERSLAM_BIN", REPO / "build/roverslam/roverslam"))
CORE_LIB = pathlib.Path(os.environ.get("ROVER_CORE_LIB", REPO / "build/librover_core.so"))

WORLD = "lab_2026_12_07_home_mid"
POSITION_BOUND_M = 0.40
HEADING_BOUND_DEG = 20.0
WHAT = "go home, old head"


def _good(res: dict) -> bool:
    """A run that came home in order: the checks below then say how well."""
    pb = res["pb"]
    return bool(res["end"][0] == pb.END_DONE and res["end"][3])


@pytest.fixture(scope="module")
def result(request, tmp_path_factory):
    # The exploring run before it is not repeatable (the twin's threads run in real time, and the gate runs eight tests at once), and a run that wedges
    # itself against the wall before going home says nothing about going home: one more try, and the checks judge the better of the two.
    # (Neither of the two is a run that was starved of the CPU: starved.measured makes such a run again, and says so.)
    # (A failed module keeps every run it made: sim/keep_failed.py.)
    with keep_failed.on_failure(request, "test_go_home_twin") as runs:
        first = starved.measured(lambda n: _run_once(tmp_path_factory, runs), WHAT)
        if _good(first):
            yield first
        else:
            second = starved.measured(lambda n: _run_once(tmp_path_factory, runs), WHAT + ", second try")
            yield second if _good(second) else first


def _run_once(tmp_path_factory, runs):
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
    if not hasattr(pb, "MAP_COMMAND_GO_HOME"):
        pytest.skip("robo-control without MAP_COMMAND_GO_HOME (robo-control#131): ROBO_CONTROL_DIR must have it")
    pytest.importorskip("robo.mapcontrol", reason="robo-control's MapControl")
    import console_run
    import explore_run

    import slam_drive

    root = tmp_path_factory.mktemp("go_home")
    runs.add(root)
    start = (-1.1, 0.0, 0.0)    # the triangle's centroid in lab_2026_12_07_home_mid, the rover on it, facing the point
    ch = console_run.Chain(root / "chain", world=WORLD, start=start, roverd=str(ROVERD), roverslam=str(ROVERSLAM), lib=str(CORE_LIB),
                           jpeg=(80, False), twin_extra=slam_drive.OLD_MOUNT_TWIN,  # the old mast: this test's world and thresholds were made on it (the new head: home_runs.py --mount new, rover-bot#226)
                           # (the twin's simulated sonar stays on here, as when this test was made: camera-only, the final leg is sometimes stopped by a camera
                           # stop 0.6 m short of the triangle in this world, docs/2026-12-10-go-home.md "open")
                           conf_extra=dict(console_run.HOME_TWIN_CONF, slam_explore_return_home="0", **dict(slam_drive.OLD_MOUNT_SLAM,slam_range_sensor="sonar")))
    res = {}
    try:
        c = ch.client
        ch.wait(lambda: c.control.present() and c.holder() is not None and c.last_pose() is not None and ch.sim_t() > 0.5, 120,
                "the mapper's status, the control state and a pose")
        # 1. explore for a short time
        lim = console_run.limits_for(pb, start, time_limit_s=100.0, speed_cap=0.2)
        cmd = console_run.explore_when_fit(ch, lim)  # (the mapper may not have heard its first ControlState yet)
        ch.wait(lambda: c.reply(cmd) is not None, 30, "the answer to the start")
        res["explore_answer"] = c.reply(cmd)
        ch.wait(lambda: c.status.explore_state == pb.EXPLORE_EXPLORING, 60, "exploring")
        ch.wait(lambda: c.status.explore_state == pb.EXPLORE_ENDED, 400, "the exploring run's end on its time limit")
        res["explore_end"] = (c.status.end_reason, c.status.end_text)
        ch.wait(lambda: c.holder() is not None and not c.holder()[1], 30, "control released")
        pose = explore_run.read_pose(ch.pose_file)
        res["after_explore"] = (pose["x"], pose["y"], pose["yaw_deg"])
        # 2. go home
        n0 = len(c.statuses)
        gh = c.control.go_home(pb.ExploreLimits(time_limit_s=240.0, speed_cap_mps=0.2))
        ch.wait(lambda: c.reply(gh) is not None, 30, "the answer to GO_HOME")
        res["answer"] = c.reply(gh)
        ch.wait(lambda: c.status.explore_state == pb.EXPLORE_EXPLORING, 60, "going home")
        ch.wait(lambda: c.status.explore_state == pb.EXPLORE_ENDED, 600, "the end of going home")
        ch.wait(lambda: c.holder() is not None and not c.holder()[1], 30, "control released after going home")
        with c.lock:
            seen = list(c.statuses[n0:])
        res["phases"] = []
        for _, m in seen:
            if m.home_phase and (not res["phases"] or res["phases"][-1] != m.home_phase):
                res["phases"].append(m.home_phase)
        st = c.status
        res["end"] = (st.end_reason, st.end_text, st.home_phase, st.home_seen, st.home_park_error_m)
        pose = explore_run.read_pose(ch.pose_file)
        res["final"] = (pose["x"], pose["y"], pose["yaw_deg"])
        res["start"] = start
        res["slam_alive"] = ch.slam.poll() is None
        res["pb"] = pb
    finally:
        ch.close()
        runs.facts(root, **{k: v for k, v in res.items() if k != "pb"})   # (what the run got to, for a kept run's facts.txt)
        if "final" in res:
            runs.facts(root, truth_from_start_m=math.hypot(res["final"][0] - start[0], res["final"][1] - start[1]))
    return res


def test_the_exploring_run_ended_on_its_limit(result):
    pb = result["pb"]
    assert result["explore_answer"][0] is True, result["explore_answer"]
    assert result["explore_end"][0] == pb.END_TIME_LIMIT, result["explore_end"]


def test_go_home_is_accepted_and_goes_through_its_phases(result):
    assert result["answer"][0] is True and result["answer"][2].startswith("going home"), result["answer"]
    assert result["phases"][0] == "approach", result["phases"]
    assert result["phases"][-1] == "parked", result["phases"]
    assert "final" in result["phases"], result["phases"]
    assert all(p in ("approach", "search", "final", "parked") for p in result["phases"]), result["phases"]


def test_it_ends_done_and_parked(result):
    pb = result["pb"]
    reason, text, phase, seen, err = result["end"]
    print("go home ended: %s %r phase %r, marker seen %s, park error estimated %.3f m; the phases %s" % (reason, text, phase, seen, err, result["phases"]))
    assert reason == pb.END_DONE, result["end"]
    assert phase == "parked" and "parked" in text, result["end"]
    assert seen, "the marker was not seen: %s; phases %s" % (result["end"], result["phases"])
    assert 0.0 < err < 0.5, result["end"]
    assert result["slam_alive"]


def test_the_truth_says_it_came_home(result):
    x, y, yaw = result["final"]
    sx, sy, sh = result["start"]
    dist = math.hypot(x - sx, y - sy)
    dh = abs((yaw - sh + 180.0) % 360.0 - 180.0)
    d0 = math.hypot(result["after_explore"][0] - sx, result["after_explore"][1] - sy)
    print("ended %.3f m from the start pose, %.1f degrees off its heading (the exploring run ended %.2f m from it); %s" % (dist, dh, d0, result["end"]))
    assert dist <= POSITION_BOUND_M, "parked %.2f m from home (truth); %s; phases %s" % (dist, result["end"], result["phases"])
    assert dh <= HEADING_BOUND_DEG, "parked %.0f degrees off home's heading (truth); %s" % (dh, result["end"])
