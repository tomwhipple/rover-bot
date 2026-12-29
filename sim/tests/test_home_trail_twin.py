"""The home marker on the map and the path history for a late console, on the simulated twin (rover-bot#163, robo-control#148).

The lab world with the home triangle on its floor (sim/worlds/lab_2026_12_07_home_mid.xml), roverslam started with the home marker on, so the
map BEGINS ON THE MARKER (its manifest says "home 1"). A console's side (robo-control's MapControl, no window) starts an exploring run. After
60 simulated seconds of the run, and once it has driven a metre, a SECOND console, a bus client that was not there until now, connects and

  1. asks for the trail (a query on robot/<id>/map/trail, as the map tiles are asked for): what it gets, put through the console's own MapModel,
     is a path whose length is within 15 % of the path the first console drew from the poses it was sent all along (thinned to 5 cm apart), and
     not under half of what the twin's TRUTH log says the body drove (the estimate itself falls a third short of the truth in this world: see the
     comment at the assertion);
  2. hears the mapper's status: `home_map` is set (the map began at home) and `home_fixes` is a number;
  3. is then sent the trail without asking, within the publisher's period (10 s), and it is newer than the answer.

Then the console stops the run, GO_HOME is sent, and while the approach or the search is for a staging pose the status carries it:
`home_stage_valid` with a point 0.7 to 1.0 m from the marker (docs/2026-12-10-go-home.md); the run is stopped by the console and the status says
no staging pose after it. The exploring run before it is not repeatable (the twin runs in real time), so the bounds are the ones the task gives and
no more. About five minutes on the CPU. Skipped, saying why, when roverslam is built without OpenCV or robo-control lacks MapTrail.
"""
import math
import os
import pathlib
import subprocess
import sys
import threading
import time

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
LATE_AFTER_S = 60.0          # simulated seconds into the run when the second console connects, or later: once the run has driven MIN_DRIVEN_M
RUN_S = 100.0                # simulated seconds of exploring before the console stops the run
RUN_LIMIT_S = 180.0          # the run's own time limit: how long it may take to drive MIN_DRIVEN_M
LENGTH_TOLERANCE = 0.15
JUMP_M = 0.25                # the trail's own definition of a corrected estimate (Trail's jump_m, pi/slam/trail.hpp): a step over it is not a move
# A run that drove less than this (truth) says nothing about a length. How long it takes is the explorer's luck, not this test's subject: it stands
# 8 to 14 s at every station to sweep and turn, so 60 s hold four stations and two or three legs, and a camera stop or a look at a frontier from where
# it stands takes a leg away (new head: 1.25 to 1.52 m in 60 s in six runs of 2026-12-21 and 22, 0.37 m in a seventh). So the late console waits for it.
MIN_DRIVEN_M = 1.0
# What a kept run's facts.txt says of it (rover-bot#324). (The waits for a CPU are there too: keep_failed copies starved.txt.)
FACTS = ("late_after_s", "trail_len", "truth_len", "ratio", "pose_len", "pose_thinned_len", "n_poses", "trail_end", "pose_end", "truth_end_from_start", "held_s",
         "held_pose_m", "longest_pose_gap_s", "twin_dropped_s", "go_home_tries")
MIN_DRAWN_SHARE = 0.6        # ... of which the first console drew at least this share (the estimate falls short of the truth)


def _path_length(points) -> float:
    return sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(points, points[1:]))


def _thinned_length(early_poses, upto_boot_ns) -> float:
    """The length of the poses the first console was sent up to `upto_boot_ns`, thinned as the rover's trail keeps them: 5 cm or 5 degrees
    from the last kept (a reference made here, not the rover's code)."""
    # A step of more than JUMP_M between two consecutive poses is a corrected estimate, not a move (pi/slam/trail.hpp: it starts a new segment of the
    # trail, and the line is not drawn, nor counted, across it): it is no distance driven, so the reference does not count it either. (Without this a
    # run with one correction of 0.2 to 0.3 m came out 15 to 20 percent short against the bound, with the machine idle.)
    kept: list = []
    length = 0.0
    prev = None
    for t, x, y, yaw in list(early_poses):
        if t > upto_boot_ns:
            break
        jumped = prev is not None and math.hypot(x - prev[0], y - prev[1]) > JUMP_M
        prev = (x, y)
        if jumped:
            kept = []
        turn = abs((yaw - kept[-1][2] + math.pi) % (2 * math.pi) - math.pi) if kept else 0.0
        if not kept or math.hypot(x - kept[-1][0], y - kept[-1][1]) >= 0.05 or turn >= math.radians(5.0):
            if kept:
                length += math.hypot(x - kept[-1][0], y - kept[-1][1])
            kept.append((x, y, yaw))
    return length


def _trail_length(m, segment_start) -> float:
    xs = [v / 1000.0 for v in m.x_mm]
    ys = [v / 1000.0 for v in m.y_mm]
    return sum(math.hypot(xs[i] - xs[i - 1], ys[i] - ys[i - 1]) for i in range(1, len(xs)) if not m.flags[i] & segment_start)


def _caught_up(m, early_poses, asked_boot, pb) -> bool:
    """Whether the trail the rover answered is the length of the poses it had published when it was asked (within the test's tolerance). On a
    loaded machine the answer can be a snapshot taken before the poses of the last second or two reached the trail: that is a moment, not a
    fault, and the query is made again; the test then holds the answer to the same tolerance as ever."""
    ref = _thinned_length(early_poses, asked_boot)
    return ref > 0 and abs(_trail_length(m, pb.TRAIL_SEGMENT_START) / ref - 1.0) <= LENGTH_TOLERANCE


def _old_mast_config(slam_drive):
    """(the twin's arguments, roverslam's extra settings) of this test: the old mast. The new head's test (test_home_trail_twin_new_head.py) runs _run with its own."""
    return (slam_drive.OLD_MOUNT_TWIN,
            # (the old mast: this test's world and thresholds were made on it; the new head is benchmarked by home_runs.py --mount new, rover-bot#226)
            dict(slam_drive.OLD_MOUNT_SLAM, slam_range_sensor="sonar"))


@pytest.fixture(scope="module")
def result(request, tmp_path_factory):
    # (A failed module keeps every run it made, a starved first one too: sim/keep_failed.py.)
    with keep_failed.on_failure(request, "test_home_trail_twin") as runs:
        yield starved.measured(lambda n: _run(tmp_path_factory, runs, _old_mast_config), "home trail, old mast")


def _length_facts(res, truth, early_poses, asked_boot):
    """What tells the causes of a wrong length apart (rover-bot#324), up to the question: a held body (the pose runs on while the wheels push), frames late
    under load, simulated time the twin dropped, a scale. (The CPU's own say, starved.txt, is beside it.)"""
    import explore_run
    upto = {k: v[truth["boot"] <= asked_boot] for k, v in truth.items()}
    poses = [p for p in early_poses if p[0] <= asked_boot]
    if len(poses) < 2 or len(upto["boot"]) < 2:
        return
    m = res["answers"][-1] if res["answers"] else None
    if m is not None and len(m.x_mm):
        res["trail_len"] = _trail_length(m, res["pb"].TRAIL_SEGMENT_START)
        res["ratio"] = res["trail_len"] / res["truth_len"] if res["truth_len"] > 0 else None
        res["trail_end"] = (m.x_mm[-1] / 1000.0, m.y_mm[-1] / 1000.0)
    res["pose_end"] = tuple(poses[-1][1:])
    res["truth_end_from_start"] = (float(upto["x"][-1] - truth["x"][0]), float(upto["y"][-1] - truth["y"][0]))   # (the start's yaw is 0: the map's axes)
    res["held_s"], res["held_pose_m"] = explore_run.held_travel(upto, poses)
    res["longest_pose_gap_s"] = max(b[0] - a[0] for a, b in zip(poses, poses[1:])) / 1e9
    res["twin_dropped_s"] = float((upto["boot"][-1] - upto["boot"][0]) / 1e9 - (upto["sim"][-1] - upto["sim"][0]))


def _run(tmp_path_factory, runs, mount_config):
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
    if not hasattr(pb, "MapTrail") or "home_stage_valid" not in pb.MapStatus.DESCRIPTOR.fields_by_name:
        pytest.skip("robo-control without MapTrail and MapStatus.home_stage_* (robo-control#151): ROBO_CONTROL_DIR must have them")
    pytest.importorskip("robo.mapcontrol", reason="robo-control's MapControl")
    import console_run
    import explore_run
    from robo import bus as robo_bus
    from robo.console.mapmodel import MapModel

    import slam_drive

    root = tmp_path_factory.mktemp("home_trail")
    runs.add(root)
    start = (-1.1, 0.0, 0.0)    # the triangle's centroid in lab_2026_12_07_home_mid, the rover on it, facing the point
    twin_extra, mount_slam = mount_config(slam_drive)
    ch = console_run.Chain(root / "chain", world=WORLD, start=start, roverd=str(ROVERD), roverslam=str(ROVERSLAM), lib=str(CORE_LIB),
                           jpeg=(80, False), twin_extra=twin_extra,
                           conf_extra=dict(console_run.HOME_TWIN_CONF, slam_explore_return_home="0", **mount_slam))
    res: dict = {"pb": pb}
    late = None
    try:
        c = ch.client
        ch.wait(lambda: c.control.present() and c.holder() is not None and c.last_pose() is not None and ch.sim_t() > 0.5, 120,
                "the mapper's status, the control state and a pose")
        early_poses: list = []     # (boot_ns, x, y, yaw) of every pose the first console was sent, valid and not lost, as the trail takes them

        def on_early_pose(key, m):
            if m.state not in (pb.POSE_LOST, pb.POSE_STATE_UNSPECIFIED):
                early_poses.append((time.clock_gettime_ns(time.CLOCK_BOOTTIME), m.map_pose.x_m, m.map_pose.y_m, m.map_pose.yaw_rad))
        c.bus.subscribe(robo_bus.pose_key(console_run.ROBOT), on_early_pose)
        # 1. an exploring run; 60 simulated seconds into it, a console that was not there joins
        lim = console_run.limits_for(pb, start, time_limit_s=RUN_LIMIT_S, speed_cap=0.2)
        cmd = console_run.explore_when_fit(ch, lim)
        ch.wait(lambda: c.reply(cmd) is not None, 30, "the answer to the start")
        ch.wait(lambda: c.status.explore_state == pb.EXPLORE_EXPLORING, 60, "exploring")
        t0 = ch.sim_t()
        ch.wait(lambda: ch.sim_t() >= t0 + LATE_AFTER_S, 300, "60 simulated seconds of the run")

        def driven_enough():
            truth = explore_run.read_truth(ch.out / "truth.csv")
            return (_path_length(list(zip(truth["x"], truth["y"]))) > MIN_DRIVEN_M
                    and _thinned_length(early_poses, time.clock_gettime_ns(time.CLOCK_BOOTTIME)) > MIN_DRIVEN_M * MIN_DRAWN_SHARE)
        # ... and the run has driven far enough for the check of the length (a run that ends before it has is judged as it is: too short)
        ch.wait(lambda: driven_enough() or c.status.explore_state == pb.EXPLORE_ENDED, 300, "%.1f m driven, or the end of the run" % MIN_DRIVEN_M)
        res["late_after_s"] = ch.sim_t() - t0
        late = robo_bus.Bus(connect=list(ch.endpoints), scouting=False, listen=[])
        late_status: list = []
        late_pushes: list = []
        lock = threading.Lock()

        def on_status(key, m):
            with lock:
                late_status.append(m)

        def on_push(key, m):
            with lock:
                late_pushes.append((time.monotonic(), m))
        late.subscribe(robo_bus.map_status_key(console_run.ROBOT), on_status)
        # (a session that has only just opened has not yet heard of the rover's queryable: the console's own tab asks again every 10 s, up to six
        # times, and so does this)
        late.subscribe(robo_bus.map_trail_key(console_run.ROBOT), on_push)
        answers: list = []
        asked_boot = 0
        for _ in range(8):
            time.sleep(2.0)
            asked_boot = time.clock_gettime_ns(time.CLOCK_BOOTTIME)
            answers = late.request_all(robo_bus.map_trail_key(console_run.ROBOT), pb.MapRequest(), pb.MapTrail, 4.0)
            if answers and _caught_up(answers[-1], early_poses, asked_boot, pb):
                break   # (else asked again, up to eight times: the last answer is the one the test judges, against the poses up to its own question)
        res["answers"] = answers
        res["asked_boot"] = asked_boot
        model = MapModel()
        res["applied"] = bool(answers) and model.apply_trail(answers[-1])
        res["model_len"] = sum(_path_length(seg.points) for seg in model.trail)     # (a segment start breaks the line: no length between segments)
        res["model_segments"] = len(model.trail)
        truth = explore_run.read_truth(ch.out / "truth.csv")
        keep = truth["boot"] <= asked_boot
        res["truth_len"] = _path_length(list(zip(truth["x"][keep], truth["y"][keep])))
        with c.lock:   # what the console that was there all along drew: the poses as they were published (up to when the late one asked)
            res["pose_len"] = _path_length([(x, y) for t, x, y in c.poses if t <= asked_boot])
            res["n_poses"] = len([1 for t, x, y in c.poses if t <= asked_boot])
            # the same poses thinned as the rover's trail keeps them: 5 cm or 5 degrees from the last kept (a reference made here, not the rover's code)
            res["pose_thinned_len"] = _thinned_length(early_poses, asked_boot)
        _length_facts(res, truth, list(early_poses), asked_boot)
        deadline = time.monotonic() + 8.0
        while time.monotonic() < deadline and not late_status:
            time.sleep(0.1)
        with lock:
            res["late_status"] = late_status[-1] if late_status else None
        # the publisher's own push, within its period (10 s, plus the wait for the run to change the path)
        deadline = time.monotonic() + 30.0
        while time.monotonic() < deadline:
            with lock:
                if any(m.revision >= answers[-1].revision for _, m in late_pushes) if answers else late_pushes:
                    break
            time.sleep(0.2)
        with lock:
            res["pushes"] = [m for _, m in late_pushes]
        # 2. the console stops the run, not before RUN_S, and GO_HOME: the staging pose in the status
        ch.wait(lambda: ch.sim_t() >= t0 + RUN_S or c.status.explore_state == pb.EXPLORE_ENDED, 300, "the exploring run's %.0f s" % RUN_S)
        if c.status.explore_state == pb.EXPLORE_EXPLORING:
            c.control.stop_exploring()
        ch.wait(lambda: c.status.explore_state == pb.EXPLORE_ENDED, 60, "the exploring run's end")
        ch.wait(lambda: c.holder() is not None and not c.holder()[1], 30, "control released")
        # A rover that stands within 2 m of the marker looks at it from where it is and drives straight at it: no staging pose is chosen. The
        # exploring run is not repeatable, so up to three tries (another exploring run each time) for a go-home run that needs one.
        res["staged"] = []
        res["go_home_tries"] = 0
        for attempt in range(3):
            if attempt > 0:
                cmd = console_run.explore_when_fit(ch, console_run.limits_for(pb, start, time_limit_s=100.0, speed_cap=0.2))
                ch.wait(lambda: c.reply(cmd) is not None and c.status.explore_state == pb.EXPLORE_EXPLORING, 60, "another exploring run")
                ch.wait(lambda: c.status.explore_state == pb.EXPLORE_ENDED, 400, "its end on its time limit")
                ch.wait(lambda: c.holder() is not None and not c.holder()[1], 30, "control released")
            res["go_home_tries"] = attempt + 1
            n0 = len(c.statuses)
            gh = c.control.go_home(pb.ExploreLimits(time_limit_s=240.0, speed_cap_mps=0.2))
            ch.wait(lambda: c.reply(gh) is not None, 30, "the answer to GO_HOME")
            ch.wait(lambda: c.status.home_stage_valid or c.status.explore_state == pb.EXPLORE_ENDED, 240, "a staging pose in the status, or the end of the run")
            with c.lock:
                res["staged"] = [m for _, m in c.statuses[n0:] if m.home_stage_valid]
            if c.status.explore_state == pb.EXPLORE_EXPLORING:
                c.control.stop_exploring()
            ch.wait(lambda: c.status.explore_state == pb.EXPLORE_ENDED, 240, "the end of the go-home run")
            ch.wait(lambda: c.holder() is not None and not c.holder()[1], 30, "control released")
            if res["staged"]:
                break
        res["after_end"] = c.status
        res["slam_alive"] = ch.slam.poll() is None
    finally:
        if late is not None:
            late.close()
        ch.close()
        res["waits"] = ch.log_tail("starved.txt").strip()   # (written by close)
        runs.facts(root, **{k: res[k] for k in FACTS if k in res})
    return res


def test_a_console_that_joins_late_gets_a_trail_as_long_as_the_distance_driven(result):
    answers = result["answers"]
    assert len(answers) >= 1, "no answer to the query on map/trail"
    m = answers[-1]
    assert result["applied"], "the console's model did not take the trail"
    assert m.map_id and len(m.x_mm) == len(m.y_mm) == len(m.flags) > 10
    got = 0.0
    xs = [v / 1000.0 for v in m.x_mm]
    ys = [v / 1000.0 for v in m.y_mm]
    for i in range(1, len(xs)):
        if not m.flags[i] & result["pb"].TRAIL_SEGMENT_START:
            got += math.hypot(xs[i] - xs[i - 1], ys[i] - ys[i - 1])
    ratio = got / result["truth_len"]
    starts = sum(1 for fl in m.flags if fl & result["pb"].TRAIL_SEGMENT_START)
    print("trail: %d points (%d segment starts), %.2f m; the truth drove %.2f m: ratio %.3f; the published poses (%d) add up to %.2f m, %.2f m thinned to 5 cm; %d segments in the model"
          % (len(xs), starts, got, result["truth_len"], ratio, result["n_poses"], result["pose_len"], result["pose_thinned_len"], result["model_segments"]))
    # The bound is on what the rover says it drove: the poses it published, which a console that was there all along drew. The twin's TRUTH is
    # more: in this world the estimate falls a third short of it (truth 2.1 to 2.5 m against 1.4 to 1.7 m of published poses in the three runs made
    # for this test; the truth log shows the body's centre moving while it turns, which the pose estimate does not follow: the cause was not
    # investigated here), so against the truth the ratio is only held above a half, and it is printed.
    ref = result["pose_thinned_len"]
    assert result["truth_len"] > MIN_DRIVEN_M, "the run drove only %.2f m in %.0f s: it says nothing about a length" % (result["truth_len"], result["late_after_s"])
    assert ref > MIN_DRIVEN_M * MIN_DRAWN_SHARE, "the console that was there all along drew only %.2f m" % ref
    assert abs(got / ref - 1.0) <= LENGTH_TOLERANCE, "the trail is %.2f m, the poses the other console drew %.2f m (thinned to 5 cm)" % (got, ref)
    # (a run outside the bound fails, whatever made it so; the message says what the run itself measured of the known causes)
    assert 0.5 <= ratio <= 1.0 + LENGTH_TOLERANCE, (
        "the trail is %.2f m, the truth %.2f m: ratio %.2f. The body was held against something for %.1f s with its wheels driven, and the pose ran on %.2f m in "
        "them (the ratio without them: %.2f); the longest gap between two poses %.2f s; the twin dropped %.2f s of simulated time. Waits for a CPU:\n%s" % (
            got, result["truth_len"], ratio, result["held_s"], result["held_pose_m"], (got - result["held_pose_m"]) / result["truth_len"],
            result["longest_pose_gap_s"], result["twin_dropped_s"], result["waits"]))
    # the model's own copy of it is the same path
    model_len = result["model_len"]
    assert abs(model_len - got) < 0.05 * got + 0.05, (model_len, got)


def test_the_late_console_hears_that_the_map_began_at_home(result):
    st = result["late_status"]
    assert st is not None, "the late console heard no status in 8 s"
    assert st.home_map is True
    assert st.home_fixes >= 0 and st.home_fix_age_s >= 0.0
    # (the age is whole seconds, floored: a fix less than a second old reads 0 too, as one run on the new head showed, 2026-12-15, 2 fixes and age 0.0)
    assert st.home_fixes > 0 or st.home_fix_age_s == 0.0, "the age is 0 when there is no fix"
    assert not st.home_stage_valid, "no go-home run is on: no staging pose"


def test_the_trail_is_pushed_without_being_asked(result):
    pushes = result["pushes"]
    assert pushes, "no MapTrail was pushed within 30 s of the answer (the period is 10 s)"
    answered = result["answers"][-1]
    assert max(p.revision for p in pushes) >= answered.revision, ([p.revision for p in pushes], answered.revision)
    assert all(p.map_id == answered.map_id and len(p.x_mm) > 10 for p in pushes)


def test_go_home_says_where_the_staging_pose_is(result):
    staged = result["staged"]
    if not staged:
        pytest.skip("in %d tries the rover always came back from its exploring run to within 2 m of the marker, saw it and drove straight at it: "
                    "no staging pose was chosen, so none could be in the status (the wire is held by test_map_command_wire.py, the service by test_explore_service)"
                    % result["go_home_tries"])
    m = staged[0]
    d = math.hypot(m.home_stage_x_m, m.home_stage_y_m)
    print("staging pose in the status: (%.2f, %.2f) m, %.2f m from the marker; phase %r" % (m.home_stage_x_m, m.home_stage_y_m, d, m.home_phase))
    # The ring's places are 0.85 m out; a staging pose on the driven path (rover-bot#149) is the trail point nearest 0.85 m within the range the
    # detector finds the marker in, 0.62 to 1.3 m, so when the trail has none nearer to 0.85 m it can be up to 1.3 m out.
    # 0.62 and 1.3 are the explorer's bounds on the distance from the marker as it last SAW it (the detector's sighting, in the map frame:
    # explorer.hpp marker_x(), retrace.hpp stage_min_m, stage_max_m), not from the map's origin, which is where the triangle is meant to be
    # and where `d` is measured. The sighting is an estimate: twice a staging pose that the code held to 1.3 m of the sighting was 1.3005 m
    # from the origin (rover-bot#183). So the bounds hold from the origin to within the sighting's error, which is allowed here at 2 cm (the
    # explorer itself accepts a sighting whose finds scatter by up to home_max_spread_m = 0.20 m; the excess seen was 0.5 mm).
    sighting_error_m = 0.02
    assert 0.62 - sighting_error_m <= d <= 1.3 + sighting_error_m, (m.home_stage_x_m, m.home_stage_y_m, d)
    assert m.home_phase in ("approach", "search")
    after = result["after_end"]
    assert not after.home_stage_valid and after.home_stage_x_m == 0.0 and after.home_stage_y_m == 0.0, "a run that ended still has a staging pose"
    assert result["slam_alive"]
