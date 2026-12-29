"""A restart keeps the map when the rover has not moved (rover-bot#46): the twin's tour, roverslam stopped with SIGTERM (a deploy), started again
by the service's own default (`slam_map_start = verified`), and its first frame at rest compared with the one saved at the shutdown.

Three real-time runs of the twin (about 90 s each). roverd stays up through the restart, as it does when only roverslam is deployed.
The unit tests (`test_rest_check`) hold the verdicts on real frames; these are the wiring:

  * the rover stood where it stood: the clean shutdown wrote the rest record, the next start found it, continued the same map, said so in
    its log and `start-status.txt`, and the poses lost MAP_UNVERIFIED;
  * the rover was turned while roverslam was down (roverd drove it): the check fails and the start is a NEW map, with the reason, the old
    map left as saved;
  * on the same spot, an Explore from the console is accepted straight after the restart (before this, a continued map refused every start).
"""
import pathlib
import signal
import sys
import time
import typing

import pytest

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from keep_failed import kept_run  # noqa: E402,F401
from test_stations_bus import Tap, free_port, tools, ROBOT, ROVERD, ROVERSLAM, CORE_LIB  # noqa: E402,F401
import slam_drive  # noqa: E402

pytestmark = pytest.mark.xdist_group("slam_live")


def _read(path):
    try:
        return pathlib.Path(path).read_text()
    except OSError:
        return ""


class ConsoleTap(Tap):
    """The Tap and the console's MapControl: it sends MapCommands and reads the MapStatus the mapper answers with."""

    def __init__(self):
        super().__init__()
        self.statuses = []
        self.control: typing.Any = None

    def start(self, ns, endpoints, listen=None):
        super().start(ns, endpoints, listen)
        from robo import bus as robo_bus
        from robo import mapcontrol
        bus: typing.Any = self.bus
        self.control = mapcontrol.MapControl(lambda c: bus.publish(robo_bus.map_command_key(ROBOT), c), requester="test_continue_map")
        bus.subscribe(robo_bus.map_status_key(ROBOT), self._on_status)

    def _on_status(self, key, msg):
        with self.lock:
            self.statuses.append(msg)
            self.control.apply_status(msg)

    def reply(self, cmd):
        with self.lock:
            for s in reversed(self.statuses):
                if s.reply_to == cmd.request_id:
                    return s.reply_accepted, s.reply_refusal, s.reply_text
        return None


def _wait_still_then_stop(rig, tap, t0, box, maps, power_cut=False):
    """The tour (tour_a) is over some time after 50 s (its length varies with the machine's load): wait until the pose has stood still
    for 7 s, so the head has settled too, then stop roverslam as a deploy does (with `power_cut`, SIGKILL: no handler runs, as when the
    rover is switched off)."""
    still_since = time.monotonic()
    ref = None
    while time.monotonic() - t0 < 120.0:
        time.sleep(0.2)
        with tap.lock:
            p = tap.poses[-1][1] if tap.poses else None
        if p is None or time.monotonic() - t0 < 45.0:
            continue
        here = (p.map_pose.x_m, p.map_pose.y_m, p.map_pose.yaw_rad)
        if ref is None or abs(here[0] - ref[0]) > 0.01 or abs(here[1] - ref[1]) > 0.01 or abs(here[2] - ref[2]) > 0.02:
            ref, still_since = here, time.monotonic()
        elif time.monotonic() - still_since > 7.0:
            break
    if power_cut:
        # the switch goes off some seconds after the rover stopped: by then the settle save has recorded the newest revision (up to 15 s more here)
        end = time.monotonic() + 15.0
        while time.monotonic() < end:
            dirs = [p for p in maps.iterdir() if p.is_dir()] if maps.is_dir() else []
            revs = sorted(int(r.name[4:]) for d in dirs for r in d.glob("rev-*") if r.name[4:].isdigit())
            rest = _read(dirs[0] / "rest.txt") if len(dirs) == 1 else ""
            if revs and ("revision %d\n" % revs[-1]) in rest:
                break
            time.sleep(0.2)
        box["exit1"] = rig.kill()
    else:
        rig.current.send_signal(signal.SIGTERM)
        box["exit1"] = rig.current.wait(30)     # a clean shutdown: well inside the unit's TimeoutStopSec
    box["maps1"] = [p.name for p in maps.iterdir() if p.is_dir()]
    box["rest"] = {p.name: _read(p / "rest.txt") for p in maps.iterdir() if p.is_dir()}


def _wait_status(maps, done, seconds=40):
    end = time.monotonic() + seconds
    text = ""
    while time.monotonic() < end:
        text = _read(maps / "start-status.txt")
        if done(text):
            break
        time.sleep(0.3)
    return text


def _run(tmp_path, tap, slam_args, during):
    try:
        drive = slam_drive.run_scenario("tour_a", str(tmp_path), roverd=str(ROVERD), roverslam=str(ROVERSLAM), lib=str(CORE_LIB), jpeg_gray=True,
                                        jpeg_quality=10, service=True, on_bus_ready=tap.start, bus_listen=True, quiet=True,
                                        slam_conf=slam_drive.TWIN_CAMERA, slam_args=slam_args, during=during)
        time.sleep(0.5)
        return drive
    finally:
        tap.close()


def test_a_clean_restart_continues_the_map_verified(tools, tmp_path, kept_run):
    kept_run.add(tmp_path)
    port = free_port()
    maps = tmp_path / "maps"
    slam_args = ("--maps-dir", str(maps), "--http-port", str(port), "--keyframe-host", "127.0.0.1")
    tap = Tap()
    box: dict = {}

    def during(rig):
        t0 = time.monotonic()
        try:
            _wait_still_then_stop(rig, tap, t0, box, maps)
            tap.mark("restart")
            rig.launch(list(slam_args))                # no --continue-map: the default start rule decides
            box["status"] = _wait_status(maps, lambda t: "pose verified" in t or t.startswith("NEW map"))
            time.sleep(2.0)
            with tap.lock:
                box["flags_after_check"] = list(tap.poses[-1][1].flags) if tap.poses and tap.poses[-1][1].map_id == box["maps1"][0] else None
            # `load NAME --at-home` for a map that was not begun on the home marker (this one began where the twin stood): the console's
            # marker carries the word, the start says it cannot use it and goes on with the saved pose, unverified
            rig.current.send_signal(signal.SIGTERM)
            box["exit2"] = rig.current.wait(30)
            map_id = box["maps1"][0]
            (maps / ".start-load").write_text(map_id + "\nat-home tester@desk console\n")
            rig.launch(list(slam_args))
            time.sleep(8.0)
        except Exception as e:  # noqa: BLE001
            box["error"] = repr(e)

    drive = _run(tmp_path, tap, slam_args, during)
    assert "error" not in box, box.get("error")
    assert box["exit1"] == 0, "the stopped roverslam did not end cleanly: exit %s" % box["exit1"]
    assert len(box["maps1"]) == 1, box["maps1"]
    map_id = box["maps1"][0]
    assert "rest 1" in box["rest"][map_id], "the clean shutdown wrote no rest record: %r" % box["rest"]
    assert (maps / map_id / "rest.jpg").stat().st_size > 1000
    # the second start continued the same map, verified, and said so with the numbers
    assert "continuing map %s, pose verified" % map_id in box["status"], box["status"]
    assert [p.name for p in maps.iterdir() if p.is_dir()] == [map_id], "a restart that agreed made another map"
    log2 = _read(drive["out"] / "roverslam.2.log")
    assert "pose verified" in log2, log2[-2000:]
    assert box["exit2"] == 0
    log3 = _read(drive["out"] / "roverslam.3.log")
    assert "the console asked to load the saved map %s" % map_id in log3, log3[:1500]
    assert "--at-home: map %s was not begun on the home marker" % map_id in log3, log3[:1500]
    assert not (maps / ".start-load").exists(), "the start did not take the marker"
    # and its poses lose the flag once the check has agreed
    assert box["flags_after_check"] is not None, "no pose of the second start"
    assert "MAP_UNVERIFIED" not in box["flags_after_check"], "the pose still says MAP_UNVERIFIED after the check agreed"


def test_a_rover_turned_while_off_starts_a_new_map_and_says_why(tools, tmp_path, kept_run):
    """The rover was moved while roverslam was down (here roverd turned it by 40 degrees): the saved pose is not where it is, so the start is
    a NEW map, never a guess, with the reason in the status line and the log; the old map stays as it was saved."""
    kept_run.add(tmp_path)
    port = free_port()
    maps = tmp_path / "maps"
    slam_args = ("--maps-dir", str(maps), "--http-port", str(port), "--keyframe-host", "127.0.0.1")
    tap = Tap()
    box: dict = {}

    def during(rig):
        t0 = time.monotonic()
        try:
            _wait_still_then_stop(rig, tap, t0, box, maps)
            ctl = rig.ctl
            yaw0 = ctl.pose()["yaw_deg"]
            ctl.turn_to(yaw0 + 40.0)                   # the motors drive while roverslam is down: roverd's intent count moves on too
            ctl.hold(2.5)
            box["yaw"] = (yaw0, ctl.pose()["yaw_deg"])
            rig.launch(list(slam_args))
            box["status"] = _wait_status(maps, lambda t: t.startswith("NEW map") or "pose verified" in t, 60)
            box["exit2"] = rig.current.wait(30)         # the start asked for its own restart (exit 75): the service manager starts it again
            rig.launch(list(slam_args))
            time.sleep(10.0)
            box["maps2"] = sorted(p.name for p in maps.iterdir() if p.is_dir())
        except Exception as e:  # noqa: BLE001
            box["error"] = repr(e)

    drive = _run(tmp_path, tap, slam_args, during)
    assert "error" not in box, box.get("error")
    assert box["exit1"] == 0 and len(box["maps1"]) == 1, box
    map_id = box["maps1"][0]
    assert abs(box["yaw"][1] - box["yaw"][0]) > 25.0, "the twin was not turned: %s" % (box["yaw"],)
    assert box["status"].startswith("NEW map"), box["status"]
    assert "the saved pose is not where the rover is" in box["status"] and "--at-home" in box["status"], box["status"]
    assert box["exit2"] == 75, "the start did not ask for its restart: exit %s" % box["exit2"]
    log2 = _read(drive["out"] / "roverslam.2.log")
    assert "NEW map: the saved pose is not where the rover is" in log2, log2[-2500:]
    assert "continuing map %s, pose verified" % map_id not in log2
    assert len(box["maps2"]) == 2 and map_id in box["maps2"], "the old map must stay and a new one begin: %s" % box["maps2"]
    # the old map is as it was saved (the abandoned start saved nothing over it)
    assert "rest 1" in _read(maps / map_id / "rest.txt")
    log3 = _read(drive["out"] / "roverslam.3.log")
    assert "continuing map %s" % map_id not in log3, log3[:1500]


def test_a_power_cut_at_rest_continues_the_map_verified(tools, tmp_path, kept_run):
    """rover-bot#198: the rover is switched off, not stopped. The tour ends, the rover stands, and roverslam's settle save (3 s after the
    move) writes a revision and its rest record; then SIGKILL, so nothing runs at the end. The next start finds the newest revision not
    closed cleanly, checks the view against that record all the same, and continues the map, saying it was after a power cut.
    With the camera floor on (`--floor`), the floor model the first run learnt is saved with the revision (floor.rvfm) and the continued map
    starts from it (rover-bot#123), and says so."""
    kept_run.add(tmp_path)
    port = free_port()
    maps = tmp_path / "maps"
    slam_args = ("--maps-dir", str(maps), "--http-port", str(port), "--keyframe-host", "127.0.0.1", "--floor")
    tap = Tap()
    box: dict = {}

    def during(rig):
        t0 = time.monotonic()
        try:
            _wait_still_then_stop(rig, tap, t0, box, maps, power_cut=True)
            rig.launch(list(slam_args))
            box["status"] = _wait_status(maps, lambda t: "pose verified" in t or t.startswith("NEW map"), 60)
            time.sleep(1.0)
        except Exception as e:  # noqa: BLE001
            box["error"] = repr(e)

    drive = _run(tmp_path, tap, slam_args, during)
    assert "error" not in box, box.get("error")
    assert box["exit1"] == -signal.SIGKILL, "roverslam was not killed: exit %s" % box["exit1"]
    assert len(box["maps1"]) == 1, box["maps1"]
    map_id = box["maps1"][0]
    assert "how settle" in box["rest"][map_id], "no settle save before the cut: %r" % box["rest"]
    log1 = _read(drive["out"] / "roverslam.log")
    assert "rest record for revision" in log1 and "(settle)" in log1, log1[-2000:]
    assert "continuing map %s after a power cut" % map_id in box["status"] and "pose verified" in box["status"], box["status"]
    assert [p.name for p in maps.iterdir() if p.is_dir()] == [map_id], "a start after the cut that agreed made another map"
    log2 = _read(drive["out"] / "roverslam.2.log")
    assert "NOT closed cleanly" in log2, log2[:3000]
    # the learnt floor model went with the map, and the continued map started from it
    assert any((r / "floor.rvfm").is_file() for r in (maps / map_id).glob("rev-*")), "no revision kept the floor model"
    assert "floor model: the map's, saved with map %s" % map_id in log2, log2[:3000]
    assert "floor model: the map's" in box["status"], box["status"]


def test_an_explore_is_accepted_straight_after_a_restart_on_the_same_spot(tools, tmp_path, kept_run):
    """Before rover-bot#46 a continued map refused every start ("the map was continued without a check of where the robot is"). With the check
    agreeing, the Explore of the console is accepted and the mapper explores."""
    kept_run.add(tmp_path)
    port = free_port()
    maps = tmp_path / "maps"
    slam_args = ("--maps-dir", str(maps), "--http-port", str(port), "--keyframe-host", "127.0.0.1")
    tap = ConsoleTap()
    box: dict = {}

    def during(rig):
        t0 = time.monotonic()
        try:
            _wait_still_then_stop(rig, tap, t0, box, maps)
            rig.launch(list(slam_args))
            box["status"] = _wait_status(maps, lambda t: "pose verified" in t or t.startswith("NEW map"))
            rig.ctl.release()                            # the script is over: the explorer may take control
            import robo_v1_pb2 as pb
            replies = []
            end = time.monotonic() + 45.0
            accepted = False
            while time.monotonic() < end and not accepted:
                cmd = tap.control.explore(pb.ExploreLimits(time_limit_s=40, speed_cap_mps=0.1))
                for _ in range(40):
                    time.sleep(0.25)
                    r = tap.reply(cmd)
                    if r is not None:
                        break
                replies.append(r)
                accepted = bool(r and r[0])
                if not accepted:
                    time.sleep(2.0)
            box["replies"] = replies
            if accepted:
                exploring = False
                for _ in range(80):
                    with tap.lock:
                        exploring = tap.control.status is not None and tap.control.status.explore_state == pb.EXPLORE_EXPLORING
                    if exploring:
                        break
                    time.sleep(0.25)
                box["exploring"] = exploring
                tap.control.stop_exploring()
                time.sleep(3.0)
        except Exception as e:  # noqa: BLE001
            box["error"] = repr(e)

    _run(tmp_path, tap, slam_args, during)
    assert "error" not in box, box.get("error")
    map_id = box["maps1"][0]
    assert "continuing map %s, pose verified" % map_id in box["status"], box["status"]
    replies = box["replies"]
    assert replies and replies[-1] is not None and replies[-1][0], "the Explore was not accepted after the restart: %s" % (replies,)
    import robo_v1_pb2 as pb
    assert all(r is None or r[1] != pb.REFUSAL_MAP_UNVERIFIED for r in replies), "refused as unverified: %s" % (replies,)
    assert box["exploring"], "accepted, but the mapper never said it was exploring"
