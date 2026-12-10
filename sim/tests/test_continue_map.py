"""A restart keeps the map when the rover has not moved (rover-bot#46): the twin's tour, roverslam stopped with SIGTERM (a deploy), started again
by the service's own default (`slam_map_start = verified`), and its first frame at rest compared with the one saved at the shutdown.

One real-time run of the twin (about 90 s). roverd stays up through the restart, as it does when only roverslam is deployed, so the rover is
standing where it stood and the check must agree. The unit tests (`test_rest_check`) hold the verdicts on real frames; this is the wiring: the
clean shutdown writes the rest record, the next start finds it, continues the same map, says so in its log and `start-status.txt`, and the
poses lose MAP_UNVERIFIED.
"""
import pathlib
import signal
import sys
import time

import pytest

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from test_stations_bus import Tap, free_port, tools, ROVERD, ROVERSLAM, CORE_LIB  # noqa: E402,F401
import slam_drive  # noqa: E402

pytestmark = pytest.mark.xdist_group("slam_live")


def _read(path):
    try:
        return pathlib.Path(path).read_text()
    except OSError:
        return ""


def test_a_clean_restart_continues_the_map_verified(tools, tmp_path):
    port = free_port()
    maps = tmp_path / "maps"
    slam_args = ("--maps-dir", str(maps), "--http-port", str(port), "--keyframe-host", "127.0.0.1")
    tap = Tap()
    box: dict = {}

    def during(rig):
        t0 = time.monotonic()
        try:
            # The tour (tour_a) is over some time after 50 s (its length varies with the machine's load): wait until the pose has stood still
            # for 4 s and 3 s more, so the head has settled too, then stop roverslam as a deploy does.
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
            rig.current.send_signal(signal.SIGTERM)
            box["exit1"] = rig.current.wait(30)         # a clean shutdown: well inside the unit's TimeoutStopSec
            box["maps1"] = [p.name for p in maps.iterdir() if p.is_dir()]
            box["rest"] = {p.name: _read(p / "rest.txt") for p in maps.iterdir() if p.is_dir()}
            tap.mark("restart")
            rig.launch(list(slam_args))                # no --continue-map: the default start rule decides
            end = time.monotonic() + 40
            while time.monotonic() < end:
                text = _read(maps / "start-status.txt")
                if "pose verified" in text or text.startswith("NEW map"):
                    break
                time.sleep(0.3)
            box["status"] = _read(maps / "start-status.txt")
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

    try:
        drive = slam_drive.run_scenario("tour_a", str(tmp_path), roverd=str(ROVERD), roverslam=str(ROVERSLAM), lib=str(CORE_LIB), jpeg_gray=True,
                                        jpeg_quality=10, service=True, on_bus_ready=tap.start, bus_listen=True, quiet=True,
                                        slam_conf=slam_drive.TWIN_CAMERA, slam_args=slam_args, during=during)
        time.sleep(0.5)
    finally:
        tap.close()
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
