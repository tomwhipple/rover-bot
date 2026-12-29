"""A hung I2C bus does not hang the stop, end to end (rover-bot#240 gap 1; docs/2026-12-15-sensor-presence.md).

On the bench the IMU breakout failed with its clock line held low, a read on the bus then blocked in the kernel for minutes, and systemd killed
roverslam at the end of TimeoutStopSec (30 s) with the map and the recording unsaved. The fix (rover-bot#248) gives the bus threads a bounded join
(slam_bus_join_ms, 4 s) and leaves a stuck one behind; pi/slam/test_recorder.cpp proves the library's half. This is the whole service's: roverslam
started the way the Pi's unit starts it, on the simulated twin, with `--sim-imu-hang` (pi/slam/sim_imu_bus.hpp): its IMU is a simulated hub that
answers, then from HANG_S seconds after the run began every call on its bus blocks for ever (however late a loaded machine lets the run begin).
A run is started from the console's side (a MapCommand), the gyro goes quiet under it, and roverslam is stopped as systemd stops it (SIGTERM) with the run on. Then:

  * it exits, with status 0, within STOP_BOUND_S of the signal (well inside systemd's 30 s), and not before the join deadline (the thread was stuck);
  * it says it left the IMU's thread behind, and the summary says so (bus_threads_abandoned = 1, imu = FAILED: its bus hung);
  * the map was saved at the stop (a clean revision written after the signal, no failed save);
  * the run's recording was closed (run.txt state=ended, meta.txt written to its last key);
  * the gyro's state was on MapStatus all along: present while the hub answered, failed ("last report ... ago") once the bus hung.

Real time on the CPU: about half a minute. Skipped, saying why, when roverslam is built without OpenCV or robo-control has no MapStatus sensors.
"""
import os
import pathlib
import re
import signal
import subprocess
import sys
import time
import typing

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

HANG_S = 5.0         # the hub answers this long after the run began
JOIN_S = 4.0         # slam_bus_join_ms's default: the stop waits this long for the bus threads
STOP_BOUND_S = 15.0  # the stop must end within this of the SIGTERM: half of the unit's TimeoutStopSec (pi/roverslam.service)
SYSTEMD_STOP_S = 30.0


def kv(path):
    out = {}
    for line in pathlib.Path(path).read_text().splitlines():
        if "=" in line:
            k, v = line.split("=", 1)
            out[k] = v
    return out


def stat(log, name):
    m = re.search(r"^\s*%s = (.*)$" % re.escape(name), log, re.M)
    return m.group(1).strip() if m else None


def gyro_states(client):
    """(a run was on, state, reason) of the gyro in every MapStatus so far."""
    pb = client.pb
    with client.lock:
        rows = list(client.statuses)
    out = []
    for _, s in rows:
        for x in s.sensors:
            if x.kind == pb.SENSOR_GYRO:
                out.append((s.explore_state == pb.EXPLORE_EXPLORING, x.state, x.reason))
    return out


@pytest.fixture(scope="module")
def result(request, tmp_path_factory):
    # (A failed module keeps its run: sim/keep_failed.py.)
    with keep_failed.on_failure(request, "test_imu_bus_hang") as runs:
        yield _run(tmp_path_factory, runs)


def _run(tmp_path_factory, runs):
    for p in (ROVERD, ROVERSLAM, CORE_LIB):
        if not p.exists():
            pytest.fail("%s is not built (make sim-test builds roverd and roverslam)" % p)

    version = subprocess.run([str(ROVERSLAM), "--version"], check=True, capture_output=True, text=True).stdout
    if "opencv yes" not in version:
        pytest.skip("roverslam is built without OpenCV, so it has no camera front end: make opencv, then make roverslam")
    if "bus yes" not in version:
        pytest.fail("roverslam is built without the bus: %s" % version)
    pytest.importorskip("robo.bus", reason="robo-control's Python on PYTHONPATH (make sim-test sets it)")
    pytest.importorskip("mujoco")
    pytest.importorskip("PIL")
    import robo_v1_pb2 as pb
    if not hasattr(pb, "MapCommand") or not hasattr(pb, "SensorStatus"):
        pytest.skip("robo-control without MapCommand/MapStatus sensors (robo-control#98, #205)")
    pytest.importorskip("robo.mapcontrol", reason="robo-control without the console's MapControl (robo-control#98)")
    import console_run
    import explore_run

    root = tmp_path_factory.mktemp("imu_bus_hang")
    runs.add(root)
    recs = root / "recordings"
    recs.mkdir()
    maps = root / "maps"
    maps.mkdir()
    res: dict[str, typing.Any] = {}
    start = explore_run.STARTS["east"]
    ch = console_run.Chain(root / "chain", world="doorway", start=start, roverd=str(ROVERD), roverslam=str(ROVERSLAM), lib=str(CORE_LIB),
                           maps_dir=maps, record_dir=recs, gyro=False, imu=True, slam_extra=("--sim-imu-hang", str(HANG_S)))
    try:
        c = ch.client
        ch.wait(lambda: c.control.present() and c.holder() is not None and c.last_pose() is not None, 60,
                "the mapper's status, the control state and a pose")
        ch.wait(lambda: any(st == pb.SENSOR_PRESENT for _, st, _ in gyro_states(c)), 30, "the gyro present on MapStatus")
        lim = console_run.limits_for(pb, start, time_limit_s=600.0, speed_cap=0.2)
        # (asked again while it is unfit: the test has heard a ControlState, the mapper may still wait for its first, "no ControlState from the robot yet")
        cmd = console_run.explore_when_fit(ch, lim)
        ch.wait(lambda: c.reply(cmd) is not None, 15, "the answer to the start of the run")
        res["answer"] = c.reply(cmd)
        ch.wait(lambda: c.status.explore_state == pb.EXPLORE_EXPLORING, 30, "exploring")
        res["started_s"] = time.monotonic() - ch.wall0
        # the bus hangs under the run: the gyro is judged failed once no report came for slam_imu_window_ms (1.5 s)
        ch.wait(lambda: any(st == pb.SENSOR_FAILED for _, st, _ in gyro_states(c)), HANG_S + 30, "the gyro failed on MapStatus")
        res["exploring_at_signal"] = c.status.explore_state == pb.EXPLORE_EXPLORING
        res["gyro"] = gyro_states(c)
        t_sig = time.time()
        t0 = time.monotonic()
        ch.slam.send_signal(signal.SIGTERM)  # as systemd stops the unit
        try:
            res["code"] = ch.slam.wait(SYSTEMD_STOP_S)
        except subprocess.TimeoutExpired:
            res["code"] = None  # (ch.close kills it)
        res["stop_s"] = time.monotonic() - t0
        print("roverslam ended %.1f s after SIGTERM (code %s; the run started %.1f s after roverslam did, its bus hung %.0f s into it)" % (res["stop_s"], res["code"], res["started_s"], HANG_S))
        res["t_sig"] = t_sig
        res["log"] = (root / "chain" / "roverslam.log").read_text(errors="replace")
    finally:
        ch.close()
    res["maps"] = maps
    res["recs"] = recs
    return res


def test_the_imu_answered_before_the_hang(result):
    assert "imu on: answered" in result["log"], result["log"][-3000:]
    assert "TWIN: the IMU is a simulated hub" in result["log"]
    import robo_v1_pb2 as pb
    in_run = [st for on, st, _ in result["gyro"] if on]
    assert pb.SENSOR_PRESENT in in_run, ("the gyro was never present on MapStatus with the run on: the run did not start before the hang", result["gyro"])
    ok, refusal, text = result["answer"]
    assert ok, (refusal, text)


def test_the_gyro_failed_on_map_status(result):
    import robo_v1_pb2 as pb
    failed = [(st, why) for _, st, why in result["gyro"] if st == pb.SENSOR_FAILED]
    assert failed and "last report" in failed[0][1], result["gyro"][-5:]
    assert result["exploring_at_signal"], "the run had ended before the stop: the test meant to stop the service with a run on"


def test_the_stop_ends_within_the_bound(result):
    assert result["code"] is not None, "roverslam did not end within %.0f s of SIGTERM (systemd would kill it): %s" % (
        SYSTEMD_STOP_S, result["log"][-3000:])
    assert result["code"] == 0, (result["code"], result["log"][-3000:])
    assert result["stop_s"] < STOP_BOUND_S, (result["stop_s"], result["log"][-3000:])
    assert result["stop_s"] >= JOIN_S - 0.2, ("it ended before the join deadline: was the IMU's thread stuck at all?", result["stop_s"])


def test_the_imu_thread_was_left_behind_and_said_so(result):
    log = result["log"]
    assert "the IMU thread did not end within 4.0 s" in log, log[-3000:]
    assert "ending without unwinding: 1 bus thread(s) are stuck in the kernel (exit 0)" in log, log[-3000:]
    assert stat(log, "bus_threads_abandoned") == "1", stat(log, "bus_threads_abandoned")
    imu = stat(log, "imu") or ""
    assert imu.startswith("FAILED: its bus hung"), imu


def test_the_map_was_saved_at_the_stop(result):
    log = result["log"]
    assert stat(log, "map_save_failures") == "0", stat(log, "map_save_failures")
    revs = sorted(result["maps"].glob("*/rev-*/manifest"), key=lambda p: p.stat().st_mtime)
    assert revs, "no map revision was saved: %s" % sorted(str(p) for p in result["maps"].rglob("*"))
    newest = revs[-1]
    assert newest.stat().st_mtime >= result["t_sig"] - 0.5, ("the newest revision is older than the stop", newest, newest.stat().st_mtime, result["t_sig"])
    assert re.search(r"^clean 1$", newest.read_text(), re.M), "the shutdown's revision is not marked clean: %s" % newest


def test_the_run_recording_was_closed(result):
    runs = [p for p in result["recs"].iterdir() if p.is_dir() and (p / ".rover-run").exists()]
    assert len(runs) == 1, sorted(p.name for p in result["recs"].iterdir())
    d = runs[0]
    run = kv(d / "run.txt")
    assert run.get("state") == "ended", run
    meta = kv(d / "meta.txt")
    assert meta.get("recorder_failed") == "no", meta.get("recorder_failed")  # (the last key the closing writes)
