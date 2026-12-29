"""The service records each exploring run, and only that (rover-bot#46): roverslam started the way the Pi's unit starts it, with
slam_record_dir in its conf, on the simulated twin, a console's side starting and stopping runs with MapCommands (robo-control's MapControl:
the bus, not roverslam's own --explore).

  * idle: nothing is recorded, however long it idles;
  * a run started by a MapCommand makes exactly one recording, in a directory named by the UTC stamp, with the marker file, run.txt (the
    limits asked, the map directory's name, the end reason), the explorer's trace, odom.csv and the replay files; slam-info reads it and
    slam-replay replays it;
  * the budget (slam_record_keep_mb = 1 here): a start removes the oldest directories this recorder made until the rest fit, and leaves a
    directory without its marker and a symlink alone;
  * a recording that cannot open (the directory is read-only) does not stop the run: it is accepted, it drives, and the answer says
    "NOT recorded".

Real time on the CPU: about four minutes. Skipped, saying why, when roverslam is built without OpenCV or robo-control has no MapStatus.
"""
import os
import pathlib
import re
import shutil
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
SLAM_REPLAY = pathlib.Path(os.environ.get("SLAM_REPLAY_BIN", ROVERSLAM.parent / "slam-replay"))
SLAM_INFO = pathlib.Path(os.environ.get("SLAM_INFO_BIN", REPO / "build/slam-info"))

STAMP = re.compile(r"^\d{8}-\d{6}(-\d+)?$")
TAIL_S = 4.0  # the recorder's tail after a run (run_recording.hpp RunRecorderConfig::tail_ns)


def kv(path):
    out = {}
    for line in pathlib.Path(path).read_text().splitlines():
        if "=" in line:
            k, v = line.split("=", 1)
            out[k] = v
    return out


def run_dirs(base):
    """The recorder's own directories: named by a stamp and carrying its marker (the test's seeded old ones are not 'runs')."""
    return sorted(p.name for p in pathlib.Path(base).iterdir()
                  if STAMP.match(p.name) and p.is_dir() and not p.is_symlink() and (p / ".rover-run").exists() and not p.name.startswith("2026010"))


SEEN: dict[str, bool] = {}  # what: the status's limits.has_box while that run was driving


def one_run(ch, lim, base, what, expect_record=True):
    """Starts a run by MapCommand, waits for it to drive, stops it, waits for its recording to close. Returns the answer's text."""
    c = ch.client
    pb = c.pb
    cmd = c.control.explore(lim)
    ch.wait(lambda: c.reply(cmd) is not None, 15, "the answer to the start of " + what)
    ok, refusal, text = c.reply(cmd)
    assert ok, (what, refusal, text)
    ch.wait(lambda: c.status.explore_state == pb.EXPLORE_EXPLORING and c.holder()[1] == "roverslam-explore", 30, what + ": exploring")
    ch.driving_and_moving(what)
    SEEN[what] = c.status.limits.has_box  # (the limits in force of the run, as the console sees them: rover-bot#193)
    c.control.stop_exploring()
    ch.wait(lambda: c.status.explore_state == pb.EXPLORE_ENDED, 30, what + ": ended by the stop request")
    ch.wait(lambda: c.holder() is not None and not c.holder()[1], 20, what + ": control released")
    return text


def wait_closed(base, name, timeout=TAIL_S + 20):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        rt = pathlib.Path(base) / name / "run.txt"
        if rt.exists() and kv(rt).get("state") == "ended" and (pathlib.Path(base) / name / "meta.txt").exists():
            m = kv(pathlib.Path(base) / name / "meta.txt")
            if "recorder_failed" in m:  # (the last key the closing writes)
                return
        time.sleep(0.3)
    raise AssertionError("the recording %s did not close within %.0f s of the run's end" % (name, timeout))


@pytest.fixture(scope="module")
def result(request, tmp_path_factory):
    # (A failed module keeps its run: sim/keep_failed.py.)
    with keep_failed.on_failure(request, "test_service_runs") as runs:
        yield _run(tmp_path_factory, runs)


def _run(tmp_path_factory, runs):
    for p in (ROVERD, ROVERSLAM, CORE_LIB, SLAM_REPLAY, SLAM_INFO):
        if not p.exists():
            pytest.fail("%s is not built (make sim-test builds roverd, roverslam, slam-replay and slam-info)" % p)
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
        pytest.skip("robo-control without MapCommand/MapStatus (robo-control#98)")
    pytest.importorskip("robo.mapcontrol", reason="robo-control without the console's MapControl (robo-control#98)")
    import console_run
    import explore_run

    root = tmp_path_factory.mktemp("service_runs")
    runs.add(root)
    base = root / "recordings"
    base.mkdir()
    maps = root / "maps"
    maps.mkdir()
    outside = root / "outside"
    outside.mkdir()
    (outside / "keep.txt").write_text("not the recorder's\n")
    # old things in the budget's way: a recording this recorder made long ago (over the budget by itself), one without its
    # marker (not this recorder's), and a symlink to a directory elsewhere
    old = base / "20260101-000000"
    old.mkdir()
    (old / ".rover-run").write_text("rover-run\n")
    (old / "frames.bin").write_bytes(b"\0" * 1_300_000)
    (base / "20260101-000001").mkdir()
    (base / "20260101-000001" / "mine.txt").write_text("a person's directory\n")
    (base / "20260101-000002").symlink_to(outside)
    seeded = sorted(p.name for p in base.iterdir())

    res: dict[str, typing.Any] = {}
    start = explore_run.STARTS["east"]
    ch = console_run.Chain(root / "chain", world="doorway", start=start, roverd=str(ROVERD), roverslam=str(ROVERSLAM), lib=str(CORE_LIB),
                           maps_dir=maps, record_dir=base, record_keep_mb=1)
    try:
        c = ch.client
        pb = c.pb
        lim = console_run.limits_for(pb, start, time_limit_s=600.0, speed_cap=0.2)
        ch.wait(lambda: c.control.present() and c.holder() is not None and c.last_pose() is not None and ch.sim_t() > 0.5, 90,
                "the mapper's status, the control state and a pose")
        # 1. idle
        time.sleep(8.0)
        res["idle_listing"] = sorted(p.name for p in base.iterdir())
        res["seeded"] = seeded

        # 2. the first run
        res["answer1"] = one_run(ch, lim, base, "the first run")
        wait_closed(base, run_dirs(base)[-1] if run_dirs(base) else "none")
        res["after1"] = sorted(p.name for p in base.iterdir())
        res["runs1"] = run_dirs(base)
        res["old_gone_after1"] = not old.exists()
        res["name1"] = res["runs1"][-1]
        # (the second run's start removes it: the tests read this copy)
        shutil.copytree(base / res["name1"], root / "kept1", symlinks=True)
        res["dir1"] = root / "kept1"

        # 3. the second run: the first one's directory is over the 1 MB budget, so it is removed when this one opens
        # (with no box asked: rover-bot#193, the run has none: the status says so and the recording says "none")
        lim_nobox = console_run.limits_for(pb, start, time_limit_s=600.0, speed_cap=0.2, box=False)
        res["answer2"] = one_run(ch, lim_nobox, base, "the second run")
        names2 = [n for n in run_dirs(base) if n != res["name1"]]
        wait_closed(base, names2[-1] if names2 else "none")
        res["run2_txt"] = kv(base / names2[-1] / "run.txt") if names2 else {}
        res["seen"] = dict(SEEN)
        res["after2"] = sorted(p.name for p in base.iterdir())
        res["runs2"] = run_dirs(base)
        res["unmarked_kept"] = (base / "20260101-000001" / "mine.txt").exists()
        res["symlink_kept"] = (base / "20260101-000002").is_symlink() and (outside / "keep.txt").exists()

        # 4. a recording that cannot open: the base is read-only
        os.chmod(base, 0o555)
        try:
            res["answer3"] = one_run(ch, lim, base, "the run that cannot be recorded")
        finally:
            os.chmod(base, 0o755)
        res["after3"] = sorted(p.name for p in base.iterdir())
        res["slam_alive"] = ch.slam.poll() is None
        res["slam_log"] = (root / "chain" / "roverslam.log").read_text(errors="replace")
    finally:
        try:
            os.chmod(base, 0o755)
        except OSError:
            pass
        ch.close()
    res["base"] = base
    return res


def test_idle_records_nothing(result):
    assert result["idle_listing"] == result["seeded"], result["idle_listing"]


def test_a_run_by_command_makes_exactly_one_recording(result):
    assert len(result["runs1"]) == 1, result["runs1"]
    assert result["answer1"] == "exploring", result["answer1"]
    d = result["dir1"]
    assert (d / ".rover-run").exists()
    for f in ("run.txt", "explore-trace.csv", "odom.csv", "meta.txt", "frames.bin", "frames.idx", "events.bin"):
        assert (d / f).exists() and (d / f).stat().st_size > 0, f
    run = kv(d / "run.txt")
    assert run["state"] == "ended" and run["end_reason"] == "stopped_by_request", run
    assert run["started_by"] == "MapCommand" and run["asked_has_box"] == "1" and run["asked_time_limit_s"] == "600" and float(run["asked_speed_cap_mps"]) == pytest.approx(0.2), run
    assert run["map_dir_name"] and run["map_dir_name"] == run["map_id"], run
    assert float(run["run_seconds"]) > 3.0
    trace = (d / "explore-trace.csv").read_text().splitlines()
    assert "gyro_away,want,leg_m," in trace[0] and "stop_along_m,stop_frame_ms," in trace[0] and trace[0].endswith("choice_n,choice_src,choice_cand,choice_wait_s,home") and len(trace) > 20, trace[:2]
    assert (d / "odom.csv").read_text().count("\n") > 20
    meta = kv(d / "meta.txt")
    assert meta.get("recorder_failed") == "no" and meta.get("run_end_reason") == "stopped_by_request", meta
    assert "started_boot_ns" in meta and "started_wall_ns" in meta


def test_a_box_that_was_asked_is_in_force_and_none_asked_is_no_box(result):
    """rover-bot#193: the first run asked for a box (kept, in the status and the recording), the second asked for none (no box)."""
    assert result["seen"]["the first run"] is True and result["seen"]["the second run"] is False, result["seen"]
    run1 = kv(result["dir1"] / "run.txt")
    assert run1["asked_has_box"] == "1" and run1["box"] != "none", run1
    run2 = result["run2_txt"]
    assert run2["asked_has_box"] == "0" and run2["box"] == "none", run2
    assert "explore: no box (the whole map)" in result["slam_log"], "the run's start did not say it has no box"


def test_it_is_a_recording_the_tools_read(result):
    d = result["dir1"]
    info = subprocess.run([str(SLAM_INFO), str(d)], capture_output=True, text=True, timeout=60)
    assert info.returncode == 0 and re.search(r"frames\s+\d+", info.stdout), info.stdout + info.stderr
    run = kv(d / "run.txt")
    m = re.search(r"duration\s+([\d.]+) s", info.stdout)
    assert m and float(m.group(1)) >= float(run["run_seconds"]) - 1.0, (m and m.group(1), run["run_seconds"])  # (pre-roll and tail make it longer)
    conf = d.parent / "replay.conf"
    import slam_drive
    conf.write_text("".join("%s = %s\n" % item for item in slam_drive.TWIN_CAMERA.items()))
    out = d.parent / "replay_summary.txt"
    rp = subprocess.run([str(SLAM_REPLAY), str(d), "--conf", str(conf), "--summary", str(out)], capture_output=True, text=True, timeout=300)
    assert rp.returncode == 0, rp.stderr[-2000:]
    assert out.exists() and out.stat().st_size > 0
    # and the report reads it (tools/run_report.py) without a lab camera
    rep = subprocess.run([sys.executable, "-I", str(REPO / "tools/run_report.py"), str(d), "--no-frames"], capture_output=True, text=True, timeout=60)
    assert rep.returncode == 0 and "TIME LINE" in rep.stdout and "STRAIGHT LEGS" in rep.stdout, rep.stdout + rep.stderr


def test_the_budget_removes_the_oldest_and_only_the_recorders_own(result):
    assert result["old_gone_after1"], "the old recording over the budget was not removed when the first run opened: %s" % result["after1"]
    assert result["name1"] not in result["runs2"], "the first run's recording was not removed when the second opened: %s" % result["after2"]
    assert len(result["runs2"]) == 1, result["runs2"]
    assert result["unmarked_kept"], "a directory without the recorder's marker was removed"
    assert result["symlink_kept"], "a symlink was followed or removed"


def test_a_recording_that_cannot_open_does_not_stop_the_run(result):
    assert "NOT recorded" in result["answer3"], result["answer3"]
    assert result["answer3"].startswith("exploring"), result["answer3"]
    assert result["after3"] == result["after2"], "a recording appeared in a read-only directory?: %s" % result["after3"]
    assert result["slam_alive"], "roverslam exited when a recording could not open"
    assert "NOT recorded" in result["slam_log"] or "cannot create" in result["slam_log"], "the log does not say the recording failed"
