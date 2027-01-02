"""The rehearsal with the camera shaken by its gyro's vibration (rover-bot#226, docs/2027-01-02-rehearsal-camera-shake.md): the switch, what a run's record
says of it, and the rules that settle the floor scales. Made-up logs; no twin, no simulator."""
import os
import pathlib
import subprocess
import sys

import numpy as np
import pytest

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))

pytest.importorskip("mujoco")   # (explore_run's own imports)
import explore_run  # noqa: E402
import rehearsal_scale  # noqa: E402
import slam_drive  # noqa: E402


def spec_of(monkeypatch, *argv):
    """What explore_run's command line asks run_explore for."""
    got = {}
    monkeypatch.setattr(explore_run, "run_explore", lambda name, outdir, **kw: got.update(kw))
    monkeypatch.setattr(sys, "argv", ["explore_run.py", "lab_norange", "out", *argv])
    assert explore_run.main() == 0
    return got


@pytest.mark.parametrize("mount", ["new", "old-plain", "old", None])
def test_the_switch_adds_the_shake_and_nothing_else(monkeypatch, mount):
    args = ["--mount", mount] if mount else []
    still = spec_of(monkeypatch, *args, "--no-camera-shake")
    shaken = spec_of(monkeypatch, *args, "--camera-shake")
    assert "--camera-shake" not in still["twin_extra"]
    assert shaken["twin_extra"] == still["twin_extra"] + ("--camera-shake",)
    assert {k: v for k, v in shaken.items() if k != "twin_extra"} == {k: v for k, v in still.items() if k != "twin_extra"}


def test_the_default_goes_with_the_mounts_scale(monkeypatch):
    for settled in ((), ("new",)):
        monkeypatch.setattr(slam_drive, "REHEARSAL_SHAKE_MOUNTS", settled)
        for mount in ("new", "old-plain", "old"):
            assert ("--camera-shake" in spec_of(monkeypatch, "--mount", mount)["twin_extra"]) == (mount in settled)
        assert "--camera-shake" not in spec_of(monkeypatch)["twin_extra"]   # no mount: the twin's own camera, at the scale it was measured with
        assert "--camera-shake" not in spec_of(monkeypatch, "--mount", "new", "--no-camera-shake")["twin_extra"]


def test_the_shake_needs_a_vibrating_gyro(monkeypatch):
    with pytest.raises(SystemExit):
        spec_of(monkeypatch, "--twin-arg=--gyro-gaps", "--twin-arg=off", "--camera-shake")   # --twin-arg replaces the rehearsal's own arguments
    monkeypatch.setattr(slam_drive, "REHEARSAL_SHAKE_MOUNTS", ("new",))
    assert "--camera-shake" not in spec_of(monkeypatch, "--mount", "new", "--twin-arg=--gyro-gaps", "--twin-arg=off")["twin_extra"]


def test_a_settings_scale_on_the_command_line_wins_over_the_mounts(monkeypatch):
    """What reproduces a run made at an older scale, and what the procedure's runs are made with."""
    conf = dict(kv.split("=", 1) for kv in spec_of(monkeypatch, "--mount", "new", "--conf-set", "slam_floor_scale_permille=950")["conf_set"])
    assert conf["slam_floor_scale_permille"] == "950"


def test_the_record_says_whether_the_camera_shook():
    sensors, extra = ["--sim-sensors", "f"], explore_run.REHEARSAL_TWIN
    assert explore_run.twin_record(sensors + list(extra) + ["--camera-shake"], extra + ("--camera-shake",)) == dict(
        camera_shake=True, twin_extra=list(extra) + ["--camera-shake"])
    assert explore_run.twin_record(sensors + list(extra), extra)["camera_shake"] is False
    # the switch alone shakes nothing: with no gyro file, or a gyro that does not vibrate
    assert explore_run.twin_record([*extra, "--camera-shake"], extra)["camera_shake"] is False
    assert explore_run.twin_record([*sensors, "--camera-shake"], ())["camera_shake"] is False


def logs(pose_scale, parts):
    """(truth, odom) as pose_error_split loads them, of parts [(seconds, true speed, PWM)] along x; the pose's steps are pose_scale of the truth's, and it
    runs on at 0.1 m/s while the body is held."""
    dt = 1 / 15.0
    t, x, p, pwm = [0.0], [0.0], [0.0], [0]
    for seconds, v, w in parts:
        for _ in range(round(seconds / dt)):
            t.append(t[-1] + dt)
            x.append(x[-1] + v * dt)
            p.append(p[-1] + (pose_scale * v if v or not w else 0.1) * dt)
            pwm.append(w)
    n = len(t)
    ns = (np.array(t) * 1e9).astype(np.int64) + 4_847_275_595_290_700
    zero = np.zeros(n)
    return (dict(t=ns, x=np.array(x), y=zero, h=zero, lp=np.array(pwm), rp=np.array(pwm)), dict(t=ns, x=np.array(p), y=zero, h=zero))


def test_the_live_reading_is_the_poses_travel_over_the_truths():
    reading, travel = rehearsal_scale.live_reading(*logs(0.91, [(2, 0, 0), (10, 0.15, 60), (2, 0, 0), (3, -0.1, -60), (2, 0, 0)]))
    assert reading == pytest.approx(0.91, abs=0.002) and travel == pytest.approx(1.8, abs=0.03)
    # a body held with its wheels driven is not travel: the pose's run-on does not read as scale
    reading, _ = rehearsal_scale.live_reading(*logs(1.0, [(2, 0, 0), (10, 0.15, 60), (20, 0, 60)]))
    assert reading == pytest.approx(1.0, abs=0.03)


def test_the_rules():
    assert rehearsal_scale.refusal(dict(camera_shake=True), 3.0) is None
    assert "shake" in (rehearsal_scale.refusal({}, 3.0) or "") and "drove" in (rehearsal_scale.refusal(dict(camera_shake=True), 1.0) or "")
    ok, text = rehearsal_scale.fit_verdict([1.04, 1.06, 1.05, 1.03, 1.07], 1.05)
    assert ok and "scale 950" in text
    assert not rehearsal_scale.fit_verdict([0.95, 1.15, 1.05, 1.00, 1.10], 1.05)[0]      # the spread
    assert not rehearsal_scale.fit_verdict([1.05, 1.05, 1.05], 1.05)[0]                  # too few
    assert rehearsal_scale.check_verdict([1.02, 0.97, 1.05, 0.99], {950})[0]
    assert not rehearsal_scale.check_verdict([1.06, 1.05, 1.07, 1.04], {950})[0]         # the mean
    assert not rehearsal_scale.check_verdict([1.00, 0.86, 1.05, 1.05], {950})[0]         # one run
    assert not rehearsal_scale.check_verdict([1.0, 1.0, 1.0, 1.0], {950, 960})[0]        # two scales


@pytest.mark.parametrize("stage, runs, words", [(["fit"], 10, "--camera-shake --conf-set slam_floor_scale_permille=950"),
                                                (["check", "940", "960"], 8, "--camera-shake --conf-set slam_floor_scale_permille=9"),
                                                (["mast"], 5, "--profile twin --range none --mount old-plain")])
def test_the_batch_asks_for_its_runs(tmp_path, stage, runs, words):
    env = dict(os.environ, DRY="1", SIM_SLOT="/bin/sh", PY="python3")
    env.pop("SEEDS", None)
    out = subprocess.run(["bash", str(HERE.parent.parent / "tools/rehearsal_scales.sh"), stage[0], str(tmp_path / "o"), *stage[1:]],
                         env=env, capture_output=True, text=True, timeout=60)
    lines = out.stdout.splitlines()
    assert out.returncode == 0 and len(lines) == runs and all(words in line for line in lines), out.stdout + out.stderr
    assert len(set(lines)) == runs and not (tmp_path / "o").exists()
