"""The twin's simulated gyro and true pose (rover_twin.py SimSensors) and the guard on roverslam's side.

No twin is run here: SimSensors is driven by hand (its records are 40 bytes: boot_ns, gyro z, flags, true x, y, yaw), and
roverslam is only asked for options it must refuse, so none of it depends on timing or load.
"""
import math
import os
import pathlib
import statistics
import struct
import subprocess
import sys

import pytest

HERE = pathlib.Path(__file__).resolve().parent
REPO = HERE.parent.parent
sys.path.insert(0, str(REPO / "sim"))

pytest.importorskip("mujoco")
import rover_twin  # noqa: E402

ROVERSLAM = pathlib.Path(os.environ.get("ROVERSLAM_BIN", REPO / "build/roverslam/roverslam"))


def records(path):
    raw = pathlib.Path(path).read_bytes()
    assert len(raw) % 40 == 0
    return [struct.unpack_from("<qfIddd", raw, o) for o in range(0, len(raw), 40)]


def drive(tmp_path, seconds, yaw_rate, **kw):
    f = tmp_path / "sim_sensors.bin"
    s = rover_twin.SimSensors(str(f), (1.0, 2.0, 90.0), seed=3, **kw)
    t = 0.0
    yaw = math.radians(90.0)
    while t < seconds:
        s.step(t, int(t * 1e9) + 5_000_000_000, 1.0, 2.0 + 0.1 * t, yaw, yaw_rate, 0)
        t += 0.001
        yaw += yaw_rate * 0.001
    s.close()
    return records(f)


def test_noise_bias_and_timing_are_the_recordings(tmp_path):
    r = drive(tmp_path, 60.0, 0.0)
    assert 5500 < len(r) < 6500  # about 100 Hz
    g = [x[1] for x in r]
    assert all(abs(v * 512 - round(v * 512)) < 1e-3 for v in g)  # the hub's Q9
    assert abs(statistics.fmean(g)) < 0.002  # the bias stays within the recordings' +-0.0013
    assert 0.0015 < statistics.pstdev(g) < 0.0045  # floor-02 0.0026; floor-02..06 0.0013 to 0.0037
    dt = [(b[0] - a[0]) / 1e6 for a, b in zip(r, r[1:])]
    assert 9.0 < statistics.fmean(dt) < 11.5 and 1.5 < statistics.pstdev(dt) < 3.5  # floor-02: 2.4 ms rms


def test_the_pose_is_in_the_start_frame_and_the_yaw_continuous(tmp_path):
    r = drive(tmp_path, 4.0, 1.0)  # 1 rad/s: through more than half a turn
    x, y, yaw = r[0][3:6]
    assert abs(x) < 1e-6 and abs(y) < 1e-6 and abs(yaw) < 0.02  # the start pose is the origin
    # the body moves 0.4 m along +y in the world, which is straight ahead (+x) in the frame of a start facing +y
    assert r[-1][3] == pytest.approx(0.4, abs=0.02)
    assert abs(r[-1][4]) < 0.02
    assert r[-1][5] == pytest.approx(4.0, abs=0.05)  # not wrapped at pi
    assert all(abs(b[5] - a[5]) < 0.1 for a, b in zip(r, r[1:]))


def test_gyro_follows_the_true_yaw_rate(tmp_path):
    r = drive(tmp_path, 5.0, 0.5)
    assert statistics.fmean(x[1] for x in r) == pytest.approx(0.5, abs=0.01)


def test_dropouts_are_off_by_default_and_flag_samples_when_on(tmp_path):
    assert all(x[2] == 0 for x in drive(tmp_path, 5.0, 0.0))
    f = tmp_path / "d.bin"
    s = rover_twin.SimSensors(str(f), (0, 0, 0), seed=1, dropout_rate=50.0)
    for k in range(20000):
        s.step(k * 0.001, k * 1_000_000, 0.0, 0.0, 0.0, 0.0, 150)  # full power
    s.close()
    flags = [x[2] for x in records(f)]
    assert 0 < sum(flags) < len(flags)


@pytest.mark.skipif(not ROVERSLAM.exists(), reason="roverslam is not built")
@pytest.mark.parametrize("args,conf", [
    (["--sim-sensors", "/nonexistent"], ""),                      # the rover's settings: no twin profile
    (["--sim-true-pose"], "slam_odom_profile = twin\n"),          # the pose without a file of sensors
    (["--sim-sensors", "/nonexistent"], "slam_odom_profile = twin\n"),  # twin profile, but a real IMU is not turned off
])
def test_roverslam_refuses_the_sim_sensors_outside_the_twin(tmp_path, args, conf):
    c = tmp_path / "rover.conf"
    c.write_text(conf)
    env = dict(os.environ, ROVER_CONF=str(c))
    p = subprocess.run([str(ROVERSLAM), "--no-record", "--seconds", "1", *args], env=env, capture_output=True, text=True, timeout=30)
    assert p.returncode == 2
    assert "twin only" in p.stderr
