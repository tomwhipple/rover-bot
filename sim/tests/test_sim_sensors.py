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


def records_v2(path):
    """(boot_ns, gyro_z, flags, gyro_x, gyro_y, x, y, yaw) of each 48-byte record."""
    raw = pathlib.Path(path).read_bytes()
    assert len(raw) % 48 == 0
    return [struct.unpack_from("<qfIffddd", raw, o) for o in range(0, len(raw), 48)]


def records(path):
    """(boot_ns, gyro_z, flags, x, y, yaw): the record without the two vibration axes."""
    return [r[:3] + r[5:] for r in records_v2(path)]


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


def gap_runs(tmp_path, model, pwm, seconds=3000.0, seed=5):
    """-> (gap lengths in s, share of the time the gyro is away) of one long driven run; no time is waited for."""
    f = tmp_path / ("gaps_%s_%s.bin" % (model, pwm))
    s = rover_twin.SimSensors(str(f), (0, 0, 0), seed=seed, gaps=model)
    for k in range(int(seconds * 1000)):
        s.step(k * 0.001, k * 1_000_000, 0.0, 0.0, 0.0, 0.0, pwm)
    s.close()
    r = records(f)
    away, gaps, start = 0.0, [], None
    for a, b in zip(r, r[1:]):
        dt = (b[0] - a[0]) / 1e9
        if a[2]:
            away += dt
            start = a[0] if start is None else start
        elif start is not None:
            gaps.append((a[0] - start) / 1e9)
            start = None
    return gaps, away / (len(r) * 0.010)


def test_the_measured_gaps_real(tmp_path):
    """The statistics of docs/2026-12-07-explorer-gyro-dropouts.md: gap kinds, bursts, half of the driven time away."""
    gaps, away = gap_runs(tmp_path, "real", 75)
    assert 0.40 < away < 0.60  # floor-06's worst 16 s: 48 %, floor-04 and -05's: 62 %
    n = len(gaps)
    assert n > 1000
    unit = sum(1 for g in gaps if g < 0.35) / n
    mid = sum(1 for g in gaps if 0.35 <= g < 1.25) / n
    long_ = sum(1 for g in gaps if g > 5.0) / n
    assert 0.60 < unit < 0.78 and 0.08 < mid < 0.22 and 0.06 < long_ < 0.14  # 36, 8, 5 of 52
    assert 0.25 < min(gaps) and max(gaps) < 6.6
    # the 6 s ones carry over half of the time away, as in the recordings (56 %)
    assert 0.45 < sum(g for g in gaps if g > 5.0) / sum(gaps) < 0.70


def test_gaps_need_drive_and_the_worst_model_is_worse(tmp_path):
    assert gap_runs(tmp_path, "real", 0, 300.0)[0] == []  # at rest: none (0 in 360 s of the recordings)
    assert gap_runs(tmp_path, "real", 40, 300.0)[0] == []
    low = gap_runs(tmp_path, "real", 52, 1500.0)[1]
    assert 0.0 < low < 0.15  # the lowest drive of the recordings: 4 % (floor-03)
    assert gap_runs(tmp_path, "worst", 52, 1500.0)[1] > 0.5  # "worst" does not wait for power
    assert gap_runs(tmp_path, "worst", 75, 3000.0)[1] > gap_runs(tmp_path, "real", 75, 3000.0)[1] + 0.05


def test_the_gap_model_is_repeatable_and_checked(tmp_path):
    a = gap_runs(tmp_path, "real", 75, 200.0, seed=3)[0]
    assert a == gap_runs(tmp_path, "real", 75, 200.0, seed=3)[0] and a != gap_runs(tmp_path, "real", 75, 200.0, seed=4)[0]
    with pytest.raises(ValueError):
        rover_twin.SimSensors(str(tmp_path / "x.bin"), (0, 0, 0), gaps="mild")


@pytest.mark.skipif(not ROVERSLAM.exists(), reason="roverslam is not built")
@pytest.mark.parametrize("args,conf", [
    (["--sim-sensors", "/nonexistent"], ""),                      # the rover's settings: no twin profile
    (["--sim-true-pose"], "slam_odom_profile = twin\n"),          # the pose without a file of sensors
    (["--sim-sensors", "/nonexistent"], "slam_odom_profile = twin\n"),  # twin profile, but a real IMU is not turned off
    (["--rehearse-real-profile"], ""),                            # the rehearsal switch with no sensors file
    (["--rehearse-real-profile", "--no-imu", "--sim-sensors", "/nonexistent"], "slam_odom_profile = twin\n"),  # ... on the twin profile
    (["--rehearse-real-profile", "--sim-sensors", "/nonexistent"], ""),  # ... with the real IMU not turned off
])
def test_roverslam_refuses_the_sim_sensors_outside_the_twin(tmp_path, args, conf):
    c = tmp_path / "rover.conf"
    c.write_text(conf)
    env = dict(os.environ, ROVER_CONF=str(c))
    p = subprocess.run([str(ROVERSLAM), "--no-record", "--seconds", "1", *args], env=env, capture_output=True, text=True, timeout=30)
    assert p.returncode == 2
    assert "twin only" in p.stderr


@pytest.mark.skipif(not ROVERSLAM.exists(), reason="roverslam is not built")
@pytest.mark.parametrize("args,conf,says", [
    (["--sim-imu-hang", "5"], "", "twin only"),                                          # the rover's settings: no twin profile
    (["--sim-imu-hang", "5", "--no-imu"], "slam_odom_profile = twin\n", "IMU on"),      # the twin, but no IMU to simulate
    (["--sim-imu-hang", "5", "--no-imu", "--sim-sensors", "/nonexistent"], "slam_odom_profile = twin\n", "--sim-sensors"),  # two gyros
    (["--sim-imu-hang", "-1"], "slam_odom_profile = twin\n", "usage:"),                  # a time before the start
])
def test_roverslam_refuses_the_hanging_imu_bus_outside_the_twin(tmp_path, args, conf, says):
    """--sim-imu-hang (pi/slam/sim_imu_bus.hpp, tests/test_imu_bus_hang.py) replaces the IMU with a simulated hub: never on the rover's profile."""
    c = tmp_path / "rover.conf"
    c.write_text(conf)
    env = dict(os.environ, ROVER_CONF=str(c))
    p = subprocess.run([str(ROVERSLAM), "--no-record", "--seconds", "1", *args], env=env, capture_output=True, text=True, timeout=30)
    assert p.returncode == 2, p.stderr
    assert says in p.stderr, p.stderr
