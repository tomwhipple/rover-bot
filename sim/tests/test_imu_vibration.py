"""The twin gyro's vibration model (sim/imu_vibration.py): what the IMU rest witness reads of it must be the study's numbers per class
(docs/2026-12-07-imu-motion-witness.md): quiet at rest, 0.002 with the motors on and the body held, over the 0.008 threshold whenever the body
moves, and a strain at a drive's start. Measured with the study's own feature code (sim/imu_witness.py), not the model's."""
import pathlib
import sys

import numpy as np
import pytest

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))

import imu_vibration  # noqa: E402
import imu_witness as iw  # noqa: E402

THETA = 0.008


def stream(seconds, pwm, speed, yaw_rate, seed=1, pan_rate=0.0):
    """-> (n x 3 samples at 100 Hz of the vibration alone)."""
    v = imu_vibration.Vibration(seed)
    return np.array([v.step(0.01, pwm, speed, yaw_rate, pan_rate) for _ in range(int(seconds * 100))])


def windows(samples):
    """The witness feature over each half second, the study's code: (rms per window, the share of power on each axis)."""
    n = len(samples)
    ser = iw.Series(t=np.arange(n) * 0.01, v=samples, seg=np.zeros(n, dtype=int), rate_hz=100.0)
    p, settled = iw.band_power(ser, 1.5, 6.0)
    rms = []
    for k in range(50, n + 1, 25):
        if bool(np.all(settled[k - 50:k])):
            rms.append(float(np.sqrt(np.mean(p[k - 50:k]))))
    return np.array(rms)


def share(samples):
    hp, lp = iw.biquad("hp", 100.0, 1.5), iw.biquad("lp", 100.0, 6.0)
    p = np.array([np.mean(iw.run_biquad(iw.run_biquad(samples[:, k], hp), lp) ** 2) for k in range(3)])
    return p / p.sum()


def test_at_rest_it_is_exactly_quiet():
    s = stream(10.0, 0, 0.0, 0.0)
    assert float(np.abs(s).max()) == 0.0


def test_motors_on_and_the_body_held_read_the_studys_stall_after_the_strain():
    s = stream(14.0, 80, 0.0, 0.0)
    w = windows(s)  # windows end at 1.0 s, 1.5 s, ...
    assert w[0] > THETA                         # the strain at the drive's start (floor-03: the band is up for about 2.5 s)
    late = w[int(4.0 / 0.5):]                   # from 4 s on
    assert 0.0012 < float(np.median(late)) < 0.0035   # the stalls and the wheels in the air: 0.0019 to 0.0024
    assert float(late.max()) < THETA            # never over the witness's threshold: a held rover reads quiet
    assert 0.0 < float(np.median(w[:3])) and float(np.median(w[:3])) > 0.004


def test_head_sweeping_with_the_wheels_off_reads_the_motor_hum():
    w = windows(stream(10.0, 0, 0.0, 0.0, pan_rate=1.0))
    assert 0.0012 < float(np.median(w)) < 0.0035 and float(w.max()) < THETA   # 0.0016 / 0.0021 / 0.0031 (5 / 50 / 95 %)


@pytest.mark.parametrize("name,speed,yaw,low,high", [
    ("creep", 0.04, 0.0, 0.014, 0.075),     # 0.018 (train) to 0.074 (test): the study's medians
    ("cruise", 0.20, 0.0, 0.11, 0.24),      # 0.16 and 0.18
    ("pivot", 0.0, 0.8, 0.030, 0.090),      # 0.054
])
def test_a_moving_body_reads_the_studys_level_and_is_never_quiet(name, speed, yaw, low, high):
    w = windows(stream(80.0, 90, speed, yaw))
    late = w[int(4.0 / 0.5):]
    assert low < float(np.median(late)) < high, name
    assert float(np.percentile(late, 2)) > THETA, name          # the study: no moving window under 0.008
    assert float(np.percentile(late, 95)) / float(np.percentile(late, 5)) > 1.5, name   # and it wanders (about a factor of 4 in the study)


def test_the_axes_carry_the_studys_shares():
    cruise = share(stream(120.0, 100, 0.2, 0.0))
    assert cruise[0] > 0.65 and cruise[1] < 0.15 and 0.07 < cruise[2] < 0.25        # x 0.80 y 0.07 z 0.11
    pivot = share(stream(120.0, 90, 0.0, 0.8))
    assert pivot[2] > 0.40 and pivot[1] < 0.12                                       # z 0.56
    # the heading's own axis stays small on a straight drive: the gyro's z (the turn rate) is not wrecked by the shake (0.1 rad/s rms at 3 Hz is a
    # wobble of 0.3 degrees in the integrated heading; the real z band, measured through the witness's filters, was 0.05 in cruise)
    assert float(np.sqrt(np.mean(stream(60.0, 100, 0.2, 0.0)[:, 2] ** 2))) < 0.11


def test_the_vibration_follows_the_true_speed_not_the_command():
    # wheels driven at full power against a wall (the body does not move): the witness is quiet after the strain
    w = windows(stream(12.0, 150, 0.0, 0.0))
    assert float(w[int(5.0 / 0.5):].max()) < THETA
    # coasting with the wheels off but the body still moving: not quiet
    assert float(np.median(windows(stream(10.0, 0, 0.1, 0.0)))) > THETA


def test_it_is_repeatable_and_a_seed_changes_it():
    a, b, c = stream(5.0, 90, 0.2, 0.0, seed=2), stream(5.0, 90, 0.2, 0.0, seed=2), stream(5.0, 90, 0.2, 0.0, seed=3)
    assert np.array_equal(a, b) and not np.array_equal(a, c)
