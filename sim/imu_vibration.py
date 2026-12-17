"""The real gyro's vibration, for the twin's simulated IMU (docs/2026-12-07-lab-rehearsal.md; the study: docs/2026-12-07-imu-motion-witness.md).

The real BNO085 on the rover shakes when the rover rolls over carpet and is quiet when it stands or pushes at something. The IMU rest witness
(pi/slam/imu_witness.hpp, rover-bot#118) reads the gyro's 1.5 to 6 Hz band (a high-pass at 1.5 Hz, a low-pass at 6 Hz, the three axes' squares summed,
rms over 0.5 s) and calls the body "not moving" under 0.008 rad/s while the wheels are driven. The twin's gyro had no vibration at all, so a moving
twin read quiet and the witness was off in the twin's odometry profile. This model gives the simulated gyro the vibration, so that the witness can run
in closed loop: band-limited noise on all three axes whose level follows the TRUE body's speed, its turn and the drive.

THE FIT (sim/imu_witness_study.py's features over the labelled windows of docs/2026-12-07-imu-witness-labels.csv, 0.5 s windows; the numbers
in "FIT" below are the study's, fitted at the time of the rehearsal; tests/test_imu_vibration.py pins them):

    class (study)          band rms, rad/s, 5 / 50 / 95 percentile      what the model gives
    rest                   0.0000 / 0.0000 / 0.0019                     0 (the BNO reads exactly zero at rest)
    head sweeping          0.0016 / 0.0021 / 0.0031                     0.0021 (the motors' own hum, no motion)
    wheels in the air      0.0016 / 0.0019 / 0.0023                     0.0021 with the wheels driven
    stall (floor-03, PWM 52) 0.0018 / 0.0024 / 0.034 (the strain)       0.0021 after the drive's strain (0.03, tau 0.9 s) has gone
    creep 3 to 5 cm/s      0.014 / 0.018 to 0.074 / 0.114               0.0021 + 0.85 v = 0.036 at 0.04 m/s
    cruise 0.15 to 0.25    0.057 / 0.16 / 0.236                         0.0021 + 0.85 v = 0.17 at 0.2 m/s
    pivot                  0.020 / 0.054 / 0.18                         0.0021 + 0.07 |w| = 0.058 at 0.8 rad/s
  and the spread of each moving class, about a factor of 4 from the 5th to the 95th percentile, is a log-normal factor (sigma 0.42) that wanders with a
  time constant of 0.5 s. The axes' shares of the band's power (the same windows, medians): cruise x 0.80 y 0.07 z 0.11, creep x 0.55 y 0.03 z 0.42,
  pivot x 0.41 y 0.04 z 0.56, motors only x 0.4 y 0.2 z 0.3. The model uses those four shares; x and y are the roll and pitch rates, which the twin's
  gyro file carries beside z (record version 2).

WHAT IS ASSUMED: the level is linear in the true speed and turn rate (three classes and a spread, not a measured curve), the shares are the medians, the
vibration is Gaussian and band-limited by the witness's own two biquads (so that it reads the level asked for after the witness filters it again), the
strain at a drive's start is one exponential. A push at a wall at a high level (the loaded stall at PWM 100) is NOT in the study (its stalls are at PWM
38 to 52): the model gives it the motors' level after the strain, which is the study's stall, an extrapolation.

THE SHAKE IS AN ANGLE (rover-bot#226, docs/2026-12-14-new-head-benchmarks.md "2026-12-17"): the body shakes about its mean attitude and comes back, so
what the gyro reads of the shake integrates to a bounded angle. Band noise whose level changes (the strain at each drive's start, the wander, the
speed) does not: its integral walks, 0.7 degrees of heading at each drive's start and 3 degrees rms after 30 drives, which the twin's gyro-first
heading took for turns (the twin's heading error was mostly this). The rates are therefore the derivative of a leaky integral of that noise
(SHAKE_TAU_S, a corner at 0.3 Hz, under the witness's 1.5 Hz): the band the witness reads is the same, the integral stays within a fraction
of a degree.
"""
import math

import numpy as np

# the model's numbers (see the table above)
FIT = dict(
    motors=0.0021,        # rad/s, the band's rms with the motors on or the head moving and the body not moving
    per_speed=0.85,       # rad/s per m/s of true body speed
    per_turn=0.07,        # rad/s per rad/s of true turn rate
    spread=0.42,          # log-normal sigma of the level's wander
    spread_tau_s=0.5,     # and its time constant
    strain=0.03,          # added at the start of a drive ...
    strain_tau_s=0.9,     # ... and gone with this time constant
)
# the axes' shares of the band's POWER: (x, y, z), by what the body is doing
SHARES = dict(
    cruise=(0.78, 0.07, 0.15),
    creep=(0.55, 0.03, 0.42),
    pivot=(0.41, 0.04, 0.55),
    motors=(0.45, 0.20, 0.35),
)
GEN_BAND = (1.7, 5.2)  # the generator's own band: inside the witness's 1.5 to 6 Hz, so that the witness's filters take as little of it as they can
SHAKE_TAU_S = 0.5      # the shake's angle forgets its past with this time constant: the rates are that angle's change (see THE SHAKE IS AN ANGLE)
RATE_HZ = 100.0     # the gyro's report rate (imu_gyro_interval_us 10000): the filters are designed for it, as the witness's


def biquad(kind, fs, f0, q=0.7071067811865476):
    """RBJ second-order high-pass ("hp") or low-pass ("lp"): b0, b1, b2, a1, a2 (a0 = 1); the same arithmetic as pi/slam/imu_witness.hpp."""
    w0 = 2.0 * math.pi * f0 / fs
    cw, sw = math.cos(w0), math.sin(w0)
    alpha = sw / (2.0 * q)
    a0 = 1.0 + alpha
    if kind == "hp":
        b0, b1, b2 = (1.0 + cw) / 2.0, -(1.0 + cw), (1.0 + cw) / 2.0
    else:
        b0, b1, b2 = (1.0 - cw) / 2.0, 1.0 - cw, (1.0 - cw) / 2.0
    return (b0 / a0, b1 / a0, b2 / a0, -2.0 * cw / a0, (1.0 - alpha) / a0)


class Biquad:
    def __init__(self, c):
        self.c = c
        self.x1 = self.x2 = self.y1 = self.y2 = 0.0

    def __call__(self, x):
        b0, b1, b2, a1, a2 = self.c
        y = b0 * x + b1 * self.x1 + b2 * self.x2 - a1 * self.y1 - a2 * self.y2
        self.x2, self.x1, self.y2, self.y1 = self.x1, x, self.y1, y
        return y


class BandNoise:
    """Unit white noise through the witness's band (HP 1.5 Hz then LP 6 Hz at 100 Hz): the sample stream is what the gyro gets, one axis."""

    def __init__(self, rng):
        self.rng = rng
        self.hp, self.lp = Biquad(biquad("hp", RATE_HZ, GEN_BAND[0])), Biquad(biquad("lp", RATE_HZ, GEN_BAND[1]))

    def __call__(self):
        return self.lp(self.hp(self.rng.gauss(0.0, 1.0)))


def witness_gain():
    """The rms that the witness reads (its high-pass and low-pass run on the stream) for the stream BandNoise makes at unit level: what one
    axis of the model has to be divided by, so that the witness reads the level asked for. A constant of the two filters."""
    rng = np.random.default_rng(5)
    w = rng.normal(0.0, 1.0, 40000)
    gen = biquad("hp", RATE_HZ, GEN_BAND[0]), biquad("lp", RATE_HZ, GEN_BAND[1])
    wit = biquad("hp", RATE_HZ, 1.5), biquad("lp", RATE_HZ, 6.0)

    def run(x, c):
        f = Biquad(c[0]), Biquad(c[1])
        return np.array([f[1](f[0](v)) for v in x])

    y1 = run(w, gen)  # the stream the gyro gets, at unit white noise in
    y2 = run(y1, wit)[2000:]  # what the witness makes of it
    return float(np.sqrt(np.mean(y2 ** 2)))


_GAIN = None


class Vibration:
    """What the gyro adds, per sample: step(dt, pwm, speed, yaw_rate, pan_rate) -> (gx, gy, gz) in rad/s, to be added to the true rates."""

    def __init__(self, seed=0, fit=None):
        import random
        global _GAIN
        if _GAIN is None:
            _GAIN = witness_gain()
        self.fit = dict(FIT, **(fit or {}))
        self.rng = random.Random(seed * 104729 + 7)
        self.noise = [BandNoise(self.rng) for _ in range(3)]
        self.wander = 0.0            # the OU process behind the log-normal spread
        self.drive_t = None          # seconds since the drive began (None: not driven)
        self.level = 0.0             # the last level asked of the witness's feature, for tests and logs
        self.angle = [0.0, 0.0, 0.0]  # the shake's angles (rad) about x, y, z: what the rates integrate to

    def target(self, dt, pwm, speed, yaw_rate, pan_rate):
        """The witness's feature (band rms over the axes) that this moment should read, and the (x, y, z) shares of its power."""
        f = self.fit
        driven = abs(pwm) > 0
        if driven:
            self.drive_t = 0.0 if self.drive_t is None else self.drive_t + dt
        else:
            self.drive_t = None
        hum = driven or abs(pan_rate) > 0.05 or abs(speed) > 0.005
        base = f["motors"] if hum else 0.0
        move = f["per_speed"] * abs(speed) + f["per_turn"] * abs(yaw_rate)
        # the log-normal wander: an OU process of unit variance
        a = math.exp(-dt / f["spread_tau_s"])
        self.wander = a * self.wander + math.sqrt(1.0 - a * a) * self.rng.gauss(0.0, 1.0)
        factor = math.exp(f["spread"] * self.wander - 0.5 * f["spread"] ** 2)
        strain = f["strain"] * math.exp(-self.drive_t / f["strain_tau_s"]) if self.drive_t is not None else 0.0
        level = base + (move + strain) * factor
        if move > 0.5 * base and abs(yaw_rate) > 0.3 and abs(speed) < 0.05:
            shares = SHARES["pivot"]
        elif move > 0.5 * base and abs(speed) >= 0.1:
            shares = SHARES["cruise"]
        elif move > 0.5 * base:
            shares = SHARES["creep"]
        else:
            shares = SHARES["motors"]
        return level, shares

    def step(self, dt, pwm, speed, yaw_rate, pan_rate):
        level, shares = self.target(dt, pwm, speed, yaw_rate, pan_rate)
        self.level = level
        leak = math.exp(-dt / SHAKE_TAU_S)
        out = []
        for k in range(3):
            n = self.noise[k]()  # always advance the filters: the stream stays continuous
            # the angle the band noise turns the body by, leaking back to the mean attitude; the gyro reads its change
            a = self.angle[k] * leak + n * level * math.sqrt(shares[k]) / _GAIN * dt
            out.append((a - self.angle[k]) / dt)
            self.angle[k] = a
        return tuple(out)
