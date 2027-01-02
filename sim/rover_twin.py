#!/usr/bin/env python3
"""Simulated twin of the rover: the real firmware core (host library) plus a MuJoCo rover.

The Pi-side adapter opens the pty slave exactly as it would open the serial port.
"""
import argparse
import ctypes
import errno
import json
import math
import os
import pathlib
import queue
import random
import signal
import struct
import sys
import threading
import time
import tty
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from typing import Any

if sys.platform == "darwin":
    os.environ.setdefault("MUJOCO_GL", "cgl")
else:
    os.environ.setdefault("MUJOCO_GL", "egl")

import mujoco  # noqa: E402
import numpy as np  # noqa: E402

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import wheel_model  # noqa: E402
import sonar_faults  # noqa: E402
import imu_vibration  # noqa: E402
import tof_model  # noqa: E402
REPO = HERE.parent

# Nominal electrical parameters; none measured.
L293D_DROP_V = 2.6
MOTOR_RAD_S_PER_V = 3.5       # no-load speed per volt (TT motor, ~200 rpm at 6 V)
MOTOR_STALL_NM_PER_V = 0.025  # stall torque per volt at the wheel
RANGE_MAX_CM = 400
RANGE_NONE_CM = 999
RANGE_PERIOD_S = 0.060
POSE_PERIOD_S = 0.1         # sim time between pose dumps
# The range sensor's beam: a fan of rays across the sensor's axis out to the half-angle, one ray every
# BEAM_RAY_STEP_DEG, nearest hit wins. Measured 2026-12-04 (docs/2026-12-04-slam-measurements.md, head
# sweep): a 30 cm wide bin at 0.87 m held the real sensor's reading across 82 degrees of pan, about 30
# degrees to each side of its axis, for that target at that range (the table against range and target
# is rover-bot#39). The same sweep put the sensor's axis about 8 degrees to the left of the camera's:
# the window centred near -5 degrees of pan, the board 3 degrees left of the image centre at pan 0.
# A half-angle of 0 is one ray along the axis. Nearest-hit is not measured: the real reading flipped
# between two objects in the cone (rover-bot#41).
BEAM_HALF_ANGLE_DEG = 30.0
BEAM_AXIS_OFFSET_DEG = 8.0
BEAM_RAY_STEP_DEG = 1.0
# The right wheel's motor gain is (1 - WHEEL_MISMATCH) of the left's: matched wheels by default. The
# real rover curves right (rover-bot#29); the twin's mismatch is set per run with --wheel-mismatch.
WHEEL_MISMATCH = 0.0
# The echo range model (--range-model echo): one object answers per reading, not the nearest. An object's
# echo is its strongest ray's beam gain over d^2, times a random factor of this log-sigma, redrawn each
# reading; the strongest echo answers, at that object's nearest hit. Why: with two objects in the cone
# the real reading flipped between them while nothing moved, 181-183 and 245-247 cm, motors off
# (docs/2026-12-04-slam-measurements.md). Guesses, not measured: the gain across the beam (cos^2, zero
# at the half-angle), the 1/d^2 law, the noise.
ECHO_NOISE = 0.5
# Noise knobs, all off by default; the seed makes a run repeatable.
PAN_NOISE_TAU_S = 0.5         # correlation time of the pan's wander
LOOP_US = 300                 # nominal firmware loop time reported to the core
STEP_S = 0.001
RENDER_FPS = 15
JPEG_QUALITY = 80
MAX_CATCHUP_S = 0.1


# The resolvable carpet's numbers (tuned, docs/2026-12-12-drive-scale.md section 3): the texture's standard deviation in grey levels, the blobs' sigma in
# texels (a texel is 1 / 256 m at one repeat a metre), and the fixed pattern on the frames.
RESOLVABLE_GRAIN = 5.0
RESOLVABLE_BLOB = 1.5
RESOLVABLE_FIXED = 0.0


# Floor looks that the camera's floor fit tracks as badly as a real floor, tuned with sim/floor_stats.py against the taped legs and the explorer runs of
# 2026-12-07 (docs/2026-12-07-lab-rehearsal.md "The floor"): a plain carpet (a faint grain), a soft image (blur, a little noise) and a fixed pattern
# on every frame (dust, vignetting, codec blocks: points the front end tracks as not moving), which is what pulls the fit's forward reading down.
FLOOR_PRESETS: dict[str, dict[str, Any]] = {
    "plain-carpet-2026-12-07": dict(carpet_grain=7.0, carpet_repeat=6.0, image_noise=3.0, image_blur=1.0, image_fixed=2.3),
    # The same carpet, grain, blur and noise without the fixed pattern, for the new pan head (rover-bot#226, docs/2026-12-14-new-head-benchmarks.md "Why the new
    # head's floor fit read a third of the travel"): the lens 119 mm up sees the floor band at a grazing angle, where the grain is unresolved and the fixed
    # pattern is nearly all the picture holds there; the front end tracks it as a floor that does not move and the fit reads 0.18 of the travel (with the
    # pattern taken out of the same pictures: 0.98 before the real rover's factor; the old mast's too: 0.99). Floor scale 1000.
    "plain-carpet-2026-12-14": dict(carpet_grain=7.0, carpet_repeat=6.0, image_noise=3.0, image_blur=1.0, image_fixed=0.0),
    # A carpet the camera can resolve (docs/2026-12-12-drive-scale.md section 3): the floor's texture is smoothed noise of blobs a few pixels across
    # at the real mount, on EVERY floor material of the world (carpet, tile, ...: `--floor-look blobs`), contrast and size tuned so that the floor fit's
    # own numbers (sim/floor_stats.py: share valid, inliers, residual, quality, usable share, forward scatter) match the taped legs' replay.
    "resolvable-carpet-2026-12-12": dict(carpet_grain=RESOLVABLE_GRAIN, carpet_repeat=1.0, carpet_blob=RESOLVABLE_BLOB, image_noise=3.0, image_blur=1.0,
                                         image_fixed=RESOLVABLE_FIXED, floor_look="blobs"),
}
# The floor materials a world may use (parts/base.xml and the lab worlds); `--floor-look blobs` gives each of those the model has the blobs texture.
FLOOR_MATERIALS = ("lab_carpet", "hall_carpet", "carpet", "tile")


def blob_texture(side, std, sigma_texels, seed):
    """A `side` x `side` field of smoothed noise (periodic: a Gaussian of sigma_texels applied through the FFT), scaled to this standard deviation."""
    g = np.random.default_rng(seed).normal(0.0, 1.0, (side, side))
    if sigma_texels > 0:
        f = np.fft.fftfreq(side)
        k2 = f[:, None] ** 2 + f[None, :] ** 2
        g = np.fft.ifft2(np.fft.fft2(g) * np.exp(-2.0 * (math.pi * sigma_texels) ** 2 * k2)).real
    return g / max(float(g.std()), 1e-9) * std


def apply_floor_look(model, std, sigma_texels, repeat, seed):
    """Every floor material of the model gets a flat texture of its own mean colour plus the same smoothed-noise field (a texture a few pixels across
    at the real camera's mount, so that the floor's image has something to track: the fine grain of the plain carpet renders as nearly flat)."""
    done = []
    for name in FLOOR_MATERIALS:
        mid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_MATERIAL, name)
        if mid < 0:
            continue
        tid = int(model.mat_texid[mid][int(mujoco.mjtTextureRole.mjTEXROLE_RGB)])
        if tid < 0:
            continue
        w, h, nch = int(model.tex_width[tid]), int(model.tex_height[tid]), int(model.tex_nchannel[tid])
        adr = int(model.tex_adr[tid])
        img = model.tex_data[adr:adr + w * h * nch].reshape(h, w, nch).astype(np.float32)
        mean = img.reshape(-1, nch).mean(axis=0)
        field = blob_texture(w, std, sigma_texels, seed + 99)[:h, :w] if h <= w else blob_texture(h, std, sigma_texels, seed + 99)[:h, :w]
        model.tex_data[adr:adr + w * h * nch] = np.clip(mean[None, None, :] + field[:, :, None], 0, 255).astype(np.uint8).reshape(-1)
        model.mat_texrepeat[mid] = (repeat, repeat)
        model.mat_texuniform[mid] = 1
        done.append(name)
    return done



class SimSensors:
    """The twin's gyro (and its true pose) for roverslam, appended to a file as 48-byte little-endian records:
    int64 boot_ns, float32 gyro_z (rad/s), uint32 flags (bit 0: dropped out, roverslam takes no gyro sample), float32 gyro_x and gyro_y
    (the roll and pitch rates: zero, or the vibration of sim/imu_vibration.py with `vibration`), then
    float64 x, y, yaw of the true pose in the frame of the twin's start (pi/slam/slam_app.hpp sim_sensors_main).

    The gyro is the true yaw rate plus what the real hub does, from the real recordings (read-only, 2026-12-06): white
    noise of 0.0026 rad/s rms (floor-02 at rest, low power; 0.0016 to 0.0037 over the five floor recordings), quantised to
    the hub's 1/512 rad/s, a bias of -0.0005 to +0.0005 rad/s that wanders by 0.00005 rad/s per square-root second
    (the rest-window means of floor-02..06 span -0.0013 to +0.0011 including the noise), and sample times of a 10.0 ms mean
    with 2.4 ms rms jitter (floor-02: median 10.5, std 2.4, p99 13.5 ms).

    Optional fault (off by default): drop-outs, the hub's pauses under motor load: floor-04 and -06 have gaps of 0.3 to 6.5 s
    (12 and 23 of them in 75 and 140 s of driving). Here a dropout starts at random at a rate of `dropout_rate` per second
    at full power (scaled by the square of the PWM over 150) and lasts 0.3 to 3 s."""

    PERIOD_S = 0.010
    JITTER_S = 0.0024

    # The hub's gaps as measured in the five real floor recordings of 2026-12-06 (docs/2026-12-07-explorer-gyro-dropouts.md; 52 gaps
    # over 0.2 s in 15 minutes, 3 minutes of them driven above a PWM of 50 counts):
    #   * none at rest (0 gaps in 360 s with the wheels at 0) and none at the lowest drive; they start while the wheels are driven, at
    #     about 0.15 a second at PWM 52 and about one a second from PWM 70 up (no resolvable difference between a pivot and a straight);
    #   * a gap is one of: 0.29 to 0.31 s (one hub restart; 36 of 52), 0.4 to 1.2 s (restarts back to back; 8), 1.2 to 4.7 s (3) or 6.0 to
    #     6.5 s (the reader gave up and backed off; 5), and the five 6 s ones carry 56 % of the time the gyro is away (the three of 1 to 5 s another 16 %);
    #   * they come in bursts: 73 % of the times from the end of one gap to the start of the next are under 1 s (about 0.3 s on average),
    #     the others 2.2 to 4.4 s;
    #   * the samples after the gap are good at once: the first one is the true rate, accuracy 0 as before, no bias step.
    # "real": all of that; the gyro is away for about half of the driven time (floor-06's worst 16 s: 48 %, floor-04 and -05's: 62 %).
    # "worst": the same bursts at any drive, a quarter of the gaps the long kind (about 62 % away).
    GAP_MODELS = {
        #          P(burst), burst mean, calm range,  gap kinds: (cumulative probability, low, high)
        "real": (0.73, 0.30, (2.2, 4.4), ((0.69, 0.29, 0.31), (0.84, 0.4, 1.2), (0.90, 1.2, 4.7), (1.0, 6.0, 6.5)), True),
        "worst": (0.73, 0.30, (2.2, 4.4), ((0.55, 0.29, 0.31), (0.70, 0.4, 1.2), (0.75, 1.2, 4.7), (1.0, 6.0, 6.5)), False),
        # "new-bus": the IMU on its own bus (docs/2026-12-07-imu-own-bus.md): an occasional hub reset of 0.3 s, 0 to 2 of them in the 6 s of pivots of
        # each of four runs, none at rest: here one in 10 to 50 driven seconds (mean 30), at any drive, never a burst or a long one
        "new-bus": (0.0, 0.30, (10.0, 50.0), ((1.0, 0.29, 0.31),), False),
    }
    RAMP_PWM = (40.0, 70.0)  # the hazard's power factor: 0 at 40 counts, ((pwm - 40) / 30)^2 up to 1 at 70 (0.16 at 52)

    def __init__(self, path, start, seed=0, noise=0.0026, bias0=0.0005, bias_rw=0.00005, dropout_rate=0.0, gaps="off", vibration=False, gyro_off=False):
        self.gyro_off = gyro_off  # the IMU is absent (rover-bot#240): every record says "no gyro sample" (flags bit 0), as a hub that never answers
        if gaps != "off" and gaps not in self.GAP_MODELS:
            raise ValueError("gyro gap model %r: off, real, worst or new-bus" % (gaps,))
        self.vibration = imu_vibration.Vibration(seed) if vibration else None  # the real gyro's shake (sim/imu_vibration.py): off unless asked
        self.shake = (0.0, 0.0, 0.0)  # the angles (rad) the vibration's rates have made: about the IMU's x (the camera's pitch up) and y (its roll, right side down), z (yaw)
        self.shake_hist: list = []     # (sim_t, those three) at each gyro sample, the last second
        self.gaps = gaps
        self.gap_wait = None  # driven seconds (power-weighted) until the next gap
        self.f = open(path, "wb", buffering=0)
        self.x0, self.y0, self.yaw0 = start[0], start[1], math.radians(start[2])
        self.rng = random.Random(seed * 7919 + 13)
        self.noise, self.bias_rw, self.dropout_rate = noise, bias_rw, dropout_rate
        self.bias = self.rng.uniform(-bias0, bias0)
        self.next_t = 0.0
        self.last_t = 0.0
        self.dropout_until = -1.0
        self.yaw_prev = None
        self.yaw_unwrapped = 0.0

    def step(self, sim_t, boot_ns, x, y, yaw, yaw_rate, pwm, speed=0.0, pan_rate=0.0):
        """One gyro sample when it is due. `speed` (m/s) and `pan_rate` (rad/s) are the TRUE body's and head's, for the vibration."""
        if sim_t < self.next_t:
            return
        dt = max(sim_t - self.last_t, 1e-6)
        self.last_t = sim_t
        self.next_t = sim_t + max(self.PERIOD_S + self.rng.gauss(0.0, self.JITTER_S), 0.004)
        self.bias += self.rng.gauss(0.0, self.bias_rw * math.sqrt(dt))
        flags = 0
        if self.gyro_off:
            flags = 1
        elif self.gaps != "off":
            flags = self._gap_flag(sim_t, dt, pwm)
        elif self.dropout_rate > 0:
            if sim_t < self.dropout_until:
                flags = 1
            elif self.rng.random() < self.dropout_rate * (min(abs(pwm), 150) / 150.0) ** 2 * dt:
                self.dropout_until = sim_t + self.rng.uniform(0.3, 3.0)
                flags = 1
        gx = gy = 0.0
        vz = 0.0
        if self.vibration is not None:
            gx, gy, vz = self.vibration.step(dt, pwm, speed, yaw_rate, pan_rate)
            gx, gy = round(gx * 512.0) / 512.0, round(gy * 512.0) / 512.0
            # the angles those rates make (leaky: the shake is a band, it has no mean), for --camera-shake: the camera turns with its gyro
            leak = math.exp(-dt / 20.0)
            self.shake = (self.shake[0] * leak + gx * dt, self.shake[1] * leak + gy * dt, self.shake[2] * leak + vz * dt)
            self.shake_hist.append((sim_t,) + self.shake)
            while len(self.shake_hist) > 1 and self.shake_hist[0][0] < sim_t - 1.0:
                self.shake_hist.pop(0)
        g = yaw_rate + vz + self.bias + self.rng.gauss(0.0, self.noise)
        g = round(g * 512.0) / 512.0
        # the pose in the start frame, the yaw continuous
        c, s = math.cos(-self.yaw0), math.sin(-self.yaw0)
        dx, dy = x - self.x0, y - self.y0
        rel_yaw = yaw - self.yaw0
        if self.yaw_prev is not None:
            rel_yaw = self.yaw_unwrapped + (rel_yaw - self.yaw_unwrapped + math.pi) % (2 * math.pi) - math.pi
        self.yaw_prev = True
        self.yaw_unwrapped = rel_yaw
        self.f.write(struct.pack("<qfIffddd", boot_ns, g, flags, gx, gy, c * dx - s * dy, s * dx + c * dy, rel_yaw))

    def shake_at(self, t):
        """The shake's three angles at sim time t (linear between gyro samples; the oldest or the newest outside them)."""
        h = self.shake_hist
        if not h:
            return (0.0, 0.0, 0.0)
        if t <= h[0][0]:
            return h[0][1:]
        for i in range(len(h) - 1, 0, -1):
            if h[i - 1][0] <= t:
                t0, t1 = h[i - 1][0], h[i][0]
                f = 0.0 if t1 <= t0 else min(max((t - t0) / (t1 - t0), 0.0), 1.0)
                return tuple(a + f * (b - a) for a, b in zip(h[i - 1][1:], h[i][1:]))
        return h[-1][1:]

    def _gap_flag(self, sim_t, dt, pwm):
        """1 while the hub is away (a gap is on), else 0; a gap that has begun runs its length whatever the wheels do."""
        p_burst, burst_mean, calm, kinds, ramp = self.GAP_MODELS[self.gaps]
        if sim_t < self.dropout_until:
            return 1
        if self.gap_wait is None:
            # at least 0.04 s of samples between two gaps (the recordings' smallest: 0.03 s, a few samples)
            self.gap_wait = 0.04 + (self.rng.expovariate(1.0 / burst_mean) if self.rng.random() < p_burst else self.rng.uniform(*calm))
        lo, hi = self.RAMP_PWM
        a = abs(pwm)
        f = 0.0 if a <= 0 else (1.0 if not ramp else min(max((a - lo) / (hi - lo), 0.0), 1.0) ** 2)
        self.gap_wait -= f * dt
        if self.gap_wait > 0:
            return 0
        u = self.rng.random()
        for cum, a_lo, a_hi in kinds:
            if u <= cum:
                length = math.exp(self.rng.uniform(math.log(a_lo), math.log(a_hi))) if a_hi > 2 * a_lo else self.rng.uniform(a_lo, a_hi)
                break
        self.dropout_until = sim_t + length
        self.gap_wait = None
        return 1

    def close(self):
        self.f.close()


class Drive:
    """The twin's two motors (and, for a fitted setting, the body's drag): one step's torques from the firmware's PWMs.

    "equal" is the twin as it always was: the motor tau = kt (V g - w / kv) with g = 1 on the left and 1 - mismatch on the right, the wheel's
    frictionloss as sim/rover.xml has it. Any other name is a setting of sim/wheel_model.py: each wheel's gain and gearbox friction, the
    carpet's drag on the body (a force against its motion along its heading) and the scrub of its turning (a torque), and the delay of the
    drive after the PWM the firmware showed (the real rover's State-to-gyro lag, 0.08 s). The same code replays a recording
    (sim/twin_replay.py)."""

    def __init__(self, model, wheels="equal", mismatch=0.0):
        self.left_gain, self.right_gain = 1.0, 1.0 - mismatch
        self.drag_n = self.scrub_nm = 0.0
        ws = wheel_model.WHEELS[wheels] if isinstance(wheels, str) else wheels  # a setting's name, or a wheel_model.Wheels (the fit's)
        self.wheels = ws
        self.delay_steps = int(round(ws.delay_s / STEP_S))
        self.pending = []  # (left, right) PWMs of the last delay_s, oldest first
        self.dofs = {n: model.joint(n).dofadr[0] for n in ("root", "wheel_l", "wheel_r")}
        self.qpos_root = model.joint("root").qposadr[0]
        self.body = model.body("rover").id
        if wheels != "equal":
            self.left_gain = ws.left.gain / wheel_model.G_NOMINAL
            self.right_gain = ws.right.gain / wheel_model.G_NOMINAL
            model.dof_frictionloss[self.dofs["wheel_l"]] = ws.left.friction_n * wheel_model.WHEEL_R
            model.dof_frictionloss[self.dofs["wheel_r"]] = ws.right.friction_n * wheel_model.WHEEL_R
            self.drag_n, self.scrub_nm = ws.drag_n, ws.scrub_nm
            # the fitted friction is all the wheel's friction there is: sim/rover.xml's viscous damping (0.002 N m s/rad, a stiffness of
            # 1.8 N per m/s at the ground against the motor's 6.6) is not in the model that was fitted
            model.dof_damping[self.dofs["wheel_l"]] = model.dof_damping[self.dofs["wheel_r"]] = 0.0

    def apply(self, data, left_pwm, right_pwm, v_motor):
        if self.delay_steps:
            self.pending.append((left_pwm, right_pwm))
            left_pwm, right_pwm = self.pending.pop(0) if len(self.pending) > self.delay_steps else (0, 0)
        for act, dof, pwm, gain in ((0, "wheel_l", left_pwm, self.left_gain), (1, "wheel_r", right_pwm, self.right_gain)):
            if pwm == 0:
                tau = 0.0
            else:
                v = math.copysign(abs(pwm) / 255.0 * v_motor * gain, pwm)
                tau = MOTOR_STALL_NM_PER_V * (v - data.qvel[self.dofs[dof]] / MOTOR_RAD_S_PER_V)
            data.ctrl[act] = tau
        if self.drag_n or self.scrub_nm or self.wheels.breakaway_left_nm:
            q = self.qpos_root + 3
            w, qx, qy, qz = data.qpos[q:q + 4]
            yaw = math.atan2(2 * (w * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz))
            d = self.dofs["root"]
            fwd = data.qvel[d] * math.cos(yaw) + data.qvel[d + 1] * math.sin(yaw)
            f = -self.drag_n * max(-1.0, min(1.0, fwd / wheel_model.SMOOTH_MS))
            data.xfrc_applied[self.body, 0] = f * math.cos(yaw)
            data.xfrc_applied[self.body, 1] = f * math.sin(yaw)
            data.xfrc_applied[self.body, 5] = -self.scrub_nm * max(
                -1.0, min(1.0, data.qvel[d + 5] / (wheel_model.SMOOTH_MS / wheel_model.TRACK_M))) - self.wheels.left_breakaway(
                fwd, data.qvel[d + 5])


def load_core(path):
    lib = ctypes.CDLL(str(path))
    lib.rc_host_new.restype = ctypes.c_void_p
    lib.rc_host_free.argtypes = [ctypes.c_void_p]
    lib.rc_host_rx.argtypes = [ctypes.c_void_p, ctypes.c_char_p, ctypes.c_size_t]
    # The hello's rail_cal is fixed when the core is built (the hello is queued by its constructor).
    lib.rc_host_new_calibrated.restype = ctypes.c_void_p
    lib.rc_host_new_calibrated.argtypes = [ctypes.c_uint8]
    # (rc, now_ms, pack_mv, rail_mv, rail_trusted, range_cm, loop_us, left_pwm*, right_pwm*, pan_deg*):
    # firmware 2.2.0's ABI
    lib.rc_host_tick.argtypes = [
        ctypes.c_void_p, ctypes.c_uint32, ctypes.c_uint16, ctypes.c_uint16, ctypes.c_uint8, ctypes.c_uint16,
        ctypes.c_uint32,
        ctypes.POINTER(ctypes.c_int16), ctypes.POINTER(ctypes.c_int16), ctypes.POINTER(ctypes.c_int8)]
    lib.rc_host_tx.restype = ctypes.c_size_t
    lib.rc_host_tx.argtypes = [ctypes.c_void_p, ctypes.c_char_p, ctypes.c_size_t]
    return lib


class Stream:
    """Latest JPEG of one camera, shared with the HTTP handler threads."""

    def __init__(self):
        self.cond = threading.Condition()
        self.frame = None
        self.seq = 0
        self.clients = 0

    def publish(self, jpeg, ts_ns, boot_ns=-1):
        with self.cond:
            self.frame = (jpeg, ts_ns, boot_ns)
            self.seq += 1
            self.cond.notify_all()


# The camera server's instance, as rovercam's X-Stream-Id: this process's start in microseconds (UTC).
STREAM_ID = time.time_ns() // 1000


def make_handler(streams, stop):
    class Handler(BaseHTTPRequestHandler):
        protocol_version = "HTTP/1.0"

        def log_message(self, *a):
            pass

        def do_GET(self):
            st = streams.get(self.path.split("?")[0])
            if st is None:
                self.send_error(404)
                return
            self.send_response(200)
            self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
            self.send_header("Cache-Control", "no-cache")
            self.end_headers()
            with st.cond:
                st.clients += 1
                seen = st.seq
            try:
                while not stop.is_set():
                    with st.cond:
                        st.cond.wait_for(lambda: st.seq != seen or stop.is_set(), timeout=1.0)
                        if st.seq == seen or st.frame is None:
                            continue
                        seen = st.seq
                        jpeg, ts, boot = st.frame
                    # X-Sensor-Boot-Ns as rovercam sends it (pi/rovercam.cpp): the capture time on the boot
                    # clock (CLOCK_BOOTTIME), the stamp roverslam's fusion uses; X-Frame-Seq and X-Stream-Id as rovercam
                    # numbers its frames (roverslam's rec/frames carries them). No ring here: a reader gets the newest.
                    self.wfile.write(
                        b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: %d\r\n"
                        b"X-Timestamp-Ns: %d\r\nX-Sensor-Boot-Ns: %d\r\nX-Frame-Seq: %d\r\nX-Stream-Id: %d\r\n\r\n"
                        % (len(jpeg), ts, boot, seen, STREAM_ID) + jpeg + b"\r\n")
                    self.wfile.flush()
            except (BrokenPipeError, ConnectionResetError):
                pass
            finally:
                with st.cond:
                    st.clients -= 1

    return Handler


class Server(ThreadingHTTPServer):
    daemon_threads = True


class Encoder(threading.Thread):
    def __init__(self, streams, quality=JPEG_QUALITY, gray=False, blur=0.0, noise=0.0, seed=0, fixed=0.0):
        super().__init__(daemon=True)
        self.q: queue.Queue = queue.Queue(maxsize=4)
        self.streams = streams
        self.quality = quality
        self.gray = gray
        self.blur = blur    # Gaussian blur of the render, sigma in pixels (a lens and a JPEG that are not the renderer's): 0 = none
        self.noise = noise  # sensor noise added to every pixel, standard deviation in grey levels of 255, fresh each frame: 0 = none
        self.nrng = np.random.default_rng(seed)
        self.fixed = fixed  # a fixed pattern added to every frame, standard deviation in grey levels: 0 = none
        self.pattern = None

    def run(self):
        import io
        from PIL import Image, ImageFilter
        while True:
            item = self.q.get()
            if item is None:
                return
            name, rgb, ts, boot = item
            buf = io.BytesIO()
            im = Image.fromarray(rgb)
            if self.blur > 0:
                im = im.filter(ImageFilter.GaussianBlur(self.blur))
            if self.noise > 0 or self.fixed > 0:
                a = np.asarray(im, dtype=np.float32)
                if self.noise > 0:
                    a = a + self.nrng.normal(0.0, self.noise, a.shape).astype(np.float32)
                if self.fixed > 0:
                    # the same pattern on every frame, whatever the camera sees (sensor dust, vignetting, a codec's blocks): a "feature"
                    # that does not move with the floor, which the front end tracks as a point of no motion
                    if self.pattern is None or self.pattern.shape[:2] != a.shape[:2]:
                        p = np.random.default_rng(1234).normal(0.0, self.fixed, a.shape[:2]).astype(np.float32)
                        for ax in (0, 1):  # a little smoothing ([1 2 1] / 4 along each axis): dust and blocks are not single pixels
                            p = (np.roll(p, 1, ax) + 2.0 * p + np.roll(p, -1, ax)) / 4.0
                        self.pattern = p * (self.fixed / max(float(p.std()), 1e-6))
                    a = a + (self.pattern if a.ndim == 2 else self.pattern[:, :, None])
                im = Image.fromarray(np.clip(a, 0, 255).astype(np.uint8))
            if self.gray:
                im = im.convert("L")
            im.save(buf, "JPEG", quality=self.quality)
            self.streams[name].publish(buf.getvalue(), ts, boot)


MODEL_CAM_HEIGHT_M = 0.280  # the model's mast camera above the floor, level: the body rests 0.043 m up, the pan axis 0.237 m above that
                            # (TWIN_CAMERA says 267 mm: the front end reads the twin's floor 4.5 % long at 0.28, docs/2026-12-06-slam-odometry-twin.md)


# The two mounts of the real rover the twin can wear (rover-bot#226, docs/2026-12-14-new-head-geometry.md): the old mast (lens 165 mm up, 4.7 degrees up,
# 50 mm ahead of the pan axis: the model's own place; no sensor) and the new pan head (119 mm up, level, 27 mm ahead of the axis; the simulated VL53L8CX
# 23 mm ahead of the axis, 21 mm to its left, at the lens's height). `--mount old|new` fills in what the individual flags leave unset.
MOUNTS: dict[str, dict[str, Any]] = {
    "old": dict(cam_height_m=0.165, cam_tilt_up_deg=4.7, cam_ahead_m=None, tof_ahead_m=None, tof_left_m=None, tof_height_m=0.165),
    "new": dict(cam_height_m=0.119, cam_tilt_up_deg=0.0, cam_ahead_m=0.027, tof_ahead_m=0.023, tof_left_m=0.021, tof_height_m=0.119),
}


def set_range_site(model, ahead_m, left_m):
    """The range sensor's site (the sonar's, and the time-of-flight sensor's origin) on the pan body: `ahead_m` ahead of the pan axis and `left_m` to
    its left (None: the model's own 0.055 m ahead, on the axis)."""
    sid = model.site("range").id
    if ahead_m is not None:
        model.site_pos[sid][0] = ahead_m
    if left_m is not None:
        model.site_pos[sid][1] = left_m


def set_mast_camera(model, height_m, tilt_up_deg, ahead_m=None):
    """The mast camera at `height_m` (None: the model's) and pitched `tilt_up_deg` up from level (None: level), at pan 0, `ahead_m` ahead of the pan axis
    (None: the model's 0.05). The camera
    rides on the pan body, whose axis is vertical, so its height is a shift of its local z and the tilt a turn about its own x axis.
    The model's camera looks along the body's +x with image up = +z (xyaxes 0 -1 0 0 0 1)."""
    cid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_CAMERA, "mast")
    if ahead_m is not None:
        model.cam_pos[cid][0] = ahead_m
    if height_m is not None:
        model.cam_pos[cid][2] += height_m - MODEL_CAM_HEIGHT_M
    if tilt_up_deg is not None:
        t = math.radians(tilt_up_deg)
        xaxis, yaxis = np.array([0.0, -1.0, 0.0]), np.array([-math.sin(t), 0.0, math.cos(t)])
        mat = np.column_stack([xaxis, yaxis, np.cross(xaxis, yaxis)])
        quat = np.zeros(4)
        mujoco.mju_mat2Quat(quat, mat.reshape(9))
        model.cam_quat[cid] = quat


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--pty-link", help="symlink to create/replace, pointing at the pty slave")
    ap.add_argument("--http-port", type=int, default=0, help="MJPEG port (0 = free port)")
    ap.add_argument("--http-host", default="127.0.0.1", metavar="ADDR",
                    help="the address the MJPEG server listens on (default 127.0.0.1; 0.0.0.0 for a console on another machine, "
                         "which the lab simulator service's simulators are, robo-control#153)")
    ap.add_argument("--pack-mv", type=int, default=11800)
    ap.add_argument("--rail-mv", type=int, default=5000,
                    help="the board's 5 V rail, as the firmware measures it and reports in T's last field (mV; "
                         "the firmware raises RAIL when it stays outside 4750..5250). Below 4750 or above 5250 "
                         "simulates a sagging or surging rail; 0 = not measured (default: %(default)s)")
    ap.add_argument("--no-render", action="store_true")
    ap.add_argument("--cam-height-m", type=float, default=None, metavar="M",
                    help="the mast camera's lens height above the floor (the model's is %.3f m, level; the real rover's is 0.165, "
                         "0.165 with --cam-tilt-up-deg 4.7 is the real mount: slam_drive.REAL_MOUNT_SLAM is the matching roverslam settings)" % MODEL_CAM_HEIGHT_M)
    ap.add_argument("--cam-tilt-up-deg", type=float, default=None, metavar="DEG",
                    help="the mast camera's pitch up from level, at pan 0 (the real rover's is 4.7, docs/2026-12-06-board-ground-truth.md)")
    ap.add_argument("--start", nargs=3, type=float, metavar=("X", "Y", "YAW_DEG"), default=None,
                    help="start pose; default: the world's own (twin_start in its model), else 0 0 0")
    ap.add_argument("--dump-pose-file", help="JSON state file, rewritten every --pose-period of sim time")
    ap.add_argument("--pose-period", type=float, default=POSE_PERIOD_S, metavar="S",
                    help="seconds of sim time between pose dumps (default: %(default)s)")
    ap.add_argument("--pose-log", metavar="PATH",
                    help="write every pose dump as a line of JSON as well: complete whatever the host does, where --dump-pose-file only ever "
                         "holds the newest")
    ap.add_argument("--lib", help="firmware core host library")
    ap.add_argument("--model", default=str(HERE / "rover.xml"))
    ap.add_argument("--world", metavar="NAME", help="a world of sim/worlds/ (e.g. home), in place of --model")
    ap.add_argument("--range-model", choices=("nearest", "echo", "none", "tof"), default=None,
                    help="tof: the sonar is gone as with none, and the VL53L8CX time-of-flight sensor (sim/tof_model.py) writes its frames "
                         "to --sim-tof PATH; "
                         "none: no range sensor (it burned; the firmware reports 999, no echo, for ever); "
                         "nearest: the nearest hit in the cone answers; echo: one object answers, the one "
                         "with the strongest echo, so two objects in the cone flip (default: the model's "
                         "twin_range_echo, else nearest)")
    ap.add_argument("--echo-noise", type=float, default=ECHO_NOISE, metavar="S",
                    help="echo model: log-sigma of each object's echo strength per reading "
                         "(default: %(default)s, a guess)")
    ap.add_argument("--pan-noise", type=float, default=0.0, metavar="DEG",
                    help="the pan's actual angle wanders around the commanded one by this much (rms, "
                         "correlation time %.1f s) while the firmware reports the command; 0 = off "
                         "(the real head followed the reported pan within 0.7 degrees)" % PAN_NOISE_TAU_S)
    ap.add_argument("--pan-kp", type=float, default=None, metavar="KP",
                    help="the pan servo's gain (the model's act_pan kp is 1: the head follows the command with a "
                         "0.2 s time constant, and the firmware reports the command, so the image lags what State "
                         "says by far more than the real head's 44 ms); 5 gives about 40 ms. Default: the model's")
    ap.add_argument("--frame-jitter-ms", type=float, default=0.0, metavar="MS",
                    help="each frame's capture is this much (sigma, ms) early or late; 0 = off")
    ap.add_argument("--seed", type=int, default=0, help="seed of the noise (default: %(default)s)")
    ap.add_argument("--camera-shake", action="store_true",
                    help="with --gyro-vibration: the mast camera turns with the vibration its gyro reports (pitch, roll and yaw, as the front end's derotation "
                         "reads them, at the middle of each frame's exposure): without it the gyro shakes and the camera does not, and the front end "
                         "removes a rotation that did not happen (docs/2026-12-12-drive-scale.md)")
    ap.add_argument("--pitch-log", metavar="PATH",
                    help="with --truth-log: the body's true pitch (degrees, nose down positive) at every frame the mast camera renders, as CSV "
                         "(boot_ns, pitch_down_deg): the camera's attitude changes with it (docs/2026-12-12-drive-scale.md)")
    ap.add_argument("--truth-log", metavar="PATH",
                    help="write the true pose at every frame the mast camera renders, as CSV: the frame's "
                         "X-Sensor-Boot-Ns, the sim time, x, y, yaw (rad, continuous), pan (deg), the "
                         "firmware's applied PWM; the truth that a recording of the stream is compared with")
    ap.add_argument("--jpeg-quality", type=int, default=JPEG_QUALITY, metavar="Q",
                    help="quality of the streams' JPEGs (default: %(default)s)")
    ap.add_argument("--sonar-faults", choices=("off", "floor-2026-12-07"), default="off",
                    help="the real sonar's faults (sim/sonar_faults.py, docs/2026-12-07-sonar-no-echo.md): geoms named soft* never answer "
                         "(the firmware's 999: a wall under a desk), a surface seen at more than --sonar-graze degrees off its normal does not "
                         "answer, and 12.6 %% of the readings (bursts of two) give the next object farther in place of the nearest "
                         "(default: off, the nearest hit always answers)")
    ap.add_argument("--sonar-graze", type=float, default=None, metavar="DEG",
                    help="with --sonar-faults: the angle off a surface's normal beyond which it does not answer (default %s; 90 = never)"
                         % sonar_faults.GRAZE_DEG)
    ap.add_argument("--image-blur", type=float, default=0.0, metavar="PX",
                    help="Gaussian blur of every rendered frame, sigma in pixels (the real lens and JPEG are softer than the renderer; a floor that "
                         "the front end tracks as badly as the real carpet is tuned with it, docs/2026-12-07-lab-rehearsal.md); 0 = none (default)")
    ap.add_argument("--image-noise", type=float, default=0.0, metavar="LEVELS",
                    help="sensor noise: Gaussian, this standard deviation in grey levels (of 255) on every pixel of every frame; 0 = none (default)")
    ap.add_argument("--carpet-grain", type=float, default=0.0, metavar="LEVELS",
                    help="worlds with a material named lab_carpet: noise of this standard deviation (grey levels of 255) on every texel of the "
                         "carpet's texture, the carpet's own speckle; 0 = the file's texture (default)")
    ap.add_argument("--carpet-repeat", type=float, default=0.0, metavar="R",
                    help="lab_carpet's texrepeat (both axes), the size of a texel on the floor; 0 = the file's (default)")
    ap.add_argument("--carpet-blob", type=float, default=0.0, metavar="TEXELS",
                    help="with --floor-look blobs: the sigma, in texels, of the smoothed noise the floor's texture is made of (the size of the blobs the "
                         "camera tracks); the standard deviation is --carpet-grain, the size of a texel --carpet-repeat")
    ap.add_argument("--floor-look", choices=("file", "blobs"), default="file",
                    help="file: each world's own floor textures (default); blobs: every floor material (carpet, tile, the lab's carpet) is made of "
                         "smoothed noise the camera can resolve (--carpet-grain, --carpet-blob, --carpet-repeat; --floor-preset resolvable-carpet-2026-12-12)")
    ap.add_argument("--floor-preset", choices=sorted(FLOOR_PRESETS), default=None,
                    help="the settings of --carpet-grain, --carpet-repeat, --image-noise, --image-blur and --image-fixed that make the camera's floor "
                         "fit track about as badly as the real lab carpet did (docs/2026-12-07-lab-rehearsal.md); needs the lab world's material")
    ap.add_argument("--image-fixed", type=float, default=0.0, metavar="LEVELS",
                    help="a fixed pattern on every frame (the same on each: sensor dust, vignetting, codec blocks), this standard deviation in grey "
                         "levels; the front end tracks it as points that do not move with the floor; 0 = none (default)")
    ap.add_argument("--jpeg-gray", action="store_true",
                    help="grey JPEGs (a third the size; roverslam decodes to grey anyway); for test data")
    ap.add_argument("--bus-pose", metavar="ROBOT_ID",
                    help="publish the true pose as a LabPose on <ROBO_NS>/lab/pose/<ROBOT_ID> every "
                         "--pose-period, over Zenoh (ROBO_ZENOH_* as roverd); needs ROBO_NS set to a "
                         "namespace of its own, and robo_v1_pb2 and zenoh importable")
    ap.add_argument("--beam-half-angle", type=float, default=BEAM_HALF_ANGLE_DEG, metavar="DEG",
                    help="half-angle of the range sensor's fan of rays around its axis; 0 = one ray "
                         "(default: %(default)s, measured 2026-12-04: ~30 deg each side for a 30 cm bin at 0.87 m)")
    ap.add_argument("--beam-axis-offset", type=float, default=BEAM_AXIS_OFFSET_DEG, metavar="DEG",
                    help="the range sensor's axis, left of the pan direction (the camera's axis) "
                         "(default: %(default)s, measured 2026-12-04)")
    ap.add_argument("--wheel-mismatch", type=float, default=WHEEL_MISMATCH, metavar="M",
                    help="the right wheel's motor gain as a fraction below the left's; 0 = matched "
                         "(default), positive curves right (default: %(default)s)")
    ap.add_argument("--wheels", default="equal", choices=sorted(wheel_model.WHEELS),
                    help="the drive's motors, a setting of sim/wheel_model.py: equal (default: matched wheels, the twin's nominal motors) or "
                         "carpet-2026-12-07, fitted to the real rover (a weak right wheel with more friction, a drag the carpet adds, "
                         "a delay of the drive; docs/2026-12-07-unequal-wheels.md), or carpet-2026-12-06, fitted to that day's straight "
                         "speeds, curves and pivot rates and to the day after's (with a breakaway that holds a left pivot at 0.35; "
                         "docs/2026-12-09-twin-fit.md). Not with --wheel-mismatch")
    ap.add_argument("--sim-sensors", metavar="PATH",
                    help="write the simulated gyro and the true pose to PATH for `roverslam --sim-sensors PATH` "
                         "(SimSensors: noise, bias and timing from the real recordings)")
    ap.add_argument("--sim-tof", metavar="PATH",
                    help="write the time-of-flight sensor's frames (sim/tof_model.py: 8 x 8 zones, 45 degrees, 15 a second, on the head beside "
                         "the camera, level) to PATH for `roverslam --sim-tof PATH`; the sonar stays as --range-model says unless it is tof")
    ap.add_argument("--tof-ambient-klux", type=float, default=0.0, metavar="KLUX",
                    help="the ambient light on the time-of-flight sensor (datasheet table 19: dark, or 5 kLux)")
    ap.add_argument("--tof-noise", type=float, default=1.0, metavar="X", help="scale of the time-of-flight sensor's range noise (0: none, and no random detection)")
    ap.add_argument("--tof-mode", choices=("8x8@15", "8x8@5", "4x4@10"), default="8x8@15",
                    help="the time-of-flight sensor's resolution and rate: 8x8@15 (the datasheet's), 8x8@5 and 4x4@10 (what the shared IMU bus will probably give)")
    ap.add_argument("--tof-pitch", type=float, default=0.0, metavar="DEG", help="the time-of-flight sensor's mount pitch (up positive): a mount error to study")
    ap.add_argument("--mount", choices=sorted(MOUNTS), default=None,
                    help="the real rover's mount: old (the mast to 2026-12-12: lens 0.165 m up, 4.7 degrees up) or new (the pan head: 0.119 m up, level, lens 27 mm "
                         "and the time-of-flight sensor 23 mm ahead of the pan axis, 21 mm left of it); fills in the flags below that are not given")
    ap.add_argument("--cam-ahead-m", type=float, default=None, metavar="M", help="the mast camera's lens ahead of the pan axis (the model's: 0.05)")
    ap.add_argument("--tof-ahead-m", type=float, default=None, metavar="M", help="the range sensor's face ahead of the pan axis (the model's: 0.055)")
    ap.add_argument("--tof-left-m", type=float, default=None, metavar="M", help="the range sensor to the left of the pan axis (default 0)")
    ap.add_argument("--tof-height-m", type=float, default=None, metavar="M", help="the time-of-flight sensor's height above the floor (default 0.165, the old mast's lens)")
    ap.add_argument("--max-catchup", type=float, default=MAX_CATCHUP_S, metavar="S",
                    help="the most the twin's simulated time may fall behind the wall clock (a starved CPU) before "
                         "it drops the rest, so that sim time then lags wall time; it steps the missed time at once "
                         "otherwise. A test that reads sim time (State's ms, the pose dump's t) and has no camera "
                         "wants a large value, so that no simulated time is dropped (default: %(default)s)")
    ap.add_argument("--gyro-noise",type=float, default=0.0026, metavar="RADPS",
                    help="the gyro's white noise, rms (default: %(default)s, floor-02)")
    ap.add_argument("--gyro-dropouts", type=float, default=0.0, metavar="PER_S",
                    help="the hub's pauses under motor load (floor-04, floor-06): the rate per second at full power of a "
                         "gyro dropout of 0.3 to 3 s; 0 = none (default). The first guess; --gyro-gaps is the measured one")
    ap.add_argument("--gyro-off", action="store_true",
                    help="the IMU is not there (unplugged, rover-bot#240): the gyro never reports (the sim sensors file carries the true pose and no gyro sample), "
                         "so roverslam is in its declared no-gyro mode; the filter, the explorer and the recording run as they do with the real rover's IMU unplugged")
    ap.add_argument("--gyro-gaps", choices=("off", "real", "worst", "new-bus"), default="off",
                    help="the hub's gaps as measured in the real floor recordings (SimSensors.GAP_MODELS): real = bursts of 0.3 s restarts and "
                         "now and then 6 s, from a PWM of about 50 up, the gyro away about half of the driven time; worst = at any drive, "
                         "about 62 percent away; new-bus = the IMU on its own bus since 2026-12-07: a reset of 0.3 s once in about 30 driven "
                         "seconds (default: off)")
    ap.add_argument("--gyro-vibration", action="store_true",
                    help="the real gyro's vibration (sim/imu_vibration.py, docs/2026-12-07-lab-rehearsal.md): band-limited noise on all three axes "
                         "whose level follows the true body's speed and turn and the drive, quiet at rest and when the body is held; what the IMU "
                         "rest witness reads. With --sim-sensors (default: off, the twin's gyro has none)")
    args = ap.parse_args()
    if args.gyro_vibration and not args.sim_sensors:
        ap.error("--gyro-vibration needs --sim-sensors")
    if args.range_model == "tof" and not args.sim_tof:
        ap.error("--range-model tof needs --sim-tof PATH")
    if args.world:
        wp = HERE / "worlds" / (args.world + ".xml")
        if not wp.exists():
            ap.error("no world %r: sim/worlds/ has %s" % (args.world, ", ".join(sorted(
                f.stem for f in (HERE / "worlds").glob("*.xml")))))
        args.model = str(wp)
    if args.bus_pose and os.environ.get("ROBO_NS", "robo") == "robo":
        ap.error("--bus-pose needs ROBO_NS set to a namespace of its own, never the lab's default")
    if args.floor_preset:
        for k, v in FLOOR_PRESETS[args.floor_preset].items():
            if not getattr(args, k) or (k == "floor_look" and getattr(args, k) == "file"):  # an option given on the command line wins
                setattr(args, k, v)
    if args.image_blur < 0 or args.image_noise < 0 or args.image_fixed < 0:
        ap.error("--image-blur and --image-noise are not negative")
    if args.pan_noise < 0 or args.frame_jitter_ms < 0 or args.echo_noise < 0:
        ap.error("the noise knobs are not negative")
    if not 0 <= args.beam_half_angle < 90:
        ap.error("--beam-half-angle must be in 0..89 degrees")
    if not -45 <= args.beam_axis_offset <= 45:
        ap.error("--beam-axis-offset must be in -45..45 degrees")
    if not -1 < args.wheel_mismatch < 1:
        ap.error("--wheel-mismatch must be in -1..1: both wheels keep a gain")
    if args.wheels != "equal" and args.wheel_mismatch:
        ap.error("--wheels %s sets each wheel's gain: not with --wheel-mismatch" % args.wheels)
    if not 0 <= args.rail_mv <= 0xFFFF:
        ap.error("--rail-mv must be in 0..65535 (0 = not measured)")

    libpath = args.lib
    if not libpath:
        for cand in ("librover_core.dylib", "librover_core.so"):
            p = REPO / "build" / cand
            if p.exists():
                libpath = p
                break
    if not libpath or not pathlib.Path(libpath).exists():
        sys.exit("firmware library not found; run: make rover-core-lib")
    core = load_core(libpath)
    rc = core.rc_host_new_calibrated(1)  # the twin's rail is exact: its hello says rail_cal=1

    model = mujoco.MjModel.from_xml_path(args.model)
    if args.mount:  # the named mount fills in what the flags leave unset
        for k, v in MOUNTS[args.mount].items():
            if getattr(args, k) is None:
                setattr(args, k, v)
    if args.cam_height_m is not None or args.cam_tilt_up_deg is not None or args.cam_ahead_m is not None:
        set_mast_camera(model, args.cam_height_m, args.cam_tilt_up_deg, args.cam_ahead_m)
    if args.tof_ahead_m is not None or args.tof_left_m is not None:
        set_range_site(model, args.tof_ahead_m, args.tof_left_m)
    tof_height_m = args.tof_height_m if args.tof_height_m is not None else 0.165  # (as it always was; --mount sets it to the lens's)
    if args.pan_kp is not None:
        act = model.actuator("act_pan").id
        model.actuator_gainprm[act, 0] = args.pan_kp
        model.actuator_biasprm[act, 1] = -args.pan_kp
    if args.floor_look == "blobs":
        names = apply_floor_look(model, args.carpet_grain or RESOLVABLE_GRAIN, args.carpet_blob or RESOLVABLE_BLOB, args.carpet_repeat or 1.0, args.seed)
        print("floor look blobs on %s: std %.1f levels, sigma %.2f texels, %.2f repeats a metre" % (
            ", ".join(names) or "no material", args.carpet_grain or RESOLVABLE_GRAIN, args.carpet_blob or RESOLVABLE_BLOB, args.carpet_repeat or 1.0), file=sys.stderr)
    elif args.carpet_grain or args.carpet_repeat:
        # the floor's look, set at run time (the lab rehearsal's floor is tuned with these: docs/2026-12-07-lab-rehearsal.md)
        mid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_MATERIAL, "lab_carpet")
        if mid < 0:
            sys.exit("--carpet-grain and --carpet-repeat need a world with a material named lab_carpet")
        if args.carpet_repeat:
            model.mat_texrepeat[mid] = (args.carpet_repeat, args.carpet_repeat)
        if args.carpet_grain:
            tid = int(model.mat_texid[mid][int(mujoco.mjtTextureRole.mjTEXROLE_RGB)])
            adr, n = int(model.tex_adr[tid]), int(model.tex_width[tid]) * int(model.tex_height[tid]) * int(model.tex_nchannel[tid])
            base = model.tex_data[adr:adr + n].astype(np.float32)
            grain = np.random.default_rng(args.seed + 99).normal(0.0, args.carpet_grain, n // int(model.tex_nchannel[tid]))
            model.tex_data[adr:adr + n] = np.clip(base + np.repeat(grain, int(model.tex_nchannel[tid])), 0, 255).astype(np.uint8)
    data = mujoco.MjData(model)
    jid = {n: model.joint(n) for n in ("root", "wheel_l", "wheel_r", "pan")}
    qadr = {n: j.qposadr[0] for n, j in jid.items()}
    vadr = {n: j.dofadr[0] for n, j in jid.items()}
    def numeric(name, default):
        i = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_NUMERIC, name)
        return [float(v) for v in model.numeric_data[model.numeric_adr[i]:model.numeric_adr[i] + model.numeric_size[i]]] \
            if i >= 0 else default

    if args.start is None:
        args.start = numeric("twin_start", [0.0, 0.0, 0.0])
    echo = args.range_model == "echo" if args.range_model else bool(numeric("twin_range_echo", [0])[0])
    render_w, render_h = int(model.vis.global_.offwidth), int(model.vis.global_.offheight)
    rng = random.Random(args.seed)
    x0, y0, yaw0 = args.start
    qa = qadr["root"]
    data.qpos[qa:qa + 2] = (x0, y0)
    half = math.radians(yaw0) / 2
    data.qpos[qa + 3:qa + 7] = (math.cos(half), 0, 0, math.sin(half))
    mujoco.mj_forward(model, data)
    rover_bid = model.body("rover").id
    site_id = model.site("range").id

    bus_pub = bus_session = None
    bus_seq = [0]
    if args.bus_pose:
        try:
            import zenoh
            import robo_v1_pb2 as pb
        except ImportError as e:
            sys.exit("--bus-pose needs zenoh and robo_v1_pb2 (make sim-test sets PYTHONPATH): %s" % e)
        cfg = zenoh.Config()
        cfg.insert_json5("mode", json.dumps(os.environ.get("ROBO_ZENOH_MODE", "peer")))
        for var, key in (("ROBO_ZENOH_LISTEN", "listen/endpoints"), ("ROBO_ZENOH_CONNECT", "connect/endpoints")):
            eps = [e for e in os.environ.get(var, "").split(",") if e]
            if eps:
                cfg.insert_json5(key, json.dumps(eps))
        if os.environ.get("ROBO_ZENOH_SCOUTING", "1") == "0":
            cfg.insert_json5("scouting/multicast/enabled", "false")
        bus_session = zenoh.open(cfg)
        bus_pub = bus_session.declare_publisher(
            "%s/lab/pose/%s" % (os.environ["ROBO_NS"], args.bus_pose),
            reliability=zenoh.Reliability.RELIABLE, congestion_control=zenoh.CongestionControl.BLOCK)

    # pty, raw, slave kept open here so the adapter may close and reopen it
    master, slave = os.openpty()
    tty.setraw(slave)
    slave_path = os.ttyname(slave)
    os.set_blocking(master, False)
    link = None
    if args.pty_link:
        link = pathlib.Path(args.pty_link)
        try:
            link.unlink()
        except FileNotFoundError:
            pass
        link.symlink_to(slave_path)

    stop = threading.Event()
    for s in (signal.SIGTERM, signal.SIGINT):
        signal.signal(s, lambda *a: stop.set())

    streams = {"/mast.mjpg": Stream(), "/overview.mjpg": Stream()}
    cams = {"/mast.mjpg": "mast", "/overview.mjpg": "overview"}
    shake_cam = None  # (the mast camera's id, its quaternion before the shake) with --camera-shake
    if args.camera_shake:
        if not args.gyro_vibration:  # (make twin-leg has no gyro: its "camera shake on" legs did not shake)
            print("rover_twin: --camera-shake does nothing without --sim-sensors and --gyro-vibration: the camera stays still", file=sys.stderr)
        _cid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_CAMERA, "mast")
        shake_cam = (_cid, model.cam_quat[_cid].copy())
    port = 0
    renderer = None
    encoder: Encoder | None = None
    if not args.no_render:
        server = Server((args.http_host, args.http_port), make_handler(streams, stop))
        port = server.server_address[1]
        threading.Thread(target=server.serve_forever, daemon=True).start()
        renderer = mujoco.Renderer(model, render_h, render_w)
        encoder = Encoder(streams, args.jpeg_quality, args.jpeg_gray, args.image_blur, args.image_noise, args.seed,
                          args.image_fixed)
        encoder.start()

    truth_f = None
    truth_yaw: list = [None]
    if args.truth_log:
        truth_f = open(args.truth_log, "w", buffering=1)
        truth_f.write("boot_ns,sim_t,x,y,yaw,pan_deg,left_pwm,right_pwm\n")
    pitch_f = None
    if args.pitch_log:
        pitch_f = open(args.pitch_log, "w", buffering=1)
        pitch_f.write("boot_ns,pitch_down_deg\n")
    pose_log = open(args.pose_log, "w", buffering=1) if args.pose_log else None  # before READY: whoever reads READY may open it

    sensors = SimSensors(args.sim_sensors, args.start, args.seed, noise=args.gyro_noise,
                         dropout_rate=args.gyro_dropouts, gaps=args.gyro_gaps, vibration=args.gyro_vibration, gyro_off=args.gyro_off) if args.sim_sensors else None

    tof = tof_model.TofSampler(model, data, site_id, rover_bid, args.sim_tof,
                               tof_model.TofParams(ambient_klux=args.tof_ambient_klux, noise_scale=args.tof_noise, pitch_deg=args.tof_pitch, height_m=tof_height_m,
                                                    side=int(args.tof_mode[0]), rate_hz=float(args.tof_mode.split("@")[1])),
                               args.seed) if args.sim_tof else None

    print(f"READY pty={slave_path} http={port}", flush=True)

    pack_v = args.pack_mv / 1000.0
    v_motor = max(pack_v - L293D_DROP_V, 0.0)
    left = ctypes.c_int16(0)
    right = ctypes.c_int16(0)
    pan = ctypes.c_int8(0)
    txbuf = ctypes.create_string_buffer(512)
    tx_pending = b""
    range_cm = RANGE_NONE_CM
    next_range = 0.0
    next_render = 0.0
    next_dump = 0.0
    pan_off = 0.0
    kv, kt = MOTOR_RAD_S_PER_V, MOTOR_STALL_NM_PER_V
    act_l, act_r, act_pan = 0, 1, 2
    drive = Drive(model, args.wheels, args.wheel_mismatch)
    # the fan's angles across the pan, in the head's frame: the sensor's axis (offset left of the pan) and,
    # each side of it, rays out to the half-angle, the half-angle included; one ray at the axis
    n_rays = int(round(args.beam_half_angle / BEAM_RAY_STEP_DEG))
    beam_deg = [args.beam_axis_offset + i * args.beam_half_angle / n_rays
                for i in range(-n_rays, n_rays + 1)] if n_rays else [args.beam_axis_offset]
    beam_cos_sin = [(math.cos(math.radians(a)), math.sin(math.radians(a))) for a in beam_deg]

    ray_gain = [math.cos(0.5 * math.pi * (a - args.beam_axis_offset) / args.beam_half_angle) ** 2
                if args.beam_half_angle else 1.0 for a in beam_deg]

    faults = sonar_faults.SonarFaults(graze_deg=args.sonar_graze if args.sonar_graze is not None else sonar_faults.GRAZE_DEG) \
        if args.sonar_faults != "off" else None
    geom_kind = {int(mujoco.mjtGeom.mjGEOM_BOX): "box", int(mujoco.mjtGeom.mjGEOM_CYLINDER): "cylinder"}

    def ray_incidence_deg(g, origin, d, dist):
        """The angle off the surface normal where a ray hit geom g (boxes and cylinders; anything else is taken head-on)."""
        kind = geom_kind.get(int(model.geom_type[g]))
        if kind is None:
            return 0.0
        rot = data.geom_xmat[g].reshape(3, 3)
        local = rot.T @ (origin + d * dist - data.geom_xpos[g])
        return sonar_faults.incidence_deg(kind, d, local, model.geom_size[g], rot)

    def measure_range():
        mat = data.site_xmat[site_id].reshape(3, 3)
        origin = data.site_xpos[site_id].copy()
        gid = np.zeros(1, dtype=np.int32)
        hits: dict[int, list[float]] = {}  # geom id -> [nearest hit, strongest gain / d^2]
        for (c, s), gain in zip(beam_cos_sin, ray_gain):  # across the pan, level with it
            d = np.ascontiguousarray(c * mat[:, 0] + s * mat[:, 1])
            dist = mujoco.mj_ray(model, data, origin, d, None, True, rover_bid, gid)
            if dist < 0 or dist * 100 > RANGE_MAX_CM:
                continue
            if faults is not None and not faults.ray_answers(
                    mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, int(gid[0])) or "", ray_incidence_deg(int(gid[0]), origin, d, dist)):
                continue
            h = hits.setdefault(int(gid[0]), [dist, 0.0])
            h[0] = min(h[0], dist)
            h[1] = max(h[1], gain / (dist * dist))
        if not hits:
            return RANGE_NONE_CM
        if faults is not None and not echo:  # a jump: the next object farther answers in place of the nearest
            answer = faults.choose([h[0] for h in hits.values()], rng)
            return RANGE_NONE_CM if answer is None else int(round(answer * 100))
        if echo:  # one object answers: the strongest echo, its strength redrawn each reading
            nearest = max(hits.values(), key=lambda h: h[1] * math.exp(rng.gauss(0.0, args.echo_noise)))[0]
        else:     # the nearest hit wins
            nearest = min(h[0] for h in hits.values())
        return int(round(nearest * 100))

    def dump(t_sim):
        q = data.qpos
        w, qx, qy, qz = q[qa + 3:qa + 7]
        yaw = math.degrees(math.atan2(2 * (w * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz)))
        state = {"t": t_sim, "x": float(q[qa]), "y": float(q[qa + 1]), "yaw_deg": yaw,
                 "pan_deg": math.degrees(q[qadr["pan"]]), "range_cm": range_cm,
                 "left_pwm": left.value, "right_pwm": right.value, "pan_cmd": pan.value,
                 "wheel_l": float(data.qvel[vadr["wheel_l"]]), "wheel_r": float(data.qvel[vadr["wheel_r"]])}
        if pose_log is not None:
            pose_log.write(json.dumps(state) + "\n")
        if args.dump_pose_file:
            tmp = args.dump_pose_file + ".tmp"
            with open(tmp, "w") as f:
                json.dump(state, f)
            os.replace(tmp, args.dump_pose_file)
        if bus_pub is not None:
            publish_pose(t_sim, q[qa:qa + 3], (w, qx, qy, qz), yaw)

    def publish_pose(t_sim, pos, quat, yaw_deg):
        """The true pose as a LabPose in the twin's world frame, as the lab cameras' tag service publishes
        it (docs/lab-tags.md), with no tags, no reprojection error and no camera of the lab's."""
        bus_seq[0] += 1
        m = pb.LabPose(header=pb.Header(source_time_ns=time.time_ns(), synced=True, seq=bus_seq[0],
                                        sim_time_ns=int(round(t_sim * 1e9))),
                       robot_id=args.bus_pose, camera="twin", x_m=float(pos[0]), y_m=float(pos[1]),
                       z_m=float(pos[2]), qw=float(quat[0]), qx=float(quat[1]), qy=float(quat[2]),
                       qz=float(quat[3]), yaw_deg=yaw_deg, calibrated=True, timestamp_source="camera")
        assert bus_pub is not None
        bus_pub.put(m.SerializeToString())

    wall0 = time.monotonic()
    sim_t = 0.0
    try:
        while not stop.is_set():
            # bytes from the adapter
            try:
                rx = os.read(master, 4096)
                if rx:
                    core.rc_host_rx(rc, rx, len(rx))
            except BlockingIOError:
                pass
            except OSError as e:
                if e.errno not in (errno.EIO, errno.EAGAIN):
                    raise

            target = time.monotonic() - wall0
            if target - sim_t > args.max_catchup:
                sim_t = target - args.max_catchup
            while sim_t < target:
                if sim_t >= next_range:
                    range_cm = RANGE_NONE_CM if args.range_model in ("none", "tof") else measure_range()  # none: the sensor is gone (burned), no echo for ever
                    next_range = sim_t + RANGE_PERIOD_S
                core.rc_host_tick(rc, int(sim_t * 1000) & 0xFFFFFFFF, args.pack_mv, args.rail_mv, 1, range_cm, LOOP_US,
                                  ctypes.byref(left), ctypes.byref(right), ctypes.byref(pan))
                drive.apply(data, left.value, right.value, v_motor)
                if args.pan_noise:  # an Ornstein-Uhlenbeck wander of the actual angle, rms pan_noise
                    pan_off += -pan_off * STEP_S / PAN_NOISE_TAU_S + math.radians(args.pan_noise) * \
                        math.sqrt(2 * STEP_S / PAN_NOISE_TAU_S) * rng.gauss(0.0, 1.0)
                data.ctrl[act_pan] = math.radians(max(-90, min(pan.value, 90))) + pan_off
                mujoco.mj_step(model, data)
                sim_t += STEP_S
                # (between two steps, so that a twin that makes up missed time in a burst leaves no dump out)
                if (args.dump_pose_file or pose_log is not None or bus_pub is not None) and sim_t >= next_dump:
                    next_dump = sim_t + args.pose_period
                    dump(sim_t)
                if tof is not None and sim_t >= tof.next_t:
                    tof.step(sim_t, time.clock_gettime_ns(time.CLOCK_BOOTTIME) - int((target - sim_t) * 1e9))
                if sensors is not None and sim_t >= sensors.next_t:
                    w_, qx_, qy_, qz_ = data.qpos[qa + 3:qa + 7]
                    sensors.step(sim_t, time.clock_gettime_ns(time.CLOCK_BOOTTIME) - int((target - sim_t) * 1e9),
                                 float(data.qpos[qa]), float(data.qpos[qa + 1]),
                                 math.atan2(2 * (w_ * qz_ + qx_ * qy_), 1 - 2 * (qy_ * qy_ + qz_ * qz_)),
                                 float(data.qvel[vadr["root"] + 5]), max(abs(left.value), abs(right.value)),
                                 speed=math.hypot(float(data.qvel[vadr["root"]]), float(data.qvel[vadr["root"] + 1])),
                                 pan_rate=float(data.qvel[vadr["pan"]]))
                while True:
                    n = core.rc_host_tx(rc, txbuf, len(txbuf))
                    if not n:
                        break
                    tx_pending += txbuf.raw[:n]
            if tx_pending:
                try:
                    n = os.write(master, tx_pending)
                    tx_pending = tx_pending[n:]
                except (BlockingIOError, OSError):
                    if len(tx_pending) > 8192:
                        tx_pending = b""

            if renderer and sim_t >= next_render:
                next_render = sim_t + max(1.0 / RENDER_FPS + rng.gauss(0.0, args.frame_jitter_ms / 1000.0), STEP_S)
                for path, st in streams.items():
                    if encoder is not None and st.clients > 0 and not encoder.q.full():
                        if shake_cam is not None and sensors is not None and path == "/mast.mjpg":
                            # the camera turns as its gyro says, at the middle of the frame's exposure as the front end times it (the stamp
                            # less 6 ms: shutter_t0_ms -14 plus half the readout of 16)
                            sx, sy, sz = sensors.shake_at(sim_t - 0.006)
                            rv = np.array([sx, sz, -sy])
                            ang = float(np.linalg.norm(rv))
                            if ang > 1e-9:
                                qj, qo = np.zeros(4), np.zeros(4)
                                mujoco.mju_axisAngle2Quat(qj, rv / ang, ang)
                                mujoco.mju_mulQuat(qo, shake_cam[1], qj)
                                model.cam_quat[shake_cam[0]] = qo
                            else:
                                model.cam_quat[shake_cam[0]] = shake_cam[1]
                        renderer.update_scene(data, camera=cams[path])
                        rgb = renderer.render().copy()
                        wall_ns = time.time_ns()
                        boot_ns = time.clock_gettime_ns(time.CLOCK_BOOTTIME)
                        encoder.q.put((path, rgb, wall_ns, boot_ns))
                        if truth_f is not None and path == "/mast.mjpg":
                            w, qx, qy, qz = data.qpos[qa + 3:qa + 7]
                            yaw = math.atan2(2 * (w * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz))
                            if truth_yaw[0] is not None:  # continuous, not wrapped
                                yaw = truth_yaw[0] + (yaw - truth_yaw[0] + math.pi) % (2 * math.pi) - math.pi
                            truth_yaw[0] = yaw
                            truth_f.write("%d,%.4f,%.5f,%.5f,%.6f,%.3f,%d,%d\n" % (
                                boot_ns, sim_t, data.qpos[qa], data.qpos[qa + 1], yaw,
                                math.degrees(data.qpos[qadr["pan"]]), left.value, right.value))
                            if pitch_f is not None:  # the body's pitch, nose down positive: minus the elevation of its forward axis
                                pitch_f.write("%d,%.4f\n" % (boot_ns, -math.degrees(math.asin(max(-1.0, min(1.0, 2 * (qx * qz - w * qy)))))))
            time.sleep(0.001)
    finally:
        stop.set()
        if renderer:
            server.shutdown()
            if encoder is not None:
                encoder.q.put(None)
        core.rc_host_free(rc)
        if truth_f is not None:
            truth_f.close()
        if pose_log is not None:
            pose_log.close()
        if sensors is not None:
            sensors.close()
        if tof is not None:
            tof.close()
        if bus_session is not None:
            bus_session.close()
        if link is not None:
            try:
                link.unlink()
            except FileNotFoundError:
                pass


if __name__ == "__main__":
    main()
