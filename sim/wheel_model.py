"""The rover's drive as a small rigid-body model, shared by the fit (sim/fit_wheels.py), the twin's settings (sim/rover_twin.py) and
the explorer's host-test stand-in (pi/slam/test_explorer_lopsided.cpp implements the same equations; docs/2026-12-07-unequal-wheels.md).

It is the twin's physics (sim/rover.xml: a DC motor on each wheel, a 1.3 kg body, friction in each wheel's gearbox) written out for the
body's two degrees of freedom, forward speed v and yaw rate w, with no-slip wheels:

    wheel speeds   u_l = v - (b/2) w,   u_r = v + (b/2) w          (b = TRACK_M)
    wheel force    F_i = K (G_i * V_i - u_i) - F0_i * s(u_i)        K: the motor's stiffness, N per m/s (kt / (kv r^2) of the twin's motor)
                                                                    G_i: the speed the motor would run at per volt, m/s per V (kv r g_i)
                                                                    F0_i: the gearbox's Coulomb friction at the wheel, N; s() is sign(), made smooth
    body           M dv/dt = F_l + F_r - R s(v)                     R: drag the carpet adds to a body that moves
                   J dw/dt = (b/2)(F_r - F_l) - S s(w)              S: scrub of the caster and tyres while the body turns
    volts          V_i = sign(pwm_i) (pack - 2.6) |pwm_i| / 255, applied `delay` after the State shows the PWM.

What follows from it, with nothing put in by hand: a wheel starts when K G V exceeds its friction, i.e. at the deadband V0 = F0 / (K G);
a wheel held at rest by its friction while the other runs makes the body pivot about it, and the running wheel is slowed by the stall's
drag; a body in motion keeps going for a few tens of milliseconds when the volts are cut (the friction stops it).
"""
from __future__ import annotations

import dataclasses
import math

TRACK_M = 0.18
DROP_V = 2.6
WHEEL_R = 0.033
# the twin's motor and body (sim/rover_twin.py, sim/rover.xml): kt 0.025 N m per V, kv 3.5 rad/s per V; the 1.2 kg body and two wheels of
# 0.05 kg whose rotation (armature 1e-4 and the disc's inertia) weighs as much as 0.12 kg each at the ground
MOTOR_KT, MOTOR_KV = 0.025, 3.5
K_N_PER_MS = MOTOR_KT / (MOTOR_KV * WHEEL_R ** 2)
G_NOMINAL = MOTOR_KV * WHEEL_R
CASTER_X_M = 0.08  # the caster's distance behind the axle (robo/robot.json caster_x_m; nominal)
MASS_KG = 1.54
INERTIA_KGM2 = 0.014
SMOOTH_MS = 0.004  # s(u) = clamp(u / SMOOTH_MS, -1, 1)
BREAKAWAY_RAD_S = 3.0 * SMOOTH_MS / TRACK_M  # a breakaway holds a turn under this rate (3.8 deg/s); above it, the turn is free


@dataclasses.dataclass(frozen=True)
class Side:
    gain: float      # G: m/s per volt
    friction_n: float  # F0


@dataclasses.dataclass(frozen=True)
class Wheels:
    left: Side
    right: Side
    drag_n: float      # R
    scrub_nm: float    # S
    delay_s: float     # from the State's PWM to the wheel's volts (the gyro's own lag is in it)
    # A breakaway torque against starting a left (counter-clockwise) turn in place, N m: the real rover does not start a left pivot at
    # 0.35 where it starts a right one at 18 deg/s, and once turning it pivots left about as fast as right (0.45, 0.55), while its
    # straight lines curve as much forward as in reverse, which rules out the wheels (docs/2026-12-09-twin-fit.md). It acts only while
    # the turn rate is under BREAKAWAY_RAD_S, and is scaled by the share of the caster's motion that is sideways (1 in a pivot, small
    # while the body also rolls), so it holds a pivot's start and leaves the curves of straight lines alone. The cause is not known; the
    # caster is the candidate.
    breakaway_left_nm: float = 0.0

    def deadband_v(self, side: Side) -> float:
        return side.friction_n / (K_N_PER_MS * side.gain)

    def left_breakaway(self, v: float, om: float) -> float:
        """The torque (N m, against the turn) of breakaway_left_nm at forward speed v and turn rate om."""
        if not self.breakaway_left_nm or om <= 0.0 or om >= BREAKAWAY_RAD_S:
            return 0.0
        side = om * CASTER_X_M
        return self.breakaway_left_nm * sat(om / (SMOOTH_MS / TRACK_M)) * side / math.hypot(side, v)


# EQUAL: the matched pair of every scenario before this one: the twin's nominal motors (G 0.1155, the wheel's frictionloss 0.02 N m
# = 0.606 N, a deadband of 0.8 V) and nothing else. CARPET_2026_12_07 is fitted by sim/fit_wheels.py (docs/2026-12-07-unequal-wheels.md).
WHEELS = {
    "equal": Wheels(Side(G_NOMINAL, 0.02 / WHEEL_R), Side(G_NOMINAL, 0.02 / WHEEL_R), 0.0, 0.0, 0.0),
    # fitted on the twin's own physics (sim/twin_replay.py --fit): the deadbands are 0.60 V (left) and 1.04 V (right)
    "carpet-2026-12-07": Wheels(Side(0.1487, 0.591), Side(0.1376, 0.955), 1.964, 0.0007, 0.033),
    # The same, with the scrub of a steady pivot on the carpet (a caster dragging sideways, the tyres scuffing): the fit above is of pulses and
    # straight legs and has almost none, so a pivot at the explorer's 0.45 turned 90 to 95 deg/s in the twin where the real rover's explorer
    # and drive recordings of the day turn 44 to 53 (x-a, x-leg1). The scrub is tuned on the twin's own pivots (docs/2026-12-07-lab-rehearsal.md).
    "carpet-2026-12-07-pivot": Wheels(Side(0.1487, 0.591), Side(0.1376, 0.955), 1.964, 0.09, 0.033),
    # Fitted on the twin's own physics to the straight speeds and curves and the pivot rates of 2026-12-06 at 0.35 to 0.70, together
    # with the day after's pulses and taped legs at a quarter of their weight (sim/floor_figures.py --fit --with-2026-12-07;
    # docs/2026-12-09-twin-fit.md; robo-control#10): the right wheel's gain 19 % under the left's, its friction 8 % over (deadbands
    # 1.29 V left, 1.72 V right: the right wheel starts near level 0.29 at 12.6 V, the left near 0.22), and a left breakaway of
    # 0.26 N m that holds a left pivot at 0.35 and lets it go at 0.45 (anything in 0.22 to 0.30 does). The delay is
    # carpet-2026-12-07's. Every figure of sim/floor_figures.py within its tolerance (sim/tests/test_floor_figures.py).
    "carpet-2026-12-06": Wheels(Side(0.1800, 1.523), Side(0.1456, 1.644), 0.889, 0.0084, 0.033, 0.2584),
}

# The same recordings fitted on this module's own Plant (sim/fit_wheels.py --fit), which the explorer's host test mirrors in C++
# (pi/slam/test_explorer_lopsided.cpp): deadbands 0.91 V and 1.18 V, the right wheel's gain 14 % under the left's.
REDUCED = {
    "carpet-2026-12-07": Wheels(Side(0.1174, 0.702), Side(0.1005, 0.777), 0.851, 0.0102, 0.017),
}


def sat(x: float) -> float:
    return -1.0 if x < -1.0 else (1.0 if x > 1.0 else x)


def volts(pwm: float, pack_v: float) -> float:
    return math.copysign(max(pack_v - DROP_V, 0.0) * abs(pwm) / 255.0, pwm) if pwm else 0.0


class Plant:
    """The body's speeds and pose, stepped from the applied PWMs (the delay is the caller's: it feeds the PWM that is `delay` old)."""

    def __init__(self, w: Wheels, pack_v: float = 12.0):
        self.w, self.pack_v = w, pack_v
        self.v = self.om = 0.0
        self.x = self.y = self.th = 0.0

    def step(self, pwm_l: float, pwm_r: float, dt: float) -> None:
        w, b = self.w, TRACK_M
        ul, ur = self.v - 0.5 * b * self.om, self.v + 0.5 * b * self.om
        fl = K_N_PER_MS * (w.left.gain * volts(pwm_l, self.pack_v) - ul) - w.left.friction_n * sat(ul / SMOOTH_MS)
        fr = K_N_PER_MS * (w.right.gain * volts(pwm_r, self.pack_v) - ur) - w.right.friction_n * sat(ur / SMOOTH_MS)
        a = (fl + fr - w.drag_n * sat(self.v / SMOOTH_MS)) / MASS_KG
        al = (0.5 * b * (fr - fl) - w.scrub_nm * sat(self.om / (SMOOTH_MS / b)) - w.left_breakaway(self.v, self.om)) / INERTIA_KGM2
        self.v += a * dt
        self.om += al * dt
        self.x += self.v * math.cos(self.th) * dt
        self.y += self.v * math.sin(self.th) * dt
        self.th += self.om * dt

    @property
    def omega(self) -> float:
        return self.om

    @property
    def speed(self) -> float:
        return self.v
