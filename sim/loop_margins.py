#!/usr/bin/env python3
"""Gain and phase margins of the explorer's heading loop on the fitted wheel model (docs/2026-12-07-unequal-wheels.md).

The loop (pi/slam/explorer.hpp, drive()): omega_cmd = kp * (heading error) - kd * (turn rate), both read from the pose; the command
becomes a difference between the wheels' PWMs through the mean of the filter's two gains; the rover's turn rate follows it through the
differential mode of the drive, a first-order lag of tau_y = 2 J / (b^2 K) (sim/wheel_model.py: J the body's yaw inertia, b the track,
K the motor's stiffness at the wheel), and a delay. Open loop, from the command's summing junction round to it:

    L(s) = (kd + kp / s) * k_g / (tau_y s + 1) * exp(-s Ld)

k_g is the true gain over the gain the explorer assumes (its mean of the filter's gains, kept within 1/1.5 to 1.5 times 0.07 m/s per volt:
the filter's gains are 0.65 of the truth in distance today, so k_g is about 1.6 to 1.8; at the lower clamp it is 2.3).
Ld is the sum of what is between the command and the pose that shows its effect (the budget below). The integral of the trim is a
second loop an order of magnitude slower (time constant 2.5 s against a crossover near 2 rad/s) and is left out.

  python3 sim/loop_margins.py
"""
import math
import sys

import numpy as np

sys.path.insert(0, __file__.rsplit("/", 1)[0])
import wheel_model as wm  # noqa: E402

KP, KD = 1.5, 0.4
TAU_Y = 2 * wm.INERTIA_KGM2 / (wm.TRACK_M ** 2 * wm.K_N_PER_MS)
# the delay budget, seconds: the plant's own (the drive answers 17 ms late), the serial line and roverd (15 ms), the Intent's 50 ms hold
# (half of it on average), the pose's age (80 ms: the frame's processing) and its 15 a second (half a frame), the explorer's 5 ms tick
BUDGET = [("drive's delay", 0.017), ("roverd and the serial line", 0.015), ("Intent hold, mean", 0.025), ("pose age", 0.080), ("pose frame hold, mean", 1 / 15 / 2),
          ("explorer tick, mean", 0.0025)]


def loop(w, kg, ld, kp=KP, kd=KD):
    s = 1j * w
    return (kd + kp / s) * kg / (TAU_Y * s + 1) * np.exp(-s * ld)


def margins(kg, ld, kp=KP, kd=KD):
    w = np.logspace(-2, 2, 40000)
    L = loop(w, kg, ld, kp, kd)
    mag, ph = np.abs(L), np.unwrap(np.angle(L))
    # gain crossover: the last frequency where |L| falls through 1
    idx = np.nonzero((mag[:-1] >= 1) & (mag[1:] < 1))[0]
    if len(idx) == 0:
        return None
    i = idx[-1]
    wc, pm = w[i], 180.0 + math.degrees(ph[i])
    # phase crossover (-180): the first frequency past the crossover's lowest where the phase falls through -180
    jdx = np.nonzero((ph[:-1] > -math.pi) & (ph[1:] <= -math.pi))[0]
    gm = None
    wp = None
    if len(jdx):
        j = jdx[0]
        wp, gm = w[j], 1.0 / mag[j]
    return wc, pm, wp, gm


def main():
    ld = sum(v for _, v in BUDGET)
    print("tau_y = %.3f s (2 J / (b^2 K): J %.4f, b %.2f, K %.2f)" % (TAU_Y, wm.INERTIA_KGM2, wm.TRACK_M, wm.K_N_PER_MS))
    print("delay budget %.3f s: %s" % (ld, ", ".join("%s %.0f ms" % (n, v * 1000) for n, v in BUDGET)))
    print("kp %.2f /s, kd %.2f" % (KP, KD))
    print("%-34s %6s %9s %10s %12s %14s" % ("case", "k_g", "wc rad/s", "phase deg", "gain margin", "delay margin s"))
    cases = [("true / assumed gain, filter mean 0.0621", 0.109 / 0.0621, ld), ("prior gain 0.07", 0.109 / 0.07, ld), ("filter mean at the upper clamp 0.105", 0.109 / 0.105, ld),
             ("filter mean at the lower clamp 0.0467", 0.109 / 0.0467, ld), ("gain 1.75, a pose 0.25 s old", 0.109 / 0.0621, ld - 0.08 + 0.25),
             ("gain 1.75, no damping (kd 0)", 0.109 / 0.0621, ld)]
    for name, kg, d in cases:
        kd = 0.0 if "no damping" in name else KD
        r = margins(kg, d, KP, kd)
        if r is None:
            print("%-34s %6.2f  no crossover (|L| < 1 everywhere)" % (name, kg))
            continue
        wc, pm, wp, gm = r
        dm = math.radians(pm) / wc if pm > 0 else float("nan")
        print("%-34s %6.2f %9.2f %10.1f %12s %14.3f" % (name, kg, wc, pm, ("%.1f (%.1f dB)" % (gm, 20 * math.log10(gm))) if gm else "none", dm))


if __name__ == "__main__":
    main()
