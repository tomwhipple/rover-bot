"""roverd's drive_trim on the twin's carpet wheels (rover-bot#29; record: docs/2026-12-09-drive-trim.md).

The twin's carpet-2026-12-06 setting (sim/wheel_model.py, fitted to the real rover's straight lines and pivots on the carpet,
docs/2026-12-09-twin-fit.md) curves right going forward and left in reverse, as the rover does. These tests drive its own drive
(rover_twin.Drive on sim/rover.xml, as sim/floor_figures.py does: no firmware, no clock, deterministic) straight at the cruise level
with the PWMs roverd sends: the bare mix, the mix with the real rover's default drive_trim, and the explorer's own trim with and
without drive_trim on top, which pins why the two must never stack (roverd relays an Intent with own_trim = 1 untrimmed:
pi/roverd/tests/test_roverd.py, sim/tests/test_explore_wire.py).
"""
import math
import pathlib
import sys

import mujoco

SIM = pathlib.Path(__file__).resolve().parent.parent
sys.path.insert(0, str(SIM))
import floor_figures as ff  # noqa: E402
import rover_twin  # noqa: E402

ROVER_DRIVE_TRIM = 150   # pi/roverd/src/protocol.hpp: the real rover's default
STEER_TRIM0 = 0.08       # pi/slam/explorer.hpp ExploreConfig::steer_trim0: the explorer's prior, angular level per unit of linear level
CRUISE = 0.6             # the cruise level of an open-loop straight: the console test of 2026-12-03, the taped legs of 2026-12-07,
                         # robo-control's cap for an agent's drive
PWM_MAX = 150
RUN_S = 4.0


def mix(linear, angular):
    """roverd's mix (pi/roverd/src/protocol.cpp), inside its range."""
    left, right = (linear - angular) * PWM_MAX, (linear + angular) * PWM_MAX
    return int(math.copysign(math.floor(abs(left) + 0.5), left)), int(math.copysign(math.floor(abs(right) + 0.5), right))


def trim(wheels, t):
    """roverd's trim: positive slows the left wheel by t / 1000, rounded to nearest."""
    def slow(v, p):
        return 0 if v == 0 else int(math.copysign(max(1, (abs(v) * (1000 - p) * 2 + 1000) // 2000), v))
    left, right = wheels
    return (slow(left, t), right) if t > 0 else (left, slow(right, -t)) if t < 0 else (left, right)


def yaw_rate(pl, pr):
    """The twin's mean turn rate (deg/s, positive left) from 0.5 s to RUN_S of a run from rest at these PWMs."""
    model = mujoco.MjModel.from_xml_path(str(SIM / "rover.xml"))
    data = mujoco.MjData(model)
    drive = rover_twin.Drive(model, ff.SETTING)
    mujoco.mj_forward(model, data)
    root = model.joint("root").dofadr[0]
    n = int(round(RUN_S / rover_twin.STEP_S))
    k0 = int(round(0.5 / rover_twin.STEP_S))
    turn = 0.0
    for i in range(n):
        drive.apply(data, pl, pr, ff.PACK_V - rover_twin.L293D_DROP_V)
        mujoco.mj_step(model, data)
        if i >= k0:
            turn += data.qvel[root + 5]
    return math.degrees(turn / (n - k0))


def test_the_trim_arithmetic_is_roverds():
    """The same PWMs as pi/roverd/tests/test_units.cpp's (test_intent_wheels) at the cruise level."""
    assert mix(CRUISE, 0) == (90, 90)
    assert trim(mix(CRUISE, 0), ROVER_DRIVE_TRIM) == (77, 90)
    assert trim(mix(-CRUISE, 0), ROVER_DRIVE_TRIM) == (-77, -90)


def test_the_default_trim_straightens_the_cruise_line_forward_and_back():
    """At the cruise level the bare mix curves right forward (about 18 deg/s, the recordings' 21 at 0.55) and left in reverse; the real
    rover's default trim takes out at least two thirds of it both ways and does not turn it past straight."""
    for sign in (1, -1):
        bare = yaw_rate(*mix(sign * CRUISE, 0))
        trimmed = yaw_rate(*trim(mix(sign * CRUISE, 0), ROVER_DRIVE_TRIM))
        print("cruise %+.1f: bare %+.1f deg/s, drive_trim %d %+.1f" % (sign * CRUISE, bare, ROVER_DRIVE_TRIM, trimmed))
        assert -sign * bare > 12.0, bare  # forward turns right (negative), reverse left
        assert abs(trimmed) < abs(bare) / 3, (bare, trimmed)
        assert -sign * trimmed >= 0.0, "past straight: %+.1f" % trimmed


def test_one_factor_helps_at_every_drive_level():
    """One factor is not right at every level (the right wheel's start threshold is not a gain), but over the levels a straight
    is driven at it takes out more than half of the curve, and never turns it past straight."""
    for level in (0.45, 0.55, 0.70):
        bare = yaw_rate(*mix(level, 0))
        trimmed = yaw_rate(*trim(mix(level, 0), ROVER_DRIVE_TRIM))
        print("level %.2f: bare %+.1f deg/s, trimmed %+.1f" % (level, bare, trimmed))
        assert abs(trimmed) < abs(bare) / 2 and trimmed <= 0.0, (level, bare, trimmed)


def test_the_two_trims_are_one_correction():
    """The explorer's prior trim (its Intents carry own_trim, so roverd relays its mix untrimmed) and roverd's default are the same
    correction, within a degree a second of each other at the cruise level: stacked, the rover would get it twice, and the explorer's
    learning would have to unlearn one. Both move the line the same way, and both together move it further than either (the twin
    turns less per PWM of wheel difference than the rover: the taped legs of 2026-12-07 went straight at 83/97, where the twin still
    turns right, so on the rover the stacked pair is a left curve; docs/2026-12-09-drive-trim.md)."""
    bare = yaw_rate(*mix(CRUISE, 0))
    explorer = mix(CRUISE, STEER_TRIM0 * CRUISE)
    own = yaw_rate(*explorer)
    roverd = yaw_rate(*trim(mix(CRUISE, 0), ROVER_DRIVE_TRIM))
    stacked = yaw_rate(*trim(explorer, ROVER_DRIVE_TRIM))
    print("cruise: bare %+.1f, explorer's trim %+.1f, drive_trim %+.1f, both %+.1f deg/s" % (bare, own, roverd, stacked))
    assert explorer == (83, 97)
    assert abs(own - roverd) < 1.0, (own, roverd)
    assert abs(own) < abs(bare) / 3 and abs(roverd) < abs(bare) / 3
    assert stacked - bare > 1.3 * max(own - bare, roverd - bare), (bare, own, roverd, stacked)
