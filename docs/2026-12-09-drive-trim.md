# 2026-12-09: roverd's drive_trim and the explorer's trim (rover-bot#29)

The rover's right wheel is the weak one, so a straight command curves right forward and left in reverse. Two corrections existed:
roverd's static `drive_trim` (`/etc/rover.conf`, applied to every relayed Intent after the mix; deployed at 0) and the explorer's
`steer_trim0 = 0.08` with its learned correction (`pi/slam/explorer.hpp`, 440fa3e). The explorer's Intents go through roverd like any
controller's, so a nonzero `drive_trim` would have stacked on the explorer's trim. This record has the decision on how they divide the
work, the value chosen and the evidence. **Everything here is on recordings and the twin; the rover was off.**

## The decision: roverd trims every Intent but the explorer's

`drive_trim` applies to every controller that drives open loop: the console, robo-control's agent interface and autonomy runner,
scripted drives, `make drive-check`. An Intent that carries the channel `own_trim` = 1 is relayed with the bare mix: its sender
corrects the wheels itself. roverslam's explorer is the one that does; every Intent it writes carries it (`pi/slam/explore_wire.hpp`).
The channel is roverd's, not the robot description's (`robo/robot.json` lists linear, angular and pan): the console never shows or
sends it. Details: [serial-protocol.md](serial-protocol.md#wheel-trim).

Why this and not the others:

- **`drive_trim` left at 0, the explorer's trim the only one**: the console and every agent drive curve right at about 20 deg/s
  at the cruise level. The owner asked for the static trim for exactly those (2026-12-03).
- **`drive_trim` for everything, the explorer's prior at 0**: the explorer's tuning and its margins
  ([2026-12-07-unequal-wheels.md](2026-12-07-unequal-wheels.md)) are for the bare mix: the trim it learns, its pivots (which
  `drive_trim` also slows on one side), its back-off. Its twin tests run on `roverd --simulated` with no trim, so they would stop
  testing what the rover runs.
- **The explorer reads `drive_trim` as its prior and undoes it**: two services each reading the file at their own start, and an
  inverse of roverd's rounding and clamping; a mismatch stacks silently.
- **By control role (only a human's Intents trimmed)**: robo-control's agent interface and autonomy runner take control as agents
  and drive open loop; they need the trim as much as the console does.

The flag is on each message, so nothing has to agree on a setting: the explorer behaves exactly as it did, whatever `drive_trim` is,
and anything else is trimmed. The one way to stack is a roverslam without the flag against this roverd; `make deploy` installs both
together.

## The value: 150 on the real rover, 0 on the twin

The default is in roverd, not in `/etc/rover.conf`: `make deploy` never rewrites that file, and a missing key (or `drive_trim = auto`)
is 150 without `--simulated` and 0 with it (the twin's default wheels are equal; its tests are unchanged). A number in the file wins.

What the cruise level (0.6, PWM 90: the owner's 2 s console test of 2026-12-03, the taped legs of 2026-12-07, robo-control's cap on an
agent's drive) needs, from each source:

| source | what it gives | drive_trim (right wheel at 90) |
|---|---|---|
| taped legs, 2026-12-07 (`tape-leg1`, `tape-leg5` to `7`; State's applied PWM and the gyro after 0.5 s) | open loop 90/90: -19.7 deg/s; the damped heading hold drove 83/97 (leg 6, 4 s: +0.4 deg/s; leg 7 +0.4; leg 5 +3.2) | 144 by the ratio; 150 with the wheels' start thresholds of the 12-06 fit |
| the reduced model's gain ratio (440fa3e) | right gain 14 % under the left's | 140 |
| the explorer's prior, `steer_trim0` 0.08 | angular 0.048 at 0.6: the same 83/97 | 148 |
| the MuJoCo twin, `carpet-2026-12-07` | the steady curve is zero at | 180 |
| the MuJoCo twin, `carpet-2026-12-06` (PR #137) | zero at 220, at every level from 0.45 to 0.70 | 220 |

The issue's "about 75 from the MuJoCo fit" was the 12-07 twin's gain ratio alone (7 %); its right wheel's higher friction is the rest
of the curve, and the whole twin needs 180. Both twins need more than the rover: they turn less per PWM of wheel difference than it
does (the taped legs: 14 PWM of difference took out 20 deg/s, about 1.4 deg/s per PWM; the 12-06 twin at 83/97 still turns -4.7 deg/s
where the rover held within 3). The value is the direct measurement at the cruise level: **150**. One factor does not hold at every
level, since the weak wheel's start threshold is not a gain; on the twin it takes out at least two thirds of the curve from 0.45 to 0.70
and never turns it past straight:

| level | twin's curve, bare (deg/s) | with 150 |
|---|---|---|
| 0.45 | -12.3 | -3.2 |
| 0.55 | -16.2 | -4.0 |
| 0.60 forward / reverse | -18.3 / +17.4 | -4.4 / +3.9 |
| 0.70 | -22.7 | -4.3 |

Stacked, the explorer's 83/97 would go out as 71/97: 12 PWM more difference than the rover needed, about +17 deg/s to the left by the
taped legs' slope, for its learning to unlearn on every run.

`sim/tests/test_drive_trim.py` holds the twin's numbers (the trim's effect at cruise forward and back and at the other levels, and that
the explorer's prior and roverd's default are one correction); `pi/roverd/tests` hold roverd to "own_trim = 1 is never trimmed, anything
else is" and to the defaults; `sim/tests/test_explore_wire.py` holds every explorer Intent to carrying `own_trim` = 1. Scratch scripts
for the sweep and the legs: `~/rover-data/analysis/2026-12-09-trims/` (not committed).

## What the next session with the rover checks

1. After `make deploy`, roverd's start line (`journalctl -u roverd -b | head`) says `drive trim 150 (the default on the real rover ...)`.
   If it says `(drive_trim in the settings)`, the Pi's `/etc/rover.conf` has a `drive_trim` line of its own: comment it out (or set it)
   and `sudo systemctl restart roverd`. `make hw-check` and `make drive-check` expect the trimmed PWM (they read it from Info).
2. A 2 m straight from the console at 0.6, forward and reverse, on the carpet: its end heading by the gyro. Curving right still: raise
   the trim in steps of 10 to 20 in `/etc/rover.conf`; left: lower it.
