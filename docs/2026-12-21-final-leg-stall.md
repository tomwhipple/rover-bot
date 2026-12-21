# 2026-12-21: a stall on the final leg is not a pose scale (rover-bot#149)

Trigger: one run in about 40 of `test_go_home_twin` on the twin, 2026-12-20 (old mast; run `05-fix`, mira
`~/rover-data/analysis/2026-12-20-go-home-receive-time/gh/05-fix`, scripts `leg.py` and `stall.py` there). The run parked 0.78 m from the triangle by the
twin's truth and said "home: parked on the marker, error 0.05 m (finds 5, spread 0 cm)", with its own pose 0.71 m from the origin.

## What happened

From the trace (`leg.py gh 05-fix#0`), the final leg began 0.77 m from the marker, scale x1.00:

- From 1.2 s to about 6 s into the leg the body stood (the truth moved under 3 cm) with the drive at about 0.6, while the pose went on about 0.3 m (and
  its heading with it: a "turning again" at 5.3 s). Why the twin's wheels held is not known; another run held for 3.7 s while exploring.
- `final_servo` (`pi/slam/explorer.hpp`) measures the leg's scale as the marker's range closed over the pose's travel since the leg began. At 6.9 s, moving
  again, a glimpse said 0.66 m: the range had closed 0.11 m over 0.39 m of the pose's travel, a ratio of 0.28. It was clamped to `home_scale_lo` (0.6)
  and taken as the leg's scale, and the leg's end (the travel so far plus the range over the scale) went from 0.96 to 0.39 + 0.66 / 0.6 = 1.49 m (1.47 m
  at the last glimpse).
- On the twin the pose reads its travel about 1.5 times short while the body moves, so the remaining 1.08 m by the pose was about 1.6 m of floor: the body
  drove 0.7 m past the triangle.
- The park's report took its error from the finds' spread and the blind metres only, so it said "parked on the marker" whatever the pose said.

## Changes

1. **A stall is not a scale** (`home_servo_stall_share`, 0.3; 0 = no stall check, a low ratio clamped as before; change 2's restart length holds either way). For each `home_servo_min_m` (0.15 m) of the pose's travel on the final
   leg, the marker's range must close by at least 0.3 of that travel: half of the lowest believable scale, `home_scale_lo` 0.6, with the other half left for
   the glimpses' scatter. If it closes less, the travel was a stall. The stall is counted (`home_leg_stalls`, run.txt `home_run_leg_stalls`) and logged
   ("the marker's range closed X m over Y m of the pose's travel: a stall, not a scale"). The leg's scale goes back to the last one measured over travel that passed
   the check (the one the leg began with, until a stretch passes) and is measured again from that find. The leg's end still follows the latest range (it was right all along: the range is the true distance left). With the
   guard on, a ratio under `home_scale_lo` is not learnt at all; before, it was clamped to `home_scale_lo`.
2. **The stall is handled by the leg, not by a stop.** The rover keeps driving the leg, with the held scale, to the end the range sets. A stop and a fresh
   sighting at that distance (about 0.65 to 0.8 m) would stand at the near edge of where the agreeing finds come from, and the leg's end is already right.
   When the pose's heading wanders during a stall, the code turns again ("turning again"), as before. The leg then starts driving again with the length
   the servo last set; before, it started again with the first sighting's length.
3. **"Parked on the marker" only when the pose agrees** (`home_park_off_m`, 0.15 m; 0 = off). At the park the explorer computes where the pose would be if
   the leg had ended on the marker: the leg's start plus the finds' vector to the marker over the leg's scale. It compares the pose with that point; the
   gap goes to run.txt as `home_run_park_off_m`. If the gap is over 0.15 m (the twin's parking bar), the end text is "home: parked, but the pose is X m from
   where it would be on the marker (leg scale x.., N stalls on the final leg): NOT known to be on it, error E m", and the park error includes the gap.
   It is still a park (END_DONE, `home_phase` parked), because the rover did stop and turn there. It is measured against the scale's own point, not
   against the marker itself: a correct leg with a scale of 1.35 ends with the pose 0.2 m short of the marker by design.
   - Why 0.15 m: over the 42 final legs of the two batches in that directory (`gh`, `gh-batch2`), the pose at the park was within 0.05 m of that point
     on every leg the body drove freely, whatever its true error. By the arithmetic of its trace, the stall run with the guard would have been about 0.3 m off it.
   - The check needs the guard. A stall taken for a scale is just what that scale explains: on the stall run as it was, the gap is 0.01 m.

`tools/run_report.py` shows both numbers in its "Go home" section. The defaults are on, for the real rover too. On the real floor the pose reads about
22 % long, so a leg's scale near 0.8 is believable, and the guard refuses only ratios under 0.6.

## Host test (`pi/slam/test_explorer_home.cpp`, `home_stall_test`)

The stand-in's wheels hold for 4 s, 0.8 m from the marker on the final leg, while the reported pose goes on at the commanded speed (0.39 m). The finds go
on during the hold.

| setting | stalls | leg scale | truth to the marker | end |
|---|---|---|---|---|
| guard and check (the defaults) | 2 | x1.00 | 0.04 m | "parked, but the pose is 0.39 m from where it would be on the marker ... NOT known to be on it, error 0.40 m" |
| neither (guard and check off; the restart length of change 2 still on) | 0 | x0.60 | 0.40 m past | "parked on the marker, error 0.08 m" |
| check alone | 0 | x0.60 | 0.40 m past | "parked on the marker" (the gap is what the wrong scale explains) |

**Fix after review (PR #276's review, same day).** The stall first went back to the scale the leg began with (the run's). A stall late on the leg, after
the finds had learnt the scale, then left the blind part and the park's check on the run's scale. `home_late_stall_test`: a pose 1.5 times short, the
finds' scale learnt, then from 0.9 m the finds read 0.3 m long until the check fires (a false stall), one true find, and no more. Going back to the run's
scale (x1.00), the body ended 0.31 m past the marker and the end said "NOT known to be on it" (0.22 m). Going back to the last scale measured over travel
that passed the check (x1.62), it ended 0.09 m from the marker, "parked on the marker", 0.03 m off the leg's point. `home_servo_stall_share = 0` turns off
the check only: the restart length of change 2 is not part of it (the config comment said otherwise).

In `home_scale_test`, a pose that reads 1.5 times short (servo and fixes' scale) is no stall and still "parked on the marker" (gap under 0.08 m).

## Not covered

- A stall with no finds after it, for example in the blind last 0.6 m, is not seen. The pose's travel then ends the leg short of the marker. Nothing on the
  rover but the camera can tell a stall from travel there: the push stop and the hit check go by the pose, which went on.
- Why the twin's wheels held is not known.
- The twin's pose reading its travel short while the body moves still costs a leg whose scale was not measured (after a stall, the scale is measured
  again only over the next 0.15 m of travel with finds).
- Not yet run on the twin: a batch of `test_go_home_twin` (the 40-run comparison) is owed, in a daytime slot.
