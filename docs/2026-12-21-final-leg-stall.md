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

## On the twin, 2026-12-21 (daytime batch)

Mira `~/rover-data/analysis/2026-12-21-final-leg-stall/` (RECORD.md, the scripts, the per-run extracts). `test_go_home_twin`, old mast, each run in its
own network namespace under `sim-slot`, each exploring run recorded (`slam_record_dir`, the deployed setting) for its run.txt.

**40 runs on main (146235d).** 39 passed; one failed both tries on "the marker was not seen" (parked 0.07 and 0.11 m from the triangle by the truth,
on the pose alone). No final leg's wheels held (the truth, `stall.py`'s test: 1.5 s commanded over 0.2 with the body moving under 3 cm), none while
exploring either; `home_run_leg_stalls` was 0 on every run and no end said "NOT known to be on it". The 39 parks on the marker: `home_run_park_off_m`
median 0.038 m, largest 0.094 m (none over 0.15 m); the truth from the triangle's centroid median 0.117 m, mean 0.126, largest 0.280 (8 over 0.2 m);
3 of them 0.16 to 0.23 m past the centroid along the leg (a free leg's scale, not a stall). The 2026-12-20 batch's arms: median 0.094 and 0.087 m
(permutation p 0.28 and 0.35 on the median: no difference shown).

**A forced hold.** With no stall to judge, the twin was made to hold: a `sitecustomize` hook in the analysis directory (no change to the twin) pins the
body's place (it may still turn and shake) for 4.4 s once it is within 0.80 m of the triangle on a final leg, the wheels driven, as 05-fix's body
stood on 2026-12-20. On main, 12 runs: every held final leg (11) counted its stalls (2 or 3) and ended "NOT known to be on it", none "parked on the
marker"; but 6 of the 11 ended 0.18 to 0.33 m past the centroid. The cause is not the explorer. During the hold the filter's wheel gains fell to the
bottom of their band (0.07 to 0.12 before, 0.061 after, on all 13 held legs): the front end never said "nothing moved" (the body shook) and the gyro read
the shake, so no fit counted as rest (STUCK, which keeps the gains, never rose); the sonar's range-rate (no closing) and the floor's fits that read
about none were used as forward measurements and taught the gains zero grip. After the hold the pose read its travel 1.05 to 1.33 times short
(05-fix on 2026-12-20: about 1.6), and the blind part, driven on the scale measured before the hold, ran long. Separately, the stall check restarts
the scale's measure at the stall's find, while the body is still held: on one run the next scale, x0.66, was measured over 0.16 m of the pose's
travel of which 0.05 m was the stall's.

**Fixes** (branch `day/149-stall-gains`):

4. **A stall STUCK does not see holds the gains** (`gain_stall_share` 0.3, `gain_stall_frames` 6, `gain_stall_window_s` 1.5, `gain_stall_min_m`
   0.04). Over the last six frames with a forward measurement used (within 1.5 s), the measurements read under 0.3 of the motor model's travel: the
   gains do not learn, and what those six frames taught is undone. The hold ends when they read over 0.45 of it. A grip inside the gains' band (1.45
   either way of the prior) reads at 0.48 of the model at the least, so no grip the band allows is refused.
5. **The sonar teaches the gains only when that window can judge** (it holds 0.04 m of the model's travel or more). On the held body the sonar was
   used in bursts of two or three frames about two seconds apart, each frame moving the gains by their step limit (0.103 to 0.067 in two bursts), and
   a burst is too short for the window to judge. Driving at a surface it is used frame after frame and teaches them as before. (A first try that
   stopped the sonar teaching the gains at all left the twin's gains, which only the sonar taught while exploring, never learnt: their sd and the
   pose's grew, the pose read UNCERTAIN in most runs (38 times in 25 go-home runs against 4 in 86 on main), and the gate's `test_home_trail_twin`
   lost the pose. `OdomConfig::sonar_gains` false still does that.)
6. **After a stall, the scale is measured from where the range closes again** (`final_servo`): while the range has closed by less than
   `home_servo_stall_share` of the pose's travel since the find the measure begins at, that find moves on to the latest one.

Host tests: `test_odometry` `test_a_stall_the_camera_does_not_call_rest_does_not_teach_the_gains` (the held plant with the sonar every frame, the
shaking fits, and the sonar in bursts: the gains fall 31, 32 and 31 % as the filter was, 0 % now; without rule 5 the bursts still take 31 %; the
sonar alone driving at a surface still teaches them; a floor at 0.6 of the prior is still learnt and never held); `test_explorer_home`
`home_stall_tail_test` (a hold from 0.95 m of 3.25 and 4.75 s: before, x0.77, 0.16 m past the marker, and the 3.25 s one said "parked on the marker"
with the gap 0.13 m; now x0.99 and x1.00, 0.05 and 0.07 m from it, "NOT known to be on it").

On the twin with the fixes, forced hold, 8 runs: all 7 held legs with the marker's finds counted (2 to 4 stalls) and said "NOT known to be on it",
none "parked on the marker"; 1 of 7 past the centroid by more than 0.15 m (0.17 m, its scale x0.82); the truth median 0.128 m (main's forced hold
0.179 over its 11), largest 0.197; along the leg median 0.09 m short (main's 0.18 m past). The gains held through 7 of the 9 holds (03 and 05 lost
0.013, one step each). Two holds fell on a leg with no finds (the marker never seen on it): not counted, both ended short (0.25 and 0.26 m), said
"the marker was not seen". With the first try's build (the sonar teaching nothing), 12 runs: 1 of 11 past.

With the fixes and no hold, 8 runs: all passed; no hold, no stall counted; `home_run_park_off_m` median 0.055 m, largest 0.130 m; the truth median
0.110 m (main 0.117), largest 0.248; none past the centroid by more than 0.15 m. The gains' sd at the end of exploring 0.054 (main 0.054), the
pose's sd 428 mm (main 410); the pose read UNCERTAIN twice in 16 go-home runs. `test_home_trail_twin` passed twice (and three times on main).

A held run of the first try (09) and one of main's (08) parked short of the marker's sight and then, "the marker was not seen", drove to the map's
origin by the pose and ended 0.27 and 0.34 m past; main's free batch had that end once with no hold (18, 0.34 m). That end says it parked by the pose
(its sd about 0.2 m), not on the marker.

## Not covered

- A stall with no finds after it, for example in the blind last 0.6 m, is not seen. The pose's travel then ends the leg short of the marker. Nothing on the
  rover but the camera can tell a stall from travel there: the push stop and the hit check go by the pose, which went on.
- Why the twin's wheels held on 2026-12-20 is not known; 40 runs on 2026-12-21 had no hold at all. The forced hold is a stand-in for it.
- The marker-not-seen end parks by the pose alone and can end 0.3 m past the triangle (with or without a hold); it does not claim the marker.
- A leg whose scale was measured before a stall keeps it for the blind part; the pose's scale on the twin moves along a leg by itself (0.8 to 1.4).
- On the real rover the sonar is gone (2026-12-07) and the time-of-flight sensor is no forward measurement, so rule 5 changes nothing there; rule 4
  acts on the floor's fits, whose real scatter is up to 25 mm a frame on the carpet. It was checked against the real floor's recordings the next day, and so
  was the stall in the blind part ([2026-12-22-stall-window-real.md](2026-12-22-stall-window-real.md)).
