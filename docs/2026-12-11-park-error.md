# 2026-12-11: where Go home's parking error comes from (rover-bot#149)

Trigger: `sim/tests/test_go_home_twin.py` failed once on main with "parked on the marker, error 0.08 m" reported and 0.470 m by the twin's truth.

## The reference is not the cause

The test's start pose is the marker's centre in `lab_2026_12_07_home_mid` (and `_wall`); the rover starts there and the map origin is there. Passing and failing runs differ in what the rover did, not in the reference. The test fails when a run's last leg is wrong, which is a rover effect (below).

## Numbers from the twin's truth (`sim/home_truth_join.py RUN RECORD`)

1. Marker sightings: forward bias about +3.5 cm (the find reads the triangle slightly farther than it is), lateral about 0 cm, spread 3 to 6 cm. Not the cause. The real rover's 0.2 m east bias is NOT reproduced by the twin (lateral about 0 here); it must be a pan zero or camera yaw on the real mount, to be measured on the floor.
2. The fix: moves the pose by 2 to 22 cm per fix in the runs; estimate-minus-truth after a fix is within the sightings' 5 cm. Not the cause.
3. The final leg: the cause. The pose filter reads travel short on the twin at the real camera mount: truth over estimate 1.1 to 1.9, varying run to run (the floor-scale setting 1650 does not hold it within 10 % any more; its effect is noisy). The last 0.6 to 1.2 m is driven by that pose, so a leg driven by the pose over-runs the marker (by 0.1 to 0.5 m) while the rover reports the finds' spread (0.08 m). On the real rover the same scale reads about 22 % long: about 15 cm over a 0.75 m leg, in the other direction.
   Also found: the tape in the picture triggers the "no floor" camera stop and the uncertified-floor rule on legs near the triangle and on the final leg from the staging pose, which ended runs "blocked" or sent the rover round the marker.
4. The reference: see above.

## Changes (each shown over 6 seeds, camera only, 100 s of exploring)

- The final leg is scaled by the pose's travel scale learned from the home fixes (`home_scale`), and servoed on the marker's own range from the glimpses while it drives (`home_servo`): the leg length is re-set from the range left to the triangle.
- Within `home_nofloor_near_m` (1.3 m) of the origin the no-floor stop is off, the floor certificate runs to `home_near_cert_m`, and the tape is not a foot (as on the final leg).
- A fix that moves the frame at the start of the final leg now stands and looks again instead of pivoting (it used up search steps and ended runs "not seen").

## Results (true park error m / heading deg)

Before (earlier camera-only runs): open seeds 1 and 2 BLOCKED at the final leg.
Last batch before the final two edits (`build/pe/i1`, `i2`): open 0.047, 0.130, 0.456 (blocked), 0.123, 0.432, 1.112 (blocked); wall 0.314, 0.228, 0.033, 0.176, 0.087, 0.250.
Final batch (`j1`, `j2`): open 0.382, (seed 2 harness timeout, not a rover result), 0.350 not seen, 0.885 not seen, 0.116, 0.184 blocked; wall 0.112, 0.246, 0.072, 0.132, 0.189, 0.030 (headings 0.2 to 2.4 deg, all seen).

Within 0.15 m: wall 3 of 6, open 1 of 5. The 0.15 m target is NOT met; the open world is noisy (runs vary seed to seed and batch to batch), and its remaining misses are "marker not seen" and blocked ends, not the final leg's scale. What the design can promise in the twin: heading within a few degrees when the marker is seen, position 0.03 to 0.25 m in the wall world.

## After the twin's odometry fix (main 037f100, same seeds, camera only, 100 s of exploring)

Main alone, true park error m (end): open world seeds 1 to 5: 0.724, 0.765, 0.651, 0.665, 0.625, ALL END_BLOCKED (the tape's no-floor stops, 6 to 12 camera stops after Go home began, 0 fixes in four of five runs); wall world seeds 1 to 6: 0.029, 0.219, 0.119, 0.308, 0.210, 0.163 (1 camera stop each; 2 of 6 within 0.15 m).
This branch: open 0.074, 0.146, 0.137, 0.291, 0.191 (3 of 5 within 0.15 m; headings under 1.5 deg; 1 camera stop each; last fix moved the pose by 0.02, none, 0.02, 0.00, 0.08 m); wall 0.176, 0.125, 0.055, 0.128, 0.021, 0.019 (5 of 6; last fix 0.02, 0.02, 0.02, 0.03, 0.11, 0.02 m).
So the branch is still needed: the tape's stops (open world) are not touched by the odometry fix. Target 5 of 6 met in the wall world; 4 of 5 not met in the open world (misses 0.291 and 0.191).
In both misses the rover reports 0.05 m and the pose is 0.04 and 0.25 m ahead of truth along the heading at the park, with the last fix small. In seed 5 the offset (0.19 m along) is already there when the final leg starts, so the leg's driving is not the cause; the map frame carries it from before (a fix that agreed with a biased sighting, or none that took in that frame). Not diagnosed further. The `home_scale` servo is untested without the old odometry artefact: the final leg's est/true path ratio is 1.00 (seed 4) and 0.82 (seed 5), so the scale learning is not over-correcting.

## Owed

- Open-world misses (not seen, blocked) not diagnosed further.
- The real floor: the scale error has the opposite sign there; the servo uses the marker's range so should cope, to be verified. The 0.2 m east bias needs the pan zero / camera yaw measured.
- `docs/slam.md` and `2026-12-10-go-home.md` say 1650 brings legs within 10 %: no longer true.
