# A lost pose is found again without a restart (rover-bot#46, 2026-12-10)

On the afternoon of 2026-12-10 the pose passed the hard drift limit after 60 microcontroller restarts and two long hand drives. Explore was
refused ("the pose is lost") and the only way out was restarting `roverslam`, which began a new map. This is the way out that keeps the map.

## What a person can say, and what it does

All three are `MAP_COMMAND_CONFIRM_POSE` (`maprun confirm-pose [--at-home]`, the Map tab's "Confirm position" with its "on the home marker"
tick, shown while the pose is unverified or LOST). Refused while a run is on, and refused with "the rover is moving" unless the pose has
been still (|v| under 2 cm/s, |w| under 0.05 rad/s) and fresh. Logged with who sent it.

| Word | Pose filter (`PoseFix`) | Map frame | Why that covariance |
|---|---|---|---|
| confirm-pose, pose LOST | covariance set to sd 0.6 m, 0.3 rad; correlations with the other states cleared; the mean is untouched | not moved | nobody measured it: UNCERTAIN (soft limit 0.5 m, 0.25 rad), not LOST, so a run revisits before it trusts the map |
| confirm-pose --at-home (a map whose origin is the home marker) | sd 0.05 m, 5 deg | moved by the rigid transform that takes the pose now to (0, 0, 0): heading +x | the same hand placement as `load --at-home`; below both limits |
| an applied home fix (existing) | its rows, as before; if the pose is still LOST after them: the larger sds are brought to max(2 sigma, 0.1 m) and 0.3 rad | moved by the fix, as before | the position is measured; the heading may not have been (the gyro's sd was small, the row skipped) |

The filter's own mean is never moved (the frame carries the move: `docs/2026-12-08-pose-corrections.md`), so there is no discontinuity
in the speed, gains or bias. A map that did not begin on the marker refuses `--at-home` and says so.

## What happens to cells drawn while the pose was LOST

None are drawn: the mapper drops every reading while the pose is LOST (`skip_lost` in the map's skipped counts, in the status line) and the
declaration logs how many it dropped, e.g. `... 412 readings were dropped while the pose was LOST (nothing is drawn while it is)`. The
cells that were drawn on the way there, while the pose was UNCERTAIN (sd over 0.5 m), are smeared (the beams are widened by the sd) and stay
where they were drawn: a shifted frame does not move them. The stations made while the pose drifted keep their (drifted) poses; the graph
corrector, when it has the stations to do it, pulls them in at the next station.

## Tests

* `test_odometry`: a declared pose clears LOST (the state exactly as it was, the variances the declared ones, no correlations); a hand
  placement on the marker is neither LOST nor UNCERTAIN; a measured fix that leaves the heading LOST gets the floor, and one that clears
  LOST itself is not touched by it.
* `test_map_anchor`: the worker's `declare_pose(at_home)` moves the frame so that the pose and the shared frame's carried filter pose are the
  origin, and does not call the observer's own fix.
* `test_home_fix`: an applied home fix carries the floor; watch mode posts nothing.
* `test_explore_service`: a LOST pose refuses Explore and says how to go on; the word clears it (declared once, by whom); a moving rover, a
  run on, and `--at-home` on a map that is not a marker map are refused and declare nothing; unverified but not lost: the filter is not
  touched.
* twin (`sim/tests/test_continue_map.py`): the rover turned 40 degrees by roverd while `roverslam` was down starts a NEW map with the reason
  ("the views differ: tight bound: 3 matches of 408/324 features, 1 agree (33 %), the view moved 35.79 deg ... roverd relayed commands since
  the save"), the old map stays as saved, exit 75; and an Explore from the console is accepted straight after a restart on the same spot
  (62 matches, 58 agree, 0.02 deg).
* robo-control: `confirm_pose(at_home)`, `maprun confirm-pose --at-home`, the Map tab's tick.

## Not done

* A twin run of the whole loop (lose the pose, confirm it standing still, explore on): losing the pose in the twin takes a drifting twin
  (wheel mismatch for minutes); the pieces are covered by the unit tests above.
* The learnt floor model's persistence (`feat/123-floor-model` changes the model itself first).
