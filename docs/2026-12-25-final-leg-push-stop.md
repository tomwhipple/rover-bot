# 2026-12-25: a push stop on the final leg blocked its own second try (rover-bot#149)

**The fault.** The wheels hold for a moment on the final leg. The pose stands, the push stop fires, backs the rover off and marks the way ahead as an obstacle found by contact.
The camera can never lift such a mark. The second try is then refused by the map within 0.1 s, unless the mark lies within 0.35 m of the marker (`home_tri_m`), and the run ends "no way onto the home
marker" 0.5 to 1.0 m from home. It showed in the pilot of `2026-12-25-held-legs-batch.md`, on the new head's twin, where the pose stands in a hold as the real rover's does.

**The change.** `home_push_again` (on): the first push stop on a final leg of a go-home run stops, backs off and counts as before, but holds its mark back, so the second try is driven. A second
one marks and ends the run. The mark is made after all if the back-off is not known to have freed the rover (pinned, cut short by LOST, the run ends). Tilt stops, hits, camera
stops and every push stop off the final leg mark at once, as before.

**The batch** (bars written down before the first run; mira `~/rover-data/analysis/2026-12-25-push-again/`): the new head's go-home test, `slam_range_sensor = none`, seeds equal, side by side, 24 runs an arm:
10 with the wheels held 4.4 s from 0.65 m, 8 from 0.50 m, 6 free.

| | off | on | |
|---|---|---|---|
| runs passed (the test gives each two tries) | 14 of 24 | 24 of 24 | |
| attempts with a push stop on a final leg that gave up | 32 of 32 | 1 of 20 | p < 0.0001 |
| held attempts over 0.15 m from the marker (truth) | 34 of 45 | 3 of 27 | p < 0.0001 |
| median park error, held from 0.65 m; from 0.50 m | 0.92 m; 0.77 m | 0.05 m; 0.04 m | |
| more than two push stops, or "stuck too often" | | none | |
| free runs failed; median park error | 0 of 6; 0.056 m | 0 of 6; 0.055 m | |

**A lasting obstacle the camera does not see** was not in the batch. The host test has it (`home_push_again_test`): the second push stop marks, the run ends, the obstacle is not passed. The
cost of the switch is one more push against it, at the push stop's own level and time.

**The three that still missed**
- far-B/03#0 and far-B/10#0: a home fix moved the map's frame before a final leg was driven (0 and 0.02 m of it), and that leg still used up one of the two tries (`home_final_tries`). Fixed
  the same day: a leg ended that way within 0.05 m (`home_final_driven_m`) gives its try back, at most 3 times a run. Host test `home_given_back_test`; no twin run has shown
  these two parking.
- long-B/08#0: the map refused the leg at its start, the search saw nothing, and the rover parked by its pose, 0.28 m off.

**Not known.** How often the real rover's final leg meets a push stop: none of its recorded final legs ended in one, but all are of the old head, and there are few.
