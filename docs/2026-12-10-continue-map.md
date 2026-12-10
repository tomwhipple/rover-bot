# A restart keeps the map (rover-bot#46, 2026-12-10)

**Problem.** `make deploy` (and any restart of roverslam) began a new map at the rover's pose, so the owner's map vanished from the
console ("why did the map reset???"). A map continued by hand (`--continue-map`, the console's `load`) could not be explored: every
Explore and Go home was refused as `map_unverified`, since nothing checked where the rover was.

**What was built.** The start rule in [slam.md](slam.md) ("The start rule"): continue the newest cleanly saved map when the first frame at
rest agrees with the frame saved with it, else begin a new map and say why; the same check on a load; the operator's word
(`confirm-pose`, the Map tab's *Confirm position*) and a home fix end "unverified"; `load NAME --at-home`; `make deploy` ends with how the
mapper started. This record holds the numbers the bounds were chosen from.

## The comparison

Two frames taken at rest with the head at the same pan are compared by what the rover could do between them. If it has not moved, a
feature seen in both frames is the same ray in the world, so every match's ray in the second frame is the ray of the first turned by one
small rotation (the camera and the head's pan error, a fraction of a degree). If the rover has been moved, the matches disagree (nearby
things shift by parallax, far ones by the turn) and the biggest agreeing group is small or far from zero.

For each match, the two pixels become rays (`geom::ray_from_pixel`, with the head's pan, tilt, roll of the mount); the **consensus shift**
is the displacement (azimuth, elevation, degrees) that the most matches agree on within `tol` (each match's shift tried as the centre, then
the mean of its members, twice). Measured: the matches (ORB 500 features, the station matcher's descriptor matching), the agreeing
ones, their share of the matches, the size of the consensus shift and the spread of the agreeing ones. The code is `pi/slam/rest_check.hpp`; the tool
`slam-rest-check cmp A.jpg PAN_A B.jpg PAN_B [normal|tight]` runs it on two JPEG files and `slam-rest-check scan|cut` pulls frames out of a
recording. The frames below are in `pi/slam/testdata/rest-check/` and `test_rest_check` asserts the verdicts.

The bounds (`RestCheckParams`):

| | matches | agreeing within | agreeing share | agreeing count | shift of the consensus |
|---|---|---|---|---|---|
| normal (roverd's evidence: ran on, no command relayed) | >= 25 | 1.0 deg | >= 40 % | >= 20 | <= 1.5 deg |
| tight (no such evidence: roverd or the Pi restarted) | >= 25 | 0.7 deg | >= 50 % | >= 30 | <= 0.8 deg |

The head must be within 20 degrees of the saved pan for a comparison at all, and steady (within 0.5 degree over 0.3 s). The tight bound is
the frame alone: a rover pushed a few centimetres without any move of its wheels is only seen by parallax, so the evidence-free case wants
a closer agreement; with the evidence the motors are known not to have driven it, so only a hand could have moved it, and a hand moves it
by more than a degree of view or by a visible change of parallax.

## Numbers from the real frames

All from `~/rover-data/recordings/` (read only), the head at pan 0, `slam-rest-check cmp`, the normal bound. "Pose" is the filter's, at the
frame.

| case | frames (recording, t) | matches | agree | share | shift | verdict |
|---|---|---|---|---|---|---|
| same place, 9.6 s apart | 20261210-184219 t 117.31 s and 126.91 s (pose x 2.11 y 0.58, heading 14 deg) | 283 | 282 | 100 % | 0.11 deg | agree |
| same place, 15 s apart | 20261210-182507 t 3.10 s and 18.43 s | 429 | 429 | 100 % | 0.01 deg | agree |
| moved 0.17 m, turned 20.5 deg | 20261210-182507 t 302.91 s to 318.90 s | 93 | 47 | 51 % | 23.2 deg | differ (shift over 1.5 deg) |
| moved 0.34 m, turned 9 deg | 20261210-182507 t 259.18 s to 243.19 s | 63 | 20 | 32 % | 11.95 deg | differ (share under 40 %) |
| a turn of 18 to 40 deg on the spot | 20261210-182507 / -184219, three pairs | 3 to 14 | | | 19 to 40 deg | differ (too few matches) |
| changed exposure: x0.55 | the second frame of the "same place" (b) pair | 419 | 418 | 100 % | 0.01 deg | agree |
| changed exposure: x1.5 and -20 | likewise | 225 | 225 | 100 % | 0.02 deg | agree |
| a person: a quarter of the width, 80 % of the height, hidden | likewise | 159 | 156 | 98 % | 0.01 deg | agree |
| the view 90 % hidden | likewise | 6 | 2 | 33 % | | differ (too few matches): a new map, not a guess |
| the same picture claimed at a pan 4 deg off | b0 and b2 | | | | 4 deg | differ |

The exposure changes and the hidden parts are made on the grey image in `test_rest_check.cpp` (a gain and offset; a flat box). Every case
gives the same verdict under the tight bound (`test_rest_check` runs both).

**Reading the table.** The separation is wide: places that are the same agree to a tenth of a degree with every match; the moves seen are
over 10 degrees of shift or under a third of the matches. The bounds sit in the empty middle, with room to spare on both sides, and
the cost of a false "differ" is a new map (the old one stays on disk and `load` brings it back), not a lost map, while a false "agree"
would draw into the map at the wrong place, which is why a view that is mostly hidden is a "differ".

**Where it cannot decide.** A rover moved by a hand a few centimetres, straight, in an empty hall of far walls, changes the view by less
than the bound: the check cannot tell it from not moved. That is the limit of any single camera at rest; roverd's evidence (no motor
command since the save, the same Pi boot) and the operator's own deploy habits are what make it unlikely, and the home marker's fix or
the corrector's matching at the next stations measure the pose anyway.

## What roverd's evidence is, and the two bounds

roverd already publishes it, so no counter was added: every `State` has `header.seq` (per publisher, rising from 1 at roverd's start),
`header.synced`, `header.source_time_ns`, and `last_intent_seq` (the commands relayed so far). The rest record holds them at the save.
At the start, roverd ran on and relayed nothing when: the Pi's `boot_id` is the same, `last_intent_seq` is unchanged, State's count has
grown as much as State's rate over the time since the save says (a roverd that restarted counts from 1, behind by its uptime), and the
clock is synchronised. Then the motors did not move the rover between the shutdown and the start, and the normal bound applies. Otherwise
the tight bound. If a `Drive` was relayed in the gap the evidence is "motors may have driven": the tight bound again, and the frame alone
decides.

## Time

Host (this machine, `-O2`): ORB of a frame 4 to 6 ms, matching and the decision 1 ms. The Pi's ORB at 500 features is 10 to 27
ms a keyframe ([2026-12-08-pose-corrections.md](2026-12-08-pose-corrections.md)); two of them, two decodes and the match come to well
under 0.2 s. The check starts when the first frame at rest is steady (the head settles in a second or two) and is tried every 0.4 s, at
most three differing frames, so the start's cost to the *continuing* is the wait for a still frame, not compute. The Pi was not reached for
this record (it is in use); the Pi number is the documented keyframe timing, not a measurement of this check.

## Cross-checks and refusals

* A start that is not `verified` mode (`new`, `continue`, a `load`) never drops a map on a differing view: a load goes on unverified.
* The rest record is only written when the pose is trusted (a new map, or a continued map that was verified), so a continued guess never
  becomes the evidence for the next start. A record for another revision than the one loaded is refused.
* A failed check under `verified` writes `.start-new` with the reason and ends roverslam (exit 75) without saving the polluted map: the
  map on disk is as it was at the shutdown, and `load NAME` can bring it back (with `--at-home` if the rover is on the marker).
