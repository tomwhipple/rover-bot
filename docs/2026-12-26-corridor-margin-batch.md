# 2026-12-26: the leg check's clearance beside the body, judged on the twin: not taken (rover-bot#149)

`slam_explore_corridor_margin_mm` (PR #302, branch `fix/149-corridor-margin` at a33b247) makes the map's check of a leg look across the body's width plus a
margin, and asks it of the final leg before it is begun (`2026-12-24-gains-and-corridor.md`, Q2). A twin batch compared 40 mm with 0 (off).
**It is not taken: two of the three bars failed.** The PR is closed; the code stays on its branch, not on main. The contacts it was meant to prevent happen
because the camera does not see a thin post, so the map never holds it. A wider check of the map cannot help there.

Data, scripts and the declared bars: mira `~/rover-data/analysis/2026-12-26-corridor-batch/` (`DECLARED.txt`, `corridor-result.txt`,
`contact-geometry-result.txt`, `raw/`).

## What ran

Old mast, `slam_range_sensor = none` (the real rover's camera-only path), one build for both arms, seed = run index, 36 runs an arm: go home in the lab world
(8), in the wall world (8) and in the lab world with one post (10); exploring for 420 simulated s in the two worlds (5 each).

**A change made before any run.** The plan had a scripted start under the armchair (the pose of the one contact of 2026-12-20). The pilot never left the marker: camera-only, the
rover will not drive toward the armchair ("no floor in the picture"), and in none of the 112 camera-only attempts of 2026-12-25 did it get south of y = -0.6 m. The run
of 2026-12-20 had the sonar. That kind was replaced by a post 4 cm square and 0.28 m tall, 0.45 m from the marker at bearing 195 degrees, beside where about a
quarter of the recorded final legs pass.

## Result

| bar | A (0) | B (40 mm) | |
|---|---|---|---|
| C1 go-home runs home at the first attempt | 16 of 26 | 17 of 26 | |
| C1 ... at any attempt (B no fewer) | 25 of 26 | 24 of 26 | **fails** |
| C2 chassis contacts in B (none allowed) | 11 | 24 | **fails** |
| C3 explore coverage (B at least 0.95 of A) | 0.514 | 0.519 | passes |
| legs abandoned because of the map, go home and explore | 18 | 57 | (not a bar) |

- C1 fails by one run, which chance alone does often (the declaration said about two times in five). C2 is the bar that decides.
- Every contact was in the post world, and all but one with the post. Attempts with a contact: A 5 of 23, B 9 of 21 (one-sided Fisher p 0.07). So the margin did not prevent
  contacts; whether it makes them more frequent is not shown.
- The margin refused a final leg in one attempt of 56 (twice, and the run ended "no way onto the home marker").
- One of the 35 contacts was on a final leg (B, 03#1).
- Many attempts were short of the CPU by `sim/starved.py`'s count (A 35 of 51, B 34 of 56), about as in 2026-12-25's batch (64 of 112). It counts equally against both arms.

## Why the rover meets the post

`contact_geometry.py`: the first contact of each of the 14 attempts that had one.
- The pose was right: 0.01 to 0.03 m from the truth in all 14.
- The rover was driving forward in all 14; 13 were in the exploring run, before going home.
- The camera reported the nearest foot at 128 to 158 cm in 11 of them and none at all in 3, with the post touching the body.

(Corrected 2026-12-27, `2026-12-27-thin-posts.md`: the follower does not run past the post. Its foot was never in the picture; it stood in the start's blind strip, which the map declares free.)

So the camera's floor boundary ran past the post. With 40 mm the check would refuse a leg whose corridor holds an occupied cell, and in B the legs into the post were
driven, which fits the post not being in the map (the map itself was not examined). `2026-12-06-floor-follower.md` names
thin dark objects on dark carpet as the follower's blind spot; this post is wood-coloured on a pale carpet, so the blind spot is wider than that. Why the follower
runs past it was not looked into. The later contacts of an attempt were mostly turns against the post by a rover already touching it.

## What follows

- **For the real rover:** camera-only, expect it to bump thin posts such as chair and table legs while exploring. On the twin the push stop noticed in only 2 of
  the 14 attempts with a contact. How often it happens on the real floor is open: this is the twin's post, wood-coloured on the twin's carpet.
- **What could help** is something that sees the post: the time-of-flight sensor on the pan head (#143, #226), or a check in the floor follower for narrow upright things.
  This batch's post world (`world/day302_home_post.xml` with the data) is a ready test for either; arm A's 5 of 23 attempts is the number to beat.
- The margin is worth another look once posts reach the map.
