# 2026-12-27: `slam_start_strip = seen` in the twin: fewer posts hit, and too often no start at all; not taken (rover-bot#149, #44)

[2026-12-27-thin-posts.md](2026-12-27-thin-posts.md) found that the map calls the blind strip in front of the lens free at the start, whatever stands in it, and proposed `slam_start_strip = seen`:
only what the picture looked over is free. This is the twin batch it planned. **The default stays `declare`.**

- **`seen` does what it was written for while exploring, and not enough overall.** Attempts with a post contact: 4 of 31 against 10 of 30. The bar was at most 2, at p under 0.05.
- **It shuts the rover in.** 12 of 44 go-home attempts never left their start, against 1 of 42 (p 0.001). Four of the 20 runs did not get home at any attempt, against none.
- **Why:** the unknown patch lies where the rover stands and cannot see. It looks at each frontier from the spot, settles none, gives them all up and ends the run. Looking more from the same place
  does not help: these attempts already looked 7 to 12 times.

## The batch

mira `~/rover-data/analysis/2026-12-27-strip-batch/` (`DECLARED.txt`, written before any run; `strip-result.txt`; `shut-in.txt`; `raw/`). Main 865dd88, one build, the arms differing only by the setting:
**D** `declare`, **S** `seen`. Old mast, `slam_range_sensor = none`, `slam_body_half_mm` 83, seed = run index, two lanes side by side, 08:15 to 11:27. All 60 planned runs ran, none was left out.

| bar | D | S | |
|---|---|---|---|
| P1 go-home attempts with a contact with the post (S at most 2, one-sided p under 0.05) | 10 of 30 | 4 of 31 | **fails**, p 0.055 |
| P2 go-home runs that got home at any attempt (S at least D less one) | 20 of 20 | 16 of 20 | **fails** |
| P3 explore coverage, mean of both worlds (S at least 0.95 of D) | 0.517 | 0.508 | passes, 0.98 |
| P4 runs that drove under 0.30 m in all (S at most D plus one) | 0 | 1 | passes |

P4 passes only because a failed attempt is made again. The declaration named that weakness before the batch and asked for the attempts' count beside it: 1 of 42 against 12 of 44.
Of the attempts that did move 0.30 m or more, 10 of 29 met the post with `declare` and 4 of 22 with `seen` (p 0.17), so part of the difference in P1 is a rover that stayed where it was.

## Where the contacts were

| | D (10 attempts) | S (4 attempts) |
|---|---|---|
| first contact while exploring | 10 | 1 |
| first contact on the way home | 0 | 3 |
| the post's four cells at the contact | all four free in 9, three in 1 | none free to two free |
| the post's middle beside the leg's line | 0.00 to 0.10 m | 0.035, 0.100, 0.104, 0.134 m |

- **While exploring, the strip's fault is what `seen` cures:** 1 of 31 attempts against 10 of 30 (p 0.002; among the attempts that moved 1 of 22 against 10 of 29, p 0.01). This split was made after the
  results were read, so it says where to look and decides nothing.
- **The three on the way home are not the strip's.** The rover drove the straight leg to its staging pose 0.10 to 0.13 m beside the post. The twin's chassis is 0.10 m in radius and the post 0.02 m,
  and the planner keeps 83 mm (the real rover's half-width), so such a leg can touch. The pose then read 0.82 to 0.83 m from the marker with the body 0.34 to 0.39 m from its start, and the marker was not found: these are three of the five "not seen" ends of S.
  For those three the cells come from a replay of the second recording with an empty map, so they do not say what the planner's map held.

## Why it did not leave

| first exploring run, per attempt | S, stayed (12) | S, moved (32) | D, moved (41) |
|---|---|---|---|
| looks at a frontier, median (range) | 8 (7 to 12) | 5 (4 to 10) | 4 (1 to 6) |
| frontiers the camera could not settle | 8 | 4 | 3 |
| legs asked | 1.5 | 7 | 8 |

Nine of the 12 ended with "open floor the camera could not certify", three with the time limit. The few legs asked were stopped by the camera before the wheels turned, for "something at or inside the blind
strip". D's one attempt that stayed looks the same (9 looks, 8 given up). It happened in the world without a post as well (3 of 13 attempts of `glab`), so it is the price of the rule, not caution about a post.

The replays had shown a fifth less floor at the start and 4 of 56 real starts nearly shut in. The twin's rate, 27 %, is worse: a replay follows a rover that drove, and cannot show one that never does.

The exploring runs from the lab's two usual starts lost nothing (coverage 0.98, no run short), so the cost depends on what is round the start. The go-home test starts at (-1.1, 0) in a small box.

## What follows

1. `slam_start_strip` stays `declare`; `seen` stays as a setting. The host test holds both.
2. By the declaration a setting that is right and too dear asks for more looking at the start. The logs say that looking from the spot is used up. What is missing is **moving a little**: the declared strip stops mattering
   once the rover has moved 0.15 m, because the floor ahead has then been seen from farther back. A first leg that creeps 0.15 to 0.20 m over ground `seen` leaves unknown, in the direction with the most floor beyond it,
   and stops on a push, would touch a post slowly instead of driving into it. The seam's creeping probe (`seam_probe.hpp`) is the nearest thing built. Not designed, not tried.
3. The legs that pass 0.10 to 0.13 m from a post are a question of the body's half-width in the twin (chassis 100 mm, planner 83 mm), for either setting.
4. On the new head the strip ends 0.30 m from the lens instead of 0.565 m, so both the fault and the price should be smaller. Nothing here measured that: the batch is the old mast's.
