# 2026-12-28: the creeping first leg in the twin: no rover shut in any more, but still too many posts hit; not taken (rover-bot#149)

The twin batch declared in [2026-12-28-creep-first-leg.md](2026-12-28-creep-first-leg.md): `slam_start_strip = seen` with `slam_start_creep = on` against main's `declare`. **One bar of five failed (posts). Both settings stay as they were:
`declare`, and the creep off.**

- **The creep does its job.** No go-home attempt of 38 stayed at its start, against 12 of 44 with `seen` alone the day before (p 0.0003). It was begun in 15 attempts, driven to its end in all 15, and each of those attempts drove 1.17 m or more in all. It touched nothing.
- **The post is still hit while exploring:** 4 of 29 attempts, against 8 of 30 with `declare`. The bar was at most 2, at p under 0.05 (it is 0.18).
- **None of the four contacts came in an attempt that crept.** All four were on ordinary legs that passed 0.08 to 0.10 m beside the post.
- **Nothing was lost:** home in 20 of 20 runs against 19 of 20, coverage 1.06 of `declare`.
- **Since:** the clearance from unknown cells proposed under "What follows" was judged by replay and not built, and the planner does keep one: [2026-12-29-start-clearance.md](2026-12-29-start-clearance.md).

## The batch

mira `~/rover-data/analysis/2026-12-29-first-leg-batch/` (`DECLARED.txt`, written before any run; `first-leg-result.txt`; `first-leg-verbose.txt`; `post-cells.json`; `raw/`). Main d0292e7, one build, the arms differing only by the settings:
**D** `slam_start_strip = declare`, `slam_start_creep = off`; **C** `seen`, `on`. Old mast, `slam_range_sensor = none`, `slam_body_half_mm` 83, seed = run index, two lanes side by side, 12:31 to 15:45. All 60 planned runs ran and none was left out.
In both arms the floor was learned with `slam_start_learn = patch`, the default of that build.

| bar | D | C | |
|---|---|---|---|
| B1 go-home attempts that drove under 0.30 m (C at most 4, p under 0.05 against 12 of 44, at most D plus 3) | 3 of 42 | 0 of 38 | **passes**, p 0.0003 |
| B2 attempts with a contact with the post while exploring (C at most 2, fewer than D at p under 0.05) | 8 of 30 | 4 of 29 | **fails**, p 0.18 |
| B3 go-home runs home at any attempt (C at least D less one) | 19 of 20 | 20 of 20 | passes |
| B4 explore coverage, mean of both worlds (C at least 0.95 of D) | 0.483 | 0.514 | passes, 1.06 |
| B5 the creep is safe: no run ended pinned or tilted after one, none faster than 0.13 m/s in a contact, at most 3 a run | | none, no contact in a creep, at most 1 | passes |

The declaration calls the result undecided only with C at 1 or 2, so this is a fail. It is not evidence that `seen` with the creep is as bad as `declare`.

## Arm C's contacts while exploring

| attempt | the leg's line beside the post's middle | the post's four cells at the contact |
|---|---|---|
| gpost 08, second attempt | 0.089 m | 2 free, 2 unknown |
| gpost 12, first | 0.081 m | 4 unknown |
| gpost 13, second | 0.096 m | 1 free, 3 unknown |
| gpost 14, first | 0.097 m | 2 free, 2 unknown |

- **`seen` still keeps the leg from pointing at the post:** arm D's eight were 0.015 to 0.101 m beside it, five of them under 0.06 m, and the post's cells were all free in six.
- **The body's width does not excuse these four.** The twin touches within 0.12 m and the real body (165 mm) within 0.103 m, so on these lines the real rover would have touched too, by 6 to 22 mm.
- **The planner keeps its 0.10 m from what it knows is occupied.** In all four, some or all of the post's cells were unknown, and unknown ground beside a leg costs it nothing. That fits the lines, and is not proven: no run was made with another rule.

## Also seen

- `declare` shut the rover in as well: 3 of 42 attempts, in two runs. Two of the three stood within 0.02 m of the start and ended "already home". One of the two runs is the one of arm D that did not get home.
- In one run of arm D the rover parked facing 120 degrees wrong: [2026-12-28-park-a-third-off.md](2026-12-28-park-a-third-off.md).

## What follows

1. `slam_start_strip` stays `declare` and `slam_start_creep` stays off.
2. The next thing to try, by replay first: with `seen`, a leg near the start keeps the body's clearance from the cells the start left unknown as well, not only from occupied ones. The recordings of these 60 runs say whether the four legs would have been refused, and how many
   others with them. The danger is the shut-in again; the creep is there for that.
3. The new head's strip ends 0.30 m from the lens instead of 0.565 m. Both the fault and its price should be smaller there. Not measured.
