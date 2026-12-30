# 2026-12-29: a thin post at the start, with the head the rover wears: hit at 0.30 m, nearly never at 0.45 m; `seen` does not cure it, and had a fault of its own (rover-bot#149)

Every measurement of the start's blind strip so far was the old mast's. This is the twin batch with the new head (camera 0.119 m up, level; its picture meets the floor 0.417 m from the axle), and two follow-ups.
**`slam_start_strip` stays `declare` and `slam_start_creep` stays off. The item stays open for things nearer than the picture reaches.**

- **A post 0.45 m from the start is close to solved by the new head:** 3 contacts in 88 runs (true rate under 8.6 %, 95 % one-sided). The old mast hit it in 5 of 24.
- **A post 0.30 m from the start is hit in 17 of 64 runs** with main's settings. In all 17 the start rule had called the post's cells free. In 12 of the 17 the leg passed under 0.103 m from the post's middle, so the real body (half-width 83 mm) would have touched too.
- **`seen` with the creep failed there:** 25 of 64, all with the post at bearing 25 degrees (25 of 32) and none at 250 degrees (0 of 32).
- **A fault in `seen` made it worse, and is fixed here.** Unseen ground within 0.25 m of the axle keeps the old rule, and that circle travelled with the rover over its first 0.15 m. In all 25 contacts the post's cell was unknown at the start and free later.
- **The fix is not enough:** 24 of 64. The cell now stays unknown in all 24, and the leg passes 0.073 to 0.099 m beside the post instead of 0.037 to 0.114 m. What is left is a graze: the planner keeps 83 mm from the middle of an unknown cell, and that does not cover the half of the thing in it.

## The batch

mira `~/rover-data/analysis/2026-12-29-new-head-post/` (`DECLARED.txt`, written before any run; `new-head-post-result.txt`; `contact-cells.json`; `raw/main`). Main 82f67ed, one build, main's settings in every arm: `slam_start_strip = declare`, `slam_start_creep = off`,
`slam_start_learn = floor`, `slam_body_half_mm` 83, `slam_range_sensor = none`. A run explores for 100 simulated s from the triangle and ends. Two lanes, 08:16 to 11:23. All 220 planned runs ran, none was cut or left out.

| arm | head | the post | runs with a contact | |
|---|---|---|---|---|
| N45 | new | 0.45 m, bearing 25 / 250 degrees | 0 of 44 / 3 of 44 | **near zero** (at most 3 of 88) |
| N30 | new | 0.30 m, bearing 25 / 250 degrees | 13 of 32 / 4 of 32 | **hit** (at least 6 of 64) |
| O45 | old | 0.45 m, bearing 195 degrees | 5 of 24 | the control passes (at least 3) |
| O30 | old | 0.30 m, bearing 195 degrees | 6 of 24 | no bar |

The other controls pass: with no post, the new head's runs cross the posts' places in 0.35 of 20 runs at 0.45 m and 0.47 at 0.30 m (at least 0.15), and every new-head run with a post drove 0.30 m or more.
As bad a pass as the old mast's would have given about 11.6 contacts at 0.45 m and 11.4 at 0.30 m. So the new head cures the first and not the second.

- **0.45 m is at the bar, not under it:** one more contact would have been "undecided". In the three contacts the post's cells were partly free, partly unknown or occupied, not all free as at 0.30 m.

## `seen` with the creep at 0.30 m (the declared follow-up)

The same worlds and seeds, `slam_start_strip = seen`, `slam_start_creep = on` (`seen30-result.txt`, `seen30-cells.json`; 11:23 to 12:18), then the same again with the fix (`DECLARED-2.txt`, written before its runs; `seen30-fixed-result.txt`, `leg-maps-fixed.txt`; 12:19 to 13:14).

| | `declare` | `seen` + creep | the same, fixed | bar |
|---|---|---|---|---|
| runs with a contact, of 64 | 17 | 25 | 24 | at most 2, and p under 0.05: **both fail** |
| ... post at 25 degrees, of 32 | 13 | 25 | 24 | |
| ... post at 250 degrees, of 32 | 4 | 0 | 0 | |
| drove under 0.30 m | 0 | 1 | 0 | at most 3 more: pass |
| the post beside the leg's line, median | 0.098 m | 0.054 m | 0.098 m | |
| the post's cell when it was met | free | free | unknown | |

- **At 25 degrees `seen` is worse than `declare`** (one-sided p 0.002, and 0.005 with the fix; asked after the results). At 250 degrees it does what it is for.
- **Why it still grazes:** the first leg, 0.18 m at 45 degrees, stops with the post about 0.15 m from the axle. The next leg turns to about -33 degrees and passes it 0.098 m from its middle. The planner has the cell as unknown and keeps 83 mm from the cell's middle.
  The real body would touch at under 0.103 m: here by 4 to 30 mm.
  (Corrected on 2026-12-30: the 83 mm does forbid these legs; two exceptions of the planner's let them by: [2026-12-30-strip-blocked.md](2026-12-30-strip-blocked.md).)
- **These are nearly one case, 24 times.** Same world, same first leg, seeds that hardly change it. It shows the fault is there, not how often a real start has it.

## The fix

`floor_layer.hpp`: the 0.25 m circle (`strip_near_m`) is round the place of the first followed frame, not the moving axle. Nothing changes with `declare`. `test_start_strip` drives the first 0.14 m past the post on both heads at two headings: with the old line its cell goes to -24 (free) in all four,
with the new one it is never free, and on open carpet the way along the leg stays free.
Not replayed here: whether the fixed circle leaves the real recordings less room at their start. `docs/2026-12-27-thin-posts.md` has the numbers for the old one, [2026-12-30-strip-blocked.md](2026-12-30-strip-blocked.md) both: a little less (0.77 of `declare`'s cells against 0.80), and the same 4 of 56 nearly shut in.

## What this does not say

- One post (4 cm square, 0.28 m), two bearings, one room, one start, a twin whose body is 100 mm in radius where the real one is 83 mm.
- 133 of the 284 runs of main's build carry the twin's STARVED flag, nearly all for one short wait. Contacts were as common without it: at 0.30 m 6 of 29 clean runs against 11 of 35 flagged, at 0.45 m 2 of 52 against 1 of 36.
- The cells were read by replaying the recordings: for main's build with an older replay (865dd88, which learns the start's floor as `patch`), for the fixed one with its own code.

## What follows

1. The defaults stay. No more work on the old mast's strip, nor on a post the picture can reach.
2. `seen` treats two kinds of cell alike: ground **no picture looked at**, and ground where a picture **showed something standing** (`StripView::kBlocked`). The clearance judged on 12-29 ([2026-12-29-start-clearance.md](2026-12-29-start-clearance.md)) was refused because it applied to both and cost 40 of 91 harmless legs.
   To try next, by replay first: a clearance of 0.12 m from the second kind only, on the new head's short strip. The recordings are kept with their frames (`with-frames/`): the 24 contact legs, and the legs of the 40 other runs of the fixed arm as the harmless ones.
3. On the real floor, nothing new: put down facing open floor, with nothing standing within about 0.4 m.
