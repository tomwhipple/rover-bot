# 2026-12-30: keeping clear only of what a picture showed standing at the start: refuses every leg into the post, and shuts in three more real starts; not built (rover-bot#149)

A thin post 0.30 m from the start is nearer than the new head's picture reaches ([2026-12-29-new-head-post.md](2026-12-29-new-head-post.md)). With `slam_start_strip = seen` the rover still met it in 24 of 64 twin runs.
The idea judged here: keep 0.12 m from cells of the start's strip where a picture showed something standing (`StripView::kBlocked`), and not from ground no picture looked at.
Replays only: no simulator, no rover. **One of the four declared bars fails, so the code was taken out again and there is no twin batch.** `slam_start_strip` stays `declare`, `slam_start_creep` stays off.

- **It does what it is for.** All 24 legs into the post are refused, and none of the 225 harmless legs that moved.
- **It costs starts on the real floor.** 7 of 56 real starts are left nearly shut in, against 4 with `seen` alone. The bar was: no more than now.
- **Why the 24 legs were offered was not what the 12-29 record says.** The planner's 83 mm does forbid them. 22 went through its "way out" exception, 2 because the post's cell counted as the rover's own floor.
- **Closing only that gap is not enough either.** On other recordings it refuses 10 of 17 legs into the post (bar: 14).

## The bars

mira `~/rover-data/analysis/2026-12-30-strip-blocked/` (`DECLARED.txt`, written before the rule's code and before any result; the README has the commands). A cell is marked when one frame of the start shows no floor behind it. The mark counts while the map
still has the cell as unknown. "Refused" means that this rule alone forbids the leg's line. The legs are those of the 64 runs with `seen`, the creep and the fixed circle.

| bar | result | |
|---|---|---|
| 1: legs into the post refused, at least 20 of 24 | 24 of 24 | passes |
| 2: harmless legs that moved refused, at most 15 % (the 40 runs without a contact) | 0 of 225 | passes |
| 3a: twin starts shut in, no more than with the rule off (0) | 0 of 64 | passes |
| 3b: real starts nearly shut in (under 30 cells to drive to), no more than `seen` now | **7 of 56, against 4** | **fails** |

The checks on the method hold: the planner takes all 24 legs with the rule off, and the marks change no map (156 recordings replayed with and without, byte for byte).

- **Bar 2 is kinder than it looks.** 32 of its 40 runs have the post at the other bearing, where the rover leaves another way. In the 24 runs that met the post, the first leg, which was harmless, is refused too: 0.11 m is offered in place of 0.18 m.
- **Bar 3a is weak.** The replayed explorer follows the live one only for about a third of its log lines. What carries it is that no leg of the 32 runs at the other bearing is refused.

## The real starts

The same recordings and measure as [2026-12-27-thin-posts.md](2026-12-27-thin-posts.md), all with the old mast: 56 explorer runs, at the moment the rover had moved 0.15 m. Cells the planner can reach:

| | median | share of `declare`'s, median (quartiles) | nearly shut in |
|---|---|---|---|
| `declare` | 305 | 1 | 0 |
| `seen`, the circle round the moving axle (as on 12-27) | 232 | 0.80 (0.72, 0.85) | 4 |
| `seen`, the fixed circle (f093084) | 219 | 0.77 (0.61, 0.82) | 4, the same four |
| ... with the rule | 194 | 0.69 (0.48, 0.77) | 7 |

- **The old numbers come out again**, and the fixed circle costs little: that was open since 12-29.
- **What the starts shut in have in common: the rover had hardly turned.** All 7 are among the 13 that had turned less than 20 degrees; none is among the 43 that had turned more. The four of `seen` alone are among the 13 too. Seen after the results.
- **The twin hides the price.** At the same moment the median real start has 35 marked cells still unknown, the twin's 2. The real picture's nearest row says "not floor" far more often, and the old mast's strip is longer. The new head has no recording of a real start yet.
- The count was made twice, by the script of 12-27 and by the planner itself: the same seven.

## Why the planner offered those legs

It keeps 83 mm from unknown cells, and all 24 legs pass a cell 0.05 or 0.07 m from the post's own, which was unknown and marked. Two rules let them by:

- **The way out (22 legs):** a step that gets farther from an *occupied* cell is allowed whatever unknown lies beside it. One cell beyond the post is marked occupied, so passing the post counted as leaving that cell.
- **The rover's own floor (2 legs):** cells within 0.15 m of the axle count as free, because the rover stands there. The post's cell was 0.148 and 0.149 m away.

## The narrower rule, tried after the results

Today's 83 mm from marked cells, without those two ways past. On the recordings above it does all that is asked: 24 of 24, 0 of 225, 4 real starts. But it was chosen on them. So it was declared again (`DECLARED-2.txt`) and asked of recordings not used so far:

| bar | result | |
|---|---|---|
| W1: main's 17 legs into the post at 0.30 m, on the map `seen` gives: at least 14 refused, and 3 more than by `seen` alone | **10**; `seen` alone 1 | **fails** |
| W2: harmless legs that moved in those 64 runs, at most 15 % | 0 of 247 | passes |
| W3: the same on the old mast (arm C of 12-28), at most 15 % | 7 of 83 (8 %) | passes |

**The seven it misses:** four pass the post at 0.098 to 0.110 m, wider than 83 mm reaches (0.12 m refuses them). In the other three the post's cell was never marked: these are first legs to about -95 degrees, chosen before any picture had shown the post there. No clearance from marked cells can refuse those.

## Also learned

- **A clearance of 0.12 m would still graze in the twin.** Letting the explorer drive on over the frozen map with ideal wheels, all 29 runs that the rule changes get away from the start, but 5 pass 0.103 to 0.112 m from the post's middle; the twin touches at 0.120, the real body at 0.103.
  The planner's line is 0.12 m or more away, but the drive leaves it: in the twin's recordings first legs to about 0 degrees run 0.03 to 0.04 m to the left of their line. Why was not looked into.
- **None of this says what a real start does.** One post, two bearings, one room; the real recordings are the old mast's.

## What follows

1. No more clearance rules for the start's strip. Three have now been judged: from all unknown ground (12-29), from marked cells at 0.12 m, and the exception alone. Each either shuts the rover in or leaves legs into the post.
2. What stands nearer than the picture reaches has to be seen by something else. The time-of-flight sensor on the same head looks there (#143). Whether it finds a 4 cm post at 0.30 m was not measured.
3. Until then, as before: put the rover down with nothing standing within about 0.4 m.
