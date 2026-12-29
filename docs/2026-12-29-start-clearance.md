# 2026-12-29: keeping the body's clearance from the start's unknown cells: refuses the legs into the post only with two in five of the others; not built (rover-bot#149)

The creep batch ([2026-12-28-creep-batch.md](2026-12-28-creep-batch.md)) left four legs that met the thin post, and one idea: with `seen` and the creep, a leg near the start keeps the body's clearance from
unknown cells too. This is that idea by replay. **No variant passes the declared bars, so no code and no twin batch.** No simulator and no rover ran.

- **The planner already has the rule.** It keeps 83 mm from unknown cells. On 5 cm cells that forbids the same neighbours as the 100 mm it keeps from occupied ones. The creep record's guess, that unknown ground beside a leg costs nothing, was wrong.
- **Two of the four legs used its one exception, two kept the clearance.** Closing the exception refuses 2 of 4. Only a wider clearance refuses all four, and it refuses 40 of the 91 harmless legs that moved.
- **With the wider clearance no start has an ordinary leg that gets away.** In all 82 replayed attempts the rover is left with the creep.

## What was asked

mira `~/rover-data/analysis/2026-12-29-start-clearance/` (`DECLARED.txt`, written before any result; `run.sh` makes it all again). Every ordinary leg of the exploring recordings was asked of the replayed map as it stood
when the leg was planned, on the planner's own line. "Near the start": unknown cells within 0.70 m of it (axle to lens 0.13 m, the old mast's strip 0.565 m).

- **A:** today's clearance without its exception. The exception is the "way out": a step that gets farther from a stop's mark is allowed whatever unknown lies beside it.
- **B, the main one:** 0.12 m, no exception (the twin's chassis 0.100 m and the post's half 0.020).
- **E:** B, only for cells the blind strip covered before the rover had moved 0.15 m.
- **C:** B as a cost (12 a step), not a wall: refused when the planner, asked for the way to the same end, now offers a first leg B allows. A weak test, since the end stays where it was.

| bar | A | B | E | C |
|---|---|---|---|---|
| 1: of the four contact legs refused (at least 3) | **2** | 4 | 3 | **0** |
| 2: harmless legs refused, of 221 asked (at most 15 %) | 16 (7 %) | **105 (48 %)** | **80 (36 %)** | 0 |
| ... of the 91 that moved 0.05 m or more | **15 (16 %)** | **40 (44 %)** | **24 (26 %)** | 0 |
| 3: shut-in starts of 38, as declared (at most 3) | 0 | 0 | 0 | 0 |
| held out, 12-27's arm S: harmless refused, of 215 asked | 19 (9 %) | **120 (56 %)** | **98 (46 %)** | 0 |
| ... of the 98 that moved | **16 (16 %)** | **55 (56 %)** | **41 (42 %)** | 0 |
| ... shut-in starts of 44 | 0 | 0 | 0 | 0 |

Bold fails. Arm S's one exploring contact (a leg of 0.08 m) is refused by none.

| contact leg | the post beside its line | the nearest unknown cell to its line | refused by |
|---|---|---|---|
| gpost 08, second attempt, 0.22 m | 0.089 m | 0.10 m | B, E |
| gpost 12, first, 0.64 m | 0.081 m | 0.05 m (the exception) | A, B |
| gpost 13, second, 0.34 m | 0.096 m | 0.05 m (the exception) | A, B, E |
| gpost 14, first, 0.21 m | 0.097 m | 0.10 m | B, E |

## Is the rover shut in again?

**Bar 3 as declared says no, and says nothing.** It counted any leg begun after the rule's first difference as a departure. The first leg of every start (45 degrees) is stopped by the camera before the wheels turn, and B, E and C only make it shorter.

Measured again after that was seen, with that leg no longer counted as one:

- **B and E:** no other ordinary leg is offered in any of the 82 attempts, and a creep is begun in all 82, at about 25 s. So without the creep every start would be shut in. With it none is by this count, and every run rests on the creep, against 15 of 38 measured.
- Of arm C's 23 first legs that moved off the start itself, B refuses 13. Of the 13 whose first moving leg came after a creep, it refuses 5. Whether the rover then gets away, a replay cannot show.
- **A** leaves none shut in by either count.

## Also tried, after the results

0.105 m, the least that refuses all four: 60 of 221 harmless legs (27 %), and 37 of the 91 that moved (41 %). So the price is not in the choice of 0.12 m.

## What this does not say

- Four contacts, one post, one world, one start. The four legs' distances from the post were known when 0.12 m was chosen, so B refusing all four is no prediction. Bar 2 and arm S were not known.
- **40 of the 60 runs kept their frames**, and 20 of those are arm C's. The exploring runs from the lab's two usual starts could not be replayed.
- A refused leg is not a lost run: the planner may find another way, which was not followed. The replayed map is the camera layer's; the stops' marks are not in the leg test.
- The replayed explorer says what the live one said up to its last line in 30 of the 82 attempts. In the others it parts from it somewhere, mostly after driving.

## What follows

1. Not built. `slam_start_strip` stays `declare`, `slam_start_creep` stays off.
2. The ground that hides the post is the ground every start needs to leave by, so another clearance rule on the old mast's 0.565 m strip will pay the same price.
3. The real rover has the new head. Its strip ends 0.43 m from the axle and this post stands at 0.45 m, so its foot can be in the picture at the start. Next is to measure whether the fault is there at all, before another cure for the old mast.
