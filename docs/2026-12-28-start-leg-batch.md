# 2026-12-28: `slam_start_learn = floor` in the twin, started in front of a chair leg: far fewer legs hit; taken (rover-bot#44)

A camera-only rover learns the nearest part of its first picture as floor, for good. [2026-12-27-start-patch.md](2026-12-27-start-patch.md) showed by replay that a chair leg standing there makes the follower
run past legs of that colour, and wrote a setting that leaves the leg out. This is the twin batch it asked for. **All bars passed; `floor` is the default.**

- **Runs with a contact with a wood leg: 14 of 40 with `floor`, 35 of 40 with `patch`** (one-sided p 1e-6), fewer at each of the four starts.
- **Most of that is the leg the rover starts in front of:** 5 of 40 runs touched it against 27 of 40.
- **For the other legs a gain is not shown:** 12 of 40 against 17 of 40 (p 0.18). The camera did stop looking past them; most contacts that remain have another cause.
- **It cost nothing measurable:** coverage 1.05 of `patch` after leg starts and 1.04 after clean ones, no more wrong floor, no run stuck at its start.

## The batch

mira `~/rover-data/analysis/2026-12-28-start-leg-batch/` (`DECLARED.txt`, written before any run; `start-leg-result.txt`; `start-leg-verbose.txt`; `raw/`; `contacts-with-frames/`). Main d0292e7, one build, the arms differing only by the setting:
**P** `patch`, **F** `floor`. Old mast, `slam_range_sensor = none`, `slam_start_strip = declare`, `slam_body_half_mm` 83, a new map every run, seed = run index, two lanes side by side, 08:16 to 12:31. All 96 planned runs ran and all were scored.

Per arm: 10 runs from each of four starts with a wood leg 0.31 to 0.47 m from the axle, over 96 to 186 of the patch's 640 cells (the lab with two stools added, 300 simulated s), and 4 from each of the lab's two clean starts (420 s).

| bar | P | F | |
|---|---|---|---|
| L1 leg starts: runs with a contact with any wood leg (F fewer at p under 0.05, and at most half the rate) | 35 of 40 | 14 of 40 | **passes**, p 1e-6 |
| C1 coverage, leg starts (F at least 0.95 of P) | 0.373 | 0.393 | passes, 1.05 |
| C2 coverage, clean starts (F at least 0.90 of P) | 0.513 | 0.534 | passes, 1.04 |
| S runs that drove under 0.30 m (F at most P plus one) | 0 | 0 | passes |
| W wrong floor at leg starts, mean share (F at most 0.03 more) | 0.187 | 0.164 | passes |
| SET something left out: leg starts, clean starts | | 40 of 40, 0 of 8 | as it must be |

A pilot of 8 runs on the day before had shown its contact counts (4 of 4 with `patch`, 0 of 4 with `floor`). The bars were written before it, and it is not counted.

## Where the contacts were

| runs with a contact | P | F |
|---|---|---|
| start La | 10 of 10 | 4 of 10 |
| start Lb | 9 of 10 | 5 of 10 |
| start Lc | 7 of 10 | 1 of 10 |
| start Ld | 9 of 10 | 4 of 10 |
| with the start's own leg | 27 | 5 |
| with another leg | 17 | 12 |
| in the first 30 s | 20 | 1 |
| after 30 s | 20 | 14 |
| wood feet straight ahead in the recorded trace that the camera looked past | 517 of 1197 (43 %) | 9 of 1691 (0.5 %) |

The rows from "with the start's own leg" to "after 30 s" were split like this after the results were read, apart from "with another leg", which the declaration asked for. They say where to look and decide nothing.

- **With `patch` half of the runs drive into the leg in front of them on the first legs**, 13 to 25 s in: in all ten runs from La at 13 to 15 s, on the same line.
- **The mechanism works in a driving rover as in the replays:** 43 % of the feet ahead looked past becomes 0.5 % (the replays had 56 % and 1.5 %).
- **What is left with `floor` is mostly not the colour.** Of the 14 first contacts, 9 were with a leg whose foot had never been in the picture, and 7 were 0.10 m or more beside the leg's line (a run can be both).
  Those are the blind strip and the body's width (the twin's chassis 100 mm, the planner 83 mm): `2026-12-27-strip-batch.md`, `2026-12-28-creep-first-leg.md`.

## Not established

- **That it helps on the real floor.** No real start is known to have had a leg in the patch, and the twin's colours are synthetic. By replay `floor` leaves something out at 5 of 113 real starts and none of them lost its floor.
- **How often a run starts that way.** Put the rover down facing open floor.
- **Other rooms.** Four starts are not forty rooms, and runs from one start are alike, so the p is too kind. The result does hold at each start.
- **The new head.** The batch is the old mast's.
- **Walls and wide things** in the patch are still learned as floor, and a colour already saved in a map's `floor.rvfm` is not removed.
