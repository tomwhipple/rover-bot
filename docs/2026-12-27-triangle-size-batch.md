# 2026-12-27: the twin's home triangle at the owner's size: the finds close more of the drive, and the final legs hold (rover-bot#149)

[2026-12-27-find-scale.md](2026-12-27-find-scale.md) found that the twin's home worlds drew the tape 13 % larger than the detector (and the owner's tape measure) has it: centre lines 0.30 m long, where the
outer edges should be 0.30 m and the centre lines 0.2654 m. The fitted size then slides once the picture's bottom edge cuts the triangle, and the finds close too little range. This is the twin batch it
proposed. **All its bars passed: the five home worlds now have the true size,** and `test_worlds.py` holds them to the detector's.

- **Range closed per true metre on final legs with the base near: 0.70 before, 0.78 now.** The bar was 0.07 more; the frames had predicted about 0.85, so the gain is real and half of what was expected.
- **The final-leg settings judged on the oversized triangle hold.** Held legs ending over 0.15 m past the marker: 0 of 38, against 6 of 42 on the oversized one beside it and 5 of 43 on 12-26.
- **`slam_home_size_prior_mm = 10` closes the rest on the twin (0.94) and stays off:** on the real rover's recordings it moves the ratio by 0.03 only.

## The batch

mira `~/rover-data/analysis/2026-12-27-triangle-size-batch/` (`DECLARED.txt`, written before any run; `triangle-result.txt`; `sizes.txt`; `raw/`). One build, 71ba615; old mast, `slam_range_sensor = none`,
`sim/tests/test_go_home_twin.py`, `home_stall_restore_m` 0.25. An arm is 16 runs with a 2.0 s wheel hold from 0.80 m, 8 with 4.4 s and 6 free. 11:28 to 16:16, all 90 runs ran, none was left out.
**O**: the oversized tape. **T**: the true size. **P**: the true size and the prior at 10.

| bar | O | T | |
|---|---|---|---|
| R0 the fault is there: O closes 0.62 to 0.78 | 0.70 (27 attempts) | | passes |
| R1 T closes at least 0.07 more, p under 0.05 | 0.70 | 0.78 (34) | passes, +0.08, p under 0.0001 |
| F1 held attempts over 0.15 m past (T not worse at p 0.10) | 6 of 42 | 0 of 38 | passes |
| F2 ... short | 5 of 42 | 3 of 38 | passes |
| F3 ... off either way | 11 of 42 | 3 of 38 | passes |
| F4 free runs failed | 0 | 0 | passes |
| F5 past, against 12-26's arm with the same setting | 5 of 43 | 0 of 38 | passes |
| F6 T's finds replayed, `home_stall_restore_m` on against off | | past 0 against 2, short 3 against 3 | passes |

| P against T | T | P | |
|---|---|---|---|
| G1 closes 0.88 to 1.08, and more than T | 0.78 | 0.94 (29) | passes, p under 0.0001 |
| G-F1 to G-F3 held attempts past; short; off either way | 0; 3; 3 of 38 | 0; 7; 8 of 40 | pass; off either way at p 0.11 |
| G-F4 free runs failed | 0 | 0 | passes |

The size the detector fits, over the nominal one, on every find of the batch:

| find at | O | T | P |
|---|---|---|---|
| 0.8 to 0.9 m | x1.19 (10 to 90 %: 1.17 to 1.20) | x1.05 (1.04 to 1.06) | x1.02 (1.00 to 1.03) |
| 0.6 to 0.7 m | x1.15 (0.79 to 1.18) | x0.98 (0.77 to 1.04) | x1.00 (1.00 to 1.01) |

## What it does not show

- **R1 passed by 0.01.** T still fits 5 % over the nominal size at full view and still slides once the triangle is cut, which is the likely rest of the shortfall: P holds the size and closes 0.94. Why a tape drawn at the
  nominal size is fitted 5 % large was not looked into.
- **The F bars see only a large harm.** That T is no worse is what they say. That it is better on the legs that end past (0 against 6) was not a declared question.
- **P ends more legs short than T** (7 of 40 against 3 of 38), under the bar and in the wrong direction: a reason to be slow with the prior on the real rover too.
- **Free legs:** median true error 0.066 m (O), 0.091 m (T), 0.111 m (P), 10 to 12 attempts an arm. Reported, not judged. "Parked on the marker" was said over 0.15 m off 8, 2 and 1 times.
- **Nothing here is about the real rover.** Its finds close short as well (0.66 by its own pose), its triangle is fitted at the nominal size, and the cause is not known. The standing check at taped distances
  (issue #149, Next 2) decides that.
- Every twin result on going home before today was judged on the oversized triangle.
