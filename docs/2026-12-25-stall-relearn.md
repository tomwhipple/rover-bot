# 2026-12-25: a longer stretch for the scale measured again after a stall: not taken (rover-bot#149)

After a stall on the final leg the scale is measured again. Over the first 0.15 m of the pose's travel, just as the wheels let go, it often reads x0.60 to 0.75, and the leg ends
0.2 to 0.4 m past the marker (`2026-12-25-held-legs-batch.md`). `home_stall_relearn_m` asks for a longer stretch once a stall has been counted on the leg; until then the held scale stays.
**It stays off (0).** At 0.25 m it passed every bar on the twin and failed the last one, the gate: the host tests show it does harm where the body starts again at once.

## The twin batch

Bars written down before the first run; mira `~/rover-data/analysis/2026-12-25-relearn/`. The old mast's go-home test, `slam_range_sensor = none`, `home_foot_follow` and `home_stall_sliding` on in both
arms, `home_push_again` off in both. Holds of 2.0 s (18 runs with 0, 16 with 0.25: the clock stopped the second lane), 4.4 s (8 each) and none (6 each).

| | 0 | 0.25 | |
|---|---|---|---|
| held attempts that end on a scale under 0.75 | 5 of 38 | 0 of 38 | p 0.027 |
| held attempts over 0.15 m from the marker (truth) | 17 of 38 | 10 of 38 | p 0.075 (bar: under 0.10) |
| ... of them on a scale of 0.75 or more | 13 | 10 | |
| free runs failed; median park error | 1 of 6; 0.093 m | 0 of 6; 0.074 m | |

The passes are narrow: the fault was seen exactly as often as the least the batch asked for. Other jobs loaded the machine all afternoon (28 of 54 and 36 of 58 attempts were starved of the CPU for a moment).

## The host tests

`home_stall_sliding_test`'s 18 short holds, on a stand-in whose body moves at the pose's speed as soon as the wheels let go:

| | 0 | 0.25 |
|---|---|---|
| distance from the marker, mean; worst | 0.046 m; 0.11 m | 0.071 m; 0.15 m |
| says "parked on the marker" | 8 of 18 | 12 of 18 |

One hold ends 0.154 m off and says "parked on the marker", over the test's 0.15 m, and `home_stall_test`'s 4 s hold ends 0.12 m off in place of 0.04 m.

**Why.** The finds made as the hold begins read a little of the held travel: x0.99, then x0.91, then x0.85, each stretch still passing the stall check. That low scale is the one held
(`good_scale_`) when the stall is counted. With 0 the next 0.15 m corrects it. With 0.25 there is often no more visible travel, and it stays. The claim suffers with it, because the pose agrees with a scale that is low.

With a stand-in that starts slowly after the hold (0.65 of the pose's speed for 1.2 or 1.6 s) the setting helps: 3 of 36 holds over 0.15 m off against 10.

## What to try next

Hold a scale that the hold has not touched: when a stall is counted, go back to the scale from before the stretch that failed, and further back than that by the finds that led into it. Then ask for the longer
stretch. Judge it first over today's recorded finds (`relearn.py`) and the host tests, then by a twin batch.

Not looked into: why 10 of the 38 held attempts with 0.25 ended over 0.15 m off on a scale of 0.75 or more.
