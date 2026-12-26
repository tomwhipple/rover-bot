# 2026-12-25: three switches for held final legs, one twin batch (rover-bot#149)

The batch that `2026-12-25-held-legs-no-range.md` and PR #303 asked for. Arm A is main (5883b39), arm B the same tree with all three switches on.
Old mast's go-home test, `slam_range_sensor = none`, wheels held by force on the way to the marker. Seeds equal, arms side by side, 34 runs an arm (14 with a hold of
4.4 s, 12 of 2.0 s, 8 free). The bars were written down before the first run. Everything is on mira in `~/rover-data/analysis/2026-12-25-held-batch/`
(`DECLARED.txt`, `bars-result.txt`).

| switch | what it does | verdict |
|---|---|---|
| `home_foot_follow` | the triangle's tape is exempt where the latest find put it | **on**: all its bars pass |
| `home_stall_sliding` | the stall check looks back from every find, not in blocks | **on**: all its bars pass, with the reservation below |
| `home_park_closed_m` 0.04 | "parked on the marker" only if the range was seen to close | **stays off**: it took back no wrong claim (bar C2), so it is undecided |

## What was measured

| | A | B | |
|---|---|---|---|
| long-held final legs the camera stopped | 14 of 21 | 0 of 21 | p < 0.0001 |
| long-held attempts over 0.15 m off (truth) | 20 of 25 | 6 of 22 | p 0.0003 |
| long-held attempts, median park error | 0.44 m | 0.05 m | |
| short-held attempts over 0.15 m off, of those with a held leg | 3 of 13 | 7 of 19 | B worse at p 0.34: not shown either way |
| held attempts past the marker by over 0.15 m | 2 of 34 | 9 of 40 | bar: at most 1 in 3 of B |
| held legs with the pose seen to run on 0.15 m or more and no stall counted | | 0 of 37 | |
| free runs failed; median park error | 0 of 8; 0.062 m | 1 of 8; 0.059 m | the one never began to go home: the run was refused |
| right claims `home_park_closed_m` would lose (both arms) | 2 of 22 | | |
| wrong claims it would take back (both arms) | 0 of 3 | | |

**The head.** A six-run pilot chose it by a rule written before. On the new head's twin the pose hardly moves in a hold (median 0.03 m, against 0.48 m on the old mast's),
with or without floor fits, so this fault does not show there. What the batch proves is the rule, on the twin where the pose runs on.
The real rover's pose also stands in most stalls (`2026-12-22-stall-window-real.md`).

**The reader was corrected** before any run was read: it had counted a push stop's back-off as a camera stop. On the old mast there are none, and yesterday's
numbers do not change.

## The reservation on the sliding check

Among the short holds, 7 of B's 17 legs ended on a scale under 0.9 against 1 of A's 11, which made the sliding check a suspect after the bars had passed. `servo.py` runs both
checks over the same recorded finds:
- Long holds: the same scale on all 37 legs.
- Short holds: they differ on 4 of 32 legs. Sliding is worse on two (+0.30 and +0.43 m of leg), better on one (-0.38 m), about equal on one. It misses 2 stalls where the
  blocks miss 7.
- The rebuild gives the run's own scale to 0.03 on 45 of 54 legs, so four legs are too few to overturn the bars, and too few to call the check a gain in parking. What it does show is
  that more stalls are counted. That mostly keeps the claim honest, not always: short-B/09#1 counted its stall and still said "parked on the marker" 0.25 m off, because the
  hold moved the pose 0.15 m and the park's check read 0.133 m, under its limit of 0.15 m.

## Why held legs still end past the marker

Not the switches: **the scale measured again after a stall reads low.** It is learnt over the first 0.15 m of the pose's travel after the range closes again, just
as the wheels let go, and often reads x0.60 to 0.75. The blind part that follows is driven at x0.98 (truth, median).
- Attempts that ended on a scale under 0.75: 8 of 9 over 0.15 m off. On a scale of 0.75 or more: 4 of 45 (`lowscale.py`).
- Rebuilt with other rules over the same finds (`relearn.py`; the prediction is within 0.1 m of the measured park error on 45 of 50 legs of B): past by over 0.15 m on 14 of 58
  held legs as it is, on 4 when 0.25 m of travel is asked for after a stall. Free legs do not change. The same finds suggested the rule and judged it, so it had a batch of its own, and was not taken: `2026-12-25-stall-relearn.md`.

## The wheel gains in a hold

The held long recordings were replayed for `gain_low_judged` (`2026-12-25-gains-in-a-hold-no-range.md`). The gains fell in 1 of 47 holds (-31 %), and the switch stops that one. With the 29
of that record it is 4 in 76. Only 2 of the 47 holds had any forward fit. A twin batch of 32 holds an arm would see one or two falls and cannot decide it. It stays off until recordings of the
real rover's new head show how many inliers a held body gives.
