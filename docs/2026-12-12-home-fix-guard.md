# The home fix guard (2026-12-12, part of rover-bot#46, #149)

Result in one paragraph: a switch, off by default, that refuses a home fix larger than `guard_base + guard_per_m x (metres driven since the last fix)`
whatever the filter's sd says (`slam_home_guard_base_mm`, `slam_home_guard_per_m_mm`; both 0 = off). On the 41 real fixes of 2026-12-10 to 12 the rule 80 mm +
100 mm per metre refuses 4 (one of them was not applied anyway), the rule 100 + 120 refuses 1. Recommended for the real rover: 80 and 100 once Tom has read
the four refused fixes against his tape points; it is the only change here that can refuse a correct fix, so it ships off.

## Why

The shipped gate is `min(cap, 150 mm + 3 sd + 80 mm per metre)`. Its sd term grows with the filter's doubt: a find that is wrong by 0.3 m is let through
exactly when the filter is least sure of itself (`~/rover-data/analysis/2026-12-11-home-fix/RECORD.md`: the shipped gate refused nothing, its largest
err/gate was 0.65). The real fixes follow the distance driven: size over metres driven since the previous fix has quartiles 0.053, 0.107, 0.274 m per
m (max 0.71), median 0.107 against the 0.048 m per m of the record's fit on the 39 fixes of 12-10/11 (it counts all of d_since, which the declaration at home does not reset).

## What it does

`HomeFixer` (`pi/slam/home_fix.hpp`): after the agreement rule and the heading, a fix whose size `err` exceeds `guard_base_m + guard_per_m x path_since_fix`
is refused like one outside the gate (`home_refused: outside the gate` counts it; the find rows say "outside the guard"). `slam-home-fix` takes
`--guard-base M --guard-per-m M`; `sim/home_guard_real.py REC_DIR...` prints what a rule would have refused among the recordings' own `home-fixes.csv` rows.
Unit test: `pi/slam/test_home_fix.cpp` (`outside_the_gate`).

## Numbers (real recordings 20261210-* to 20261212-*, 13 recordings with home-fixes.csv; numbers only)

| rule | refuses | which |
|---|---|---|
| off (shipped) | 0 of 41 | |
| 80 mm + 100 mm per m | 4 (3 applied) | 20261210-182031 fix 8 (0.198 m after 1.05 m, not applied), 20261211-165843 fix 8 (0.284 m after 1.06 m), 20261211-203012 fix 3 (0.219 m after 1.09 m), 20261212-170222 fix 3 (0.609 m after 4.97 m) |
| 100 mm + 120 mm per m | 1 | 20261211-165843 fix 8 |

Against the twin (docs/2026-12-12-map-accuracy.md): the one home fix in five lab runs (the twin sees the triangle rarely) was 0.37 m where the filter's true error was 0.32 m
(0.06 m left, at the best-fitting moment): a right fix, and 80 + 100 allows 0.08 m + 0.10 m per metre, so it passes only after 2.9 m of path since the last fix (the run's path before it was not logged: the twin runs say nothing more here). The twin's detector is exact, so the twin cannot show a guard refusing a wrong find; the evidence for
it is the real fixes' own shape, fitted on a few cases (the record says so too). Nothing here moves the pose; a refused fix leaves the pose where the
filter had it, and the next sighting at the standing rover may be accepted.

## Not done

`d_since` is not reset when the pose is declared at home (the record's 12.63 m against 5.6 m driven); with the guard that makes the allowance larger than it
should be after a declaration (it errs toward accepting). Resetting it needs the map actions' thread to tell the home service; left.
