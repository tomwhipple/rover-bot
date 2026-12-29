# 2026-12-29: should a start fix refuse finds that do not look like the triangle? Judged on the recordings and not built (rover-bot#149)

In the start window an agreeing cluster of finds that reads the point places the rover at home with no gate (`HomeFixer::open_start`). Five real recordings of one evening, 2026-12-10, hold finds of another yellow object about 10 m
from home, fitted at the size limit, and one cluster of them would have done that ([2026-12-29-centre-line.md](2026-12-29-centre-line.md), "Not covered"). Replays only: no simulator ran, no picture was opened. Lab
record: mira `~/rover-data/analysis/2026-12-29-start-fix-size/`.

## Result

- **No rule meets the bar, so nothing is built.** 463 rules of one or two features were tried on the choosing part (fitted size, rms, coverage, inlier share, cover of the second-best centre line). None meets all of it.
- **The clean split by size is one cluster's.** At the recorded geometry the object's only placing clusters (20, from 7 finds in 0.8 s of one recording) fit at x1.25 with an rms of 14 mm, and the triangle's
  at x0.98 and 6.8 mm (medians, choosing part). With the camera's pitch 1 degree off, or its height 13 % low, another recording of the same object gives placing clusters at x1.10 to x1.21 and 10 to 11 mm. Those pass a size rule.
- **A size rule also costs the triangle when the camera is not calibrated**, as the new head is not: at x1.22 up to 7.3 % of its clusters, at x1.20 up to 6.7 % on the choosing part alone.
- **It is one object, in five recordings of one day.** What another yellow thing would fit like is not known.

## The bar

Declared before the split (`DECLARED.txt`), to hold on the choosing part and on the held-out one:

1. No wrong placing cluster accepted in any recording, and at most 5 % of the object's loose clusters. A loose cluster agrees on the place and is not asked for the point: it lacks only the point to place the rover.
2. At the recorded geometry no real recording loses its only right placement, at most 1 twin recording a half does, and at most 2 % of the right clusters are lost.
3. The same with a camera that is wrong: the real recordings detected again with the lens height x1.15 and x0.87 (the 1150/1000 floor scale of #42, either way) and the pitch 1 degree off either way. At most 5 % of the right
   clusters lost in each, and at most 1 recording's only placement.

A cluster is what the fixer accepts (four sharp finds in 1.5 s that agree, three that read the point within 3 degrees), at 3 Hz in ten phases, so counts of clusters are not independent. The five recordings were split
3 to 2, all others by a hash of their path. The size counts of the earlier record were known when the bar was written.

On the choosing part 117 rules meet 1, 118 meet 2, 39 meet 2 and 3, and none meets 1 and 2. The two rules below were frozen there and looked at once on the held-out part, for the record only: the single feature that does best
while meeting 2 and 3, and the lowest size that meets them.

| clusters refused, choosing part / held out | median rms 11 mm or more | median size x1.22 or more |
|---|---|---|
| the object, loose and placing, recorded geometry | 81 % / 73 % | 66 % / 60 % |
| the object's placing clusters, recorded geometry | 20 of 20 / there are none | 20 of 20 / there are none |
| the object's placing clusters, wrong geometries | 4 of 4 / **12 of 40** | 4 of 4 / **26 of 40** |
| the triangle, recorded geometry (14 / 9 recordings) | 0.1 % / 0 % | 0.4 % / 0.7 % |
| the triangle, worst wrong geometry | 4.6 % / 2.7 % | 3.9 % / **7.3 %** |
| the triangle, twin at the owner's size (33 / 27 recordings) | 0 / 0 | 0 / 0 |

- No recording lost its only right placement under either rule, at any geometry.
- The rms does better than the size: it costs the triangle little, and stays the first thing to try. It misses by what it lets through, not by what it refuses.
- The loose half of part 1 is what fails on the choosing part. The held-out part shows it was not too strict: 28 of 40 placing clusters the object makes there under a wrong camera pass the rms rule.

## What this leaves

- **A start in view of another yellow thing can still put the rover at home, ungated.** It takes a continued map begun on the marker, a start that does not trust its saved pose, and the thing within about 1.2 m, seen for a second
  with a point read in it. The object's clusters read the point 90 to 131 degrees off home's heading and 10 m from its place, but a rover set down by hand may truly be that far from its saved pose, so neither tells.
- Not tried: a second look from another place or pan before a start fix is applied. The place of a true triangle should stay and its size too; what the object's do was not looked at.
- What would decide a shape rule: recordings of the new head, calibrated, with the triangle at taped distances (#149 Next 2), and with other yellow things put on the floor within 1.2 m.
