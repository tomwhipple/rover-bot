# 2026-12-29: why the marker's point is read a third of a turn off, and when the detector now says it cannot tell (rover-bot#149)

The park was made robust against such a reading the day before ([2026-12-28-park-a-third-off.md](2026-12-28-park-a-third-off.md)). This is about the detector, and the start window, which takes its
word without a gate. Replays and host tests only: no simulator ran, no picture was opened. Lab record: mira `~/rover-data/analysis/2026-12-29-centre-line/`.

## Result

- **Cause (shown on the twin): the wrong line is made of the true one.** The picture's bottom edge has cut off a corner, and the fit has slid to a smaller triangle (x0.81 to 0.84 of nominal, median) with its centre 3.6 cm off
  where good finds of the same place put it. The real centre strip then runs across one of that figure's other two centre lines, and its points near the crossing are counted for that line. 1841 of the 1942 points counted for
  a wrong line lie on the true strip, and they are the most of them in 336 of the twin's 341 misreads. (The good finds' own offset, 2 to 4 cm short on the twin, is taken off.)
- **The margin between the best and second line does not tell.** Asking for 6 times the second's points instead of 2 loses 17 % of the right readings and leaves 32 of 125 wrong ones.
- **What tells is whether the line is there along its length.** The right line has tape along all of it that is in view (100 % at the 5th percentile); a wrong one, only crossed, along 45 % (median), 75 % at the 95th.
- **The detector now asks for that** (`HomeMarkerParams::point_min_cover` 0.85): the line it picks must have tape at 85 % of its samples in the picture, and one sample at least there. Otherwise the
  point is not known. Find, place and size are unchanged on all 52,208 finds. There is no setting in `rover.conf`.

## The bar and the counts

Declared before the split (`DECLARED.txt`): at least 90 % of the wrong readings gone and no wrong window left; at most 5 % of the right ones lost; no recording loses its last right window. Twin runs were halved by a hash of
their path, the rule chosen on one half. The real recordings were all held out. Every frame was replayed. A window is what the fixer hands on: four finds in 1.5 s that agree, three that read the point.

| | right readings | wrong by a third | right windows | wrong windows |
|---|---|---|---|---|
| twin, chosen on (55 runs) | 18821 to 18765 | 125 to 3 | 6670 to 6758 | 0 to 0 |
| twin, held out (46 runs) | 14100 to 14006 (-0.7 %) | **216 to 4** | 5188 to 5207 | **63 to 0** |
| real, the triangle | 4123 to 4103 (-0.5 %) | **52 to 21** | 1915 to 1938 | 0 to 0 |

- **163 of the 216 are one run** (the one of 12-28 that parked wrong), and so are all 63 windows. Without it the held-out half goes 53 to 4.
- **Two parts of the bar are missed.** One held-out recording of 66 loses its last right window (it had 14 right readings). On the real recordings 60 % of the wrong readings go, not 90 %.
- **The real ones that stay are a different kind.** Nearer than 0.95 m 32 become 4. Beyond it 20 become 17: there the three lines are a few pixels apart and tape is within the tolerance of all of them. They come singly, and no
  window was ever made of them. The real truth is the pose's heading, not a measurement.
- By the cut, twin: 236 of the 341 have the near corner 10 to 15 cm below the picture, 11 have the whole triangle in view.
- 157 of the 172 right readings lost had none of the picked line in view, clear of the outline.

`test_home_marker` draws the cut triangle at 36 turns, 5 ranges and 3 bearings: 3 misreads without the rule, none with it, 435 right readings to 415. The same scenes on the new head's mount: 12 to 1, and 648 to 646.

## The start window

- **Several finds that agree are no check there.** A rover that stands sees the same picture each time: the run above misread it in 163 frames, and 63 windows of it agreed on the wrong third.
- **With the rule the window needs no further gate against a misread.** Over the standing finds of all recordings no cluster held more than one wrong reading of the triangle (up to five before), and three are needed.
  Asking that every find of the cluster reads the point was tried on the same finds: 15 of 160 twin recordings lose their only placement, and nothing is gained.
- **When the point is not read** the cluster is judged by the usual gate, as before, and the log now says once "the marker is seen at the start, but not which way its point lies". If nothing else places the rover
  the start ends in a new map, which is what it did for a marker not found; that line now says "did not place the rover".

## Who uses the reading

| | point not known |
|---|---|
| home fix | position only; a heading needs three readings in the window |
| staging, final leg | home's heading from the map (+x) |
| park | turns to the map's +x |
| start window | no placement |
| messages, console | the direction is not sent; `home.csv` leaves `point_deg` empty |

All of them did this already (a point beyond 1.1 m was never read). The park's own rule of 12-28 stays: it covers what the detector still misreads.

## Not covered

- **Another yellow thing.** Five real recordings of 12-10 hold finds of something about 10 m from home that is not the triangle. It is fitted at the size limit (x1.20 or more in 110 of its 115 point readings, against 105 of 4103 of the
  triangle's), has tape along all three lines, and made one agreeing cluster in one recording. In a start window that cluster would place the rover at home, ungated. Refusing a start fix whose fitted size is at the limit
  would stop it. That was seen after the fact on one object. Judged by itself it does not hold and is not built: [2026-12-29-start-fix-size.md](2026-12-29-start-fix-size.md).
- **The new head** has synthetic scenes only.
- The fit still slides to the smaller triangle ([2026-12-27-find-scale.md](2026-12-27-find-scale.md)). Only its word about the point is withheld.
