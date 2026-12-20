# Guiding a join's search with the operator's alignment (2026-12-20, rover-bot#164 Next 3)

Result in one paragraph: an operator's alignment ([2026-12-20-join-alignment.md](2026-12-20-join-alignment.md)) could only judge the matches found without
it, and half of the refused twin pairs had no one-place match to judge. Guiding the matcher with it, in which pairs are tried and in what the
matcher assumes, finds nothing: 85 % of the true pairs are tried already, and what refuses them is the pictures' geometry. What works is the other way
round: each of B's stations is looked up on the whole of A by the finder of [2026-12-18-find-on-map.md](2026-12-18-find-on-map.md), which is not told
the alignment, and three places that agree with each other and with the operator join the maps. On twin maps not used to choose the rule, 40 % of
the rough placements then join a refused pair, against 10 % before, with no wrong join that was not there before. Where it runs, the join takes about
three to five times as long; it runs only when an alignment is given and the matches leave it open. On the real maps it has joined nothing more yet.

Everything here is numbers: no camera picture was opened, and no twin was run. The programs read the keyframes' saved ORB features.

## 1. Data and tools

* **Tuning:** the 20 pairs of [2026-12-14-join-twin.md](2026-12-14-join-twin.md), as in the alignment's record: the home held out, B matched from its first
  station 1 m from its start. 12 of them are refused on the evidence alone.
* **Held out:** the twin maps of `2026-12-15-remaining-accepts` (lab and doorway, 5 each) and `2026-12-17-new-head-error` (lab, the new head and the old
  mast): 92 pairs, 45 refused alone. The rule and its numbers were fixed on the tuning pairs before any held-out pair was run, and not changed
  after. They are the same two worlds as the tuning pairs, driven again: not another room.
* **`sim/join_guided.py`** `pairs`, `guided` and `align` give the tables of sections 2, 3 and 5. They use three study options of `slam-join`: `--pairs-csv`
  (what the matcher makes of every pair of stations), the same with `--align` (guided three ways, `pi/slam/guided_match.hpp`), and `--align-list` (a dry
  run for each of many alignments, without the look-up and with it).
* A join counts as **wrong** when the transform puts B over 0.6 m or 15 degrees from where it belongs, where the maps overlap: at B's station nearest
  the middle of the evidence, against A's truly nearest station.

## 2. Why the 12 pairs lack matches

They hold 6949 pairs of stations. In 461 the cameras truly stood within 0.35 m of each other, and in 355 of those the sweeps are turned by at most 100
degrees, so they share a view. What became of the 355:

| | pairs |
|---|---|
| never tried: not among the 6 that look most alike | 42 |
| never tried: the screen finds under 8 matches | 11 |
| tried, refused: two motions explain the same matches (a flat wall) | 97 |
| tried, refused: too few matches (48), or too few inliers (53) | 101 |
| tried, refused: inliers in a narrow band of the picture | 49 |
| tried, refused: two different motions fit (repeated structure) | 26 |
| tried, refused: inliers in too few places of the pictures | 1 |
| accepted, with a heading only | 20 |
| accepted as one place | 8 |

* **Not the choice of pairs.** 85 % were tried. Of the 53 that were not, the matcher accepts none when it is given them (43 have too few matches). Over
  all 5315 untried pairs it accepts one one-place match, and that one is wrong.
* **Not the distance either:** a join has no limit on the distance between stations.
* 6 of the 12 map pairs have no right one-place match among all their pairs of stations, tried or not.

## 3. Guiding the matcher: no gain

3 rough placements (0.25 m an axis, 5 degrees) and 8 wrong ones for each of the 20 pairs. Every pair of stations that the placement puts within 0.8 m was
matched four ways. A match counts when its heading is within 20 degrees of the placement's.

| the matcher | rough: one-place matches right / wrong | headings (over 10 degrees wrong) | placements with a right one, of 60 | wrong placements: one-place matches |
|---|---|---|---|---|
| as it is, on every near pair | 33 / 2 | 162 (23) | 26 | 0 |
| the alignment as its estimate | 14 / 0 | 157 (24) | 12 | 0 |
| the turn chooses between two motions | 33 / 2 | 164 (25) | 26 | 0 |
| ... and features compared only within the turn's window | 31 / 0 | 144 (18) | 26 | 0 |

No way of guiding gives more placements a right match than no guiding. The turn settles many of the flat-wall refusals (805 become 466), but all but 2 of
those settled then fail another gate: mostly the band is too narrow, or the heading too uncertain. Passing them would mean loosening the gates that
tell a repeated wall from the same place, so this was not wired in. `guided_match.hpp` is a study.

## 4. What works: look B's stations up on A, then ask the operator

The matches of a refused pair still hold the true motion. The finder lets all the matches of all of A's stations vote for one pose of a sweep. On its own it is
not good enough to trust: on the 12 refused pairs 77 of the 141 places with a score of 40 and a lead of 5 are right (within 0.5 m and 15 degrees), and 27
are 0.5 to 1.4 m off with the right heading, as a repeated wall shifts them. But its wrong places rarely agree with each other and with the operator.

The rule (`map_join.hpp` `search_check`) runs only with an alignment, and only when the join would otherwise be refused because the evidence is too thin or a
tie that the alignment allows both ways of. A refusal because something contradicts the alignment, or because of a strong rival, stands.

* Each of B's stations is looked up on the **whole** of A. The finder is told nothing of the alignment, so a place cannot agree with the operator because
  the operator said so. A place counts from a score of 40 and a lead of 5 over the runner-up.
* B is placed by the largest set of places that agree with each other (0.45 m and 12 degrees) and may stand with the alignment (as a one-place match may): at
  least 3 stations, two of them 0.3 m apart.
* **The gates against repeated texture:** refused when a rival set that the alignment also allows has at least 2 places of its own and half as many as
  the set has that it has not; when a rival anywhere on A has more of its own; and when the matcher's own pairs contradict the set.
* The alignment has no weight in the result. The places are edges of the graph (0.15 m, 3 degrees), and the solved join must still lie where the operator put it.

**Without an alignment nothing changes:** the 20 tuning pairs and the 8 real pairs of [2026-12-14-join-maps.md](2026-12-14-join-maps.md) give the same output before
and after, line for line (the times aside), and the look-up never runs (`test_map_join`).

## 5. What it does, with the truth known

Only the map pairs refused alone; 10 placements of each kind a pair (*aimed*: 4 at each place where a wrong one-place match, or a wrong place of the finder,
would put B, the first exactly there). Joined without the look-up, then with it; in brackets how many of those are wrong.

| the operator's placement | tuning, 12 map pairs | held out, 45 map pairs |
|---|---|---|
| good (0.1 m an axis, 2 degrees) | 20 → 70 of 120 | 46 → 191 of 450 (190 in a second run) |
| rough (0.25 m an axis, 5 degrees) | 19 → 65 of 120 | 47 → 180 of 450 |
| 0.6 to 1.2 m off | 15 → 35 of 120 | 34 (2) → 91 (2) of 450 |
| 1.2 to 3 m off, some turned by 90 to 270 degrees | 0 → 0 of 120 | 0 → 0 of 450 |
| aimed | 0 → 14 of 212 | 4 (4) → 22 (4) of 260 |

* **Map pairs** a rough placement joins at least once: 3 → 8 of 12, and 6 → 20 of 45. The others stay refused, with good placements too.
* **How far off:** B's origin, all rough joins with the look-up: 0.19 to 0.51 m (median 0.27) on the tuning pairs, 0.01 to 0.45 m (0.12) held out. Where the
  maps overlap: 0.04 to 0.30 m (0.08) and 0.04 to 0.37 m (0.12).
* **The wrong ones** are one held-out map pair, 0.88 m off, and it joins without the look-up too: wrong one-place matches of the matcher that a wrong
  alignment lets through (the case [slam.md](slam.md) names). The look-up runs only after a refusal, so it does not catch them.

**A stress run, after the rule was fixed:** both orders of every two maps, B also begun 4 and 8 stations later, new placements.

| the operator's placement | tuning maps, 80 pairs refused alone | held-out maps, 290 pairs refused alone |
|---|---|---|
| rough | 65 → 178 of 480 | 108 → 526 of 1740 |
| 0.6 to 1.2 m off | 73 → 174 of 960 | 151 (12) → 496 (12) of 3480 |
| 1.2 to 3 m off | 3 → 3 of 960 | 5 (2) → 5 (2) of 3480 |
| aimed | 45 → 103 of 1080 | 59 (14) → 115 (14) of 1232 |

The look-up added 483 joins in the first table and 1091 in the second, and took none away. None of the added ones is wrong: the farthest is 0.46 m off in the
overlap, the most turned 9.4 degrees. The tries are far from independent: they share 38 twin maps of two worlds.

## 6. The real maps

Seven real maps, every two of them, the home held out, the operator at 0.15 and -0.15 m and 4 degrees (the home says 0, 0, 0), one placement a pair. **The
look-up joins none that was not joined before.** Of the 21 pairs 10 join either way. 6 are refused before the look-up: 3 by a strong rival, 3 because the
matches contradict the operator. In 5 it ran and refused, each time for a rival set that the alignment also allows:

| A + B | stations of B with a place | agree with the operator | the rival's own, against the set's |
|---|---|---|---|
| 12-10 18:12 + 12-10 22:29 | 64 of 74 | 9 | 2 against 2 |
| 12-10 18:12 + 12-12 16:44 | 38 of 52 | 12 | 6 against 8 |
| 12-10 22:29 + 12-11 16:33 | 25 of 47 | 4 | 5 against 4 |
| 12-10 22:29 + 12-12 16:44 | 30 of 52 | 3 | 2 against 3 |
| 12-11 16:33 + 12-12 21:01 | 41 of 61 | 12 | 3 against 3 |

So the finder does find places on real maps, and they split. Why was not looked into. One possible reason is that real maps bend more than the twin's, so two sets
that say nearly the same are more than 0.45 m apart somewhere; whether such rivals may be merged is the next thing to try. The rule was not tuned here: these
maps have no truth beyond the home.

## 7. Time

`slam-join --dry-run`, one thread on the lab server (load 3 to 6 from other work, nothing else of this study running), the look-up left out and in, where it ran:

| | without | with the look-up |
|---|---|---|
| 10 twin pairs (22 to 31 + 15 to 40 stations) | 0.8 to 1.5 s | 2.1 to 4.4 s |
| 12-10 18:12 + 12-10 22:29 (74 stations of B) | 10.9 s, 41 MB | 42.1 s, 76 MB |
| the four other real pairs of section 6's table | 5.3 to 7.6 s, up to 42 MB | 23 to 29 s, up to 75 MB |

On the Pi 4, at the 4 to 6 times slower these records assume (not measured): 1.5 to 4 minutes for a real pair, where the join without it takes 20 to 65 s. The
service joins on its worker thread, a stop still cuts it short between two stations, and `maprun join` waits 10 minutes.

## 8. The host test

`test_map_join` (`align_search`), with a stand-in finder: four places join the maps within 0.12 m; another rough placement gives the same transform bit for bit; a
wrong one is refused; two places, weak ones, all at one place, or too uncertain are refused; stations that disagree are left out; two shifted together
by 0.8 m refuse the join; as many places elsewhere do not, one more does; the matcher's pairs that agree stay and those that contradict are left out or
refuse it; no look-up without an alignment, when the matches decide, or when they contradict it; a stop cuts it short.

Each rule was taken out in a copy, one at a time: 21 of 21 caught (two only after the test was made stronger).

## 9. Not checked, and open

* The rover, the Pi's time and memory, and the live stack. The check to make is the one of the alignment's record, with a pair that needs the look-up.
* A real pair that the look-up joins (section 6).
* The twin's walls repeat every 0.4 m. A real room with a longer repeat, and a placement wrong by just that much, is the case that could still fool three
  stations. The reply's "look at the walls" stands.
* The twin never put three wrong places together: of the 64 wrong ones over the 45 refused held-out pairs, at most two agreed. With a stand-in finder, three
  stations shifted by the same 0.8 m and an alignment off by the same amount do join, 0.8 m wrong (a reviewer's test). Two right places refuse it.
* The reply says how many of the matches used are looked-up places, first, with "look at the walls". `MapJoinReport` has no field for it.
