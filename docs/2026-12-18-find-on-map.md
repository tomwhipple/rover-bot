# Finding the rover on a saved map from one sweep (2026-12-18, rover-bot#45 Next 5)

Result in one paragraph: `pi/slam/map_find.hpp` takes a standing sweep and a saved map's stations and says where the rover is, or "not found".
**It does not meet the bar (no wrong "found" on held-out data), so nothing on the rover uses it.** On held-out twin maps with truth one sweep is found in
285 of 4306 trials (6.6 %), 281 of them right (median 0.06 m and 1.2 degrees off) and **4 wrong, all about 1 m off** along a wall whose texture
repeats. **Most of the finds are the start:** every twin run begins at the same pose, and the first two sweeps of a run are found in 198 of 422 trials, none
wrong; **every other sweep in 87 of 3884 (2.2 %), 4 of them wrong, 1 in 22**. That is the number for #45, where the rover may stand anywhere. On held-out real maps two of 90 same-map finds are plainly wrong (101 and 77 degrees off, between neighbours that are right in heading); the
real maps' own places are too uncertain to judge the rest to 0.5 m. A map of a different place was never taken for this one (0 of 5881 trials). The
library, its test and the offline tool `slam-find` are in the repo for the next try; section 6 says what would change the answer.

Everything here is numbers. No camera picture was opened: the programs read the keyframes' saved ORB features. No twin was run for this record.

## 1. Why not the matcher's verdicts

The obvious way is `match_pair` against every saved station, then a vote of the accepted pairs. Across two runs of one twin world it has too little to
vote with: of 1072 sweeps of the tuning maps (up to 30 candidates each) 769 have no accepted pair, 220 one, 73 two and 10 three or more. A pair gives no
distance either, and 46 of the 295 direction-only claims were over 8 degrees off in heading.

So all the matches of all the pairs vote for one pose, also those of pairs the matcher refuses (the header of `map_find.hpp` has the method). What each
part was worth on the tuning sweeps, as the share whose BEST pose is right (found or not): matches and headings alone 19 %; with the distance limits (a
point cannot be under the floor, nearer than 0.10 m or past 8 m) 28 %; with a looser descriptor test and 1 degree of heading slack 42 %; with a
station's worth damped instead of cut off 46 %.

"Found" needs 3 stations that agree, two of them 0.3 m apart, a score of 160 and a lead of 40 over the best other place (more than 0.5 m or 15 degrees
away).

What each rule does with the others in place (the tuning twins' 1340 trials on a map of the same world, each rule taken out of the finished finder; run after the held-out
data was seen, and nothing was changed for it):

| without | best pose right | found | wrong |
|---|---|---|---|
| nothing (as it is) | 530 | 23 | 0 |
| the distance limits | 355 | 5 | 1 |
| the head's offset | 517 | 19 | 0 |
| the slack in heading | 551 | 21 | 0 |
| the check that a point is in front | 537 | 25 | 0 |

Only the distance limits clearly earn their place. The last two are kept because every number here is of the finder with them, not because they help. Of the verdict's
four rules the lead and the score do the work: over the held-out twins' 5606 trials the lead alone refuses 200 (43 of them wrong), the score alone 79 (1
wrong), the 0.3 m alone 2 (none wrong) and the 3 stations alone none. With one sweep those two are a guard, not a filter.

## 2. Data, and what was held out

| set | maps | used for |
|---|---|---|
| twin `2026-12-14-join-twin` (lab, doorway; 5 seeds each) | 10 | tuning |
| real 12-10 18:12, 20:59, 22:29 | 3 | tuning |
| twin `2026-12-15-remaining-accepts/runs/45-accepts` (lab_home, doorway_home; 5 each) | 10 | held out |
| twin `2026-12-17-new-head-error/runs` (lab, 9 new head and 9 old mast) | 18 | held out |
| real 12-11 16:33, 12-11 20:21, 12-12 16:44, 12-12 21:01 (begun on the marker) | 4 | held out |
| real 12-09 20:44, 12-09 23:30, 12-10 00:11 (no marker: same-map trials only) | 3 | held out |

The twin sets are under `~/rover-data/analysis`, the real maps under `~/rover-data/maps`. The twin split was fixed before any result was read. The thresholds
were set on the tuning maps and not touched after the held-out run. Two things were done with the held-out maps before that run:

* **The matcher ran on them before any tuning.** A scratch program wrote `match_pair`'s verdicts for all pairs of the held-out twin maps and for some real pairs
  at 01:05 to 01:09; the first tuning run of the finder is from 01:10. The commands kept show the files being read for the tuning twins only, so nothing
  was chosen from the others, but they were there.
* **The real split was redrawn after the real maps had been joined.** `slam-join` ran on all 45 pairs of the ten real maps, and which pairs it refused and where it
  put the rest was read; a minute later the split changed. Before: the four oldest maps for tuning. After: the table's. The reason was that only
  maps begun on the marker have a joined placement to compare with. No real trial of the finder had been run then, but the choice was made knowing the joins,
  which are also what the "other map" trials are judged against.

* **The trials.** `slam-find --all [--sweeps N] --csv FILE MAP [FROM_MAP]` for every ordered pair of maps in a set, every station of FROM_MAP a trial. With one map
  (a revisit) the stations made within 120 s of the sweep are left out, so it never meets frames taken seconds before from the same spot.
* **Trials are not independent.** The same sweep is tried on up to 10 maps, and neighbouring sweeps see the same things: the 285 twin finds come from
  101 different sweeps on 23 maps.
* **Right** on the twin: within 0.5 m and 15 degrees of the sweep's true place, taken from the truly nearest station of the map and carried to that
  station's SAVED pose, because a place on a bent map is a place beside its stations. Against the true pose in the start's frame ("absolute") one more
  find is wrong (5, not 4).
* **Right** on real maps: against the sweep's own saved pose (same map), or the pose `slam-join` gives it (two maps). Both are the odometry's, bent
  by the solve; the record of 2026-12-10 (landmark-matching-real) has the pose 0.13 to 1.76 m off at the triangle. They can judge a heading, not a place to
  0.5 m.
* The scoring scripts were scratch and are not in the repo; the rule above is all they do.

## 3. One sweep

| twin | trials | found | wrong |
|---|---|---|---|
| tuning, other run of the same world | 1072 | 23 (2.1 %) | 0 |
| tuning, same map, 120 s left out | 268 | 0 | 0 |
| tuning, the other world (lab and doorway) | 1340 | 0 | 0 |
| **held out**, lab (level camera) | 564 | 14 (2.5 %) | 0 |
| **held out**, doorway (level camera) | 476 | 16 (3.4 %) | **4** |
| **held out**, lab, new head | 1384 | 95 (6.9 %) | 0 |
| **held out**, lab, old mast | 1296 | 158 (12.2 %) | 0 |
| **held out**, same map, 120 s left out | 586 | 2 | 0 |
| **held out**, the other world | 1300 | 0 | 0 |
| **held out**, real sweeps on twin maps and back | 4581 | 0 | 0 |

The right ones are 0.06 m (median), 0.14 m (p90), 0.39 m (most) and 1.2, 2.8, 13.8 degrees off. Where the map has a station near the sweep (heading
difference in degrees plus 60 a metre under 30) 257 of 1200 are found, 255 of them right.

**Where the finds are.** All the twin runs start at one pose, so the first sweeps of two runs see the same view, which a rover put down anywhere does not get:

| held-out twins, same world | trials | found | wrong |
|---|---|---|---|
| sweeps 0 and 1 of a run | 422 | 198 (47 %) | 0 |
| **every other sweep** | 3884 | 87 (2.2 %) | **4: 1 in 22 finds** |
| by place: truly within 0.5 m of the start | 619 | 138 (22 %) | 0 |
| by place: further from it | 3687 | 147 (4.0 %) | 4: 1 in 37 finds |

**The four wrong ones** are sweeps 7, 16, 17 and 18 of doorway seed 5 on the map of seed 3, 1.07, 0.81, 0.82 and 0.81 m off with 4 to 12 stations in
agreement, scores 165 to 459 and leads 59 to 168. The finder says the sweep stood 0.1 to 0.3 m from stations that truly stood 0.8 to 1.1 m from it.
**The cause is the walls' texture, which repeats every 0.4 m** (`sim/worlds/parts/base.xml`). With the true poses, the two rays of each match were followed to the
wall: the north wall (y = 2) for sweep 7, the partition for 16 to 18. Of the agreeing stations' 5608 matches 5096 (91 %) meet that one flat wall with both rays, and
5072 of those join two points at the same height a whole number of repeats apart, within 3 cm: 3639 of them two repeats (0.8 m). At 16 to 18 most
agreeing stations say two, and the finds are 0.8 m off; at 7 two stations say two and two say three, and the find is 1.07 m off. (Sweep 15, a right find
on the same partition: 641 of 962 at zero.) So the stations that agree do so because they look at the same wall, and their number is not independent
evidence. The floor, which repeats every 0.5 m, is not the cause: followed to the floor instead, 3 to 26 % of the matches that look down
join points a whole number of its repeats apart (within 0.1 m on both axes; chance is 16 %).

Higher thresholds do not remove them: at a lead of 80 and a score of 300, 29 are right and 3 are still wrong.

**A rule tried after the held-out data was seen, so its numbers are no evidence for it.** The stations that agree may stand close together: counted at 0.3 m from each
other they are only 2, 5, 2 and 4 places for sweeps 7, 16, 17 and 18. `FindConfig::min_places` (`--set min_places=3`) asks for a number of places. At 3:

| | found | wrong | right ones lost |
|---|---|---|---|
| tuning twins | 23 of 23 | 0 | 0 |
| held-out twins, same world | 265 of 285 | 2 of 4 | 18 of 281 |
| ... the sweeps after the first two | 75 of 87 | 2 of 4 (1 in 38 finds) | 10 of 83 |
| held-out real, same map | 85 of 90 | both plain ones stay (4 and 7 places) | 3 of 50 |

(Two runs' maps only, without the same-map trials: 17 of 279 right ones lost.) It halves the wrong ones and cures nothing, and the tuning maps, with no wrong find, give no
reason for it. It is in the code, off (1), for the next try on new maps; all numbers elsewhere in this record are without it.

| real | trials | found | within 0.5 m and 15 deg | over 0.5 m | over 15 deg |
|---|---|---|---|---|---|
| tuning, same map | 312 | 140 | 105 | 35 | 0 |
| tuning, other map (the join's placement) | 386 | 102 | 37 | 65 | 1 |
| **held out**, same map, begun on the marker (4) | 233 | 58 | 35 | 22 | 2 |
| **held out**, same map, older (3) | 150 | 32 | 15 | 16 | 4 |
| **held out**, other map (the join's placement; 10 ordered pairs) | 565 | 55 | 51 | 4 (0.50 to 0.54 m) | 0 |

By the letter of the rule (0.5 m) the real maps have many wrong finds, on the tuning maps already. Most are the reference: on 12-11 20:21 the "error" is 0.9 to
1.5 m from station 45 to 72, find after find, with the heading within 11 degrees (station 59 apart). Two are the finder's: station 59 of that map (77 degrees and 2.19 m
off; its found neighbours 58 and 60 are 2 degrees off) and station 7 of 12-10 00:11 (101 degrees and 2.80 m; its neighbours 4, 8 and 9 are 2 to 12 off).
Three on 12-09 20:44 are 29 to 30 degrees off together: the map's heading or the finder's, not known. The sixth over 15 degrees is station 51 of
12-12 16:44: 16 degrees and 0.49 m off, just over the one line and just under the other, with nine stations at nine places in agreement, a score of 219 and a lead
of 48; none of the four stations before or after it is found, so nothing beside it says whether the map or the finder is off. It counts as wrong by the rule and
is not one of the two plain ones. All ten real maps show the
lab: **there is no real map of a different real place**, so the refusal of one rests on the twin's two worlds and on real against twin, which is easy.

## 4. Several sweeps (a study: the thresholds are for one)

| held-out twins | trials, same world | found | wrong |
|---|---|---|---|
| 1 sweep | 4306 | 285 (6.6 %) | 4 |
| 3 sweeps, the odometry between them | 3884 | 942 (24 %) | 35 |
| 5 sweeps | 3464 | 1411 (41 %) | 47 |

No find on the other world (1200 and 1100 trials). More sweeps find more and do not cure the wrong ones; at 3 sweeps, a lead of 80 leaves 4 wrong to 492 right.

## 5. Cost

On mira, one thread, nothing else of this work running (load 3 to 9 on 32 cores): 77 ms median, 152 ms p90, 278 ms most a query on the twin maps (2600 queries);
329 ms median, 443 ms p90, 473 ms most on a real map of 73 stations (12-11 20:21). At the 5x these records use for the Pi 4 that is about 0.4 s and 1.6 to 2.4 s:
an estimate, not run on a Pi. It allocates about 2 MB for each station matched (24 at most a sweep).

## 6. Why it is not wired, and what would change that

The bar was no wrong "found" on held-out data. There are four on the twin, 1 in 22 finds away from the runs' first sweeps, and at least two on real maps. Away
from the start it also finds little: 2.2 % of the trials. One wrong start draws into the wrong place
of a saved map; a "not found" only begins a new map, which can be joined later. So the start is unchanged, and there is no setting and no shadow mode.

What might change it, none of it measured here:

* **A second look that the first cannot fool.** Agreement between two finds a leg apart would have caught the two real ones (their neighbours disagree), not
  the twin's three in a row, which are all shifted by the same 0.8 m. That needs something other than the pictures: the ToF sensor's distances round the
  sweep against the saved grid at the pose found. But the shift is ALONG the wall that repeats, and the distance to that wall stays the same: only other
  surfaces show it (the wall across its end, a doorway, furniture), and only when the sensor reaches them from there. So the check has to ask that
  the sweep met such a surface, and say "not found" when it did not.
* **Evidence from more than one surface.** All four wrong ones rest on one flat wall. A rule that the agreeing matches lie on two surfaces that are not parallel
  would see that, where the number of stations or of places does not.
* **Trials that start elsewhere.** The twin runs share their start, so most finds say little; maps of one world begun at different places would.
* **Straighter maps.** The vote lets each station be 0.12 m and 1 degree off its neighbours; saved poses that keep to that would allow a tighter vote.
* **Real truth.** Sweeps at measured places in the lab (tape marks), and one saved map of another room. Without them no threshold can be defended
  on real pictures.

## 7. Checked, and not

* `test_map_find` (synthetic rooms, under ASan and UBSan): found within 0.25 m and 4 degrees; another room, a hall with two ends alike, stations all at one
  place, two agreeing stations of three and a map of two stations are refused, each for its own reason; a bent map; three sweeps; each threshold just over what
  a good find has refuses it; one match's vote in each bin of distance (the floor, the least and the greatest distance, behind the cameras); the slack in
  heading; the head's offset, to 1e-9 m.
* Each of those rules taken out in a copy of the header, one at a time (16 copies): the test fails for every one. The first version of the test passed without
  seven of them.
* The rebuilt `slam-find` gives the same 12877 held-out one-sweep rows as the build the tables are from, but for the time.
* `match_pair`'s pooling is now a function of its own (`pool_matches`), for the finder to share; its tests pass unchanged.
* Not checked: the Pi's time and memory, sweeps with people or changed light as such, real maps made with the new head (none was in the sets).
