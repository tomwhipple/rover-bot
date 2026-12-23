# How thick the camera draws walls and the door frame (2026-12-23, part of #44)

**Result.** On the twin's recordings the camera layer draws the doorway's frame 7.9 cm into the free floor and 2.0 cm into the solid, per metre of drawn face
(walls 5.6 and 4.2 cm); a map with exact feet and the lens at its true place would have 0.3 and 3.8 cm. The largest cause is the **range error of the
floor boundary**, not the cell size. A rule chosen on seven recordings takes 13 to 14 % off on the other 45, where the bar was a third, and more of the frame goes
missing. It is **not shipped: the map is drawn as before**. The measuring tool, the replay option it needs and this record are what this change adds.

## Method

`sim/wall_thickness.py` replays an existing twin recording that has a `truth.csv` with `slam-replay --map --camera-only` (new: the layer as the service sets it up with no range sensor),
draws the floor grid again from the replay's range log at the simulator's true pose, and compares it with the footprints of the world's solids. The second drawing is a numpy copy of
`FloorLayer::apply()`; it is checked against the C++ grid of the same replay first, and a run that differs in more than 1 % of its cells is refused (seen: 3 to 18 cells of 4000 to 5000).
Each cause is then taken away on its own. No simulator was run and no picture was opened.

| measure | meaning |
|---|---|
| excess | area of occupied cells in the rooms' true free space within 0.30 m of a solid, over the length of face that is drawn: the side the rover drives |
| > 5 cm | the part of it that lies more than 5 cm from the face |
| behind | occupied area inside the solids or outside the rooms, over the same length |
| missed | share of the face samples a used frame saw within 1 m that have no occupied cell within 5 cm |
| freed | true cells occupied today that become free (planner's limits, +8 and -8) |
| clearance | the doorway's narrowest column, as the planner measures it |

52 recordings of 2026-12-14 to 12-21: 26 in `doorway_home`, 26 in the lab world; the mast of before 12-14 (165 mm), a level 267 mm camera, and the new head (8 runs, **lab world only: no
doorway recording has the new head**).

The measures, the sets (7 to tune on, 45 held out) and the bar were written down before the first map was measured. One measure was corrected afterwards: as first written, the outer
face of a 10 cm outer wall could count as drawn; the tables here have it right. The verdict was made with the first form and is the same with both (below).

## The split (all 52 runs, true pose unless stated; cm)

| | walls: excess | > 5 cm | behind | missed | frame: excess | > 5 cm | behind | missed |
|---|---|---|---|---|---|---|---|---|
| as drawn today | 5.64 | 2.76 | 4.19 | 43.9 % | 7.88 | 5.09 | 1.98 | 38.0 % |
| lens at its true place | 4.45 | 1.19 | 5.01 | 43.0 % | 6.61 | 3.51 | 2.03 | 34.2 % |
| exact range, lens as today | 3.72 | 0.01 | 1.18 | 14.2 % | 3.05 | 0.17 | 1.36 | 30.6 % |
| exact range, lens at its true place | 0.60 | 0.00 | 4.71 | 14.8 % | 0.26 | 0.00 | 3.83 | 15.9 % |
| no feet from the picture's bottom row | 5.23 | 2.57 | 2.01 | 48.0 % | 6.05 | 3.63 | 0.81 | 51.0 % |
| marks to 0.75 m only (today 1.0 m) | 5.05 | 2.27 | 5.82 | 69.1 % | 6.72 | 4.57 | 2.43 | 58.3 % |
| at the filter's pose (what the rover has) | 7.20 | 5.95 | 3.27 | 81.5 % | 10.79 | 10.24 | 0.36 | 95.5 % |

The effects overlap, so the differences do not add up to the total.

- **Range error of the boundary** (scatter, false and late feet): the largest, about 5 cm of the frame's 7.9 and nearly everything farther than 5 cm from a face. Of the feet the picture puts
  within 1 m, 21 % have nothing solid within 0.3 m beyond them (37 % on the new head). On the new head a foot on a real face 0.5 to 1.0 m away reads 1 to 2 cm far in the median and is within 5 cm in
  71 to 84 % of cases, but the nearest tenth is 18 to 31 cm short. In the lab world the old mast reads walls nearer than about 0.6 m some 40 cm too far (the dark skirting taken
  for floor).
- **The lens's place: a placement error in the layer**, 1.2 to 1.3 cm. With the pan mount the layer puts the lens on the pan axis (`FloorConfig::camera_ahead_m` = 0), but the mount's own
  setting has it 27 mm ahead (old mast 50 mm), and the picture's ranges are from the lens. Every foot *and* every free cell is drawn that much too near.
- **Feet in the picture's bottom row**: about 1.8 cm on the frame, 0.4 cm on walls. Such a foot says "nearer than the blind strip" and is drawn at the strip's edge, which may be behind the
  object: through a 10 cm frame it lands in the next room, which is why "behind" falls most here.
- **Cells and bearing smear together**: 0.3 to 0.6 cm on the driven side. A mark is one cell deep from the foot's row away from the rover, so its thickness falls into the solid.
- **Far marks that near views do not overwrite**: 6231 occupied cells lie 5 to 30 cm in front of a face; 79 % were later looked at from at least 5 cm nearer, and in all but one of those the last such look
  left the cell alone, because it fell into the strip between the certified floor and the foot (one sigma). Only 55 ever got a free vote. Dropping far marks altogether is no
  cure: it takes 0.6 to 1.2 cm off and misses 20 to 25 points more.
- **Pose drift** (it comes on top; the layer cannot mend it): +1.6 cm on walls, +2.9 cm on the frame, and it moves the drawing, so that nearly all of the true frame is
  missed (95.5 %).

**The "26 %"** (marked cells within 5 cm of a true surface, in the issue and in the doorway record). For these recordings the figure is 36 % at the true pose and 12 % at the filter's pose; with
the lens at its place 44 % and 12 %. So it is mostly pose drift and foot scatter; the systematic part, "closer than they are", is the lens's 27 or 50 mm.

## The fix that was tried

Chosen on the seven tuning runs: (1) a bottom-row foot draws nothing where the layer already holds an occupied cell inside the blind strip on that ray; (2) a cell between the certified floor and a foot
whose own cell is already occupied loses marks, down to unknown and never to free.

| held out, 45 runs | bar | walls | frame |
|---|---|---|---|
| excess | -33 % | 5.66 to 4.85, **-14 %** (measure as first written: -18 %) | 8.04 to 7.00, **-13 %** (-12 %) |
| missed | at most +1 point | **+3.2** | **+9.5** (+9.2) |
| freed | at most 1 % | 0.5 % (15 of 2865) | (counted together) |
| clearance | up | | up in 4 of 24 doorways (three of them by less than 4 cm), same in 20 |

**Missed**, on excess and on what goes missing. On the tuning runs it had looked twice as good (-29 % and -32 % in the first form).

After the verdict, on the same held-out runs, so only a hint for a next try: the lens at its place alone frees 171 of 2865 true cells (6 %), because the late foot and the
one-cell-deep mark now hide part of the error. The lens at its place, feet drawn in the cell they fall in, and both rules above: walls -21 %, frame -31 %, 2.8 % freed; with the certified
floor left where it is drawn today: -22 %, -27 %, 1.4 % freed, one doorway's clearance down by 1 cm. Those miss the bar too.

## What it would take

1. **A taped distance** from the lens to a wall's foot at 0.4 to 1.0 m on the real floor with the new head (#44, Next 4). The lens's place, the late foot and the one-cell-deep rule partly
   cancel, so they have to be corrected together, against a real reading.
2. **Fewer false and scattered feet**: this is most of the thickness, and it is made in the floor follower, not in the grid.
3. **Less pose drift** (#45); at the filter's pose the frame is missed almost entirely, whatever the layer draws.
4. A range from the time-of-flight sensor at the frame (#143).
5. Doorway recordings with the new head; without them none of this can be judged for the rover as it is now.

## Not checked

- Real recordings: they were not replayed, because the drawing does not change. The check "no new free cell where the rover got stuck" is due with the next candidate.
- The twin's floor and walls stand in for real ones; the foot error on the real floor is not known.
- `rover-data/analysis/2026-12-23-frame-thickness` on mira has the declaration, the scripts, the tables and the rejected change as a patch.
