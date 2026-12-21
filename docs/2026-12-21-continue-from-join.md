# Continuing map A from here, through a join (2026-12-21, rover-bot#164 Next 4)

Result in one paragraph: the rover stands in a map B, its pose verified, and the operator knows the room is also in an older saved map A. A new map
command, `MAP_COMMAND_JOIN_AND_CONTINUE` (`maprun continue A`), saves B, joins it to A as `JOIN_MAPS` joins, and goes on with the joined map with the
rover's pose carried through the join. The join's evidence is the check, so the next start takes the pose as verified (no `CONFIRM_POSE`); the load
marker carries the pose and its uncertainty. Separately, every join now copies the rest record of the map whose last pose it keeps, with the pose
carried the same way. A `join --load` therefore gets a view check at the next start, as any load does, and once that check passes the restart after
it continues the joined map. On 2026-12-16 the twin instead found no home marker in 20 s and began a new map. Tested on the host (the join in a maps
directory, the service with a stand-in join, the marker, the wire against robo-control's classes). Not tried on the twin's bus or on the rover yet.

## 1. What went wrong on 2026-12-16

The daytime run joined two twin maps and loaded the result (`join lab-a lab-b --name C --load`). The mapper restarted on C:

* the pose was the joined map's last pose: B's last pose, carried into the joined frame (`map_join.hpp` writes the newer map's). It was marked
  unverified, because a join's revision is not clean and has no rest record, so no view check could run;
* an unverified pose writes no rest record (`station_keeper.hpp write_rest`: "a guess is never made into the next start's evidence"). The
  revisions saved on C after that had no record either;
* the next restart was a verified start of C. With no rest record, only the home marker could place the rover (`start_rule.hpp`). The rover was
  not facing the marker, the 20 s window passed, and a new map was begun.

Two separate things were missing. A join's output had no rest record, though the record of the map it took the last pose from is just as good
in the joined frame: the frame is the same picture, and only the pose moves. And there was no way to say "I am standing in B, and B is part of A,
so go on with A from here", with the join's own evidence instead of the operator's word.

## 2. The rest record carried with the join

`join_maps` (`pi/slam/map_join.hpp`) already wrote the joined map's last pose: the last pose of the map saved later, moved by the correction of
that map's station nearest it (joined o saved^-1, the same correction the grid is re-drawn with). It now does the same with that map's rest record
when the record is for the revision the join read (`load_rest_record`):

* `rest.jpg` is copied byte for byte, so its size and CRC-32 still match the record;
* `rest.txt` keeps the pan, the time, the boot id and roverd's word (`roverd_run`: the adapter instance and its count of motion commands);
* the revision becomes the joined revision, the pose is carried as the last pose is, and the variances get the join transform's own covariance
  added, with the heading's share at the pose's distance from the frame's origin (the lever arm: a heading error of T turns a pose 5 m out by
  5 m times that error).

The view check of the next start then judges the rover against that frame as it would have judged it against B. If roverd ran on and relayed no
command since B's save, the normal bound applies; otherwise the tight one. A `join --load` start is a load, so the check only ends "unverified"
when it agrees (`new_on_differ` is false for a load). Once it agrees, the run writes rest records of its own, and the next restart continues the
joined map. If the rover was not where B left it (the 12-16 run had the mapper on a third map), the check differs and the pose stays unverified,
which is the right answer: nothing knows where the rover is.

The plain join and `slam-join` carry the record too. The record is best effort: a join whose record cannot be written still stands (it was so
before).

## 3. The command

```
MapCommand kind = MAP_COMMAND_JOIN_AND_CONTINUE (10)
  join_a      the saved map to go on with (A)
  join_b      the name the map being built (B) is saved under; empty: its own name, or its map id when it has none
  name        the joined map's name; empty: join-<A>-<B>
  dry_run     save B and compute the join; nothing else saved, no restart
  has_align, align_*   an operator's alignment, as for JOIN_MAPS
```

What roverslam's map service does (`explore_service.hpp join_and_continue_request`):

1. It refuses at once, before anything is saved, while a run is on or a join runs or roverslam restarts (`BUSY`); while the pose is LOST
   or UNCERTAIN (`POSE_LOST`) or the map is unverified (`MAP_UNVERIFIED`), because carrying a guess through a join would make it look checked; with no fresh pose
   or with the rover moving (the same test as `CONFIRM_POSE`); for a bad name, for A being the map being built, or for the joined map's name being B's
   (`BAD_NAME`); for an A no saved map has (`NO_SUCH_MAP`); and without a maps directory.
2. It saves B (a revision now, with a rest record when the rover stands, as any save does) and notes the filter's pose and the revision's number.
   The join refuses if B was saved again before it read it (`JoinAsk b_seq`), so the pose carried is the one of that save.
3. It joins A and B on the worker thread as `JOIN_MAPS` does, with `JoinAsk carry`. The joined map's last pose and rest record are then B's even if
   A was saved later (`JoinConfig last_from_b`). The verdict carries that pose in the joined frame and its sd: the join transform's sd combined with
   the pose's own (B's rest record variances) and the lever arm, at least 3 cm and 1 degree.
4. When the join holds, B's save left a rest record (without it the pose's own sd is not known), the carried sd is at most 0.5 m and 20 degrees,
   and the filter's pose is fresh, still within 3 cm and 2 degrees of the pose at B's save, standing and not LOST, it writes the load marker with
   the carried pose and restarts. The marker names the joined map by the id the join wrote. The answer is accepted only when it goes on (or, with a
   dry run, would go on). A join that holds otherwise is saved, listed and not gone on with, and `reply_text` says why.

The marker (`map_dir.hpp parse_start_load`, `.start-load`): line 1 is the map id, as before. Line 2 is now one of

* `at-home <who>` (unchanged);
* `carried <x> <y> <heading> <sd_m> <sd_rad> <boot_id> <boot_ns> <who>`, the kernel's boot id and boot clock at the writing.

The carried pose holds only for the restart that follows: a start in another boot (the rover was powered off and may have been carried anywhere)
or more than 120 s after the writing (`map_dir.hpp carried_fresh`) loads the map and checks the pose as any load does. The boot clock, not the
wall clock, measures the age, because the Pi has no real-time clock and its wall clock jumps when it first syncs.

The next start (`main.cpp`) places the rover at the carried pose with that sd added to the filter's covariance. It runs no view check (the join
vouched, as the operator does with `at-home`), takes the pose as verified, and says so in the log and in `start-status.txt` ("pose verified by
the join: <who>, the join of 'A' and 'B'"). A `carried` line whose numbers are unusable gives a plain load, unverified, and so does an older
roverslam, which knows only `at-home`.

`MapJoinReport` gains fields 33 to 40: `continue_here`, `has_carried_pose`, the pose and its sd, and `continued`. `map_b` holds the name B was saved
under.

## 4. Choices, and why

* **The joined map, not A itself.** The issue said "A (or the joined map)". Going on with A alone would throw away what B saw, and A would keep
  growing from a pose that only the join placed, with B's stations never in its graph. The joined map holds both maps' stations and keyframes
  in one solved graph and one frame (A's, or B's when only B began on the home marker). It is what the join was for. A and B stay as they were.
* **The join's evidence as the check.** The pose in B is verified, and the join is the same join a dry run or `JOIN_MAPS` would make, refused on
  the same evidence. The carried pose has the uncertainty the join gives it; past 0.5 m or 20 degrees it is not taken at all, and a large one
  below that leaves the filter UNCERTAIN, so the explorer revisits before it trusts the map. That is the same treatment as a confirmed LOST pose. No view check is run at that start: the frame it would compare
  with is B's own last frame, taken seconds before, and it would add nothing but the restart's few seconds.
* **The pose at B's save, guarded.** A join takes seconds on the lab server and up to minutes on the Pi. A hand drive is not refused while it
  runs, so the pose that is carried is the pose at the save, and a move beyond a standing rover's jitter (3 cm, 2 degrees) cancels the
  continue. The joined map is kept, and the operator can load it and confirm.
* **Its own kind, not a flag on JOIN_MAPS.** The command saves the map being built, refuses on the pose's state, and its answer means "going on";
  `JOIN_MAPS` joins two saved maps and touches nothing of the live one. A console from before it shows "unknown command" for it, and a mapper from
  before it answers `REFUSAL_NOT_SUPPORTED`.
* **Not built: a console button.** `maprun continue A` is the way in for now. A button in the Map tab's Join group ("Continue A from here",
  enabled when the pose is verified and A is chosen) is Mac work, and is a Next item in the issue.

## 5. Tests

* `test_map_join` `service_carry`: with two twin-like maps begun on the home marker, a plain join writes B's rest record for the joined revision,
  and a start's `load_rest_record` reads it. The frame, the pan, `how` and roverd's word are B's; the pose is the joined last pose; the variances
  grew. With A saved later and `carry`, the pose and record are still B's. A dry run says the pose and writes nothing. The sd is at least the floor,
  the transform's and B's own. A B saved again after the asked revision is refused. A as the map being built is refused. B without a rest record
  still joins, with the pose, no record and `carried_own` false.
* `test_explore_service` `test_join_and_continue`: each refusal at once (an UNCERTAIN pose among them), with nothing saved; a B never named saved
  under its id; the join asked with `carry` and B's revision; the report from the start; the marker with the verdict's pose, the joined map's id
  and who asked; the restart. A dry run loads nothing. A move of 0.2 m or a LOST pose during the join, a join with no pose, with no rest record
  for B, with too large an sd, and a refused join do not go on.
* `test_map_dir` `start_load_marker`: the marker's lines read back, unusable `carried` lines give plain loads, and a carried pose is fresh only in
  its own boot and for 120 s.
* `test_map_command_wire` and `sim/tests/test_map_command_wire.py`: kind 10 and `MapJoinReport` 33 to 40 against robo-control's classes.

Not tested: the whole command on the twin's bus (save, join, restart, the start's log line), which is a daytime step, and on the rover.
