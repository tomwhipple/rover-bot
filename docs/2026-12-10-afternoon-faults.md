# 2026-12-10 afternoon: four faults on the real rover (rover-bot#123)

Build 9a6b91d, `slam_camera_stop = near`, rest gap 80 mm, camera only. Evidence: the recordings `20261210-210038` to `-214519`, the lab bus (`~/lab-sessions/robo/20261208-231756Z-biped_rover-5/bus.mcap`,
read with robo-control's `reader.py`) and the lab and mast video. Everything was replayed through the real code with `tools/camera_stops_run.sh` (the service's settings) and
`tools/floor_model_probe.py`; the stop lines come from each recording's `explore-trace.csv`. Helper scripts used are not kept in the repo (they read the same files as `tools/run_report.py`).

## 1. "Nearest floor end 30 cm ... 0 frames in a row": the no-floor rule, in the foot rule's words

**What fired.** Not a floor end. `explorer.hpp` has two other ways to stop that share one log line: the no-floor rule (3 sharp frames in a row whose floor model "does not describe the
floor", marked 30 cm from the lens, `nofloor_mark_m`) and the bottom-row bound (something at or inside the blind strip, put at the body's front: 0 gap, which reads as "-3 cm" because the lens is 3 cm
ahead of the front). Both printed the foot rule's text from stale fields: range = the mark (30 cm) or the gap less 3 cm; bearing = the last frame's foot bearing (0, default); "frames in a row" =
the foot memory's streak (0, because no foot was seen). So "30 cm, +0 deg, 0 frames" is the signature of the no-floor rule.

**Counts (trace of `20261210-214519`, 18 camera stops).** 1 real foot (stop 1: 11 cm, 7 frames), 1 bottom-row bound (stop 8: -3 cm, in front of the white tray), 16 no-floor stops (30 cm).
Over the lab runs of the afternoon (run.txt): no-floor stops 7 of 14 camera stops (210038), 4 of 7 (211543), 7 of 11 (212102), 2/7, 3/5, 2/5, 3/5, 1/2 (the doorway runs), 12 of 18 (214519): 41 of 90 camera stops.
The "-3 cm" stops: the home triangle and `-214519` stop 8 (bound, held 3 frames).

**Were the 16 right?** Frames at each stop (rover camera, Read by eye; `-214519` boot clock 3076.2 to 3405.0 s):
- right (something fills or blocks the view): 7 times the laundry pile, 3 times the white plastic tray low in front (3094.8, 3109.2, 3160.7: a real object, 0.3 to 0.5 m), once a door panel at 0.3 to 0.5 m. 11 of 16.
- wrong or doubtful: 3343.5 and 3384.2 (stops 11 and 17): open sunlit carpet through the bedroom doorway, nothing in the way; 3358.7, 3361.6, 3405.0 (stops 13, 14, 18): the pile to one side, a wall ahead
  at about 0.6 m with floor in view and the model not matching it (a short drive was possible; doubtful). 5 of 16.
- The rover also stood in a pocket (pile, tray, wall): "no leg could be driven" was close to true here. The hallway run is a poor test of the rule's false alarms.

**Why the model says "no floor" on the carpet.** Probe of the frame at 3384.2 (`floor_model_probe.py REC 472.66 --trace-time`): the prototypes (learned in the hallway from 3 start frames and the patches driven over) are
y 194 to 285, cu -28 to -33, cv -1 to -16 (quarter levels; chroma in 1/256). The sunlit bedroom carpet in the same picture reads y 719 to 995 (three to four times as bright, near clipping) with chroma cu about 0;
the shadowed stripes read y 225 to 250 (as the model) but cu 0, cv -11 to -16: 27 to 31 off the prototype's cu, against the model's limit `in_c` = 20. Auto white balance and exposure move with the
backlit window; brightness in sun is beyond anything a brightness limit can allow. Hallway run: 62 to 69 % of the head-centred sharp frames are "model does not describe the floor"
(most in views of the pile, the wall and the sun), against 2 to 25 % on the lab runs.

**Candidates measured offline** (replay with `--floor-param`, on the 16 stop frames, then on the nine recordings of 2026-12-09/10 and the bins):

| candidate | pile/door (8, must stay "no") | tray (3) | open sunlit floor (2 wrong) | wall + floor (3) |
|---|---|---|---|---|
| as it was (`in_c` 20) | no | no (one frame followed) | one frame followed | no |
| `in_c` 32 or 40 | no | tray frame 3109 followed | both followed | no |
| `in_c` 48, brightness free (`in_y` and `in_y_dark` 400) | 5 of 8 followed (pile and door taken as floor) | all followed | all followed | all followed |

Brightness cannot be loosened: with y free, the laundry pile and the door are floor. Chroma can, a little: **`in_c` 20 -> 32** keeps every stop the nine earlier recordings had
(the replay's "same" counts are unchanged or one more on all nine; the replayed rule's totals move by -2 to +2), the bins' frames (`20261210-004214`, 466.6 to 470.4 s) stay "model does not describe the floor", and it turns
the two sunlit-doorway frames, and one tray frame, into followed ones. Not built: a sun/shade hypothesis (scale a prototype's brightness along the illuminant when chroma and texture match and
the patch continues smoothly from accepted floor with no edge that persists under motion). The measurement says it must also refuse the pile and the door, whose chroma and texture are floor-like; that
needs the edge test, which is more than a parameter, and a labelled set (frames marked floor / not floor, sun / shade) that does not exist yet: that set is the next step.

**Changed.**
- `floor_follower.hpp`: `in_c` 20 -> 32 (comment says why).
- `explorer.hpp`, `camera_stop.hpp`: the stop's log line and the console's short verdict now name the rule. No-floor: `camera stop: no floor in the picture: the floor model did not describe 3 frames in a row (frame T s, none of them a foot), blocked ahead, marked 30 cm from the lens; ...`.
  Bottom-row bound: `camera stop: something at or inside the blind strip: the picture's bottom row was not floor for 3 frames in a row ..., a bound that put it at the body's front (gap, trigger)`.
  A real foot keeps its old words. `ApproachMemory::foot_bound` says which a remembered foot is.
- Tests: `test_explorer_camera` (the bins case checks the new line and that the old 30 cm line is not logged), `test_floor_follower` (the chroma limit on the hallway's prototype: 28 off is in, 40 off is out, a sun patch four times as bright is out).

**Replay counts, before (`in_c` 20) -> after (32).** The explorer itself cannot be replayed on a recording; the stand-in is the front end's: how often 3 head-centred sharp frames in a row say "model does not describe the floor"
(the no-floor rule's trigger; blur frames neither count nor reset) and the share of such frames.

| recording | no-floor share | trigger events | service no-floor stops (run.txt) |
|---|---|---|---|
| 210038 (lab, 900 s) | 17.8 -> 13.5 % | 190 -> 148 | 7 |
| 211543 | 2.1 -> 1.7 % | 5 -> 4 | 4 |
| 212102 | 39.5 -> 29.3 % | 163 -> 120 | 7 |
| 212737 | 33.5 -> 24.7 % | 62 -> 47 | 2 |
| 213034 | 22.5 -> 16.8 % | 33 -> 25 | 3 |
| 213254 | 21.4 -> 12.6 % | 36 -> 18 | 2 |
| 213613 | 23.3 -> 13.6 % | 22 -> 11 | 3 |
| 213838 | 22.1 -> 2.8 % | 15 -> 1 | 1 |
| 214519 (hallway) | 69.4 -> 65.9 % | 452 -> 427 | 12 |

The hallway run barely changes (its no-floor stops are mostly right, above). The doorway runs fall by a third to a half. Earlier recordings (233118 to 004214, 6 of them): 61/48/55/28/10/41/60 -> 36/42/55/19/0/41/46 events, "same" stop counts unchanged.
Stops that were right and stay: the pile (7), the tray (3 of 4 frames), the door (1) in 214519; the bins; the 11 cm real foot (stop 1) and the bound in front of the tray (stop 8).
Still unknown: what the live service does after the change (the explorer was not replayed), and whether the doorway runs would then get through (they also had other causes, `docs/2026-12-10-doorway.md`).

## 2. The desk leg: touched, not pushed

**The recording does not show a push.** `-211543`, leg 8 (187.7 to 191.5 s) drove at 0.12 to 0.15 m/s toward the desk's white leg (thin, white, on cream carpet). The lab camera
(frames at run +191 s) shows the rover's front against the leg's foot. In the rover camera the leg is only a white band at the picture's left edge in the last frames (1326.1 to 1326.3 s): it was never in the 20 cm corridor
and the floor layer saw no foot for it (cam_foot 0, cam_n 0 over the last 0.5 s). Contact at about 191.1 s: the filter's visual speed fell from 0.19 to 0.04 m/s while the model speed stayed 0.12 (slip ratio 0.3), the filter's speed went to 0.0 at 191.4 s.
The leg then ended at 191.5 s by a **no-floor stop** (the 30 cm rule above, the leg filling the view), backed off 0.14 m and swept; the owner's STOP came at 198.7 s (bus +12.3 s of the window) with the rover standing 0.2 m from the leg, commands zero.
So the push lasted at most 0.3 s. The breakaway controller did not raise the level (`cmd_lin` 0.447 to 0.400, no raise); there was no time for it.

**Which detector should have fired.** STUCK needs the filter's `stuck_s` to run for some seconds (its largest value in this run was 0.33 s; I did not look up the threshold), and the hit rule needs the speed to fall from above
`hit_fast_mps`; here the speed fell about 0.3 s before the no-floor stop ended the leg anyway. Neither had time. The leg was ended by the no-floor rule (the leg's close proximity), not by contact detection.

**Proposed contact rule (not built): "wheels driven, no visual motion, no gyro motion for N s".** Counted on the 31 recordings of 2026-12-09/10 from `odom.csv` (driven = 1, visual speed under 0.02 m/s, IMU rms under 0.12):
episodes of at least 1.0 s: 49 over 31 recordings (0 to 8 per run, longest 2.7 s); of at least 1.5 s: 20. They are breakaway starts, pivots (the wheels turn in place) and slow starts, not contacts (I did not check each by eye). The rule false-fires at any N up to 2.7 s, so it is not
a clean test and nothing was built. A usable rule needs the gyro and wheel *difference* (wheels commanded forward, yaw rate zero, visual speed zero, and level at the breakaway floor or higher); with one real contact in the data
(this one, 0.3 s) it cannot be tuned here.

## 3. Position in the hand drive, and the firmware restarts

**The estimate did move about 1.0 m, not 0.5.** Bus pose (map frame, session bus): at the owner's STOP (21:19:02 UTC) the rover was at (2.75, -0.10); after the hand drive (human controller from 21:19:17 to 21:19:43) it was at (2.93, -1.09), and
`-212102` starts there (2.934, -1.091). Path by the estimate 1.4 m. The doorway is on the morning's map at y -1.5 to -2.0; the mast camera at run +238 s (21:19:41 UTC) already looks through the doorway past the fan.
So the estimate was 0.4 to 0.9 m short, i.e. 30 to 45 % under for a drive of 1.5 to 2.5 m. No home fix was applied after the hand drive (home-fixes.csv of `-212102`: none); the fix of 61 mm was in `-211543` before it.

**What the filter did** (pose `sources`/`flags` at 0.5 s steps, 40 samples of the drive): camera present in 78 % of them. Sample by sample: `imu+wheels` (no camera) 8 times, mostly during pivots and arcs ("applied" levels -20/118 and the like, turn rates 1 to 2.2 rad/s: the frames
are blurred and `fwd_max_turn_rad` gates the forward measurement); `camera+wheels` (no IMU) once; and from 21:19:23 on, during the NO_LINK gaps below, `camera+imu` without `wheels`. The drive was a sequence of arcs
(intents `lin 0.3 to 0.6, ang +-0.4` with applied levels like L -20, R 118) and reverses; the wheel model's slip on arcs of a draggy right gearmotor is the largest unknown, with no on-rover recording to settle it. The two stretches of
featureless view (brown door at 21:19:26 to 21:19:35; the white wall) are texture-poor: that is where `imu+wheels` appears.

**Firmware restarts (`NO_LINK` ... `LINK_OK`).** 60 in the session; 17 of them inside `-210038`, 3 in `-211543`, 2 in `-212102`, 1 in `-213034`, `-213254`, `-214519` each. Three fall in the 25 s hand drive (+14.7 s,
+8.4 s, +4.7 s of the 21:19:23 window). The filter's treatment is sound: `BodyInputs::wheel_segments` holds a State for 250 ms at most (the firmware stops the motors 300 ms after the last command) and then takes the wheels as not
driven (`known` false); in the pose message `wheels` disappears from `sources` for the gap (seen at 21:19:38 to 21:19:39: `camera+imu`, speed -0.01 to -0.09 while the intent was +0.59 and the last applied levels 77/87). During the
gap the camera and gyro carry the pose, as they should. What the filter does not know is that the drive it will resume with is a fresh start (the firmware's counter stepped back; the motors were
off for about 1 s). Should do when a restart is reported: (1) treat the pose speed as zero at the gap's start (it already measures zero); (2) widen the speed variance for the next second so the first visual speed after the restart is
taken even above the gate; (3) mark `wheels` unknown until two State messages after `LINK_OK`; (4) tell the explorer, so that a leg's "has it moved" and the stuck timer reset (in `-210038` 11 of the 17 restarts came during legs
with `cmd_lin` 0.45 to 0.60 and the filter at 0.0 to 0.03 m/s: they can look like a leg that "had not moved" or a stall). Not built: the reporting is on the firmware/roverd side (another builder).
The restarts do not explain the hallway stops (one NO_LINK in 500 s).

**Would newer main have kept it?** `main` (e738908, "Map and label while a person drives") records a hand drive and keeps view keyframes for the labeller; it does not correct the pose from them, and nothing in main fixes the pose
against the map in a hand drive except the home triangle. Candidates that would: (a) a tape fix or a map match (the keyframes are now there) offered to the filter when its sd is under the gate; (b) driving the hand drive at the wheel levels
the filter tracks (the owner's intents were 0.58 to 0.60 with arcs of 1 to 2 rad/s; the morning's 3 m drive tracked); (c) the operator's CONFIRM_POSE (main has it, 9a6b91d) only vouches, it does not correct. Not built.

**VISION_LOST in the hallway run (bus, 21:45:19 to 21:53:40).** 25 episodes, 86 poses of 7516 (1 %), 6 s in all, each 0.0 to 0.7 s, all during pivots (turn rates 0.4 to 1.35 rad/s: blur). The pose moved at most 0.01 m and turned at most 4 degrees per episode
(wheels and gyro carry it). The "11 in 6 minutes" count is real and harmless: it is the blurred frames of pivots, not blank walls; the blank-wall views gave `used` frames with few features but did not lose vision. This morning's run had 1 episode.

## 4. The dog

Frames: `-210038`, boot 233.9 s (left edge, lying), 239.9 s (0.8 to 1 m, lying), 245.9 s (curled, 0.5 to 0.7 m ahead and to the right), and again at 287.9 s and 299.9 s (head in view). Also the person's foot in socks at 251 to 269 s, and a leg.
- **The floor layer marked her as not-floor.** Overlays at 239.9 s and 245.9 s (`status used`): the floor was followed up each band to the dog's outline and stops there (feet at the body's silhouette, `nearest 0.65 m`, 40 of 40 bands with a foot at 245.9 s).
  So she was an obstacle in the corridor for as long as she lay there.
- **The map kept cells for her after she left.** The replay's map at 25 s and 75 s has a dark (occupied-leaning, grey 113 against 128 unknown and 176 free) arc of cells at x 0.6 to 1.1 m, y 0.2 to 0.6 m (the dog's outline); at 900 s the arc is still there for
  x 0.65 to 0.95, y 0.45 to 0.6 (grey 113). She lay about 1 m east of home. The ghost fades only where later frames saw floor beyond (a foot is forgotten when the floor is followed clear past it from nearer; the cells to the side were not looked at again).
- **The labeller never named her.** `map/objects` on the bus over the run: the labels were trash bin, chair, camera, tripod, desk, cable, cardboard box, shelf, tag, filing cabinet, plant pot, remote control, legging, sock, fire extinguisher, books, appliance, "dog collar tag"
  (first at +214 s into the window, i.e. 21:04:13 UTC) and later "bin". No "dog", no "animal". The collar tag appears when she was nearer the camera; it is the one trace.

**What "things that move" need (proposal only).** (1) A cell's occupancy from the camera should decay unless re-seen: a foot with no frame within the camera's view for N seconds, while the rover has been looking at the place from nearer (the existing
"foot forgotten when the floor is followed clear past it" rule), and the cells beside it should be looked at again by a second look. (2) A "moved" layer: cells whose camera evidence flipped from occupied to free between two views of the same place in a run are marked
`transient` and planned around at a lower cost, and the labeller's object tracks that disappear are dropped from `map/objects`. (3) The labeller needs a motion cue (the same object seen at two places, or at one place then not) and a vocabulary
(dog, person, cat) with a "moves" flag, so the director can be told. (4) For safety the stop rule needs nothing new: she was a foot in the corridor and the rover stopped.

## Unknown / not done

- The explorer on a real recording (no replay harness): only the front end's no-floor trigger was replayed.
- Whether `in_c` 32 raises any miss of a real object on a floor not in these recordings (the replay "same" counts say no on the nine; the yardstick is the old rule's own stops).
- A contact rule (fault 2) and any filter change for restarts (fault 3): proposed only.
- A ground-truth distance for the hand drive (the lab camera loses the rover at the doorway).
