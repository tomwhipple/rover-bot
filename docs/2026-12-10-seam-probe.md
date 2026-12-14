# The creeping probe (rover-bot#123, part 2 of docs/2026-12-10-floor-seam.md)

**Since 2026-12-14 the trigger is the floor model's "unknown, floor-like" only, three frames in a row; the v1 rule below is gone** (docs/2026-12-14-probe-trigger.md,
with the labelled measure: it does not separate seams from obstacles either).

**Assumption, first.** The probe drives the rover, slowly, onto floor the camera has refused. That is safe only where no drop can be
reached. The owner states this for this house ("The rover cannot reach any stairs", 2026-12-10). A camera cannot verify it. The probe is off by
default: it runs only with `slam_floor_seam = cross`. The shipped config stays `observe`.

**`slam_floor_seam = cross` is not to be enabled yet.** As built, the trigger qualifies 23 % of the corridor-foot frames on the day's recordings
and 16 of 16 qualifying frames sampled away from the doorway were real obstacles or walls, so a probe would creep up to and touch ordinary
things (a bin, a chair base, a wall) and there is a dog in this house. The shipped default is `observe`. The trigger is to be replaced by the floor
model's state "unknown, floor-like" (branch `feat/123-floor-model`) when that lands; see "Next".

**The v2 trigger and the vision models (2026-12-11).** Under `slam_floor_model = v2` the probe qualifies only where the floor model says "unknown,
floor-like" (`FloorColumns::soft`) on every foot band across the body's corridor, with the width test (6 bands, none clear) kept; under v1 the rule below.
Replayed with `--floor-param model=2` over the same 44 recordings (59 255 followed frames, 38 030 with a foot in the corridor within 1 m): **the v2
trigger qualifies 2 732 of them (7.2 %)**, against 23.6 % for the v1 rule on the same replay. The labelled set `pi/slam/testdata/floor-set` is
patches, not corridor frames, so it cannot give a frame rate; its patch figures (docs/2026-12-11-floor-model.md: about half of the foot patches are soft
per band) are why the all-bands-across-the-corridor rule is needed. I looked at 12 v2-qualifying frames away from the doorway (20261210-223003, -210038,
20261209-233118, -225023): a stool, a chair base and legs, a wall with skirting and cables, books and boxes, **a sleeping dog**. **12 of 12 were
real obstacles or walls.** The doorway runs do qualify (20261210-191927, the run that starts in the hallway: 63 % of its corridor frames), but so do
the obstacles, at a lower rate. v2 is better than v1 and still not a seam test. No vision model met the bar: the Mac's qwen4 called 3 of 83 held-out obstacle
frames floor (all the clear bin and the tray), mira's best 14.5 %. So the time-of-flight sensor decides; `cross` stays off.

## What it is

The seam classifier (PR A) flickers and cannot separate the doorway from a plywood panel or a wall skirting, so it is not the trigger.
The trigger is the stop itself. A leg the camera would stop at (near rule, foot in the corridor) goes on instead when the last frame with a foot
in the corridor (at most 1.5 s old, from this leg) passes `seam_probe_qualifies()` (`pi/slam/seam_probe.hpp`, the one place a better test, such as
the floor model's coming state "unknown, floor-like", replaces):

- (a) the foot spans the corridor: at least 6 foot bands in the body's corridor and none clear;
- (b) no strong vertical structure above it: at most 20 % of those feet have a run of 6 cells with texture t > 60 within 12 cells above (`FloorLayer::foot_up`);
- (c) textured ground above it: at least 70 % of them have 3 of 4 cells above with t >= 6 (`FloorLayer::foot_tex`; paint is not carpet).

Then, in the explorer (`begin_probe`): one probe per place (0.30 m), at most 12 a run, nothing remembered, marked, occupied or off-limits on
the way (`corridor_blocked`). The leg becomes: on to the line (the foot's range) and 0.40 m past it, at 5 cm/s with the breakaway ladder finding
the level that moves the rover (the camera's stops are not asked; the no-progress abandon is off).

- **Moved freely** the whole way: the no-go capsules the camera's stops left on that line are cleared; the camera layer's driving-over rule learns
  the floor under the body (it certifies after 0.55 m of travel, so a probe of 0.4 m past a line plus the approach reaches it; a slow drive
  gives sharp snapshots, the hand drives showed that; the probe's frames are not measured here: **not verified**).
- **Contact** (moved at least 2 cm and then no 1 cm of progress for 2 s with the wheels driven, or STUCK, or the hit rule): `give_up_here`:
  stop, back off, mark an obstacle at the front. The place stays in the probed list, so it is not probed again this run.

Log lines: `explore: probe N: a floor end that is wide ... frame T s; creeping ... from (x, y)`, then `probe: moved freely ...: crossed` or the
give-up lines. Stats: `probes`, `probes_crossed`, `probes_contact`.

Contact rule relied on: main's STUCK flag (`stuck_backstop_s`) and the hit rule, plus the probe's own still rule. The contact rule another
builder is adding on `fix/123-afternoon-faults` is not here; when it lands the probe's own still rule can go.

## What was measured (the decision function on the day's recordings, `tools/probe_study.py`)

58 241 followed frames in 44 recordings; 38 000 have a foot in the corridor within 1 m; **8 840 (23 %) qualify**. The function does **not**
separate seams from obstacles. I looked at 16 qualifying frames from 4 recordings away from the doorway (20261209-204920, -233118,
20261210-210038, -223003): a box and cable clutter, a power strip with the wall's skirting, a camera tripod, a bin, a chair's base, a plain wall
with a socket, a door and a tower fan, all qualify. None is a seam. Of the first run of this test without (c), 78 % qualified; (c) removed
two thirds, mostly paint walls, not furniture. The doorway frames qualify: 20261210-214519 at 3343.5 s (18 bands, 18 textured, 0 upright) and
at 3384.2 s the frame before is 16 of 20 textured and qualifies; the lab doorway runs qualify in some frames at 0.55 to 0.9 m
(20261210-185958: 28 frames, -190244: 93, -190556: 15, -191339: 1). The -191927 and -192049 runs, which start in the doorway facing the hallway,
have none.

So by this measure the probe will be offered at many obstacles. What stops it being harmful is the contact rule, not the qualification:
a false probe creeps up to its end at 5 cm/s into the thing, is stopped by contact, backs off 10 cm, marks it, and does not return. That is
a cost (time, a bump at 5 cm/s), not a danger, in a house with no reachable drop; it is capped at 12 a run. It is also why the setting ships off.
How many of the stops at bins, the laundry pile, the tray and the door panel would be probed is not established: the replay has frames, not
the explorer's stop decisions. Counting by frames, a bin face or a door panel qualifies when its foot is wide and its upper cells are
textured, which is common.

## Tests

- `test_explorer_camera`: the decision function (wide/narrow/clear beside/upright/paint), a second-carpet run (the camera sees a wide foot, nothing
  blocks: every probe moves freely, the body goes over the line, no contact), a low solid box (probe ended by contact, no place probed twice)
  and a narrow foot (3 bands: never probed, no contact). In the stand-in the camera line is one long segment, so after crossing it a
  second probe can follow along it; the test asserts what holds either way.
- Not done: twin worlds (second carpet, carpet-coloured box, narrow leg) and a replay of the plywood-panel recording through the explorer. The
  host stand-in above covers the same three cases without rendering; the twin and the panel case are the follow-up.

## Measured on the recordings

**The level that moves the rover** (`tools/level_speed.py`, the explorer traces of 2026-12-09 and 12-10: 11 093 forward-drive rows). Every forward level
ever applied was between 0.40 and 0.60 (the breakaway controller's floor is learnt per kind of move and the explorer asks for little more):
at 0.40 to 0.50 the rover moved (|v| above 2 cm/s) in 87 % of the rows, median speed 9.3 cm/s (10 366 rows); at 0.50 to 0.60 in 97 %, median 15.1 cm/s (718 rows).
No level below 0.40 was applied while driving forward, so the data say nothing about a lower one. The forward cap of the breakaway
controller is 0.80 and nothing in the data needed it. **The probe's 5 cm/s is below what any steady level was seen to give (9 cm/s at the
lowest) and below the explorer's own creep (6 cm/s, held by the speed loop): it is untried on the carpet.** If the speed loop cannot hold 5
cm/s the probe will sit at the ladder until it stops for contact (a false contact, backed off and marked). Setting `seam_probe.mps` to
`creep_mps` is the safe change when it is first driven.

**Sharpness of the frames at creep speed** (`tools/creep_blur.py`: variance of the Laplacian of the lower half of the frame, against the
odometry's speed over the half second before). Within one recording the scene changes more than the speed does, so only the shape is reliable:
- 20261210-182507 (2 454 followed frames): median 123 at rest, 93 at 1 to 4 cm/s, 114 at 4 to 7, 108 at 7 to 11, 106 at 11 to 16, 50 above 16 cm/s, 38 turning faster than 30 deg/s.
- 20261210-190244: 50 at rest, 78 at 4 to 7 cm/s, 72 at 7 to 11, 52 at 11 to 16, 15 turning.
- 20261210-230641 (the hand drive, one scene at rest of 221 frames, so the rest figure is not comparable): 57 at 4 to 7 cm/s, 29 at 7 to 11, 37 at 11 to 16, 37 above 16, 18 turning.
So translation up to 16 cm/s costs no measurable sharpness; blur appears above that and while turning faster than 30 deg/s (a half to a third).
Creep-speed frames are sharp enough. That makes blur an unlikely reason the faster hand drive taught nothing; the drive-over rule's other needs
(a snapshot every 0.08 m, 0.55 m of travel inside 0.15 m of lateral and 0.45 rad of turn) are more likely, but that was not tested here.

## Next

- **The trigger is replaced** by the floor model's state "unknown, floor-like" (`feat/123-floor-model`): `seam_probe_qualifies()` in `pi/slam/seam_probe.hpp`
  is the one function that takes a frame's corridor summary (`CameraRangeIn`); the swap changes its body and the three fields it reads (`bands_foot`,
  `foot_up_bands`, `foot_tex_bands`). Nothing else in the probe reads the frame.
- Floor-model persistence (it is memory only; a learned hallway carpet is lost at restart): not done here.
- Twin worlds and the plywood-panel replay through the explorer.
- Drive it on the real rover with `cross`, only after the trigger is replaced, and with the speed set to the creep that is known to move it.
