# The next bench and floor session, step by step

For the Claude agent that runs the session on `mira` with Tom beside the rover (rover-bot#46). Checked against main 7a6bc51 (robo-control origin/main), 2026-12-29.
Nothing here has been tried on the rover; it is put together from the open issues and the records they cite.

**How to run it**

- Give Tom **one step per message**: the action, the wiring or tape points in full, and what the reading decides.
- "Tom" steps are hands. "Agent" steps are commands on mira, from `~/code/rover-bot` unless it says `[rc]`, which is `~/code/robo-control`.
- **Never wire while the rover is powered.** Do not move the rover unasked. Before a restart, say what it does to the map.
- Never open a camera picture. Never run the console on mira: it runs on Tom's Mac. No `rpicam` tool while `rovercam` streams.
- Real exploring is a service run (Map tab or `maprun`), not a script. Pass Tom's goals to the director word for word.
- "Record it" means that no source gives a pass value. Write the number in the issue.
- Stop between blocks at any time. **If time is short: 0, 2, 3, 5**, with the ToF sensor unplugged. Block 1 opens the ToF issues; blocks 2 and 3 open nearly all the others.

**Which sensor is plugged in.** The IMU and the ToF sensor each work alone on bus 3 and fail together (#143). Until block 1 passes with both, only one is plugged in:

| Block | IMU | ToF | Why |
|---|---|---|---|
| 1A to 1C | in | in | the fault itself |
| 1D | **out** | in | the sensor's own checks, and the no-gyro check |
| 2 to 6 | in | **out** | trim, pivots, tilt stop and gyro hold need the gyro |

Change plugs at the place used on 2026-12-26, power off. Block 1 comes before block 2 because it handles the cable at the head; a knocked head must be calibrated again.

## Have at hand

| For | Things |
|---|---|
| All blocks | tape measure (over 3 m), ruler readable to 0.5 mm, masking tape for marks, charged 3S pack and a spare (drive-check wants 10.5 to 12.9 V), Tom's Mac with the console |
| 1 Bench | meter with fine probes, oscilloscope with two or more probes, a stand that holds both wheels free, a flat light wall with 3 m clear, something 1 to 3 cm high with a straight edge |
| 1B | scrap of stripboard, 4 pins, 4 sockets, two 22 pF C0G capacitors (two 47 pF as well), soldering iron |
| 1C, only if A and B fail | plain Raspberry Pi Pico, USB cable, 1 kΩ, two 4.7 kΩ, a 24LC512 EEPROM or like it |
| 2 Calibration | ChArUco board, 5 x 7 squares of 36 mm (`~/Documents/rover-charuco-5x7-36mm.pdf`, printed at 100 %, its 100 mm bar checked), taped to something stiff |
| 2 Standing checks | cardboard box, chair leg, cable, binder, the bin; other yellow things |
| 5 Runs | the home triangle: yellow tape, 0.30 m a side, centre line north-south, point south |
| Optional | kitchen scale; `~/code/robo-control/build/lab-tags/lab-tags.pdf` printed at 100 % (50 mm bar), stiff card |

## Block 0: before Tom arrives (agent; the rover must be powered on)

If the rover is off, do 0.1 and 0.2, and ask Tom to switch it on as the first step.

| # | Do | Read, pass | Decides | Issue |
|---|---|---|---|---|
| 0.1 | `git status -sb && git pull --ff-only`, here and in `[rc]` | both clean and level with origin/main | `make deploy` refuses a dirty tree. The rover runs 73ae52e, which lacks the bench tools of block 1 | #143 |
| 0.2 | `make deploy-dry-run` | what would be sent. It changes nothing | go on, or repair first | |
| 0.3 | `ssh rover.local cp /etc/rover.conf rover.conf.before-session` | no error | the way back for every setting below | |
| 0.4 | `make deploy` | ends with the `deploy: map: ...` line; no check failed | see "What a deploy does to the map" | #46 |
| 0.5 | `make deployed` | programs match the manifest; roverd, rovercam, roverslam active; note every `settings:` line that differs | an own `drive_trim` line: see 3.1 | #29 #46 |
| 0.6 | `make board-reset ARGS=--check` | GPIO18 is an output, high | not so: stop, nothing drives | #46 |
| 0.7 | `ssh rover.local "journalctl -u roverd -b \| grep -E 'version\|firmware restarts\|FIRMWARE_RESTART' \| tail"` | `firmware restarts 0`; the start line names firmware settings and `drive trim`. A restart's cause is only here (`the controller restarted (cause: ...)`), not in `make deployed` | restarts at rest: look at the reset wire before driving | #46 |
| 0.8 | `systemctl --user list-units 'robo-*'` | logger, keyframes, labeller, maps, director running | without the logger, block 6 has nothing to check | #163 |
| 0.9 | `[rc] make map-run CMD="status" HOST=rover.local` | the mapper answers; note the `sensor ...` lines | the bus works from mira | |

**What a deploy does to the map.** It restarts only the services whose programs changed. roverslam saves its map when stopped, then checks the view at rest:

- `continuing map X, pose verified ...`: the rover had not moved; the map goes on. A restart of roverd also restarts roverslam.
- `NEW map: ...`: moved, or not provable. The old map stays on disk. A map saved under a name and begun on the marker comes back with
  `[rc] make map-run CMD="load NAME --at-home"`, the rover on the triangle.

Blocks 1 to 4 move the rover by hand and will begin several new maps. That is expected. The map that counts begins in block 5.

## Block 1: the bench, IMU and ToF sensor on one bus

Time: the pair run is about 15 minutes at rest (Tom is free) and 5 minutes with the wheels turning (Tom watches). Stop at the first of A, B, C that passes.

**The pair run** (used by A and B). Rover on the stand, wheels free.

| # | Who | Do | Read, pass |
|---|---|---|---|
| P1 | Agent | `ssh rover.local sudo systemctl stop roverslam` | stopped. The map is saved |
| P2 | Agent | Terminal 1: `make imu-dump ARGS="--seconds 940 --stats --quiet --raw /tmp/pair-rest-1.raw"` (a new file name each run) | starts |
| P3 | Agent | Terminal 2, within 20 s: `make tof-dump ARGS="--seconds 900 --stats --quiet --hz 5 --yield-ms 1"` | both end with a `PASS TABLE` line. **Pass, "within" on both:** IMU read errors 0, unsolicited resets 0, longest gyro gap 25 ms or less; ToF at the asked rate (at most 2 % under), bus errors 0, corrupted 0 |
| P4 | Agent, Tom watches | Only if P3 passed. The same two with `--seconds 340` and `--seconds 300` and a new file, and meanwhile five times: `make drive-check ARGS="--wheels-up --no-pan --level 0.6 --seconds 5"` | the printed limits are for rest; compare with `2026-12-07-imu-own-bus.md`: **pass** is 0 to 25 failed reads and 0 to 2 resets. Record the ToF counts |
| P5 | Agent | If P3 failed, read each restart's cause in the `--stats` output | cause 1: the supply. Cause 3, or 2 by itself: the bus. A 2 after the reader's own soft reset says nothing |
| P6 | Agent | `ssh rover.local sudo systemctl start roverslam` | running |

| # | Who | Do | Read, pass | Decides | Issue |
|---|---|---|---|---|---|
| 1.1 | Agent | With roverslam running: `make imu-dump ARGS="--seconds 2 --stats --quiet"` | refused, `in use by another program: roverslam` | the per-device lock (seen working on 12-26; one line to confirm on this build) | #240 |
| **A** 1.2 | Tom | Power off. Both boards plugged in as they were, wheels free. Power on | | | #143 |
| 1.3 | Tom | Meter: VCC to GND at the IMU breakout, then VIN to GND at the ToF carrier. Read again during P3, with the sensor ranging | 3.25 V or more, steady | lower or jumping: a supply or contact fault. Repair it before B | #143 |
| 1.4 | Agent | The pair run | pass table | pass: skip B and C, leave both in for good. Fail: B | #143 #228 |
| **B** 1.5 | Tom | Power off. Make the adapter: 4 pins in, 4 sockets out, VIN, GND, SDA, SCL straight through; 22 pF from SDA to GND and 22 pF from SCL to GND. Check with the meter that no two lines are shorted. Plug it in at the carrier's end of its cable. Solder nothing to the carrier. Power on | | | #143 |
| 1.6 | Agent | The pair run | pass table | pass: the adapter stays. Better but not clean: 47 pF in place of 22 (not more), once. Fail: C on another day, go to 1D | #143 |
| **C** 1.7 | both | The Pico as the sensor's own bus: `2026-12-09-tof-pi-side.md`, "Option C": checks A to F on mira, then steps 1 to 8. Firmware: `~/code/claude-runs/reviews/rover-bot-143-i2c_adapter.uf2` | as written there | never run yet; its spare-part check alone takes an hour. Do not start it in floor time | #143 |

**1D. The sensor's own checks.** Pair failed: power off, **IMU out**, power on. Pair passed: do 1.8 to 1.13 with both in; for 1.14 take the IMU out.

| # | Who | Do | Read, pass | Decides | Issue |
|---|---|---|---|---|---|
| 1.8 | Agent | roverslam stopped as P1. `make tof-dump ARGS="--seconds 30 --stats --quiet --hz 5"` | `PASS TABLE` within. Tom reads VIN to GND meanwhile: 3.25 V or more | the sensor may be used alone | #143 |
| 1.9 | Tom, agent | Carrier 0.3, 1.0, 2.0, 3.0 m from the flat light wall, square to it, by tape. At each: `make tof-dump ARGS="--seconds 5 --stats --every 1 --flip-cols"` | middle zones against the tape; status 5 or 9 counts as valid. Record the error at each | the sensor's offset and its stop distance | #143 #39 #226 |
| 1.10 | Tom, agent | A hand in front of the sensor's left half (seen from behind the rover), same command | near ranges in columns 0 to 3 | on the right: `slam_tof_flip_cols` is wrong. Up and down swapped with left and right: the reader needs a change | #228 |
| 1.11 | Tom, agent | Rover on the floor, open carpet ahead, then the 1 to 3 cm edge 0.46 m ahead. Same command each time | the lowest rows' ranges with and without the edge. Record both | the mount's pitch (4.9 % of range a degree; 2 degrees nose-up moves the floor band past 0.50 m), and whether an edge shows. Needed before `slam_floor_seam = cross` | #39 #123 #226 |
| 1.12 | Agent | In `/etc/rover.conf`: `slam_tof_read = on`. Start (or restart) roverslam; `tof_dump` must not run | `ssh rover.local "journalctl -u roverslam -b \| grep time-of-flight"` shows `time-of-flight: ranging (start ...)` | the reader works in the service | #228 #143 |
| 1.13 | Tom | Console on the Mac, *Range zones* on: the zones over the video, the rays on the map, the *TIME OF FLIGHT* line. A hand on the left shows on the left | fresh, about 5 Hz; zones line up with things in the picture | wrong place: record what is off | #228 rc#190 rc#125 |
| 1.14 | Agent | IMU out: `[rc] make map-run CMD="status" HOST=rover.local`. Tom looks at the console | `sensor gyro: ABSENT (...)` before any run | half of rc#205; the "no-gyro" mark on a run is 5.18 | rc#205 #240 |
| 1.15 | Tom, agent | Power off, ToF out, **IMU in**, power on. Tom looks at the console, then the agent sets `slam_tof_read = off` and restarts roverslam. (Pair passed: leave both in, and `on`) | the ToF zones and the line are gone, the sensor reported absent | ready for the floor. (rc#205 speaks of pulling the plug while it runs; we never do that on the header) | rc#205 |

**1E. The scope** (any time the wheels are up; needs no sensor).

| # | Who | Do | Read, pass | Decides | Issue |
|---|---|---|---|---|---|
| 1.16 | Tom | By eye: the motor shield's PWR jumper is **off**; the EXT_PWR screws and the buck's input screws are tight | jumper off, nothing loose | a loose return explains bad lines and restarts | #30 |
| 1.17 | Tom, agent | Scope on the 5 V rail and on the Pi to aLaMode serial lines together. Agent runs the `drive-check` of P4 (level 0.6 is 90 PWM). For a longer drive Tom holds W on the console, scale 0.6 | the rail's dips and spikes, and whether they fall on broken serial characters. Record them | supply noise: work on the return and the buck. Clean rail: look at the serial wiring | #30 |
| 1.18 | Agent | `ssh rover.local "journalctl -u roverd -b \| grep 'bad lines' \| tail -2"` before and after five minutes of driving at 0.6 | the counter's rise. **Pass: 0** (3.7 a minute before) | 0 closes #30 | #30 |

## Block 2: the new head's calibration, and the standing checks

This opens most of the rest. The board sweep needs no IMU. Every recording made by hand (`slam-record`) stops the service and starts it again.
Use `--seconds`: Ctrl-C does not reach the rover from an agent's shell. The two `FALLBACK` lines later on are expected.

| # | Who | Do | Read, pass | Decides | Issue |
|---|---|---|---|---|---|
| 2.1 | Tom | Rover on its carpet. Board 60 cm ahead of the lens (50 to 80 is fine), facing it, square to the rover, lower edge level | | | #226 #39 |
| 2.2 | Tom | Measure to 0.5 mm: floor to the lower edge of the lowest **squares** (not the paper), at the left and right end seen from the rover. Then the top edge of the highest squares: 252 mm more on an upright board | two numbers, and the 252 check | a wrong number is not noticed by the tool | #226 |
| 2.3 | Tom | Measure floor to the middle of the lens, to 1 or 2 mm | about 118.5 | | #226 |
| 2.4 | Agent | `make slam-record REC=head-1 ARGS="--seconds 240 --no-save"` | "recording to ..." | | #226 |
| 2.5 | Tom | Console: TAKE CONTROL. Q six times, E twelve times, Q six times, a full second after each. Drive keys untouched; nobody touches rover or board. RELEASE | done before the 240 s end | | #226 |
| 2.6 | Agent | `make slam-fetch REC=head-1`, then `make head-calibration REC=head-1 BOTTOM=<left>,<right> HEIGHT=<lens>` | `OK` and the `slam_mount_*` lines, or `REFUSED` and why | refused: do what it says, repeat | #226 #39 |
| 2.7 | Tom, agent | Roll the rover 0.5 m away and back. Repeat 2.1 to 2.6 as `head-2` | the two pitches agree within 0.5 to 1.1 degrees | further apart: measure the heights again, make `head-3` | #226 |
| 2.8 | Agent | Put one run's lines into `/etc/rover.conf`; `ssh rover.local sudo systemctl restart roverslam`. Leave `slam_cam_calibrated = 0` | `make deployed` shows the lines | opens #42, #45, #46, #123, #149. Record the pan-0 angle to the board: it is the pan zero's error if the rover stood square | #226 #39 |

**Standing checks.** Rover still, head centred, IMU in. One recording per target; the agent writes down the clock time of each distance.
Command: `make slam-record REC=<name> ARGS="--seconds 600 --no-save"`, then `make slam-fetch REC=<name>`.

| # | Who | Do | Read, pass | Decides | Issue |
|---|---|---|---|---|---|
| 2.9 | Tom | `stand-tri`: the triangle's **centre** at 0.3, 0.6, 0.9, 1.05 and 1.2 m from the pan axis, straight ahead; then 30 degrees to each side at 0.6 and 0.9. 5 s each | `make slam-home-marker REC=stand-tri ARGS="--table build/stand-tri.csv"`: `det_range_m`, `found` against the tape. The new head's window is 0.26 to 1.08 m, so 1.2 should not be found. Record the scatter | real range of the detector; where the 0.2 m scatter comes from; whether finds close short by themselves | #149 #226 |
| 2.10 | Tom | `stand-yellow`: other yellow things on the floor within 1.2 m, triangle out of view | `found` rows in the same table | examples for a shape rule; none is chosen yet | #149 |
| 2.11 | Tom | `stand-wall`: lens to the bin or wall 0.7, 1.0, 1.3, 1.6, 2.0 m. 3 s each, tape to the centimetre | tape list kept with the recording; evaluated after the session | the camera's range on the new head | #123 |
| 2.12 | Tom | `stand-things`: box, chair leg, cable, binder, each at 0.4, 0.6, 0.8 and 1.0 m | as 2.11. The blind strip should end at about 0.31 m | the lens's place and the late foot, corrected together | #123 #44 #226 |

## Block 3: straight drives along the tape

One set of drives serves #42, #226, #29, #45, #39 and #240. IMU in. The service records each hand drive by itself: it begins when the rover
moves and ends after 20 s standing. So **wait 25 s between drives** and each gets its own recording.

| # | Who | Do | Read, pass | Decides | Issue |
|---|---|---|---|---|---|
| 3.1 | Agent | `ssh rover.local "journalctl -u roverd -b \| grep 'drive trim'"` | `drive trim 150 (the default on the real rover ...)` | `(drive_trim in the settings)`: comment that line out, restart roverd | #29 |
| 3.2 | Agent | IMU alone under load, before anything else: roverslam stopped, wheels up, `make imu-dump ARGS="--seconds 60 --stats --quiet --raw /tmp/imu-load-1.raw"` with five `drive-check` runs as in P4. Start roverslam again | unsolicited resets and read errors. Record (the old IMU: 17 restarts in 13 minutes) | they come back: meter min/max on its 3.3 V, a capacitor at the breakout | #42 |
| 3.3 | Tom | Tape on the first carpet, 2.5 m or more. Rover beside it, straight, marks at the lens and at a wheel. Note both start readings | | | |
| 3.4 | Tom | Console, max-speed scale 0.6 (about 0.19 m/s): W for 2 m or more, stop, wait 25 s. Read both marks. Then S back the same way, wait 25 s | tape lengths, forward and reverse | | #42 #29 |
| 3.5 | Agent | `make slam-fetch REC=last`, then helper 1 | end heading within **5 degrees** of the start, forward and reverse | outside: curving right, raise `drive_trim` by 10 to 20; left, lower it; `ssh rover.local sudo systemctl restart roverd`; repeat 3.4. Inside: **closes #29** | #29 |
| 3.6 | Tom | Same with scale 0.45 (about 0.12 m/s; the sources ask for about 0.1), forward, twice. Then twice more at 0.6 | tape lengths | a second speed | #42 |
| 3.7 | Tom | 3.4 (forward only) and 3.6 on the second carpet | tape lengths | whether the scale belongs to the camera or the carpet | #42 |
| 3.8 | Agent | Each drive: `make slam-replay REC=<stamp> ARGS="--odom build/s1000.csv --set slam_floor_scale_permille=1000"`, again with 1150, and with `--odom-param drive_scale=1` | length by helper 1, over the tape length. At 1150 expect about 1.1 | the same ratio at both speeds: the 1150 belongs to the camera model. Shorter at speed: correct the fit for blur. A third of the tape: something fixed in the picture (`2026-12-14-new-head-benchmarks.md`, section 5) | #42 #226 #45 |
| 3.9 | Agent | Set `slam_floor_scale_permille` to the value whose replay gives the tape length (first guess 1150 x tape / length at 1150), and `slam_cam_calibrated = 1`. Restart roverslam | one more drive agrees with the tape. Record by how much | the calibration is finished | #226 #39 #42 |
| 3.10 | Agent | After the session: replay the same drives with `--no-imu`, and `--odom-param nogyro_far_scale=...` (now 0.955). Look at `range` in the first new recording | the no-gyro heading and length against the gyro run | new no-gyro scales | #240 |

## Block 4: pivots and contact

IMU in, calibration done.

| # | Who | Do | Read, pass | Decides | Issue |
|---|---|---|---|---|---|
| 4.1 | Tom | On the doorway corner's carpet: tape a start cross and a heading line. Pivot (A, then D) by about 90, 180 and 360 degrees, 25 s between. Mark the wheel midpoint and heading after each | helper 1: heading and x, y against the marks. Record | how far a pivot moves the pose when it should not | #42 |
| 4.2 | Tom | Same carpet, a taped course with the pose logged: 1 m, pivot 90, 1 m, pivot 90, back to the start. Once with the head still, once panning while driving | end pose against the tape. Record | separates the three leads: pivots, a shared scale, the head's lever arm | #42 |
| 4.3 | Tom | A longer drive, 5 m over both carpets, taped start and end | distance of the end pose from the tape. Record | part of #42's "Done when". Trim again if it curves | #42 #29 |
| 4.4 | Tom, agent | Rover on open floor 1 m from the desk foot, facing it. `[rc] make map-run CMD="explore --time-limit 120 --speed 0.1 --wait" HOST=rover.local`, Tom at the switch, a camera filming. Do it with a thing the camera does not see (a thin leg) as well | run.txt: `tilt_trips`, `tilt_stops`, `stall_stops`, `contact_strong`, `contact_turned`, `contact_pinned`; seconds from touch to stop, from the film (wanted: a second or two) | the back-off frees it, or the run ends `pinned: back-off did not free the rover ...`. Anything else: a fault. The rover may choose another way; then put it down again | #123 #42 |

These stops act only in a run. While a person drives they are logged and do nothing.

## Block 5: a map, exploring, going home, the power cut

Tom puts the rover **on the triangle**, wheels' midpoint over its centre, facing the point (south), open floor ahead. IMU in.

| # | Who | Do | Read, pass | Decides | Issue |
|---|---|---|---|---|---|
| 5.1 | Tom | Map tab: *New map* | the tab comes back by itself. Record the seconds (it gives up after 60) | | rc#124 |
| 5.2 | Agent | `ssh rover.local sudo systemctl restart roverslam`, the rover untouched; `make deployed` | `continuing map ..., pose verified ...` | a restart on the spot keeps the map | #46 |
| 5.3 | Tom | Map tab: box field **empty**, time limit 900 s, *Explore*. At least 10 minutes. The rover's own rule chooses | says no box, draws no rectangle; log `explore: no box (the whole map)`; run.txt `box=none` | **first half of #193** | #193 #46 |
| 5.4 | Agent | During it: `[rc] make map-run CMD="status --frontiers" HOST=rover.local`. Tom looks at the tab | numbered frontiers; the map, path and objects grow, new labels about every 30 s; the live inset, the 1.0 m wedge and the blind strip fit the room; a click on a label shows its picture | anything missing: note which item of rc#124's list | #46 rc#98 rc#124 rc#125 rc#99 |
| 5.5 | Agent | During it: `[rc] make map-run CMD="ask 'Is the rover on the home triangle, and how far off?'" HOST=rover.local`. Tom asks the same from the Map tab | an answer within about 10 s that fits the pose | **closes rc#173** with 6.5 | rc#173 #46 |
| 5.6 | Agent | At its end: `make slam-fetch REC=last`; read run.txt | `frame_rate_hz` about 15.0, `frames_dropped_core_queue` 0, `frames_dropped_recorder_queue` 0; copy `frame_cost_p50_ms`, `_p95_ms`, `_max_ms`, `frame_cost_over_budget_frames` into `2026-12-24-frame-cost.md` | **closes #38** | #38 |
| 5.7 | Agent | `[rc] make map-run CMD="home --wait" HOST=rover.local` from the middle of the room, not the doorway. Tom tapes the rover's centre to the triangle's, and the heading | within **10 cm and 10 degrees of south**. run.txt: `home_run_parked`, `home_run_marker_seen`, `home_run_park_error_m` | three out of three closes #149: repeat after 5.10 and 5.11 | #149 #46 |
| 5.8 | Tom | Rover parked, idle 10 s or more. **Switch off. Switch on.** Agent, after a minute: `make deployed` | `continuing map <id> after a power cut ..., pose verified ...` and no new map directory | first half of #198 | #198 |
| 5.9 | Tom | Map tab: *Save* as a name. Switch off, carry the rover elsewhere, switch on | `NEW map: ...` with the failed check, or `continuing map ... at home` if it saw the marker. The line must say which | **closes #198** with 5.8 | #198 |
| 5.10 | Tom | Rover on the triangle. Map tab: *Load* that name; tick "on the home marker", *Confirm position* | the old map returns, "not verified" until confirmed. Then Explore is accepted | a lifted rover can go on | #46 rc#124 |
| 5.11 | Tom | A typed box, speed cap 0.1, an off-limits rectangle; *Explore* 5 minutes | run.txt `box`, `cruise_mps`; the report's speeds under the cap; it stays in the box and out of the rectangle | **closes #193** | #193 rc#98 rc#124 |
| 5.12 | Tom, agent | `[rc] make map-run CMD="explore --director external --time-limit 900 --wait" HOST=rover.local`. After a few choices Tom **quits Ollama on the Mac** | the run goes on. run.txt: `choices_director` above 0, then `choices_late`, `choices_none_heard` or `choices_onboard` rise | closes #148's floor step, rc#122's. Start Ollama again | #148 rc#122 |
| 5.13 | Agent | After several runs in a row with no restart between, all fetched: `python3 -I tools/blocked_runs.py ~/rover-data/recordings <YYYYMMDD, UTC>` | runs end on the time limit or "explored", not "no leg could be driven" with open floor ahead; `marks lifted`, `faces carried` | still blocked at the corner: option 6 or 2 of #159 | #159 #123 |
| 5.14 | Tom | *Drive by hand*, slowly: through the bedroom doorway into the sun and back; across one sun stripe; the hallway end to end. In the morning and again in shade if possible | recordings only | the pictures the floor set lacks | #123 |
| 5.15 | Tom, agent | One route by hand twice: as shipped, then with `slam_floor_model = v2` and roverslam restarted. Put v1 back | floor refusals and stops of the two. Record | v2 or v1 | #123 #46 |
| 5.16 | Tom | Four or more taped places: stand 1 s, sweep the head wide with Q and E, stand. Note x, y from the triangle | the report's corrections section; `corrections.csv` (`ok`, `why`) against the tape and the home fixes | towards the bar for corrections: 30 pairs at 0.3 to 1.5 m, none wrong, 90 % within 2 sd. `slam_corrections` stays `shadow` | #45 |
| 5.17 | Tom | Tape the lab's walls and large furniture from the triangle: x south, y east | against the map's walls. Record the distances | makes #44's "where they are" a number. Also judges the home guard (80 + 100 mm/m), which stays off until refused fixes are read against tape | #44 #149 |
| 5.18 | Tom, agent | **Last, needs a plug change:** power off, IMU out, ToF in, power on; `slam_tof_read = on`, `slam_range_sensor = tof`, restart roverslam. A standing head sweep, then `[rc] make map-run CMD="explore --time-limit 600 --wait" HOST=rover.local` | ToF walls against 5.17; status shows `NO-GYRO RUN` if the IMU is out | #143's floor step, rc#205's second half, #44's rays. With the IMU out there is no tilt stop: Tom stays at the switch. Put both settings back afterwards | #143 rc#205 #240 #44 |

Do not turn on `slam_floor_seam = cross` (it also needs `slam_floor_model = v2`, the sensor and 1.11) or `slam_start_creep` (needs Tom's word that no drop can be reached).

## Block 6: the streams and the record (agent; Tom may go)

Replace `<stamp>` by the long Explore of 5.3. The rover must still be on for 6.1 to 6.4.

| # | Do | Read, pass | Decides | Issue |
|---|---|---|---|---|
| 6.1 | `ssh rover.local sudo systemctl restart roverslam`, then `ssh rover.local "journalctl -u roverslam -b \| grep -E 'roverslam: (record\|ring):'"` | the lines print only when roverslam ends. Expected: about 24 KB/s; 0 dropped | the stream's cost on the Pi | #163 #46 |
| 6.2 | With a run going, Tom takes the Pi's Wi-Fi away for 10 s (or the access point), if he is willing. Then 6.3 on that run | 0 holes; about 3.3 MB to catch up | the ring covers a gap | #163 rc#137 |
| 6.3 | `make slam-runs-lab`; `make slam-fetch REC=<stamp>`; `make slam-run REC=<stamp>` | 0 holes; `the lab's copy is the same as ...` | the lab's record can replace the copy. Remove `slam-fetch` only after **two** such sessions | #163 rc#137 |
| 6.4 | `make slam-report REC=<stamp>` and `make slam-report DIR=$HOME/rover-data/recordings/<stamp>` | the same report, lab frames aside | as 6.3 | rc#137 |
| 6.5 | The question of 5.5 is in the lab's session: topic `map/answer` | there, with the frames' times | closes rc#173 | rc#173 |
| 6.6 | `make pull-maps`; `[rc] .venv/bin/python -m robo.maps list`; then `[rc] tools/labeller_replay.py` once with `--archive-map <map>` and once with `--map <copy>` (not from 21:45 to 07:00) | the same keyframe ids and stations; the mirror's `index.json` count equals `keyframes.json`'s | the map archive can replace `pull-maps` | rc#137 |
| 6.7 | Tom leaves the console's Map tab open an hour, then sleeps and wakes the Mac | it stays right and comes back | | rc#124 |
| 6.8 | `make slam-home-marker` tables of the Explores in one directory, then `~/code/robo-control/.venv/bin/python sim/find_scale.py --tables <dir> --floor-start 0.336 <recordings>` | the ratio (0.66 on the old mast). Record | why finds close short | #149 |
| 6.9 | Diff `/etc/rover.conf` against the copy of 0.3. Put measured values into `pi/rover.conf` by a pull request, with a dated record | only wanted lines differ | #39's and #226's "Done when" | #226 #39 |

## Any time: ruler, scale and lab tags

| # | Who | Do | Decides | Issue |
|---|---|---|---|---|
| 7.1 | Tom | Wheel diameter; track, centre to centre of the drive wheels; mass with the pack; the body's radius | the model's last assumed numbers | rc#10 #39 |
| 7.2 | Tom | Tag 20 flat in the eMeet's view, arrow away from the camera, never moved again; tag 21 at the far right corner; tag 30 flat on the rover, arrow forward. Measure 21 from 20, and 30 from the wheels' midpoint (x, y, z), into `~/.config/robo-control/lab-tags.json` | **Before block 3 if done at all:** the drives then have a second truth | rc#90 rc#42 |
| 7.3 | Tom, agent | `[rc] make lab-calibrate ARGS="--camera emeet"`; Tom moves the board through the whole picture for a minute. 20 views, RMS under 0.5 px | then `robo/lab/pose/rover` during a drive, against the tape | rc#90 rc#42 #42 |

## Helper

1. Length and turn of a drive, from a recording's `odom.csv` or a replay's `--odom` file (for a pivot of 180 degrees or more, look at the column itself):

       python3 -I -c 'import csv,math,sys
       r=list(csv.DictReader(open(sys.argv[1]))); a,b=r[0],r[-1]; f=float
       print(math.hypot(f(b["x_mm"])-f(a["x_mm"]),f(b["y_mm"])-f(a["y_mm"])),"mm", (f(b["heading_deg"])-f(a["heading_deg"])+180)%360-180,"deg")' FILE

   A home fix during a drive jumps the pose: keep the triangle out of view in blocks 3 and 4.

## Issue to steps

"rc#" is robo-control.

| Issue | Steps | | Issue | Steps |
|---|---|---|---|---|
| #29 | 0.5, 3.1, 3.4, 3.5, 4.3 | | #228 | 1.4, 1.10, 1.12, 1.13 |
| #30 | 1.16 to 1.18 | | #240 | 1.1, 1.14, 3.10, 5.18 |
| #38 | 5.3, 5.6 | | rc#10 | 7.1 |
| #39 | 1.9, 1.11, 2.1 to 2.8, 3.9, 6.9, 7.1 | | rc#42 | 7.2, 7.3 |
| #42 | 3.2 to 3.9, 4.1 to 4.4 | | rc#90 | 7.2, 7.3 |
| #44 | 2.12, 5.17, 5.18 | | rc#98 | 5.4, 5.11 |
| #45 | 3.8, 5.16 | | rc#99 | 5.4 |
| #46 | 0.4 to 0.7, 5.2 to 5.5, 5.7, 5.10, 5.15, 6.1 | | rc#122 | 5.12 |
| #123 | 1.11, 2.11, 2.12, 4.4, 5.13 to 5.15 | | rc#124 | 5.1, 5.4, 5.10, 5.11, 6.7 |
| #143 | 1.2 to 1.9, 1.12, 5.18 | | rc#125 | 1.13, 5.4 |
| #148 | 5.12 | | rc#137 | 6.2 to 6.4, 6.6 |
| #149 | 2.9, 2.10, 5.7, 5.17, 6.8 | | rc#173 | 5.5, 6.5 |
| #159 | 5.13 | | rc#190 | 1.13 |
| #163 | 0.8, 6.1 to 6.3 | | rc#205 | 1.14, 1.15, 5.18 |
| #193 | 5.3, 5.11 | | | |
| #198 | 5.8, 5.9 | | | |
| #226 | 1.9, 1.11, 2.1 to 2.9, 2.12, 3.8, 3.9, 6.9 | | | |
