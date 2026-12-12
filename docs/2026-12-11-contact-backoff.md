# After a contact stop's back-off that does not free the rover (rover-bot#123, 2026-12-11)

Part of #123. The push stop and the tilt backstop (PR #180, `docs/2026-12-11-tilt-stop.md`) stop a leg and back off. In the first real push stop
(`20261211-210945`, boot 3005.5 s) the back-off moved the rover 1 cm and the run went on as if it were free. This record: what a back-off moves, what
the explorer does when it moves nothing, and four smaller items from the issue. Numbers only (no camera pictures were opened). Tools:
`tools/backoff_survey.py` (a back-off's pose movement from `explore-trace.csv`), `make slam-tilt ARGS="--pack DIR..."` with `tools/stall_pack.py`.

## 1. Measuring the back-off, and the two further back-offs

**What a back-off moves** (`python3 -I tools/backoff_survey.py ~/rover-data/recordings/2026121* --csv`: 182 back-offs of 1.0 s or more in the 2026-12-10/11
recordings; the metres are the pose's movement along the reversing direction over the back-off's own rows of the trace, the degrees the heading's change,
which is the gyro's):

| | back-off movement |
|---|---|
| minimum | -0.09 m (the 20261211-163525 tilt incident, which also turned 19.3 deg) |
| 5th percentile | 0.020 m |
| 10th | 0.035 m |
| 25th | 0.051 m |
| median | 0.072 m |
| 90th | 0.105 m |
| under 0.03 m | 15 of 182 (8 %); under 0.02 m: 9 |

Only two of the 182 follow a contact stop; the rest follow camera stops, which are not measured by the new rule. The two:

| back-off | level (max) | moved | turned |
|---|---|---|---|
| 20261211-210945 boot 3005.5 s, the push stop | 0.60 | 0.007 m | 2.9 deg |
| 20261211-163525 boot 615.0 s, the tilt incident (climbing the foot) | 0.60 | -0.090 m (forward) | 19.3 deg |

**The rule** (`ExploreConfig::contact_*`, `Explorer::backoff_over`). After a contact stop (push stop, tilt stop; not a STUCK, a hit or a camera stop) the back-off is measured
from its first tick to its end: it freed the rover if the pose moved **0.03 m** or the heading turned **10 deg**. 0.03 m is under the 10th percentile
of what a back-off moves in the recordings (the pinned one moved 0.007 m, a quarter of that; a freed rover that moves under 3 cm costs one stronger
back-off, a cheap error, against the opposite error, which is the run going on pinned). The gyro's turn counts because a rover that rotates is not held in place
(the climb of 20261211-163525 turned 19.3 deg); a back-off that neither moves nor turns is pinned.

Not freed:

1. **One stronger back-off:** level 0.65 for 1.5 s (the tilt retry's own numbers). The breakaway ladder raises a reverse from there by 0.05 every 0.2 s after 0.4 s to the reverse cap
   `max_pwm / 150 = 0.733`, which is the level the explorer already uses for breakaway on carpet; nothing above it. (The first back-off's ladder had reached 0.60 at its end, 1.2 s.)
2. **One turned back-off:** a reverse at level 0.55 for 2 x 0.9 s with no heading hold and a bias of 0.12 on one wheel, the right wheel (the draggy gearmotor) driven
   harder first, then the left, so the tail swings across both sides (wheel levels 0.67 and 0.43, then the other way). A reverse with a bias, not a pivot: both wheels
   stay in reverse (the pivot level cap is 0.55 and a pivot against the thing that pins the rover could drive a wheel into it). The tail swinging each way covers the case where the thing is
   behind on one side whichever it is.
3. **If neither moves it:** the run ends with `pinned: back-off did not free the rover (a stronger and a turned back-off did not move it either): a person is needed`
   (the end text the console shows; `contact_pinned` in `run.txt` with `contact_strong` and `contact_turned`). It does not go on exploring.

Every step is a log line: `contact: the back-off moved the rover 0.7 cm and turned it 2.9 deg (under 3 cm and 10 deg): still pinned: backing off once more, harder`, and
`contact: the stronger back-off freed the rover (moved ... )`. A tilt stop's own second back-off (the tilt retry, while the body is still tilted) comes first and counts
toward the measurement (the origin is the first back-off's start).

**On the recording's numbers.** The back-off of boot 3005.5 s moved 0.007 m and turned 2.9 deg: both under the limits, so under the rule the explorer would have logged
the line above, backed off at 0.65 asked (the ladder to 0.73) and, if that did not move it, swung the tail each way, and then ended the run instead of going on. The host test
(`test_explorer.cpp`, "contact") builds that case: a plant that is pinned in reverse (`pin_rev`), with a tilt trip as the contact stop:

| plant | first back-off | stronger | turned | result |
|---|---|---|---|---|
| free | freed | not run | not run | run goes on (3 legs) |
| pinned for a straight reverse (`pin_rev = 1`) | 0 cm | 0 cm | frees it | run goes on, "the turned back-off freed the rover" |
| pinned for any reverse (`pin_rev = 2`) | 0 cm | 0 cm | 0 cm | run ends "pinned: back-off did not free the rover" |

(highest level in the test 0.45 / 0.73 / 0.73). The push-stop host test (a carpet that does not let go until 0.67) goes through the stronger back-off by itself, since
the first back-off's ladder stops at 0.60 on a carpet that needs 0.67 in reverse as well.

Not known: whether the real rover's back-off at 0.65 to 0.73 frees it from the desk foot (no run yet), and whether a body of the real rover frees by the swung tail.
`slam_tilt_stop = off` turns all of it off; `contact_escalate = false` (config struct only, no setting) gives the single back-off back.

## 2. The place of a contact stop is marked

Already done by #180, nothing changed. `give_up_here(contact = true)` calls `mark_stuck` (a no-go capsule across the way: 14 cm ahead of the pose, half
width 0.5 m, radius 5 cm, which the planner treats as occupied) and `ExploreSink::stuck_mark` (the map's stuck layer), the same as a STUCK. It is wider than the camera
stop's capsule (the body plus margin) and, unlike the camera stop's mark, it is not forgotten by a second look (`nogo_range_` is set only for camera and
sonar marks). The push stop's own number is `stall_stops`.

## 3. The start-up line

`roverslam` prints once at start, from the explore config it is about to run with (`main.cpp`), for example:

`roverslam: contact stops (slam_tilt_stop = stop): tilt stop at 6.0 deg held 0.20 s (clears under 3.0 deg for 0.50 s); push stop at level 0.60 at 12.4 V (scaled by the pack, 11.0 to 12.6 V: 0.661 at 11.25 V) with under 2 cm of new ground for 0.8 s; after a back-off that moves under 3 cm and turns under 10 deg: a stronger back-off, a turned one, then the run ends (pinned)`

and `contact stops: tilt stop and push stop OFF (slam_tilt_stop = off)` or `(slam_tilt_stop = watch, watch only: no action)`. The tilt thresholds are the watch's defaults
(`TiltConfig`, which the Core builds with none).

## 4. The "-3 cm" stop

Explained in `docs/2026-12-10-afternoon-faults.md` (section 1): not a floor end 3 cm ahead but the **bottom-row bound** (the blind-strip rule: the picture's bottom row was not floor
for three frames, so something is "at or inside the blind strip", put at the body's front, gap 0). The camera range of such a stop is the gap less the lens offset (the lens is 0.13 m ahead
of the axle and the front 0.10 m: 0 - 0.03 m = -3 cm), and that was what the old log line and the trace's `stop_range_cm` showed as the range; "-6 cm" is the same with a gap of -3 cm.
PR #170 gave that stop its own log text ("something at or inside the blind strip", with the gap and trigger); the trace column keeps the lens-relative number, which is the
true value of the quantity (the mark itself is placed correctly: `mark_range` adds the lens offset back, 0.13 - 0.03 + 0.04 = 0.14 m ahead of the axle).
In the recordings of 2026-12-10/11 a negative `stop_range_cm` is on 56 of the 665 camera stops (counted once per stop number in each run's trace), 46 of them within 5 cm of the leg's start, i.e. the stops
that come "before moving". **Not a plain bug and left**: the numbers are the rule's, the false part is the rule firing on carpet the floor model rejects (a bottom row that is not
floor), which belongs to the floor model and the camera stop rules this PR does not touch.

## 5. The push stop's margin at a low pack

`make slam-tilt ARGS="--pack DIR..."` over the 69 recordings of 2026-12-10/11 (283 741 State readings; the lowest 11.10 V, under load) joined to the legs by
`tools/stall_pack.py` (1043 drive legs; 42 broke away at a pack under 11.5 V and 95 at 11.5 to 11.8 V):

| pack V | legs | breakaway level p50 | p90 | highest |
|---|---|---|---|---|
| under 11.5 | 42 | 0.46 | 0.48 | 0.53 |
| 11.5 to 11.8 | 95 | 0.46 | 0.49 | 0.53 |
| 11.8 to 12.1 | 94 | 0.45 | 0.47 | 0.55 |
| 12.1 to 12.4 | 192 | 0.45 | 0.47 | 0.55 |
| 12.4 to 12.7 | 34 | 0.44 | 0.46 | 0.47 |

Fit level = 0.246 x (12.0 / V) + 0.199, residual sd 0.029, r = 0.22 (almost no dependence on the pack: the spread of V is 0.32 V). **At 11.25 V the arming level is 0.661**
(0.60 x 12.4 / 11.25). The margin over: the highest breakaway seen at a pack under 11.8 V, 0.53: **0.131**; the fit plus 2 sd (0.52): 0.141; the physical scaling of the highest breakaway
at the reference pack (0.55 x 12.5 / 11.25 = 0.611): **0.050, the smallest margin**. The ladder can reach it at every pack: the arming level is 0.676 at the clamp (11.0 V) against the reverse
and forward cap 0.733. Over the 1043 legs the rule stops one normal leg (20261210-001129, already STUCK at 11.60 V, level 0.672) and the incident (pack 12.50 V, 0.49 s before the surge).
The margin at 11.25 V is measured only as far as the data goes (nothing under 11.4 V at a leg start): below it, it is the scaling.

## Not done

- No floor run: the back-off levels and the swing are untried on the real rover.
- The pack margin below 11.4 V is the scaling, not a measurement; the check on the floor stands.
- Nothing about remembering obstacles across runs, the floor model, the camera stop rules or what counts as floor.
