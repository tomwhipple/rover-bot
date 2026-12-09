# The pose called LOST on a poor floor: the cause was the gains, not the floor (2026-12-08, part of #42)

Finding 3 of [2026-12-07-lab-rehearsal.md](2026-12-07-lab-rehearsal.md): a moving rover on a floor the fit cannot read ended "the pose is lost" inside
two minutes, and finding 2: the wheel gains run to the edges of their band. Both come from one fault in the filter, found by tracing the position's sd
on the C++ plant of `test_rehearsal_real.cpp` (the poor floor: quality 0.1 to 0.5, the filter wants 0.5, so the floor's forward fit is never used: 0 of
about 1000 moving frames).

## 1. Where the sd came from (the plant, 150 s, before)

| t (s) | true path (m) | filter path (m) | gains l / r | gain sd | sd x / y (m) | true error (m) |
|---|---|---|---|---|---|---|
| 15 | 1.1 | 0.9 | 0.116 / 0.074 | 0.08 / 0.06 | 0.22 / 0.05 | 0.24 |
| 45 | 3.5 | 2.0 | 0.087 / 0.077 | 0.10 / 0.08 | 0.27 / 0.53 | 1.15 |
| 90 | 7.5 | 3.7 | 0.079 / 0.070 | 0.13 / 0.09 | 0.56 / 0.98 | 2.34 |
| 125 | 11.0 | 5.5 | 0.079 / 0.070 | 0.16 / 0.13 | 0.97 / 0.72 | 1.3 |

(the plant's wheels are 0.117 / 0.100, the filter's prior 0.115 / 0.101.) Two faults, opposite in sign:

* **The claimed sd was too small, not too large.** The filter made half the distance (5.5 of 11 m) and was 1 to 2.3 m off while claiming 0.3 to 1.0.
  LOST at 1 m was the filter's first honest statement. The cause of the error: the gains went to the floor of their band (0.079 / 0.070) although
  nothing measured their sum. A per-update ledger (what each measurement added to the gains) showed it was the **gyro update** (-0.14 and -0.19
  m/s/V over the run; the camera's turns the rest): a curve the wheels do not make (caster, scrub: 3 deg/s in a straight drive) was explained by the
  model through its gains, and since the two PWM differ in a steering correction a change of both gains changes the model's turn, so the gains' SUM
  (the speed's scale) took the innovation. The 0.2 m/s/V per second step limit made it fast (12 mm/s/V a frame, on every curve).
* **The gains' own sd ran away.** With no speed measurement the gains' process noise (q_gain 0.025 m/s/V per sqrt-s, for a floor that changes) had
  nothing to cancel it: 0.04 grew to 0.16 and later to 0.2, 170 % of the gain, far beyond the band the gains are clamped to. The speed's sd, and so
  the position's, followed.

## 2. The fix (odometry.hpp)

1. **A turn measurement teaches the gains' difference only** (`gain_turn_diff_only`, with the gain rules, i.e. the real profile; the twin profile
   is as it was). In `update()`, for a measurement with no speed in its row (the gyro, the camera's turns, the zero-w updates): the mean of the two
   gains' steps is removed and the deadband's step is zero. The curve is still learned as a difference (unit test), the speed is not touched.
2. **The gains' sd is capped at the prior's** (`gain_sigma_max` = `gain_sigma0` = 0.04 m/s/V; real profile). They are inside their band by
   `sanitize()`, so they are never less known than the band says; a gain the clamp had to pin gets at least that variance (it is not better known for
   being at the edge). This is the "edge inflates variance instead of silently clipping" option; the clip itself stays.
3. **Soft state.** `kFlagUncertain` (position sd over 0.5 m or heading sd over 0.25 rad) comes before `kFlagLost` (1 m, 0.5 rad, unchanged). It is on
   the wire as the flag string `UNCERTAIN` (state stays TRACKING); the explorer logs it once and goes on; the mapper already draws with the pose's
   covariance, so the map is smeared by exactly the sd; LOST (the hard limit) still stops drawing, stops the run and refuses a start.

Not done, with the reason: **a poor fit as a weak witness.** The plant's fit is 0.88 of the truth with 55 mm a frame of noise on a 10 mm step: over
1000 moving frames that is 17 % of the speed, at best a halving of the gains' sd, with a bias (12 % here; the real scale 2.1 is itself unexplained:
section 6). It would trade an honest uncertainty for a biased witness; the gain cap already bounds the speed's uncertainty by the band.

## 3. Result on the plant (150 s, `test_rehearsal_real`)

| | before | after |
|---|---|---|
| LOST frames | from 56 s on | 0 |
| path, legs | 11 m, 6 | 9.7 m, 9 |
| gains at the end | 0.079 / 0.070 (the floor of the band) | 0.128 / 0.088 (plant 0.117 / 0.100) |
| position error, max | 2.3 m | 0.5 m |
| claimed sd at the end (larger axis) | 1.0 m | 0.5 m (honest: the error is 0.4 to 0.5) |
| heading error, mean / worst | 0.9 / 1.6 deg | 0.2 / 0.5 deg |
| gyro away 1.5 s of every 8: heading mean / worst | 6.7 / 10.4 | 4.9 / 11.2 |

The known-fault mark is removed; the test pins no LOST, error under 0.8 m, sd between 0.5 times the error and 3 times the largest error, the
gains at the plant's, and that the old rule (`gain_turn_diff_only = false`, run in the same test) is 1.5 times worse.

## 4. Real recordings (replays, shipped settings, before / after)

* Position sd while driving, end of the recording (m): floor-02 0.10 / 0.10, floor-03 0.14 / 0.14, floor-05 0.14 / 0.13, floor-06 0.27 / 0.22,
  x-a 0.12 / 0.12, x-leg1 0.11 / 0.11, starts-fwd-rev-01 0.14 / 0.13. None approaches 1 m: the real recordings were never near LOST by position (they are
  short: 24 to 140 s, 0.3 to 3.8 m of path). `floor-04-pivots` is LOST for 3 s (heading sd 29 deg after the gyro's 252 dropped frames, before and after).
  Where the fit is usable (5 to 68 % of the driven frames) the measured speed holds the sd down.
* **Against the tape** (whole recordings, end distance; the tape's reading is good to about 35 mm):

| leg | tape mm | before | after | sd end before / after mm |
|---|---|---|---|---|
| 2 | 368 | 330 (-38) | 342 (-26) | 53 / 55 |
| 3 | 356 | 353 (-3) | 359 (+3) | 53 / 55 |
| 5 | 432 | 378 (-54) | 379 (-53) | 47 / 47 |
| 6 | 800 | 813 (+13) | 824 (+24) | 68 / 69 |
| 7 | 343 | 348 (+5) | 350 (+7) | 40 / 40 |

  rms error 30 / 29 mm, claimed sd 40 to 69 mm: **honest, neither inflated nor over-confident** on the real floor. The 4 s clip of leg 6 in
  `test_odometry_real` ends 56 mm long (46 more than before), so that bound is 60 mm instead of 50.
* Gains, real recordings: unchanged in range (0.09 to 0.16 / 0.07 to 0.13), never at the band's edges. **Finding 2 is a plant and twin phenomenon**; the
  replays of the real recordings did not show it with the shipped scale 2.1. Heading: filter-heading differences before / after are 0.00 to 0.01 on 7 of 10
  recordings (floor-02, -03, -04, x-a, x-leg1, starts-fwd-rev-01, tape-leg1), 0.2 deg on floor-05, 1.1 deg on tape-leg4, 2.8 deg on floor-06 (the gyro's dropouts are carried by the model, whose gains moved).
  (The filter-against-gyro-integral script of #130 was not re-run; these are before-against-after differences.)

## 5. The twin, 8 seeds, 420 s, real profile, camera-only (`--range-sensor none`) and sonar

As run (`make slam-rehearse`: the real profile's floor scale of 2.1 on the twin's floor, which reads true metres):

| set | end pos mean / max (m) | max pos mean (m) | max head mean (deg) | coverage | false-free share | LOST-pose ends | no-leg ends |
|---|---|---|---|---|---|---|---|
| none, before | 0.60 / 1.05 | 0.88 | 8.9 | 93.4 % | 28.1 % | 0 | 3 |
| none, after | 1.13 / 1.91 | 1.31 | 8.7 | 97.3 % | 38.8 % | 0 | 1 |
| sonar, before | 0.68 / 1.41 | 0.99 | 8.9 | 95.7 % | 25.4 % | 0 | 1 |
| sonar, after | 0.90 / 1.07 | 1.15 | 10.6 | 97.1 % | 34.9 % | 0 | 0 |

**The pose error is worse after, and that is the twin's doing, not the fix's.** The twin's floor reads the true metres, the real profile scales
them by 2.1, so the filter's path is 1.2 to 1.9 times the true one ([filter-heading](2026-12-08-filter-heading.md) section 4). The gains' drag
was pulling the speed down and half cancelled that over-read; with the drag gone the over-read stands alone. Setting the floor scale to 1.0 for the
twin's exact floor (`explore_run.py --conf-set slam_floor_scale_permille=1000`, new), camera-only, seeds 1, 3, 5, 7, the like-for-like comparison:

| | end pos (m) per seed 1/3/5/7 | mean end / max | false-free | coverage |
|---|---|---|---|---|
| before | 0.31 1.08 0.49 0.82 | 0.68 / 0.71 | 15.0 % | 79.4 % |
| after | 0.67 0.28 0.39 0.17 | 0.38 / 0.45 | 12.5 % | 78.0 % |

(n = 4, real-time runs, noise about 0.3 m per run: a direction, not a proof; the plant, where truth is exact, is section 3.)

No run in either set of 32 ended "the pose is lost" (the "stops" in the logs are VISION_LOST stops). The explorer's behaviour was the same in kind.

**Worst-case and no-gyro cases** (n = 2 each, noisy):

| case | before | after |
|---|---|---|
| `doorway_east` camera-only, no gyro (twin profile): seeds 1 / 2 | pose lost at 75 s / 48 s | at 58 s / 49 s |
| lab, camera-only, gyro dropouts `worst`: seeds 1 / 3, end heading error | -10 / -66 deg | -36 / -5 deg |

The doorway case is unchanged by this work, as expected (the twin profile has no gain rules, and with no gyro the heading's sd, not the position's,
reaches 0.5 rad inside a minute in a blank room: finding 3's other cause, **not fixed**). The dropout case is mixed (one worse, one better): not shown
either way.

## 6. The policy: soft, then hard

Map quality against position error, from the 32 as-run twin runs pooled (largest position error of the run): false-free share (free cells that are
walls or outside the room) 27.7 % for 0.5 to 1 m (13 runs), 35.1 % for 1 to 1.5 m (15), 41.4 % above (3); a least-squares line is **11 % + 19 % per
metre**, i.e. about 21 % at 0.5 m, 30 % at 1 m. Coverage does not depend on it (94.6 / 97.2 / 94.8 %). So a smeared map costs about 9 points of false-free
cells between the soft and the hard limit, which a run with the whole room explored can afford, and 19 points per further metre, which it cannot.
**Chosen: keep mapping, smeared by the sd, from 0.5 m (UNCERTAIN) to 1 m, then stop (LOST), as before.** The hard limit is not moved: beyond it nothing in
the filter or the service brings the sd back (the pose rows are never corrected; `docs/2026-12-08-third-run-pose-lost.md` found the same ratchet across
runs).

**Stations, keyframes, the corrector in the real service.** `roverslam.service` runs `roverslam --require-bus --status 60`: keyframes and stations are
on by default (`keep`, `keyframes` = true; they need `slam_maps_dir` and the HTTP port, which `rover.conf` leaves at their defaults), the corrector is
**off** (`--corrections` is not in the unit; `main.cpp` default false). Even on, it corrects the MAP frame (C o filter) and never the filter's
covariance, so it would not lower the sd that LOST and UNCERTAIN read: by construction it reduces the filter's sd by 0, and a loop closure would still
leave the pose LOST. Not run on the twin (the sd it would report is the same number). **A new run after "New map"** starts with a usable pose because
New map restarts roverslam (exit 75), so the filter's covariance is zero again; after LOST the service now says so ("a new map starts it again").
Re-deriving the map-frame sd from a corrected graph is the missing piece for "a new run after a correction"; not built (the corrector is off).

## 7. Floor session proposal (not code): pin the floor scale and the wheel gains

What the filter needs is two numbers, the floor scale (2.1, unexplained: the 4.7 deg pitch accounts for 1.3 to 1.5 at most) and the gains per speed.
Quickest set, 30 minutes on the carpet, tape on the floor and the rover's recording on:

1. **Three straight legs of 1.5 m, each at a different PWM** (the explorer's 0.45 cruise, 0.3, and 0.6), a stop of 2 s at the start and the end, the
   tape read at the wheel mark and the lens both, twice each. One distance per speed gives the gains' speed dependence (the plant needs 0.117 / 0.100);
   the fit's metres against the tape per speed says whether the scale is a constant, a pitch (grows with row) or a start-up offset (does not scale).
2. **One leg pushed by hand along the tape, wheels free**, 1.5 m, recording on: the fit against a known path with no motor model (the suggestion of
   [tape-drive.md](2026-12-07-tape-drive.md), "A better measurement").
3. **One 1.0 m leg at the creep (PWM 0.2)**: the creep clip reads 0.15 m/s at scale 2.1 against the lab video's 0.03 to 0.05
   ([floor-tracking-carpet.md](2026-12-07-floor-tracking-carpet.md)), the open question that one scale cannot answer.
4. **The board at 0.5 and 1.0 m, no motion**, for the pitch and height directly.
Each leg a separate recording (`slam-replay` of the whole recording, `tools/board_truth.py` for the board), so that the scale, gains and start-up are
fitted from one leg each rather than from the five 2 s legs of 2026-12-07 (a single 4 s leg set the scale).

Added 2026-12-09 ([heading-across-gyro-gaps.md](2026-12-09-heading-across-gyro-gaps.md), section 5): four camera-only Explores replayed end 2.66 m from
their start for a rough tape truth of about 2.1 (27 % over, with the heading 19 degrees off, so the forward over-read cannot be separated from it), and the
left gain ends at 0.145 to 0.167 (ceiling 0.167) in all four. That is not clear enough to move the scale; the session above stays as proposed, and the creep
leg (3) and the hand-pushed leg (2) are the ones that separate the left gain from the scale.

## What is not established

* The twin's like-for-like error comparison is 4 seeds of real-time runs; the plant (exact truth) and the 5 tape legs carry the claim.
* Whether the gap carry is better after (dropout seeds mixed) and whether the doorway no-gyro case can be saved (it is not changed).
* The gains' cap value (0.04, the prior's): chosen as the prior, not fitted or swept.
* The real-rover gain behaviour on a long floor drive: the real recordings are 24 to 140 s and 0.3 to 3.8 m.
