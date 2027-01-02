# 2027-01-02: the rehearsal with the camera shaken, and the runs that settle its floor scales (rover-bot#226)

Part of #226, Next 1. The switch and the batch are in place. **No simulator has run for this record**: the rules below were written before any of its runs.

## The switch

The rehearsal (`sim/explore_run.py lab_norange`, `lab_tof`, ...) runs the twin's vibrating gyro with a still picture, so the front end takes out a nod the
picture never made, and the floor fit over-reads (1.05 to 1.17, [2026-12-14-new-head-benchmarks.md](2026-12-14-new-head-benchmarks.md), "2026-12-17", section 4).
`rover_twin.py --camera-shake` turns the camera with its gyro. Until now no rehearsal could ask for it: only `map_accuracy.py --carpet resolvable` passed it, and
`explore_run.py --twin-arg=--camera-shake` replaced all the rehearsal's own twin arguments with that one.

* `explore_run.py --camera-shake` / `--no-camera-shake` (`make slam-rehearse REHEARSE_SHAKE=1|0`). It is refused when the twin's gyro does not vibrate.
* `result.json` says what a run had: `camera_shake`, `twin_extra` (the twin's arguments) and `rehearse_floor_scale_permille`. A run made before has none of the
  three, and its camera was still unless its twin arguments had the switch (the resolvable carpet's).

**It is an option today and becomes the default with the new scales, in one change.** A bolted camera shakes with its gyro, so on is right. But 870 and 760
were fitted with the picture still, on legs that carried the travel's parallax (1.15 and 1.31; 1.05 and 1.04 since #268). With the shake on, those scales should
make the pose read about 0.91 (new) and 0.79 (old) of the truth. So the default goes by mount, beside the scales: `slam_drive.REHEARSAL_SHAKE_MOUNTS`, empty now. A
rehearsal with no `--mount`, or with `--mount old`, keeps the still camera its scale was measured with.

**A twin leg cannot settle this.** `make twin-leg` has no gyro, and `--camera-shake` without one does nothing (the twin now says so in its log). The scales are
fitted on the rehearsal itself.

## The procedure

`tools/rehearsal_scales.sh` runs it and `sim/rehearsal_scale.py` holds the rules. Two twins at a time, each under sim-slot.

| stage | runs | reading |
|---|---|---|
| `fit` | `lab_norange`, 300 s, shaken, `--mount new` and `old-plain`, seeds 11 to 15, live scale 950 | each recording replayed at scale 1000: the fit's sum over the truth's on the driven-straight frames that pass the gate (`floor_truth.py` "usable") |
| `check` | the same, fresh seeds 21 to 24, live at the fitted scales | the live pose's travel over the truth's, both wheels driven the same way and the body moving |
| `mast` | `map_accuracy.py`, `lab_home`, `--profile twin --range none --mount old-plain`, seeds 6 to 10, the camera still as in seeds 1 to 5 | the heading error per drive |

**The rules, stated before the runs:**
1. A rehearsal counts if the camera shook, it came to its own end (not a crash, and not a simulator that stood still) and it drove 1.5 m or more; in `fit`, 1.5 m
   on frames that pass the gate. The spare seeds (16, 17; 25, 26) replace runs that do not count. They are never run because of a reading, and the verdict takes
   only the first 5 (`fit`) or 4 (`check`) seeds that count.
2. `fit`: at least 4 runs a mount count and their readings' sd is 0.05 or less. The scale is 1000 / the reading of all the mount's frames together, to the nearest 10.
3. `check`: all 4 runs count, their mean is 0.95 to 1.05, and each is 0.88 to 1.12.
4. Both mounts pass both stages: the scales and the default change together. Otherwise nothing changes, and the record says what was read. The check's runs are
   not used to fit again.
5. `mast`: the mean heading error per drive over all drives of the 10 runs (seeds 1 to 5 of 2026-12-17 and these) above +0.04 degrees overturns "chance"
   ([2026-12-26-old-mast-heading-bias.md](2026-12-26-old-mast-heading-bias.md)). At or below it, the verdict stands. Seeds 1 to 5 read +0.049 over 110 drives.

`mast` prints no verdict: rule 5 is worked out by hand with the scripts of that record.

**Expected:** about 950 (new) and 960 (old), from the legs since #268. Another value is adopted all the same if it passes.

**Why these numbers.** The fit's run-to-run sd in the 2026-12-17 replays was about 0.04 (3 seeds a mount), so 5 runs give a mount's scale to about 2 %. The
live reading of that day's ten map-accuracy runs has an sd of 0.014 (new) and 0.029 (old-plain), at a different odometry profile, so a right scale passes the check's 5 % with room,
and today's 870 and 760 should fail it.

**A warning.** On 12 recorded `lab_norange` rehearsals (old mast, patterned floor, still camera, scale 1000) the live reading ran from 1.09 to 1.62. The level does not
carry over to these runs, but the spread might, and then the check's per-run limits fail. That is an answer about the rehearsal, not a broken tool.

**Killed batches.** The same command goes on where it stopped; what the killed run left is moved to `OUT/STAGE/dead`. Each `check` of another scale needs a new OUT.

**Time:** a run takes its simulated time and some seconds (420 s took 421). Two at a time: `fit` about 27 minutes and ten replays, `check` 21, `mast` 22.

## What changes when it passes

In `sim/slam_drive.py`: `NEW_HEAD_PLAIN_FLOOR_SCALE_PERMILLE`, `OLD_MAST_PLAIN_FLOOR_SCALE_PERMILLE` and their comments, and
`REHEARSAL_SHAKE_MOUNTS = ("new", "old-plain")`. The twin profile's 950 (go-home runs, map accuracy) stays: those runs keep the still camera. A run
of before is made again with `--no-camera-shake --conf-set slam_floor_scale_permille=870` (760 for `old-plain`).

## Not covered

* The resolvable carpet's 760 and 910 (`map_accuracy.py`) were also read from legs that carried the parallax with a camera that did not shake, and its runs do
  shake. They are not settled here.
* Map accuracy at the twin profile still has the vibrating gyro and the still picture.
