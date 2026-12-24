# The cost per frame on the Pi, and where a run says it

Part of #38. The question: what a frame costs `roverslam` on the Pi with the front end running and the wheels and head moving, and
whether a run got every frame.

## What was carried before this change

| Where | What | Covers |
|---|---|---|
| `meta.txt` of a process-per-run recording (the `floor-0N`, `tape-leg*`, `x-*` sessions of 2026-12-06 and 07), from `summary.hpp` at process exit | `frontend_cost_mean_ms`, `frontend_cost_max_ms`, `core_frame_cost_mean_ms`, `core_frame_cost_max_ms`, stage means, `frames_received`, `frames_dropped_core_queue`, `core_frame_max_gap_ms`, `frontend_no_motion_frames`, `core_frame_latency_*_ms` | the whole process, mean and maximum only |
| `meta.txt` of the 92 service runs (`roverslam.service`, a `MapCommand` each, 2026-12-09 on) | none of the above: the summary is written when the process ends, and the service does not end between runs. A run's meta has `frames_written`, `duration_s` and the `run_*` lines only | nothing about cost |
| `slam-info` | `frames`, gaps, `frames_dropped_core_queue` and the like for the recording | drops and the rate, not cost |
| `slam-replay --time` | per-stage cost per frame | the machine it runs on, not the Pi |

No median or percentile existed anywhere, and a service run, which is every long real drive, had no cost at all.

## What the real recordings say

Real Pi data, `meta.txt` of 15 process-per-run recordings of 2026-12-06 and 07 (front end on two OpenCV threads, `roverd`,
`rovercam`, recorder, IMU and bus running, so the Pi as it is in a drive). 11,899 frames, none dropped by the core's queue in any of them,
15.00 frames a second in the long ones.

| Recording | Frames | Front end mean ms | max ms | Share of frames the camera saw as still |
|---|---|---|---|---|
| floor-02 | 1352 | 7.16 | 26.42 | 59 % |
| floor-03 | 2102 | 9.39 | 26.66 | 27 % |
| floor-04-pivots | 1127 | 8.16 | 24.04 | 68 % |
| floor-05-straight | 1052 | 7.89 | 16.64 | 72 % |
| floor-06-wander50 | 2102 | 8.47 | 24.42 | 25 % |
| starts-fwd-rev-01 | 1501 | 4.77 | 12.07 | 72 % |
| tape-leg1 to leg7 | 240 to 286 each | 4.1 to 4.8 | 7.7 to 11.8 | 74 to 84 % |
| x-a, x-leg1 | 473, 359 | 5.56, 4.94 | 14.44, 11.58 | 10 %, 11 % |

Frame-weighted mean over all 15: **7.10 ms**, largest single frame **26.66 ms**. The budget is 14 ms a frame on two threads
(`docs/2026-12-06-slam-front-end.md`); the mean is half of it, the worst frames are about twice it. Those frames are not dropped: the
core queue never overflowed and the largest gap between frames stayed 66.7 ms (one frame time at 15 a second).

What these cannot say:

- **No median, no p95, no count of frames over budget.** Only a mean and a maximum were kept. The maximum is one frame.
- **Moving against still is not separable.** The share of still frames is the camera's own judgement and the recordings also differ
  in build, scene and what else ran; a fit of cost against it is confounded (the `tape-leg` runs are cheap with 84 % still, `x-a` is
  cheaper than `floor-03` with 10 % still). I do not quote a still-against-moving split from them.
- **They are the front end of 2026-12-06/07**, before the odometry filter, the floor layer, the home marker and the camera view
  joined the frame path. The service runs since then have no cost record, so what a frame costs now is not known from data.
- The 15 fps for over ten minutes, none dropped, in the service runs is from the recordings' own timestamps (`slam-info`, per #38), not from
  these lines.

## What this change adds

`pi/slam/frame_cost.hpp`, `FrameCostRun`, a `RunExtras` added to the run recorder's extras in `main.cpp`. The core thread notes the
cost of each `on_frame` call (the front end and everything the library does with the frame) and the frame's latency from capture;
the run's begin resets it and the run's end writes, to `run.txt` and, with the `run_` prefix, to the run's `meta.txt`:

```
run_frame_cost_frames        frames the core worked on in the run
run_frame_cost_mean_ms  run_frame_cost_p50_ms  run_frame_cost_p95_ms  run_frame_cost_p99_ms  run_frame_cost_max_ms
run_frame_cost_over_budget_frames   frames over 14 ms
run_frame_latency_mean_ms  run_frame_latency_max_ms     capture to the core taking the frame
run_frames_offered  run_frames_taken  run_frames_dropped_core_queue  run_frames_dropped_recorder_queue  run_frame_rate_hz
```

The percentiles come from a fixed histogram of 0.5 ms buckets to 40 ms: each reads as the upper edge of its bucket (up to 0.5 ms high),
a frame beyond 40 ms is read as the exact maximum. Each frame costs one uncontended lock and an increment; nothing allocates.
`pi/slam/test_frame_cost.cpp` (in `make prepush` through `PI_TESTS`) checks the percentiles, the maximum, the budget count, the
drops as differences over the run, a fresh run starting from nothing, and an empty run.

Not done: the split into moving and still. The core does not know in the frame loop whether the wheels or head are moving, and
guessing it from the camera's no-motion flag is what the table above shows to be unreliable. The run's `odom.csv` carries the body's motion
by time; if a split is wanted, the next step is to note a moving flag from the run's own command state with each frame.

## What the next floor session must read to close #38

After `make deploy` of a build with this change, one exploring run of ten minutes or more on the real rover, then in that
run's `meta.txt` (`slam-info` prints the recording's meta; the lab's copy has the same file):

- `run_frame_rate_hz` about 15.0, `run_frames_dropped_core_queue=0` and `run_frames_dropped_recorder_queue=0`: the ten minutes with
  none dropped. (`run_frames_offered` counts what the camera reader received, so it can exceed `run_frames_taken` by frames
  refused as stale or repeated; the process's `frames_stale` and `frames_repeated` say how many.)
- `run_frame_cost_p50_ms`, `_p95_ms`, `_max_ms` and `run_frame_cost_over_budget_frames`: the cost per frame with the whole current frame
  path, wheels and head moving. Copy these into this record.

The record is then complete for the first Done-when line; the second (a drive replays on the lab server to the same outputs, twice) is
unchanged.
