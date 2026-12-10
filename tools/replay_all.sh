#!/bin/bash
# Replays the seven recordings of 2026-12-09/10 and the 2026-12-07 stall and leg recordings with a slam-replay binary, one CSV pair each
# (rover-bot#42, docs/2026-12-09-false-stuck.md). Usage: tools/replay_all.sh SLAM_REPLAY OUT_DIR   (then tools/zero_fit_survey.py OUT_DIR NAME...)
set -u
bin="$1"
out="$2"
mkdir -p "$out"
for r in 20261209-233118 20261209-234020 20261210-001129 20261210-001645 20261210-002726 20261210-003452 20261210-004214 \
         floor-03 floor-02 floor-04-pivots starts-fwd-rev-01 wheels-up-03 x-a x-leg1 tape-leg2 tape-leg3 tape-leg5 tape-leg6 tape-leg7; do
  d="$HOME/rover-data/recordings/$r"
  [ -d "$d" ] || continue
  "$bin" "$d" --csv "$out/$r.fe.csv" --odom "$out/$r.odom.csv" --summary /dev/null >/dev/null 2>&1 || echo "replay of $r failed"
done
