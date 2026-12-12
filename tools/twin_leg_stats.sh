#!/bin/sh
# A straight 2 m drive at the taped legs' level (slam_drive.py scenario lab_line) on the twin at the real rover's camera mount, replayed with the mounted
# front end (sim/twin_mounted.conf), and the floor fit's own statistics against the taped legs' (sim/floor_stats.py) and against the twin's truth
# (sim/floor_truth.py): docs/2026-12-12-drive-scale.md. Real time, one twin, about a minute.
#   usage: tools/twin_leg_stats.sh LABEL [rover_twin.py arguments, e.g. --floor-look blobs --carpet-grain 6 --carpet-blob 1.5]
# Run it through ~/code/claude-runs/bin/rover-gate -C <worktree> twin-leg ...: count the twins first (at most 4 machine-wide).
set -eu
label=$1
shift
args=""
for a in "$@"; do args="$args --twin-arg=$a"; done
out=build/twin-leg/$label
mkdir -p build/twin-leg
# a new scenario directory each time (slam_drive refuses an existing one)
run=build/twin-leg/$label-$(date +%H%M%S)
${PY:-python3} sim/slam_drive.py lab_line "$run" --twin-arg=--cam-height-m --twin-arg=0.165 --twin-arg=--cam-tilt-up-deg --twin-arg=4.7 --twin-arg=--pitch-log --twin-arg="$run/pitch.csv" $args >"$run.log" 2>&1 || { tail -5 "$run.log"; exit 1; }
mkdir -p "$out"
build/roverslam/slam-replay "$run/lab_line/rec" --conf sim/twin_mounted.conf ${REPLAY_SETS:-} --csv "$out/fe.csv" --summary "$out/fe.txt" >/dev/null 2>&1
python3 -I sim/floor_stats.py --scale=1.0 "$label=$out/fe.csv"
python3 -I sim/floor_truth.py "$out/fe.csv" "$run/lab_line/truth.csv" "$label"
python3 -I sim/twin_pitch.py "$run/pitch.csv" "$run/lab_line/truth.csv" "$label" || true
grep "floor fit" "$out/fe.txt"
