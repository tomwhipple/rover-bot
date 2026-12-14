#!/bin/sh
# One tuning run of the twin's resolvable carpet (docs/2026-12-12-drive-scale.md section 3): a short exploring run of the benchmark with the
# carpet's numbers given, its recording replayed, and the floor fit's own statistics printed next to the taped legs'.
#   usage: tools/twin_floor_tune.sh LABEL WORLD SECONDS [rover_twin.py arguments for the carpet, e.g. --carpet-grain 12 --carpet-blob 1.5]
# Run it through ~/code/claude-runs/bin/rover-gate -C <worktree> (it calls make); count the twins first (at most 4 machine-wide).
set -eu
label=$1
world=$2
secs=$3
shift 3
args=""
for a in "$@"; do args="$args --twin-arg=$a"; done
out=build/ma-tune/$label
make map-accuracy MA_WORLD="$world" MA_SEEDS="1" MA_SECONDS="$secs" MA_OUT="$out" MA_ARGS="--carpet resolvable $args" >"$out.log" 2>&1 || { tail -5 "$out.log"; exit 1; }
ROVER_MOUNT=conf make slam-replay DIR="$out/seed1/run/rec" ARGS="--conf $out/seed1/run/slam.conf --csv $out/fe.csv --summary $out/fe.txt" >/dev/null 2>&1
python3 -I sim/floor_stats.py --scale=1.0 "$label=$out/fe.csv"
grep "floor fit" "$out/fe.txt"
