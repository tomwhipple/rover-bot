#!/bin/sh
# The exploration runs of docs/2026-12-06-explorer-twin.md, one after the other (real time: about 3 to 8 minutes each).
#   sim/explore_matrix.sh OUTDIR [names...]       (no names = all of them; sim/explore_run.py --list shows them)
# Needs roverd, roverslam (with OpenCV) and the firmware library built, and robo-control's Python on PYTHONPATH.
set -u
out=${1:?usage: explore_matrix.sh OUTDIR [names...]}
shift
here=$(cd "$(dirname "$0")" && pwd)
py=${PYTHON:-python3}
if [ $# -eq 0 ]; then
  set -- doorway_east doorway_south_east doorway_north_west patches_east patches_south_east patches_north_west mismatch kerb human_takes agent_asks stop
fi
mkdir -p "$out"
for n in "$@"; do
  "$py" "$here/explore_run.py" "$n" "$out" || echo "$n: the run itself failed"
done
