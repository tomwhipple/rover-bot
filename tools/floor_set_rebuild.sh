#!/bin/sh
# Rebuild the labelled floor set from the recordings (rover-bot#123, docs/2026-12-11-floor-model.md). Reads ~/rover-data/recordings (never writes there).
#   tools/floor_set_rebuild.sh WORKDIR
# Needs: build/roverslam/slam-replay built (make slam-replay), robo-control's python (OpenCV, numpy):
#   PYTHONPATH=/home/claw/code/robo-control:/home/claw/code/robo-control/build/gen/py  PY=/home/claw/code/robo-control/.venv/bin/python
# Steps: 1 frame dumps of every recording (slam-replay --floor-dump, every 3rd frame); 2 labels by drive-over (tools/floor_set_label.py);
#        3 the table with cells, models, lighting and surface (floor_set_build.py table); 4 lighting classes (floor_set_stats.py);
#        5 the committed small set: pi/slam/testdata/floor-set/floor_set.bin and floor_set_crops.npz (floor_set_build.py pack).
# The recordings are those named in tools/floor_set_recs.txt (one directory per line), so a rebuild from a different machine lists its own.
set -eu
WORK=${1:?usage: floor_set_rebuild.sh WORKDIR}
HERE=$(cd "$(dirname "$0")/.." && pwd)
PY=${PY:-/home/claw/code/robo-control/.venv/bin/python}
export PYTHONPATH=${PYTHONPATH:-/home/claw/code/robo-control:/home/claw/code/robo-control/build/gen/py}
LIST=$HERE/tools/floor_set_recs.txt
mkdir -p "$WORK"
xargs -P 3 -n 1 "$HERE/tools/floor_dump_run.sh" "$WORK" 3 "" < "$LIST"
while read -r rec; do
  n=$(basename "$rec")
  "$PY" "$HERE/tools/floor_set_label.py" "$rec" "$WORK/$n.fdmp" "$WORK/$n.npz"
done < "$LIST"
"$PY" "$HERE/tools/floor_set_build.py" table "$WORK" "$WORK/table.npz"
"$PY" "$HERE/tools/floor_set_stats.py" "$WORK/table.npz" "$WORK"
"$PY" "$HERE/tools/floor_set_build.py" pack "$WORK/table.npz" "$HERE/pi/slam/testdata/floor-set" "$WORK"
