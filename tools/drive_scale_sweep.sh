#!/bin/sh
# The taped legs replayed with one front-end setting changed at a time, the floor scale at 1000 (docs/2026-12-12-drive-scale.md section 2): the floor fit's
# own metres against the tape as the camera's assumed pitch and height are moved. Writes OUT/leg<N>-<tag>.csv and -odom.csv; sim/drive_scale_real.py reads them.
#   usage: tools/drive_scale_sweep.sh OUT_DIR TAG KEY=VALUE [KEY=VALUE ...]      (run through rover-gate ... drive-scale-sweep SWEEP_ARGS="OUT TAG KEY=VALUE")
set -eu
out=$1
tag=$2
shift 2
sets=""
for kv in "$@"; do
  case $kv in
    param:*) sets="$sets --param ${kv#param:}" ;;  # a front-end parameter (FrontEndParams), e.g. param:derotate=0
    odom:*) sets="$sets --odom-param ${kv#odom:}" ;;  # an odometry filter setting (OdomConfig), e.g. odom:drive_scale=1
    *) sets="$sets --set $kv" ;;                   # a rover.conf setting
  esac
done
mkdir -p "$out"
for leg in 2 3 5 6 7; do
  build/roverslam/slam-replay "$HOME/rover-data/recordings/tape-leg$leg" --conf pi/rover.conf --set slam_floor_scale_permille=1000 $sets \
    --csv "$out/leg$leg-$tag.csv" --odom "$out/leg$leg-$tag-odom.csv" --summary "$out/leg$leg-$tag.txt" >/dev/null 2>&1
done
