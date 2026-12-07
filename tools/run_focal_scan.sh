#!/bin/sh
# Runs slam-match --calibrate-mount on one recording for several focal lengths and prints the calibration line of each.
# usage: run_focal_scan.sh REC_DIR F1 F2 ...
rec=$1
shift
for f in "$@"; do
  printf 'focal %s: ' "$f"
  build/roverslam/slam-match --conf pi/rover.conf --focal "$f" --calibrate-mount "$rec" 2>/dev/null | grep "mount calibration"
done
