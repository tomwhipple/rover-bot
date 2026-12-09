#!/usr/bin/env bash
# Replays the real explore recordings through the camera layer as the service ran it (no range sensor: no sonar certificate, 3 start frames, the
# exposure compensation, 10 frames a second, the far floor held) and writes what tools/camera_stops.py reads, then prints its summary line for each.
#
#   tools/camera_stops_run.sh OUTDIR "extra slam-replay arguments" [--overlay] REC_DIR...    (SLAM_REPLAY=path overrides build/roverslam/slam-replay)
# --overlay also writes a picture of every other frame with the boundary drawn (large).
set -eu
out=$1
extra=$2
shift 2
overlay=0
if [ "${1:-}" = "--overlay" ]; then
  overlay=1
  shift
fi
bin=${SLAM_REPLAY:-build/roverslam/slam-replay}
for rec in "$@"; do
  name=$(basename "$rec")
  mkdir -p "$out/$name"
  ovl=""
  if [ "$overlay" = 1 ]; then
    mkdir -p "$out/$name/ovl"
    ovl="--floor-overlay $out/$name/ovl"
  fi
  # shellcheck disable=SC2086
  nice -n 10 "$bin" "$rec" --conf pi/rover.conf --set slam_cam_mount=pan --map "$out/$name/m.map" --floor --floor-param period_s=0.1 \
    --floor-param sonar_certifies=0 --floor-param start_frames=3 --floor-param expose_pct=45 --floor-param far_confirm_m=0.75 \
    --floor-param declare_strip=1 $extra --range-csv "$out/$name/range.csv" --csv "$out/$name/fe.csv" $ovl --summary "$out/$name/sum.txt" >/dev/null 2>&1
  python3 -I tools/camera_stops.py "$rec" "$out/$name" --summary
done
