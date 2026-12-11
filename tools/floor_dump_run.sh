#!/usr/bin/env bash
# Replays recordings through the camera layer as the service ran it (the settings of tools/camera_stops_run.sh) and writes, for each, the binary frame
# dump (pi/slam/floor_dump.hpp) that tools/floor_set_build.py reads: one record per N-th frame the layer dealt with.
#
#   tools/floor_dump_run.sh OUTDIR EVERY "extra slam-replay arguments" REC_DIR...    (SLAM_REPLAY=path overrides build/roverslam/slam-replay)
# Writes OUTDIR/<name>.fdmp and OUTDIR/<name>.sum.txt. Read-only on the recordings. Two replays at a time at most (xargs -P is not used: the caller decides).
set -eu
out=$1
every=$2
extra=$3
shift 3
bin=${SLAM_REPLAY:-build/roverslam/slam-replay}
mkdir -p "$out"
for rec in "$@"; do
  name=$(basename "$rec")
  work="$out/work-$name"
  mkdir -p "$work"
  # shellcheck disable=SC2086
  nice -n 10 "$bin" "$rec" --conf pi/rover.conf --set slam_cam_mount=pan --map "$work/m.map" --floor --floor-param period_s=0.1 \
    --floor-param sonar_certifies=0 --floor-param start_frames=3 --floor-param expose_pct=45 --floor-param far_confirm_m=0.75 \
    --floor-param declare_strip=1 $extra --floor-dump "$out/$name.fdmp" "$every" --summary "$out/$name.sum.txt" >/dev/null 2>"$out/$name.err" || echo "$name: replay failed" >&2
done
