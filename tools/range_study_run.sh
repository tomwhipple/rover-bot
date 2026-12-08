#!/usr/bin/env bash
# The camera-as-range-sensor study's replays (rover-bot#123, docs/2026-12-07-camera-range.md): every recording given, replayed with the
# camera layer on, the measured mount, every frame taken, once with the layer learning the floor from the sonar (as shipped) and once with
# no sonar certificate at all (the model started by declaration, then by driving over floor), each writing the CSV tools/range_study.py reads.
#
#   tools/range_study_run.sh OUTDIR REC_DIR...        (SLAM_REPLAY=path overrides build/roverslam/slam-replay)
set -eu
out=$1
shift
bin=${SLAM_REPLAY:-build/roverslam/slam-replay}
mkdir -p "$out"
for rec in "$@"; do
  name=$(basename "$rec")
  nice -n 10 "$bin" "$rec" --conf pi/rover.conf --set slam_cam_mount=pan --map "$out/$name.sonar.map" --floor \
    --floor-param period_s=0.01 --range-csv "$out/$name.sonar.csv" --summary "$out/$name.sonar.sum" >/dev/null
  nice -n 10 "$bin" "$rec" --conf pi/rover.conf --set slam_cam_mount=pan --map "$out/$name.none.map" --floor \
    --floor-param period_s=0.01 --floor-param sonar_certifies=0 --floor-param start_frames=3 \
    --range-csv "$out/$name.none.csv" --summary "$out/$name.none.sum" >/dev/null
  nice -n 10 "$bin" "$rec" --conf pi/rover.conf --set slam_cam_mount=pan --map "$out/$name.exp.map" --floor \
    --floor-param period_s=0.01 --floor-param sonar_certifies=0 --floor-param start_frames=3 --floor-param expose_pct=45 \
    --range-csv "$out/$name.exp.csv" --csv "$out/$name.fe.csv" --summary "$out/$name.exp.sum" >/dev/null
  echo "$name done"
done
