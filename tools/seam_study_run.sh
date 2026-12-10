#!/usr/bin/env bash
# Replays recordings through the camera layer as the service ran it (the settings of tools/camera_stops_run.sh) and writes, for each,
# OUT/<name>/dump.bin (slam-replay --floor-dump: every followed frame's cells, columns, model and pose) and OUT/<name>/range.csv.
# tools/seam_study.py reads them. At most JOBS replays at once (default 3).
#
#   tools/seam_study_run.sh OUT "extra slam-replay arguments" REC_DIR...        (SLAM_REPLAY=path overrides build/roverslam/slam-replay)
set -eu
out=$1
extra=$2
shift 2
bin=${SLAM_REPLAY:-build/roverslam/slam-replay}
jobs=${JOBS:-3}
one() {
  rec=$1
  out=$2
  bin=$3
  extra=$4
  name=$(basename "$rec")
  mkdir -p "$out/$name"
  # shellcheck disable=SC2086
  nice -n 10 "$bin" "$rec" --conf pi/rover.conf --set slam_cam_mount=pan --map "$out/$name/m.map" --floor --floor-param period_s=0.1 \
    --floor-param sonar_certifies=0 --floor-param start_frames=3 --floor-param expose_pct=45 --floor-param far_confirm_m=0.75 \
    --floor-param declare_strip=1 --floor-param seam=1 $extra --floor-dump "$out/$name/dump.bin" --seam-log "$out/$name/seam.csv" --summary "$out/$name/sum.txt" >/dev/null 2>"$out/$name/err.txt" ||
    echo "seam_study_run: $name failed (see $out/$name/err.txt)"
}
export -f one
printf '%s\n' "$@" | xargs -P "$jobs" -I{} bash -c 'one "$@"' _ {} "$out" "$bin" "$extra"
