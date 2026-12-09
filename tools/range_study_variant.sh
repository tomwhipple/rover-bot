#!/usr/bin/env bash
# The range study's "exp" variant (the camera layer as shipped with no range sensor) for the recordings of `make range-study`, with extra camera-layer
# settings: the regression check of docs/2026-12-09-camera-stops-real.md (a change to the follower must not lose the box, the bin, the wall).
#
#   tools/range_study_variant.sh OUTDIR "--floor-param drift_y=160 ..."      (SLAM_REPLAY=path, RECORDINGS=dir override the defaults)
# then:  RECORDINGS=~/rover-data/recordings python3 -I tools/range_study.py legs OUTDIR exp   (and sonar, reach, ends, points)
set -eu
out=$1
extra=${2:-}
bin=${SLAM_REPLAY:-build/roverslam/slam-replay}
rec=${RECORDINGS:-$HOME/rover-data/recordings}
mkdir -p "$out"
for name in tape-leg1 tape-leg2 tape-leg3 tape-leg4 tape-leg5 tape-leg6 tape-leg7 x-leg1 x-a floor-02 floor-03 floor-04-pivots floor-05-straight floor-06-wander50 starts-fwd-rev-01; do
  # shellcheck disable=SC2086
  nice -n 10 "$bin" "$rec/$name" --conf pi/rover.conf --set slam_cam_mount=pan --map "$out/$name.exp.map" --floor \
    --floor-param period_s=0.01 --floor-param sonar_certifies=0 --floor-param start_frames=3 --floor-param expose_pct=45 $extra \
    --range-csv "$out/$name.exp.csv" --csv "$out/$name.fe.csv" --summary "$out/$name.exp.sum" >/dev/null
done
echo "done: $out"
