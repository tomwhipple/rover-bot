#!/bin/sh
# The floor fit's gate replayed with settings changed, on the taped legs of 2026-12-07 and on twin benchmark runs (docs/2026-12-14-floor-fit-gate.md):
# writes OUT/leg<N>-TAG-<scale>.csv and -odom.csv (floor scale 1000 and 1150) and OUT/<run>-TAG.csv and -odom.csv for every twin run, then prints the
# score (sim/floor_gate_study.py score). Twin runs are `make map-accuracy` output directories (MA_OUT: seed<N>/run/rec, truth.csv, slam.conf), replayed with
# their own settings and their own floor scale (from the recording's meta.txt).
#   usage: tools/floor_gate_sweep.sh OUT_DIR TAG "MA_OUT_DIR ..." [odom:K=V | param:K=V | KEY=VALUE ...]
set -eu
out=$1
tag=$2
twins=$3
shift 3
sets=""
for kv in "$@"; do
  case $kv in
    param:*) sets="$sets --param ${kv#param:}" ;;
    odom:*) sets="$sets --odom-param ${kv#odom:}" ;;
    *) sets="$sets --set $kv" ;;
  esac
done
rp=build/roverslam/slam-replay
mkdir -p "$out"
for leg in 2 3 5 6 7; do
  for s in 1000 1150; do
    $rp "$HOME/rover-data/recordings/tape-leg$leg" --conf pi/rover.conf --set slam_floor_scale_permille=$s $sets \
      --csv "$out/leg$leg-$tag-$s.csv" --odom "$out/leg$leg-$tag-$s-odom.csv" --summary "$out/leg$leg-$tag-$s.txt" >/dev/null 2>&1 &
  done
done
wait
runs=""
for ma in $twins; do
  for run in "$ma"/seed*/run; do
    [ -f "$run/truth.csv" ] || continue
    name=$(basename "$ma")-$(basename "$(dirname "$run")")
    runs="$runs $name=$run"
    # the run's own settings (slam_drive_scale is PR #202's, not main's) and its floor scale ("floor scale x0.76" in the recording's geometry line)
    rsets=$(grep -v '^slam_drive_scale' "$run/slam.conf" | grep '=' | sed 's/ *= */=/' | sed 's/^/--set /' | tr '\n' ' ')
    fs=$(sed -n 's/.*floor scale x\([0-9.]*\).*/\1/p' "$run/rec/meta.txt" | head -1)
    fs=$(awk -v f="${fs:-1}" 'BEGIN { printf "%d", f * 1000 + 0.5 }')
    # shellcheck disable=SC2086
    $rp "$run/rec" --conf pi/rover.conf $rsets --set slam_floor_scale_permille="$fs" $sets \
      --csv "$out/$name-$tag.csv" --odom "$out/$name-$tag-odom.csv" --summary "$out/$name-$tag.txt" >/dev/null 2>&1 &
  done
  wait
done
# shellcheck disable=SC2086
python3 sim/floor_gate_study.py score "$out" "$tag" $runs
