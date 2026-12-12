#!/bin/sh
# The real recordings that have home fixes replayed through the filter with settings changed (docs/2026-12-12-drive-scale.md section 5): writes
# OUT/<recording>-<tag>-odom.csv for each; sim/home_witness.py reads them. Numbers only: nothing here opens a picture.
#   usage: tools/home_witness.sh OUT_DIR TAG [odom:KEY=VALUE | param:KEY=VALUE | KEY=VALUE ...]   (through rover-gate ... home-witness WITNESS_ARGS="OUT TAG ...")
set -eu
out=$1
tag=$2
shift 2
sets=""
for kv in "$@"; do
  case $kv in
    param:*) sets="$sets --param ${kv#param:}" ;;
    odom:*) sets="$sets --odom-param ${kv#odom:}" ;;
    *) sets="$sets --set $kv" ;;
  esac
done
mkdir -p "$out"
for d in "$HOME"/rover-data/recordings/2026121*; do
  [ -f "$d/home-fixes.csv" ] || continue
  n=$(basename "$d")
  build/roverslam/slam-replay "$d" --conf pi/rover.conf $sets --odom "$out/$n-$tag-odom.csv" >/dev/null 2>&1 || echo "replay failed: $n"
done
