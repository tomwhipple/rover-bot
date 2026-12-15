#!/bin/sh
# Replays recordings twice (with the IMU and with --no-imu) and keeps the numeric outputs (odom CSV, front-end CSV, summary) for
# tools/nogyro_heading.py (rover-bot#240). Numbers only; nothing here looks at a picture.
#   usage: tools/nogyro_batch.sh OUTDIR TAG REC [REC ...]      (run from the checkout)
# TAG "before" runs the no-gyro replay with the far-field heading off (nogyro_far_primary=0: the filter as it was); any other TAG runs the
# filter as built. The with-gyro run is kept once per recording (OUTDIR/REC.g.*): the change does not touch it.
set -u
out=$1
tag=$2
shift 2
mkdir -p "$out"
here=$(pwd)
for r in "$@"; do
  for mode in g n; do
    extra=""
    [ "$mode" = n ] && [ "$tag" = gonly ] && continue  # (tag gonly: only the with-gyro runs, to compare with an earlier build's, byte for byte)
    f="$out/$r.g"
    if [ "$mode" = n ]; then
      extra="--no-imu"
      [ "$tag" = before ] && extra="--no-imu --odom-param nogyro_far_primary=0"
      f="$out/$r.$tag.n"
    fi
    [ -s "$f.sum" ] && continue
    ~/code/claude-runs/bin/rover-gate -C "$here" slam-replay REC="$r" ARGS="$extra --odom $f.odom --csv $f.csv --summary $f.sum ${NOGYRO_ARGS:-}" > "$f.log" 2>&1
  done
done
echo finished > "$out/$tag.done"
