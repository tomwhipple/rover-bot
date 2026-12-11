#!/bin/sh
# The lab server's half of `make deploy` (rover-bot#56): build the Pi's programs here, send them with
# their manifest, and run pi/deploy.sh on the Pi, which only installs.
#
#   1. pi/cross/cross.sh verify    the cross image is the pinned one and holds the reviewed scripts
#   2. pi/cross/cross.sh opencv-cache, build   the gate's OpenCV cross tree (cached by key under
#                                  ~/.cache/rover-bot/opencv, built once when missing, as the gate does), then
#                                  rover, rovercam, imu_dump, roverd, roverslam (and the host tests) for the Pi
#                                  with the camera front end (CROSS_VISION=1), every binary through
#                                  check-binaries.sh, a manifest naming the commits and roverslam_front_end=1; no network
#   3. this script refuses a manifest with a note ("NOT DEPLOYABLE"), without roverslam_front_end=1, or of a
#      dirty tree (unless ALLOW_DIRTY=1)
#   4. rsync the sources (units, scripts, rover.conf) to the Pi, then the four programs, then the
#      manifest last, to ~/$PI_DIR/deploy-in
#   5. ssh: pi/deploy.sh, which checks every program against the manifest and installs what differs
#
# Nothing is compiled on the Pi. Environment: PI_HOST, PI_DIR, PI_PREFIX, PI_CONF, PI_OPENCV,
# ROBO_CONTROL_DIR, ALLOW_DIRTY (0|1), DEPLOY_OUT (default build/pi-deploy: the build's output, apart from
# the gate's), DEPLOY_WORK (default build/cross/work-deploy), DEPLOY_DRY_RUN=1 (print what would run, run
# nothing: no docker, no ssh, no rsync).
set -eu
cd "$(dirname "$0")/.."

: "${PI_HOST:?}" "${PI_DIR:?}" "${PI_PREFIX:?}" "${PI_CONF:?}"
# pi/ carries real recordings' frames (pi/slam/testdata): the sources go only to a host on the local network or one the
# operator approved (tools/local_host.py, docs/privacy.md).
python3 -I tools/local_host.py "$PI_HOST" deploy || exit 2
out=${DEPLOY_OUT:-build/pi-deploy}
work=${DEPLOY_WORK:-build/cross/work-deploy}
dry=${DEPLOY_DRY_RUN:-0}
allow=${ALLOW_DIRTY:-0}
case $allow in 0|1) ;; *) echo "deploy: ALLOW_DIRTY must be 0 or 1" >&2; exit 64 ;; esac
rcdir=${ROBO_CONTROL_DIR:-../robo-control}
progs="rover rovercam imu_dump tof_dump roverd roverslam"

die() { echo "deploy: $*" >&2; exit 1; }
run() {
  if [ "$dry" = 1 ]; then
    printf '+'; for a in "$@"; do printf ' %s' "$a"; done; echo
  else
    "$@"
  fi
}

[ "$dry" = 1 ] || [ -f "$rcdir/core/CMakeLists.txt" ] || die "ROBO_CONTROL_DIR=$rcdir has no core/CMakeLists.txt"

# 1 and 2: the same OpenCV cross tree as the gate's (cached by key; built once, as the gate does, when missing),
# so that roverslam has its camera front end
ocvroot=$(sh pi/cross/cross.sh opencv-root)
run env CROSS_OUT="$out" CROSS_WORK="$work" ROBO_CONTROL_DIR="$rcdir" sh pi/cross/cross.sh verify
run env CROSS_OUT="$out" CROSS_WORK="$work" CROSS_OPENCV_ROOT="$ocvroot" ROBO_CONTROL_DIR="$rcdir" CROSS_VERIFIED=1 sh pi/cross/cross.sh opencv-cache
run env CROSS_OUT="$out" CROSS_WORK="$work" CROSS_OPENCV_ROOT="$ocvroot" CROSS_VISION=1 ROBO_CONTROL_DIR="$rcdir" CROSS_VERIFIED=1 sh pi/cross/cross.sh build

# 3: what was built must be deployable, before anything is sent
if [ -f "$out/manifest" ]; then
  man=$out/manifest
  note=$(sed -n 's/^note=//p' "$man" | head -n 1)
  [ -z "$note" ] || die "the manifest says: $note"
  if grep -q '^rover_dirty=1$' "$man" || grep -q '^robo_control_dirty=1$' "$man"; then
    [ "$allow" = 1 ] || die "the programs were built from a dirty tree (git status of pi, firmware, robo; robo-control's core, schemas): commit first, or make deploy ALLOW_DIRTY=1"
  fi
  [ "$(sed -n 's/^roverslam_front_end=//p' "$man" | head -n 1)" = 1 ] || die "roverslam was built without OpenCV (no roverslam_front_end=1 in the manifest): it would have no camera front end; the deploy builds with CROSS_VISION=1 and the cached cross OpenCV, so this build is not from pi/deploy-send.sh"
  for p in $progs; do
    [ -f "$out/$p" ] && [ ! -L "$out/$p" ] || die "$out/$p was not built"
    grep -q "^file=$p sha256=" "$man" || die "$p is not in $man"
  done
elif [ "$dry" != 1 ]; then
  die "the build left no manifest in $out"
fi

# 4: sources, then programs, then the manifest last (a half-sent set then fails the Pi's sha256 check)
run rsync -rlpc --delete --exclude __pycache__ --exclude /pi/rover --exclude /pi/rovercam --exclude /pi/imu/imu_dump --exclude /pi/tof/tof_dump pi firmware "$PI_HOST:$PI_DIR/"
run ssh "$PI_HOST" mkdir -p "$PI_DIR/deploy-in"
run rsync -c "$out/rover" "$out/rovercam" "$out/imu_dump" "$out/tof_dump" "$out/roverd" "$out/roverslam" "$PI_HOST:$PI_DIR/deploy-in/"
run rsync -c "$out/manifest" "$PI_HOST:$PI_DIR/deploy-in/manifest"

# 5: the Pi installs
cmd="PI_DIR=$PI_DIR PREFIX=$PI_PREFIX CONF=$PI_CONF ALLOW_DIRTY=$allow OPENCV_PREFIX=${PI_OPENCV:-/opt/rover/opencv-5.1.0} sh -s"
if [ "$dry" = 1 ]; then
  echo "+ ssh $PI_HOST \"$cmd\" < pi/deploy.sh"
else
  ssh "$PI_HOST" "$cmd" < pi/deploy.sh
fi
