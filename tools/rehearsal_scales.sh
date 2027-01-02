#!/bin/bash
# The daytime batch of docs/2027-01-02-rehearsal-camera-shake.md (rover-bot#226): the rehearsal's floor scales with the camera shaken, and five more old-mast seeds.
# Each simulator runs under sim-slot (SIM_SLOT names it), two at a time. A finished run is not run again; what a killed one left goes to OUT/STAGE/dead and
# the seed runs again. One batch at a time in an OUT. Call it through make rehearsal-scales.
#   usage: tools/rehearsal_scales.sh fit OUT                    5 shaken rehearsals a mount, replayed at 1000: the scale of each mount
#          tools/rehearsal_scales.sh check OUT NEW OLD          4 fresh seeds a mount at the scales the fit gave: confirmed or not
#          tools/rehearsal_scales.sh mast OUT                   map accuracy, old mast, seeds 6 to 10 (the camera still, as seeds 1 to 5)
# SEEDS="16 17" replaces a stage's seeds (the spares). DRY=1 prints the runs and starts nothing. Touch OUT/STOP: no new run starts.
set -u
stage=${1:-} out=${2:-}
[ -n "$out" ] || { sed -n '2,8p' "$0"; exit 2; }
cd "$(dirname "$0")/.." || exit 3
PY=${PY:-../robo-control/.venv/bin/python}
SLOT=${SIM_SLOT:-$HOME/code/claude-runs/bin/sim-slot}
[ -x "$SLOT" ] || { echo "no sim-slot at $SLOT (SIM_SLOT)" >&2; exit 3; }
LIMIT=300        # simulated seconds of a rehearsal, as the 2026-12-15 tables
FIT_SCALE=950    # the live scale of the fit's runs (the replay reads the fit at 1000 whatever it was)
DRY=${DRY:-}
if [ -z "$DRY" ]; then
  mkdir -p "$out/$stage/dead" || exit 3
  # (the simulators inherit the lock: one that outlived a killed batch keeps the next from moving its files)
  exec 9> "$out/.lock"
  flock -n 9 || { echo "a batch, or a simulator it left behind, still runs in $out" >&2; exit 75; }
fi
uid=$(id -u) gid=$(id -g)

# one simulator under its slot, in a network namespace of its own (loopback only, as rover-gate): one LOG COMMAND...
one() {
  local log=$1
  shift
  if [ -n "$DRY" ]; then echo "$*"; return 0; fi
  [ ! -e "$out/STOP" ] || { echo "$out/STOP is there: not started: $log"; return 75; }
  # shellcheck disable=SC2016
  "$SLOT" timeout -s INT -k 60 2700 unshare -rn sh -c 'ip link set lo up && ip link set lo multicast on && ip route add 224.0.0.0/4 dev lo &&
    exec unshare -U --map-user='"$uid"' --map-group='"$gid"' nice -n 10 "$@"' sh "$@" > "$log" 2>&1
  local rc=$?
  echo "$(date +%T) rc=$rc $log"
  return $rc
}

# out of the way of a new run: what a killed one left at DIR
set_aside() {
  [ -z "$DRY" ] && [ -e "$1" ] || return 0
  mv "$1" "$out/$stage/dead/$(basename "$1")-$(date +%s)" && echo "unfinished, set aside: $1"
}

# the rehearsals of one mount, one after the other: lane MOUNT SCALE SEED...
lane() {
  local mount=$1 scale=$2 bad=0 seed d
  shift 2
  for seed in "$@"; do
    d=$out/$stage/$mount-s$seed
    [ ! -e "$d/lab_norange/result.json" ] || continue
    set_aside "$d"
    one "$out/$stage/$mount-s$seed.log" "$PY" sim/explore_run.py lab_norange "$d" --mount "$mount" --seed "$seed" --sim-limit $LIMIT --camera-shake \
      --conf-set "slam_floor_scale_permille=$scale" || bad=1
  done
  return $bad
}

mast_lane() {
  local bad=0 seed
  for seed in "$@"; do
    [ ! -e "$out/mast/fix-old-s6-10/seed$seed/run/map_accuracy.json" ] || continue
    set_aside "$out/mast/fix-old-s6-10/seed$seed"
    one "$out/mast/seed$seed.log" "$PY" sim/map_accuracy.py run --world lab_home --seeds "$seed" --out "$out/mast/fix-old-s6-10" \
      --profile twin --range none --mount old-plain || bad=1
  done
  return $bad
}

both() {  # waits for the two lanes; a failed run is said and the stage goes on to its table, which counts only finished runs
  wait "$1" || echo "a run of the first lane failed: see its log" >&2
  wait "$2" || echo "a run of the second lane failed: see its log" >&2
}

case $stage in
  fit)
    # shellcheck disable=SC2086
    { lane new $FIT_SCALE ${SEEDS:-11 12 13 14 15} & a=$!; lane old-plain $FIT_SCALE ${SEEDS:-11 12 13 14 15} & b=$!; }
    both $a $b
    [ -z "$DRY" ] || exit 0
    for d in "$out"/fit/*-s*/lab_norange; do
      if [ ! -e "$d/result.json" ] || [ -e "$d/fe.csv" ]; then continue; fi
      conf=sim/twin_mounted.conf
      case $d in */old-plain-s*) conf=sim/twin_mounted_old.conf ;; esac
      # (the corner threshold is mount_floor's for this floor; the scale is the settings' 1000)
      if ROVER_MOUNT=conf nice -n 10 build/roverslam/slam-replay "$d/rec" --conf $conf --set slam_floor_corner_min_eig_milli=0 \
        --csv "$d/fe.part" --summary "$d/fe.txt" > "$d/replay.log" 2>&1; then mv "$d/fe.part" "$d/fe.csv"; else echo "replay failed, the run is left out: $d/replay.log" >&2; fi
    done
    exec "$PY" sim/rehearsal_scale.py fit "$out/fit" ;;
  check)
    new=${3:-} old=${4:-}
    case $new$old in '' | *[!0-9]*) echo "check needs the two scales the fit gave: check OUT NEW OLD" >&2; exit 2 ;; esac
    [ -n "$old" ] || { echo "check needs the two scales the fit gave: check OUT NEW OLD" >&2; exit 2; }
    # shellcheck disable=SC2086
    { lane new "$new" ${SEEDS:-21 22 23 24} & a=$!; lane old-plain "$old" ${SEEDS:-21 22 23 24} & b=$!; }
    both $a $b
    [ -z "$DRY" ] || exit 0
    exec "$PY" sim/rehearsal_scale.py check "$out/check" "$new" "$old" ;;
  mast)
    mast_lane 6 8 10 & a=$!
    mast_lane 7 9 & b=$!
    both $a $b ;;
  *) echo "stage? fit, check or mast" >&2; exit 2 ;;
esac
