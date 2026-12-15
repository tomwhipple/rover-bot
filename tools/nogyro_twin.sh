#!/bin/sh
# The twin's no-gyro rows for rover-bot#240: lab world, --mount new, 300 s, the camera alone and with the time-of-flight sensor, seeds 1 and 2,
# each with the twin's gyro off (sim/rover_twin.py --gyro-off). At most two runs of mine at once, and never while the machine already has
# four simulators (counted before every launch, once a minute). Run from the checkout; output in OUTDIR/<run>_s<seed>.
#   usage: tools/nogyro_twin.sh OUTDIR
set -u
out=$1
mkdir -p "$out"
here=$(pwd)
mine=""
for run in lab_norange_nogyro lab_tof_nogyro; do
  for seed in 1 2; do
    while :; do
      alive=""
      for p in $mine; do
        kill -0 "$p" 2>/dev/null && alive="$alive $p"
      done
      mine=$alive
      n=$(ps -eo args | grep -c "[r]over_twin.py")
      mine_n=0
      for p in $mine; do mine_n=$((mine_n + 1)); done
      if [ "$mine_n" -lt 2 ] && [ "$n" -lt 4 ]; then break; fi
      sleep 10
    done
    hhmm=$(date +%H%M)
    hhmm=${hhmm#0}
    hhmm=${hhmm#0}
    hhmm=${hhmm#0}
    hhmm=${hhmm:-0}
    if [ "$hhmm" -ge 2145 ] || [ "$hhmm" -lt 700 ]; then
      echo "no simulator between 21:45 and 07:00: stopping before $run seed $seed"
      exit 3
    fi
    mkdir -p "$out/${run}_s$seed"
    ~/code/claude-runs/bin/rover-gate -C "$here" explore-run EXPLORE_RUN_ARGS="$run $out/${run}_s$seed --mount new --seed $seed --sim-limit 300" > "$out/${run}_s$seed.log" 2>&1 &
    mine="$mine $!"
    sleep 90
  done
done
wait
echo finished > "$out/twin.done"
