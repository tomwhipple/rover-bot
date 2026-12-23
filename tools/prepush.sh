#!/bin/sh
# Everything that can be checked off the robot: the pre-push hook's work (`make prepush`).
#
# First, that AGENTS.md's common rules are the ones the robot repos share (tools/check_common_rules.sh),
# and that every tracked picture, video or container of frames is in tools/tracked_images.tsv (`make image-guard`).
# Then, one after another and alone, what every gate reads: `make generated` (the Pi programs, the
# firmware core library, roverd and its unit-test binary) and the firmware core's host test binary.
# Then the gates, which share nothing, at the same time: host, sim-test, roverd-test, roverslam-test, slam-cv-test, pi-test, opencv-test,
# cppcheck, tidy, mypy, and sketch-compile where arduino-cli is installed, and cross-gate (the Pi's
# programs cross-built and checked) where the cross image exists. Each gate is `make <gate>`
# with its output in its own log, build/prepush-logs/<stamp>-<pid>/<gate>.log; a one-line PASS or
# FAIL per gate says how long it took, and a failing gate prints `FAIL: <gate>` with the tail of its
# log and its path. Every gate runs whatever another did; exit status 1 if any failed.
#
#   PREPUSH_SERIAL=1                                  run the gates one at a time
#   PREPUSH_LOCK=0                                    do not queue behind another gate on this machine (PREPUSH_LOCK_FILE names the lock)
#   PREPUSH_ALL=1                                    run every gate even when the push changes only documents (tools/gate_plan.py)
#   ROVER_HOOK_SKIP=cppcheck,clang-tidy,mypy,arduino,cross  skip those steps (printed loudly)
#   ROVER_CHECK_WRAP='cmd args'   run the whole check as `cmd args tools/prepush.sh` (a sandbox, a lock)
#   ROBO_CONTROL_DIR, PY, PYTEST_WORKERS   as in the Makefile; passed through
#
# POSIX sh, and no GNU-only options: it runs on macOS (bash 3.2, BSD tools) too.
set -u
# Tests must not write bytecode.
PYTHONDONTWRITEBYTECODE=1
export PYTHONDONTWRITEBYTECODE

cd "$(dirname "$0")/.."
for v in $(env | sed -n 's/^\(GIT_[A-Za-z0-9_]*\)=.*/\1/p'); do unset "$v"; done

if [ -n "${ROVER_CHECK_WRAP:-}" ] && [ -z "${ROVER_CHECK_WRAPPED:-}" ]; then
  ROVER_CHECK_WRAPPED=1
  export ROVER_CHECK_WRAPPED
  # shellcheck disable=SC2086
  exec $ROVER_CHECK_WRAP "$0" "$@"
fi

# One gate at a time on a machine (rover-bot#183). The twin and roverslam run in real time, so the simulator tests bound what a run
# produced in wall-clock time (a pose rate, a live map equal to its replay, a marker seen); a second gate's compile, analysis or
# simulators beside them failed four of 282 in 431 s instead of passing in 246 s, twice on 2026-12-15. A push waits here for the
# gate that is running (no timeout under a day), says whose it is, and goes on when that one ends. The lock is a flock on a file
# in $XDG_RUNTIME_DIR (or /tmp), held by the flock process that re-executes this script once (`flock -o`: the descriptor is closed
# before the script runs, so nothing the gate starts inherits it) and released when the script exits, whatever it left running.
# PREPUSH_LOCK=0 skips it; so does a machine without flock(1) (macOS), where a gate has the machine to itself anyway.
if [ "${PREPUSH_LOCK:-1}" != 0 ] && command -v flock >/dev/null 2>&1; then
  lock_file=${PREPUSH_LOCK_FILE:-${XDG_RUNTIME_DIR:-/tmp}/rover-bot-prepush.lock}
  if [ -n "${ROVER_PREPUSH_LOCKED:-}" ]; then
    :                                     # the second run of this script: the lock is held, by the flock process above it
  elif ( : >> "$lock_file" ) 2>/dev/null; then
    ROVER_PREPUSH_LOCKED=1
    export ROVER_PREPUSH_LOCKED
    sh tools/gate_lock.sh "$lock_file" sh "$0" "$@"
    exit $?
  else
    echo "prepush: $lock_file is not writable: no lock, gates may overlap" >&2
  fi
fi

# Homebrew's llvm is keg-only: clang-tidy is not on PATH after `brew install llvm`.
if [ -z "${CLANG_TIDY:-}" ]; then
  CLANG_TIDY=clang-tidy
  for d in /opt/homebrew/opt/llvm/bin /usr/local/opt/llvm/bin; do
    if ! command -v clang-tidy >/dev/null 2>&1 && [ -x "$d/clang-tidy" ]; then CLANG_TIDY=$d/clang-tidy; fi
  done
fi
export CLANG_TIDY

MAKE_CMD=${MAKE:-make}
skip=",${ROVER_HOOK_SKIP:-},"
skipped=""
failed=""
t_all=$(date +%s)
dir=build/prepush-logs/$(date +%Y%m%d-%H%M%S)-$$
mkdir -p "$dir"

if [ -n "${ROVER_HOOK_SKIP:-}" ]; then
  echo "######################################################################"
  echo "# ROVER_HOOK_SKIP=$ROVER_HOOK_SKIP -- these checks are NOT being run"
  echo "######################################################################"
fi

# step <name> <command...>: run one serial step, timed.
step() {
  name=$1; shift
  printf '\n==> %s\n' "$name"
  t0=$(date +%s)
  if "$@"; then rc=0; else rc=$?; fi
  t1=$(date +%s)
  if [ "$rc" -eq 0 ]; then
    printf '<== %s: ok (%ss)\n' "$name" $((t1 - t0))
  else
    printf '<== %s: FAILED (%ss)\n' "$name" $((t1 - t0))
    failed="$failed $name"
  fi
}

step "common rules: AGENTS.md's shared section (tools/check_common_rules.sh)" sh tools/check_common_rules.sh
step "image guard: every tracked picture is in tools/tracked_images.tsv (docs/privacy.md)" $MAKE_CMD image-guard
step "generated: pi/rover, pi/rovercam, firmware core host library, roverd" $MAKE_CMD generated
step "compile: firmware core host test" $MAKE_CMD firmware-host-build

if [ -n "$failed" ]; then
  echo "pre-push check FAILED:$failed (no gate ran)"
  exit 1
fi

# --- the gates ---------------------------------------------------------------------------------
gates=""

# gate <make target> [<skip-name> <tool> <install hint>]: queue a gate; a missing tool fails it
# (with the hint) unless the escape hatch names it.
gate() {
  target=$1
  if [ "$#" -ge 4 ]; then
    sname=$2; tool=$3; hint=$4
    case "$skip" in
      *",$sname,"*) printf '\n%s: SKIPPED by ROVER_HOOK_SKIP\n' "$sname"; skipped="$skipped $sname"; return ;;
    esac
    if ! command -v "$tool" >/dev/null 2>&1; then
      printf '\nFAIL: %s: %s not found. Install it: %s\n      (or set ROVER_HOOK_SKIP=%s for this push)\n' \
        "$sname" "$tool" "$hint" "$sname"
      failed="$failed $sname"
      return
    fi
  fi
  gates="$gates $target"
}

run_gate() {   # leaves <gate>.log, <gate>.secs and (last) <gate>.rc
  t0=$(date +%s)
  # The tests that run the twin and the bus in real time have deadlines in milliseconds (a state not fresh, a pose later than 450 ms):
  # the other gates (compiles, analysis: they are throughput, not latency) run at nice 10, so that their bursts, which are parallel
  # now (rover-bot#183), take what the twin's tests leave (a loaded machine failed them: "the robot is not fit to drive").
  # `nice -n 0` is not idle: the lab server's scheduler service puts a new `make` at nice 19 unless `nice` started it, and what that make starts
  # inherits it (tools/say_priority.sh; the log of sim-test and roverd-test says at what priority they ran).
  case "$1" in
    sim-test | roverd-test | roverslam-test) nice -n 0 $MAKE_CMD "$1" > "$dir/$1.log" 2>&1 ;;
    *) nice -n 10 $MAKE_CMD "$1" > "$dir/$1.log" 2>&1 ;;
  esac
  r=$?
  echo $(( $(date +%s) - t0 )) > "$dir/$1.secs"
  echo $r > "$dir/$1.rc.tmp"
  mv "$dir/$1.rc.tmp" "$dir/$1.rc"
}

# The sketch needs arduino-cli and the AVR core: the lab server (mira) has both (#24); a Mac has neither.
case "$skip" in
  *,arduino,*) echo; echo "sketch-compile: SKIPPED by ROVER_HOOK_SKIP"; skipped="$skipped arduino" ;;
  *)
    if command -v arduino-cli >/dev/null 2>&1; then gates="$gates sketch-compile"
    else echo; echo "sketch-compile: skipped: arduino-cli not installed"; skipped="$skipped arduino"; fi ;;
esac

# The Pi's programs cross-built for the Pi (#56), where the pinned cross image exists (the lab server);
# the scheduled runs and the Mac have none: that is a skip, said out loud, never a failure.
case "$skip" in
  *,cross,*) echo; echo "cross-gate: SKIPPED by ROVER_HOOK_SKIP"; skipped="$skipped cross" ;;
  *)
    if sh pi/cross/cross.sh have-image >/dev/null 2>&1; then gates="$gates cross-gate"
    else echo; echo "cross-gate: skipped: no cross image (make cross-image builds it on the lab server)"; skipped="$skipped cross"; fi ;;
esac

gate host
gate sim-test
gate roverd-test
gate roverslam-test
gate slam-cv-test   # roverslam's tests that need OpenCV (about a minute); says "SKIPPED" when OpenCV 5.1.0 is not built (#46: main went red unseen without it)
gate pi-test
gate opencv-test   # builds pi/vision against the mira OpenCV build when there is one; says "SKIPPED" when not
gate cppcheck cppcheck cppcheck "brew install cppcheck  (apt install cppcheck)"
gate tidy clang-tidy "$CLANG_TIDY" "brew install llvm, then put \$(brew --prefix llvm)/bin on PATH  (apt install clang-tidy)"
gate mypy mypy "${PY:-${ROBO_CONTROL_DIR:-../robo-control}/.venv/bin/python}" "set up the robo-control venv (README), then pip install mypy"

# What this push can reach (tools/gate_plan.py): a push that changes only documents skips the gates that build or run code (and says
# which and why); anything else, a diff it cannot read, a missing python3, or PREPUSH_ALL=1 runs every gate. The steps above (common
# rules, image guard, generated, the firmware host build) and host, opencv-test, cppcheck, tidy and mypy always run.
if [ "${PREPUSH_ALL:-0}" != 0 ]; then
  printf '\nrule: full: PREPUSH_ALL=1\n'
elif plan_out=$(python3 -I tools/gate_plan.py --base "${PREPUSH_BASE:-origin/main}" $gates 2> "$dir/plan.txt") && [ -n "$plan_out" ]; then
  echo; cat "$dir/plan.txt"
  gates=" $plan_out"
else
  printf '\nrule: full: tools/gate_plan.py did not answer\n'
fi

printf '\n== gates:%s%s ==\n' "$gates" "$([ "${PREPUSH_SERIAL:-0}" != 0 ] && echo ' (one at a time)')"
trap 'kill $(jobs -p) 2>/dev/null; exit 130' INT TERM
if [ "${PREPUSH_SERIAL:-0}" != 0 ]; then
  for g in $gates; do run_gate "$g"; done
else
  for g in $gates; do run_gate "$g" & done
  wait
fi
for g in $gates; do
  if [ "$(cat "$dir/$g.rc")" = 0 ]; then
    printf 'PASS  %-14s %4ss\n' "$g" "$(cat "$dir/$g.secs")"
  else
    printf 'FAIL: %s (%ss) -- its log: %s/%s.log\n' "$g" "$(cat "$dir/$g.secs")" "$dir" "$g"
    tail -n 25 "$dir/$g.log" | sed 's/^/    | /'
    failed="$failed $g"
  fi
done

printf '\n----------------------------------------------------------------------\n'
[ -z "$skipped" ] || echo "skipped:$skipped"
printf 'total: %ss; logs in %s\n' $(( $(date +%s) - t_all )) "$dir"
if [ -n "$failed" ]; then
  echo "pre-push check FAILED:$failed"
  exit 1
fi
echo "pre-push check passed"
