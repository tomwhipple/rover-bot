#!/bin/sh
# Run tests side by side (pi-test, rover-bot#183): at most <jobs> at once, each in a scratch directory of its own, each
# one's output in a log of its own.
#
#   usage: tools/run_tests.sh <jobs> <log dir> <test>...
#
# Each <test> is one command, its words split at spaces (no quoting, no globbing): `build/test/test_grid`,
# `sh pi/test_rovercam.sh`, `python3 -I tools/test_gate_plan.py`. Its name is its last word's base name without the
# extension (test_grid, test_rovercam, test_gate_plan); two tests with one name are an error. The tests start in the
# order given (the longest first packs them best). Each runs from the current directory, stdin from /dev/null, with TMPDIR
# set to an empty directory of its own (absolute, under the caller's ${TMPDIR:-/tmp}, outside the checkout, removed when the
# test ends), so what a test makes under $TMPDIR
# (mkdtemp, mktemp -d, tempfile) never meets another's; a test that listens takes a port from the system or tries another
# when its own is taken (docs/gate-cost.md has the audit). Its output, stdout and stderr, is <log dir>/<name>.log.
#
# One line per test as it ends (ok or FAIL, its seconds); then each failing test's name and its whole log; then a summary
# with the slowest tests. Exit status 1 if any test failed or did not finish, 0 if all passed, 2 for a usage error.
#
# POSIX sh and `xargs -P` (GNU and BSD).
set -u

# name_of <command line>: the test's name, in $name.
name_of() {
  set -f
  # shellcheck disable=SC2086
  set -- $1
  set +f
  eval "name=\${$#}"
  name=${name##*/}
  name=${name%.*}
}

if [ "${1:-}" = --one ]; then
  # --one <log dir> <scratch dir> <command line>: one test, as xargs starts it. Always exits 0 (xargs stops at 255 and
  # sums up the rest): the status is in <name>.rc as "<exit status> <seconds>".
  logs=$2
  name_of "$4"
  tmp=$(mktemp -d "$3/$name.XXXXXX") || {
    echo "FAIL  $name: no scratch directory"
    echo "1 0" > "$logs/$name.rc"
    exit 0
  }
  t0=$(date +%s)
  set -f
  # shellcheck disable=SC2086
  TMPDIR=$tmp $4 < /dev/null > "$logs/$name.log" 2>&1
  rc=$?
  set +f
  secs=$(($(date +%s) - t0))
  rm -rf "$tmp"
  echo "$rc $secs" > "$logs/$name.rc.tmp" && mv "$logs/$name.rc.tmp" "$logs/$name.rc"
  if [ "$rc" -eq 0 ]; then
    printf 'ok    %-30s %4ss\n' "$name" "$secs"
  else
    printf 'FAIL  %-30s %4ss  (exit %s)\n' "$name" "$secs" "$rc"
  fi
  exit 0
fi

usage() { echo "usage: tools/run_tests.sh <jobs> <log dir> <test>..." >&2; exit 2; }
[ "$#" -ge 3 ] || usage
jobs=$1
logs=$2
shift 2
case $jobs in '' | *[!0-9]* | 0) usage ;; esac
mkdir -p "$logs" && logs=$(cd "$logs" && pwd) || { echo "run_tests: cannot make $logs" >&2; exit 2; }

names=" "
for c in "$@"; do
  name_of "$c"
  case $names in *" $name "*) echo "run_tests: two tests are named $name" >&2; exit 2 ;; esac
  names="$names$name "
  rm -f "$logs/$name.rc" "$logs/$name.log"
done

# The scratch directories are outside the checkout (pi/build-opencv.sh refuses a build root inside a git repository).
scratch=$(mktemp -d "${TMPDIR:-/tmp}/run_tests.XXXXXX") || { echo "run_tests: no scratch directory" >&2; exit 2; }
scratch=$(cd "$scratch" && pwd)
trap 'rm -rf "$scratch"' EXIT
trap 'exit 1' HUP INT TERM
t_all=$(date +%s)
printf '%s\n' "$@" | xargs -P "$jobs" -I{} sh "$0" --one "$logs" "$scratch" {}
secs_all=$(($(date +%s) - t_all))

failed=""
n=0
for c in "$@"; do
  name_of "$c"
  n=$((n + 1))
  rc=
  [ ! -f "$logs/$name.rc" ] || read -r rc secs < "$logs/$name.rc"
  [ "$rc" = 0 ] || failed="$failed $name"
done
nfail=0
for name in $failed; do
  nfail=$((nfail + 1))
  if [ -f "$logs/$name.rc" ]; then
    printf '\nFAIL: %s (exit %s) -- its log: %s/%s.log\n' "$name" "$(cut -d' ' -f1 < "$logs/$name.rc")" "$logs" "$name"
  else
    printf '\nFAIL: %s did not finish -- its log: %s/%s.log\n' "$name" "$logs" "$name"
  fi
  [ ! -f "$logs/$name.log" ] || sed 's/^/    | /' "$logs/$name.log"
done
slowest=$(for c in "$@"; do
  name_of "$c"
  [ ! -f "$logs/$name.rc" ] || { read -r rc secs < "$logs/$name.rc"; echo "$secs $name"; }
done | sort -rn | head -n 5 | awk '{ printf "%s%s %ss", (NR > 1 ? ", " : ""), $2, $1 }')
printf '\n%s tests, %s failed, %ss with %s at a time (slowest: %s); logs in %s\n' "$n" "$nfail" "$secs_all" "$jobs" "$slowest" "$logs"
[ "$nfail" -eq 0 ]
