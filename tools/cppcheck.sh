#!/bin/sh
# `make cppcheck`'s body: cppcheck over the C++ with the gate's options, in parallel, and with a build directory that
# survives between runs and between worktrees (rover-bot#183).
#
# What cppcheck's build directory (--cppcheck-build-dir) caches: for each source file one record (build/cppcheck/<name>.aN)
# holding a hash of the file as preprocessed (the file, every header it includes, the options that change the analysis, the
# cppcheck version), the findings of the last analysis, and the whole-program (cross-file) facts it left. A file whose hash is
# unchanged is not analysed again: its findings are replayed, so a failing file keeps failing. A file whose hash changed (it, or
# any header it includes, such as the pi/slam/*.hpp that nearly every file includes) is analysed from scratch, and that took
# 2 seconds for a tree whose build directory was current and up to 2500 for one whose directory was new or whose headers
# had changed. So:
#   * -j runs the files side by side (one process was the whole gate);
#   * a new worktree starts from a shared copy (ROVER_CPPCHECK_CACHE, default ~/.cache/rover-bot/cppcheck), written back
#     after each finished run. Safe between gates running at once: every record is copied under a temporary name and renamed
#     into place (a reader sees the old record or the new, never half of one), a record is used only when its hash matches the
#     file as it is now (a record from another tree or version is just a miss), a newer record replaces an older one, and
#     files.txt (which maps record names to sources, per tree) is never shared.
#
#   CPPCHECK=cppcheck   CPPCHECK_JOBS=n (default: a quarter of the cores, 2 to 8)   ROVER_CPPCHECK_CACHE=dir ('' or 'off': none)
#   CPPCHECK_EXTRA='args'   more arguments for cppcheck (a test of this script plants defects with it); the paths to check
#   come from CPPCHECK_PATHS (default: firmware pi) and the skips from CPPCHECK_SKIP (the Makefile passes them).
#
# POSIX sh and no GNU-only options: it runs on macOS too.
set -u
cd "$(dirname "$0")/.."

CPPCHECK=${CPPCHECK:-cppcheck}
build=${CPPCHECK_BUILD:-build/cppcheck}
cache=${ROVER_CPPCHECK_CACHE-$HOME/.cache/rover-bot/cppcheck}
[ "$cache" != off ] || cache=

jobs=${CPPCHECK_JOBS:-}
if [ -z "$jobs" ]; then
  cores=$(getconf _NPROCESSORS_ONLN 2>/dev/null || echo 4)
  jobs=$((cores / 4))
  [ "$jobs" -ge 2 ] || jobs=2
  [ "$jobs" -le 8 ] || jobs=8
fi

mkdir -p "$build"

# records: copy every record of $1 that is absent or older in $2, each under a temporary name, renamed into place.
records() {
  [ -d "$1" ] || return 0
  mkdir -p "$2" 2>/dev/null || return 0
  for f in "$1"/*; do
    [ -f "$f" ] || continue
    n=${f##*/}
    [ "$n" != files.txt ] || continue
    if [ ! -e "$2/$n" ] || [ "$f" -nt "$2/$n" ]; then
      cp -p "$f" "$2/.$n.$$" 2>/dev/null && mv -f "$2/.$n.$$" "$2/$n" 2>/dev/null || rm -f "$2/.$n.$$"
    fi
  done
}

[ -z "$cache" ] || records "$cache" "$build"

# shellcheck disable=SC2086
$CPPCHECK -j "$jobs" --enable=warning,portability --error-exitcode=1 --inline-suppr -q --std=c++17 \
  --cppcheck-build-dir="$build" ${CPPCHECK_SKIP:--i pi/tof/vendor -i pi/tof/uld.c} ${CPPCHECK_EXTRA:-} ${CPPCHECK_PATHS:-firmware pi}
rc=$?

# Findings (1) and success (0) are finished runs; anything else (a crash, a kill) leaves records that may be half written.
if [ -n "$cache" ] && { [ "$rc" -eq 0 ] || [ "$rc" -eq 1 ]; }; then records "$build" "$cache"; fi
exit "$rc"
