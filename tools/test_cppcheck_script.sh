#!/bin/sh
# tools/cppcheck.sh keeps the gate's findings (rover-bot#183): three planted defects of the kinds the gate catches (a warning, a
# portability finding, an error) are reported, in parallel and through a build directory, and again when the records come from
# the shared cache; a clean file passes. POSIX sh; part of pi-test.
set -u
cd "$(dirname "$0")/.." || exit 1
command -v "${CPPCHECK:-cppcheck}" >/dev/null 2>&1 || { echo "test_cppcheck_script: SKIPPED: no cppcheck (the cppcheck gate fails without it)"; exit 0; }

t=$(mktemp -d "${TMPDIR:-/tmp}/cppcheck-test.XXXXXX") || exit 1
trap 'rm -rf "$t"' EXIT
mkdir "$t/src"
printf 'int ok(int a) { return a + 1; }\n' > "$t/src/clean.cpp"
printf 'int bad_null(int* p) {\n  int v = *p;\n  if (!p) return -1;\n  return v;\n}\nvoid* bad_void(void* p) { return p + 4; }\nint bad_uninit() {\n  int x;\n  return x + 1;\n}\n' > "$t/src/bad.cpp"

fails=0
run() {   # run <build dir> <cache> <paths>: output in $t/out, status in rc
  CPPCHECK_BUILD=$1 ROVER_CPPCHECK_CACHE=$2 CPPCHECK_PATHS=$3 CPPCHECK_SKIP='-i pi/tof/vendor' CPPCHECK_JOBS=2 sh tools/cppcheck.sh > "$t/out" 2>&1
  rc=$?
}
want_findings() {
  for id in nullPointerRedundantCheck arithOperationsOnVoidPointer uninitvar; do
    grep -q "\[$id\]" "$t/out" || { echo "FAIL: $1: $id not reported"; fails=$((fails + 1)); }
  done
  [ "$rc" -eq 1 ] || { echo "FAIL: $1: status $rc, want 1"; fails=$((fails + 1)); }
}

run "$t/b1" "$t/cache" "$t/src/bad.cpp $t/src/clean.cpp"; want_findings "cold build directory"
run "$t/b1" "$t/cache" "$t/src/bad.cpp $t/src/clean.cpp"; want_findings "build directory kept (a cache hit replays the findings)"
run "$t/b2" "$t/cache" "$t/src/bad.cpp $t/src/clean.cpp"; want_findings "new worktree seeded from the shared cache"
run "$t/b3" off "$t/src/clean.cpp"
[ "$rc" -eq 0 ] || { echo "FAIL: a clean file: status $rc"; cat "$t/out"; fails=$((fails + 1)); }

if [ "$fails" -ne 0 ]; then echo "test_cppcheck_script: $fails failed"; exit 1; fi
echo "test_cppcheck_script: ok"
