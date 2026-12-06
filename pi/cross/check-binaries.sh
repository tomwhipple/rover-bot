#!/bin/sh
# Checks cross-built ELF files before they leave the image (review condition 7). Each FILE is a regular
# file (not a symlink) and a 64-bit AArch64 ELF; its program interpreter, when it has one, is exactly
# /lib/ld-linux-aarch64.so.1; it names only shared libraries the Pi has (allowed-needed.txt), no
# RPATH or RUNPATH, no TEXTREL, and a non-executable GNU_STACK; and the symbol versions it requires
# (the .gnu.version_r table, `readelf -V`) are none newer than the Pi's (pi-abi.txt: GLIBC, GLIBCXX,
# CXXABI) and never GLIBC_PRIVATE.
#
#   usage: check-binaries.sh FILE...
#   READELF  the readelf to use (default aarch64-linux-gnu-readelf)
#   CROSS_DIR  where the two lists are (default: this script's directory)
#
# Exit 1 on the first file that fails, with the reason; 64 on a bad call.
set -eu
LC_ALL=C; export LC_ALL
here=$(cd "$(dirname "$0")" && pwd)
dir=${CROSS_DIR:-$here}
readelf=${READELF:-aarch64-linux-gnu-readelf}
[ $# -ge 1 ] || { echo "usage: check-binaries.sh FILE..." >&2; exit 64; }

fail() { echo "check-binaries: $1: $2" >&2; exit 1; }
tmp=$(mktemp -d "${TMPDIR:-/tmp}/check-binaries.XXXXXX")
trap 'rm -rf "$tmp"' EXIT

grep -Ev '^[[:space:]]*(#|$)' "$dir/allowed-needed.txt" | sort -u > "$tmp/allowed"

check_one() {
  f=$1
  [ ! -L "$f" ] || fail "$f" "is a symlink"
  [ -f "$f" ] || fail "$f" "not a regular file"
  "$readelf" -h "$f" > "$tmp/h" 2>/dev/null || fail "$f" "not an ELF file"
  grep -Eq '^ *Class: +ELF64$' "$tmp/h" || fail "$f" "not a 64-bit ELF"
  grep -Eq '^ *Machine: +AArch64$' "$tmp/h" || fail "$f" "not an AArch64 binary: $(sed -n 's/^ *Machine: *//p' "$tmp/h")"

  "$readelf" -l -W "$f" > "$tmp/l" 2>/dev/null || fail "$f" "readelf -l failed"
  interp=$(sed -nE 's/.*Requesting program interpreter: ([^]]*)\].*/\1/p' "$tmp/l")
  [ -z "$interp" ] || [ "$interp" = /lib/ld-linux-aarch64.so.1 ] || fail "$f" "program interpreter is $interp, not /lib/ld-linux-aarch64.so.1"
  stack=$(awk '$1 == "GNU_STACK" { for (i = 2; i <= NF; i++) if ($i ~ /^[RWE]+$/) print $i }' "$tmp/l")
  [ -n "$stack" ] || fail "$f" "no GNU_STACK header (the stack would be executable)"
  case $stack in *E*) fail "$f" "executable stack ($stack)" ;; esac

  "$readelf" -d -W "$f" > "$tmp/d" 2>/dev/null || fail "$f" "readelf -d failed"
  ! grep -Eq '\((RPATH|RUNPATH)\)' "$tmp/d" || fail "$f" "has an RPATH or RUNPATH (a path of the image's, not the Pi's)"
  ! grep -Eq 'TEXTREL' "$tmp/d" || fail "$f" "has TEXTREL (text relocations)"
  sed -nE 's/.*\(NEEDED\).*\[(.*)\].*/\1/p' "$tmp/d" | sort -u > "$tmp/needed"
  bad=$(comm -23 "$tmp/needed" "$tmp/allowed" | tr '\n' ' ')
  [ -z "$bad" ] || fail "$f" "needs a library the Pi may not have: $bad"

  # The version needs: names in the .gnu.version_r section only.
  "$readelf" -V -W "$f" 2>/dev/null | awk '
    /^Version needs section/ { s = 1; next }
    /^Version (symbols|definition)/ { s = 0 }
    s && /Name:/ { sub(/.*Name: */, ""); print $1 }' | sort -u > "$tmp/versions"
  ! grep -qx 'GLIBC_PRIVATE' "$tmp/versions" || fail "$f" "requires GLIBC_PRIVATE"
  while read -r prefix limit; do
    case $prefix in ''|'#'*) continue ;; esac
    newest=$(sed -n "s/^${prefix}_//p" "$tmp/versions" | sort -t. -k1,1n -k2,2n -k3,3n | tail -n 1)
    [ -n "$newest" ] || continue
    top=$(printf '%s\n%s\n' "$limit" "$newest" | sort -t. -k1,1n -k2,2n -k3,3n | tail -n 1)
    [ "$top" = "$limit" ] || fail "$f" "needs ${prefix}_$newest, the Pi has up to ${prefix}_$limit"
  done < "$dir/pi-abi.txt"

  # Every (library, version) the binary needs is defined by that library on the Pi: pi-verdef/ holds
  # `readelf -V -W` of the Pi's own libc, libm, libstdc++, libgcc_s, libz and libprotobuf (the loader's
  # versions are glibc's). A file with no fixture is an error, not a pass.
  "$readelf" -V -W "$f" 2>/dev/null | awk '
    /^Version needs section/ { s = 1; next }
    /^Version (symbols|definition)/ { s = 0 }
    s && /File:/ { x = $0; sub(/.*File: */, "", x); split(x, a, " "); file = a[1]; next }
    s && /Name:/ { x = $0; sub(/.*Name: */, "", x); split(x, a, " "); print file, a[1] }' | sort -u > "$tmp/needs"
  while read -r lib ver; do
    [ -n "$lib" ] || continue
    fixture=$lib
    [ "$lib" != ld-linux-aarch64.so.1 ] || fixture=libc.so.6
    [ -f "$dir/pi-verdef/$fixture.verdef.txt" ] || fail "$f" "needs $ver from $lib, of which there are no Pi version definitions (pi-verdef/$fixture.verdef.txt)"
    # Only the definition lines (they carry "Rev:"); the fixtures also hold the library's own needs.
    grep -E 'Rev:' "$dir/pi-verdef/$fixture.verdef.txt" | grep -Eq "Name: $ver[[:space:]]*\$" || fail "$f" "needs $ver from $lib, which the Pi's $lib does not define"
  done < "$tmp/needs"
  echo "  ok: $f ($(wc -l < "$tmp/needed" | tr -d ' ') libraries, $(wc -l < "$tmp/needs" | tr -d ' ') symbol versions)"
}
# Every file is checked, and every failure is reported; the exit status is 1 if any failed.
bad=0
for f in "$@"; do
  ( check_one "$f" ) || bad=$((bad + 1))
done
[ "$bad" = 0 ] || { echo "check-binaries: $bad of $# file(s) failed" >&2; exit 1; }
echo "check-binaries: $# file(s): AArch64, libraries and symbol versions within the Pi's"
