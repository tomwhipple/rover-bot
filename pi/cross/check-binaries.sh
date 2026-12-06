#!/bin/sh
# Checks cross-built ELF files before they leave the image: each is a 64-bit AArch64 ELF, names only
# shared libraries the Pi has (allowed-needed.txt), and needs no GLIBC, GLIBCXX or CXXABI symbol
# version newer than the Pi's (pi-abi.txt).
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

for f in "$@"; do
  [ -f "$f" ] || fail "$f" "no such file"
  "$readelf" -h "$f" > "$tmp/h" 2>/dev/null || fail "$f" "not an ELF file"
  grep -Eq '^ *Class: +ELF64$' "$tmp/h" || fail "$f" "not a 64-bit ELF"
  grep -Eq '^ *Machine: +AArch64$' "$tmp/h" || fail "$f" "not an AArch64 binary: $(sed -n 's/^ *Machine: *//p' "$tmp/h")"
  "$readelf" -d -W "$f" 2>/dev/null | sed -nE 's/.*\(NEEDED\).*\[(.*)\].*/\1/p' | sort -u > "$tmp/needed"
  ! "$readelf" -d -W "$f" 2>/dev/null | grep -Eq '\((RPATH|RUNPATH)\)' || fail "$f" "has an RPATH or RUNPATH (a path of the image's, not the Pi's)"
  bad=$(comm -23 "$tmp/needed" "$tmp/allowed" | tr '\n' ' ')
  [ -z "$bad" ] || fail "$f" "needs a library the Pi may not have: $bad"
  # Versioned symbols the binary asks for: name@GLIBC_2.34 and so on, from the dynamic symbol table.
  "$readelf" --dyn-syms -W "$f" 2>/dev/null | grep -Eo '(GLIBC|GLIBCXX|CXXABI)_[0-9]+(\.[0-9]+)*' | sort -u > "$tmp/versions" || true
  while read -r prefix limit; do
    case $prefix in ''|'#'*) continue ;; esac
    newest=$(sed -n "s/^${prefix}_//p" "$tmp/versions" | sort -t. -k1,1n -k2,2n -k3,3n | tail -n 1)
    [ -n "$newest" ] || continue
    top=$(printf '%s\n%s\n' "$limit" "$newest" | sort -t. -k1,1n -k2,2n -k3,3n | tail -n 1)
    [ "$top" = "$limit" ] || fail "$f" "needs ${prefix}_$newest, the Pi has up to ${prefix}_$limit"
  done < "$dir/pi-abi.txt"
done
echo "check-binaries: $# file(s): AArch64, libraries and symbol versions within the Pi's"
