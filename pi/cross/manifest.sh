#!/bin/sh
# Writes the manifest of a cross-build: which commits the files in OUTDIR were built from, with what,
# and the sha256 of each file. `make deploy` will send it with the binaries so that `make deployed`
# can name the commit each binary came from (#56).
#
#   usage: manifest.sh OUTDIR FILE...     FILE are paths under OUTDIR; the manifest is OUTDIR/manifest
#   ROVER_COMMIT, RC_COMMIT   40 hex digits: this repo's commit and robo-control's (required)
#   ROVER_DIRTY, RC_DIRTY     0 or 1: whether the built sources differed from them (default 0)
#   CROSS_IMAGE               the image the build ran in: tag and image id, one line (default: unknown)
#   CROSS_NOTE                a one-line note for the manifest (e.g. NOT DEPLOYABLE ...), default none
#   CROSS_TOOLCHAIN           the compiler's version line (default: unknown)
#   CROSS_FLAGS               the flags the programs were built with (default: unknown)
#   ROVERSLAM_FRONT_END       0 or 1: whether roverslam was built with OpenCV, so with its camera front end
#                             (default 0; written as roverslam_front_end=; make deploy refuses a 0)
#   SOURCE_DATE_EPOCH        if set, the build time is this (a reproducible build); else the clock
#
# The file is written whole or not at all, and last, so a manifest in OUTDIR means the files beside
# it are complete. Exit 64 on a bad call, 1 on a bad value or a missing file.
set -eu
LC_ALL=C; export LC_ALL

usage() { echo "usage: manifest.sh OUTDIR FILE..." >&2; exit 64; }
die() { echo "manifest: $*" >&2; exit 1; }
[ $# -ge 2 ] || usage
out=$1; shift
[ -d "$out" ] || die "$out is not a directory"

hex40() { case $1 in *[!0-9a-f]*|'') return 1 ;; esac; [ ${#1} -eq 40 ]; }
flag01() { case $1 in 0|1) ;; *) return 1 ;; esac; }
single() { case $1 in *[![:print:]]*) return 1 ;; esac; }   # one line of printable text

rc=${RC_COMMIT:-}; rover=${ROVER_COMMIT:-}
hex40 "$rover" || die "ROVER_COMMIT must be 40 hex digits, not '$rover'"
hex40 "$rc" || die "RC_COMMIT must be 40 hex digits, not '$rc'"
rover_dirty=${ROVER_DIRTY:-0}; rc_dirty=${RC_DIRTY:-0}
flag01 "$rover_dirty" || die "ROVER_DIRTY must be 0 or 1"
flag01 "$rc_dirty" || die "RC_DIRTY must be 0 or 1"
image=${CROSS_IMAGE:-unknown}; tool=${CROSS_TOOLCHAIN:-unknown}; flags=${CROSS_FLAGS:-unknown}
note=${CROSS_NOTE:-}
front_end=${ROVERSLAM_FRONT_END:-0}
flag01 "$front_end" || die "ROVERSLAM_FRONT_END must be 0 or 1"
single "$image" && single "$tool" && single "$flags" && single "$note" || die "CROSS_IMAGE, CROSS_TOOLCHAIN, CROSS_FLAGS and CROSS_NOTE must be one line each"

if [ -n "${SOURCE_DATE_EPOCH:-}" ]; then
  built=$(date -u -d "@$SOURCE_DATE_EPOCH" +%Y-%m-%dT%H:%M:%SZ)
else
  built=$(date -u +%Y-%m-%dT%H:%M:%SZ)
fi

tmp=$(mktemp "$out/.manifest.XXXXXX")
trap 'rm -f "$tmp"' EXIT
{
  echo "rover_commit=$rover"
  echo "rover_dirty=$rover_dirty"
  echo "robo_control_commit=$rc"
  echo "robo_control_dirty=$rc_dirty"
  echo "image=$image"
  echo "toolchain=$tool"
  echo "flags=$flags"
  echo "roverslam_front_end=$front_end"
  echo "built_at=$built"
  [ -z "$note" ] || echo "note=$note"
  for f in "$@"; do
    case $f in /*|*..*|*[[:space:]]*) die "file names are plain paths under OUTDIR, not '$f'" ;; esac
    [ -f "$out/$f" ] || die "$out/$f is not a file"
    sum=$(sha256sum "$out/$f" | cut -d' ' -f1)
    size=$(wc -c < "$out/$f" | tr -d ' ')
    echo "file=$f sha256=$sum size=$size"
  done
} > "$tmp"
chmod 644 "$tmp"
mv -f "$tmp" "$out/manifest"
trap - EXIT
echo "manifest: $out/manifest ($# files, rover $(echo "$rover" | cut -c1-7)$([ "$rover_dirty" = 1 ] && echo -dirty))"
