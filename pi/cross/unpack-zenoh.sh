#!/bin/sh
# Unpacks the pinned zenoh release zips into a prefix, nothing installed, and proves it is what the Pi
# has (review conditions 5 and 6 of rover-bot-56-cross-build.review.md). Runs inside the cross-build
# image, before any cmake, from pi/cross/inside-build.sh.
#
#   usage: unpack-zenoh.sh DLDIR WORKDIR ZROOT
#     DLDIR    the downloaded zips (names and sha256 from zenoh.pins)
#     WORKDIR  scratch; WORKDIR/zenoh-zips is emptied first, so nothing stale is unpacked
#     ZROOT    the prefix to unpack the .debs into (emptied first)
#   PINS_DIR   where zenoh.pins, zenoh-lib.pins and zenoh-md5sums/ are (default: this script's directory)
#
# Fails unless the zips hold exactly three .debs: libzenohc (arm64), libzenohc-dev (arm64) and
# libzenohcpp-dev (all), each Version exactly 1.10.2, and ZROOT/usr/lib/libzenohc.so is a regular file
# (not a symlink) of the pinned size and sha256 (zenoh-lib.pins). If zenoh-md5sums/ holds the Pi's
# md5sums for a package, the .deb's own must equal them; where it does not, ZROOT.md5status says
# "unchecked": the build may be tested here but not deployed (condition 6).
set -eu
LC_ALL=C; export LC_ALL
here=$(cd "$(dirname "$0")" && pwd)
pins=${PINS_DIR:-$here}
die() { echo "unpack-zenoh: $*" >&2; exit 1; }
[ $# -eq 3 ] || { echo "usage: unpack-zenoh.sh DLDIR WORKDIR ZROOT" >&2; exit 64; }
dl=$1 work=$2 zroot=$3
zips=$work/zenoh-zips

# Emptied by name, with only files this script made: a zips directory and a prefix of its own.
rm -rf "$zips" "$zroot" "$zroot.md5status"
mkdir -p "$zips" "$zroot"

while read -r sha name _url; do
  case $sha in ''|'#'*) continue ;; esac
  [ -f "$dl/$name" ] || die "$dl/$name is missing (make cross-fetch downloads it)"
  [ "$(sha256sum "$dl/$name" | cut -d' ' -f1)" = "$sha" ] || die "$name does not have the pinned sha256 $sha"
  unzip -q -o "$dl/$name" -d "$zips"
done < "$pins/zenoh.pins"

debs=$(find "$zips" -type f -name '*.deb' | sort)
[ -n "$debs" ] || die "no .deb in the zips"
[ "$(printf '%s\n' "$debs" | wc -l)" = 3 ] || die "expected exactly three .debs in the zips, found: $(printf '%s\n' "$debs" | tr '\n' ' ')"
[ -z "$(find "$zips" -type l)" ] || die "a symlink in the zips"

seen=
for deb in $debs; do
  pkg=$(dpkg-deb -f "$deb" Package); ver=$(dpkg-deb -f "$deb" Version); arch=$(dpkg-deb -f "$deb" Architecture)
  case "$pkg $arch" in
    "libzenohc arm64"|"libzenohc-dev arm64"|"libzenohcpp-dev all") ;;
    *) die "unexpected package $pkg for $arch" ;;
  esac
  [ "$ver" = 1.10.2 ] || die "$pkg is version '$ver', not 1.10.2"
  case " $seen " in *" $pkg "*) die "$pkg appears twice" ;; esac
  seen="$seen $pkg"
done
[ "$(printf '%s\n' $seen | sort | tr '\n' ' ')" = "libzenohc libzenohc-dev libzenohcpp-dev " ] || die "the .debs are not libzenohc, libzenohc-dev and libzenohcpp-dev"

status=checked
for deb in $debs; do
  pkg=$(dpkg-deb -f "$deb" Package)
  committed=$pins/zenoh-md5sums/$pkg.md5sums
  if [ -f "$committed" ]; then
    dpkg-deb --ctrl-tarfile "$deb" | tar -xO ./md5sums | cmp -s - "$committed" || die "the md5sums of $pkg are not the Pi's ($committed)"
  else
    status=unchecked
  fi
  dpkg-deb -x "$deb" "$zroot"
  echo "unpack-zenoh: unpacked $pkg $(dpkg-deb -f "$deb" Version) ($(dpkg-deb -f "$deb" Architecture))"
done
echo "$status" > "$zroot.md5status"
[ "$status" = checked ] || echo "unpack-zenoh: the Pi's md5sums are not committed (zenoh-md5sums/): this build must not be deployed"

while read -r size sha rel; do
  case $size in ''|'#'*) continue ;; esac
  f=$zroot/$rel
  [ -f "$f" ] && [ ! -L "$f" ] || die "$rel is not a regular file under the unpacked prefix"
  [ "$(wc -c < "$f" | tr -d ' ')" = "$size" ] || die "$rel is not $size bytes"
  [ "$(sha256sum "$f" | cut -d' ' -f1)" = "$sha" ] || die "$rel does not have the Pi's sha256 $sha; stop and re-review, do not switch zips"
done < "$pins/zenoh-lib.pins"

[ "$(find "$zroot" -name zenohcConfig.cmake | wc -l)" = 1 ] || die "not exactly one zenohcConfig.cmake under $zroot"
[ "$(find "$zroot" -name zenohcxxConfig.cmake | wc -l)" = 1 ] || die "not exactly one zenohcxxConfig.cmake under $zroot"
echo "unpack-zenoh: libzenohc.so is the pinned file; zenoh prefix at $zroot"
