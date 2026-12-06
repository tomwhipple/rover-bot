#!/bin/sh
# Removes the build dependencies that THIS PROJECT put on the Pi and that it no longer needs now that
# the Pi compiles nothing (rover-bot#56, #37): cmake, protobuf-compiler, libprotobuf-dev, the zenoh
# -dev packages (libzenohc-dev, libzenohcpp-dev), libeigen3-dev, libtbb-dev, libturbojpeg0-dev and
# Debian's OpenCV 4.10 packages (libopencv-*), with the libraries only they pulled in. (The script
# keeps its first name, remove-build-tools; it removes build dependencies, not "the build tools".)
# Run ON THE PI by `make pi-remove-build-tools` (`ssh PI_HOST 'sh -s -- [--apply]' < pi/remove-build-tools.sh`).
#
# It does NOT touch the Raspberry Pi OS image's own toolchain: build-essential, gcc, g++, binutils, make,
# libc6-dev, linux-libc-dev and the kernel headers are part of that image (build-essential,
# linux-headers-rpi-* and rpi-eeprom are installed there by default), and firmware tools depend on them
# (rpi-eeprom, rpi-update, flashrom, pahole, fakeroot, dpkg-dev). A simulation that would remove any of
# those is a refusal, named as such.
#
#   remove-build-tools.sh            a dry run: prints what it found and what it would do; changes nothing
#   remove-build-tools.sh --apply    does it, if every check passes; otherwise refuses and changes nothing
#                                    (the one change it may leave is `apt-mark manual` on packages the
#                                    programs need, which only protects them)
#
# It discovers what is installed; it assumes nothing. In order:
#   1. The programs it must not break: $PREFIX/bin/{rover,rovercam,roverd,imu_dump} and the camera tools
#      rpicam-vid and rpicam-still. If one is missing it stops: it cannot say what they need.
#   2. NEEDED: `ldd` of each gives every shared library it loads; `dpkg -S` maps each to its package.
#      Those packages, the packages of the programs themselves and KEEP (the runtime libraries the
#      cross-built programs, the benchmark and the tests link: libzenohc, libprotobuf32t64,
#      libturbojpeg0, libstdc++6, libgcc-s1, zlib1g, libc6) are marked `apt-mark manual`, so nothing
#      can ever prune them. A needed package that is also a candidate for removal is KEPT and said so.
#   3. CANDIDATES: installed packages matching the patterns CAND below, minus NEEDED.
#   4. SIMULATION: `apt-get -s remove --autoremove CANDIDATES`. It must remove nothing in NEEDED and
#      nothing outside ALLOW (the candidates' own patterns, the 45 packages of the approved #37 install,
#      and the few libraries cmake and protobuf-compiler pull in). Anything else, and it refuses; a
#      package of the OS image group (above) is named as that. A dry run changes no marks, but
#      simulates as if they were made: it gives apt a copy of its extended_states (the auto-installed
#      list) without the needed packages, which is what `apt-mark manual` would do. (Without a readable
#      extended_states it falls back to reporting a needed package in the simulation as "protected".)
#   5. APPLY: `apt-get remove --autoremove -y CANDIDATES` -- the very transaction that was shown, no
#      purge, no other autoremove -- then ldd of every program again and `systemctl is-active` of roverd
#      and rovercam, reported; any program missing a library or a service that stopped is a failure.
#
# It does NOT remove /opt/rover/opencv-5.1.0 (the OpenCV tree built on the Pi): it says it is still
# there and how big it is.
#
# Exit status: 0 ok (dry run: nothing is in the way); 1 refused or failed; 2 a dry run that would refuse; 64 bad call.
# Environment, for tests only: PREFIX, OPENCV_TREE, SUDO, DPKG_QUERY, DPKG, APT_GET, APT_MARK, LDD, SYSTEMCTL, EXTENDED_STATES.
set -u
LC_ALL=C; export LC_ALL
DEBIAN_FRONTEND=noninteractive; export DEBIAN_FRONTEND

prefix=${PREFIX:-/usr/local}
ocv=${OPENCV_TREE:-/opt/rover/opencv-5.1.0}
sudo=${SUDO-sudo}
dpkg_query=${DPKG_QUERY:-dpkg-query}
dpkg=${DPKG:-dpkg}
apt_get=${APT_GET:-apt-get}
apt_mark=${APT_MARK:-apt-mark}
ldd=${LDD:-ldd}
ext=${EXTENDED_STATES:-/var/lib/apt/extended_states}
systemctl=${SYSTEMCTL:-systemctl}

apply=0
case ${1:-} in
  '') ;;
  --apply) apply=1 ;;
  *) echo "usage: remove-build-tools.sh [--apply]   (no argument: a dry run)" >&2; exit 64 ;;
esac
[ $# -le 1 ] || { echo "usage: remove-build-tools.sh [--apply]" >&2; exit 64; }

# What may be removed: the patterns that make a package a candidate...
CAND='^(cmake|cmake-data|protobuf-compiler|libprotobuf-dev|libzenohc-dev|libzenohcpp-dev|libeigen3-dev|libtbb-dev|libturbojpeg0-dev|libopencv-.*)$'
# The Raspberry Pi OS image's own toolchain and firmware tools: never removed; a simulation that would is refused by name.
OS_GROUP='^(build-essential|binutils.*|gcc.*|g\+\+.*|cpp.*|make|libc6-dev|libc-dev-bin|linux-libc-dev|linux-headers.*|linux-kbuild.*|libgcc-.*-dev|libstdc\+\+-.*-dev|rpi-.*|rpieeprom.*|librpieeprom.*|flashrom|libftdi1.*|libjaylink0|fakeroot|libfakeroot|pahole|dpkg-dev|libdpkg-perl|libalgorithm-.*|libfile-fcntllock-perl|patch|python3-pycryptodome|sq|rpcsvc-proto|libcrypt-dev)$'
# ...and the packages the simulation may remove besides them: the 45 of the approved #37 install (the OpenCV
# 4.10 runtime and its Mesa/LLVM/TBB/BLAS dependencies, rover-bot-37-pi-vision-libs.pins.txt; not libturbojpeg0, which
# stays), and what a compiler, binutils and cmake pull in. Anything else in a simulation is a refusal.
ALLOW_EXTRA='^(libblas3|libgfortran5|liblapack3|libx11-xcb1|libxcb-dri3-0|libxcb-shm0|libdrm-amdgpu1|libz3-4|libllvm19|libsensors-config|libsensors5|libxcb-present0|libxcb-randr0|libxcb-sync1|libxcb-xfixes0|libxshmfence1|mesa-libgallium|libwayland-server0|libgbm1|libglvnd0|libvulkan1|libgl1-mesa-dri|libxcb-glx0|libxxf86vm1|libglx-mesa0|libglx0|libhwloc15|libtbbbind-2-5|libtbbmalloc2|libtbb12|libopencv-.*|libarchive13t64|libjsoncpp[0-9]*|librhash[0-9]*|libuv1t64|libprotoc[0-9.]*t64|libprotobuf-lite[0-9.]*t64|zlib1g-dev)$'
# The runtime libraries that stay (the cross-built programs, bench and the tests link them).
KEEP='libzenohc libprotobuf32t64 libturbojpeg0 libstdc++6 libgcc-s1 zlib1g libc6'

say() { echo "remove-build-tools: $*"; }
die() { echo "remove-build-tools: $*" >&2; exit 1; }
mode=dry-run; [ "$apply" = 1 ] && mode=APPLY
say "mode: $mode ($([ "$apply" = 1 ] && echo 'changes the Pi' || echo 'changes nothing; --apply does it'))"

work=$(mktemp -d) || die "no temporary directory"
trap 'rm -rf "$work"' EXIT

# --- 1. the programs ---
progs=""
for p in rover rovercam roverd imu_dump; do
  [ -x "$prefix/bin/$p" ] || die "$prefix/bin/$p is not installed: nothing can be said about what it needs (make deploy first)"
  progs="$progs $prefix/bin/$p"
done
for p in rpicam-vid rpicam-still; do
  f=$(command -v "$p" 2>/dev/null) || die "$p is not installed: rovercam and rover use it, and what it loads must stay"
  progs="$progs $f"
done

# libs_of PROGRAM: the files its loader maps, one path per line; "not found" lines go to stdout as NOTFOUND name.
libs_of() {
  "$ldd" "$1" 2>&1 < /dev/null | awk '
    /not found/ { print "NOTFOUND " $1; next }
    $2 == "=>" && substr($3, 1, 1) == "/" { print $3; next }
    substr($1, 1, 1) == "/" { print $1 }'
}
ldd_check() {   # prints the failures; true when every program links
  bad=0
  for f in $progs; do
    nf=$(libs_of "$f" | grep '^NOTFOUND' || true)
    if [ -n "$nf" ]; then echo "  $f: $(echo "$nf" | sed 's/^NOTFOUND /not found: /' | tr '\n' ' ')"; bad=1; fi
  done
  [ "$bad" = 0 ]
}
say "checking that every program links now"
ldd_check > "$work/ldd.now" || { cat "$work/ldd.now"; die "a program already lacks a library (above): not touching the packages"; }

# --- 2. NEEDED ---
: > "$work/paths"
for f in $progs; do
  echo "$f" >> "$work/paths"
  libs_of "$f" | grep -v '^NOTFOUND' >> "$work/paths"
done
sort -u "$work/paths" -o "$work/paths"
: > "$work/needed"; : > "$work/unowned"
while read -r path; do
  [ -n "$path" ] || continue
  out=$("$dpkg" -S "$path" 2>/dev/null < /dev/null) || out=$("$dpkg" -S "$(readlink -f "$path" 2>/dev/null || echo "$path")" 2>/dev/null < /dev/null) || out=""
  out=$(echo "$out" | grep -v '^diversion by ' || true)   # a diverted file also prints "diversion by PKG from/to" lines
  if [ -z "$out" ]; then echo "$path" >> "$work/unowned"; continue; fi
  echo "$out" | sed -e 's/: \/.*$//' | tr ',' '\n' | sed -e 's/^ *//' -e 's/:.*$//' >> "$work/needed"
done < "$work/paths"
installed=$("$dpkg_query" -W -f '${Status}\t${Package}\n' 2>/dev/null < /dev/null | awk -F'\t' '$1 == "install ok installed" { print $2 }' | sed 's/:.*//' | sort -u)
for k in $KEEP; do echo "$installed" | grep -qx "$k" && echo "$k" >> "$work/needed"; done
sort -u "$work/needed" -o "$work/needed"
say "the programs load $(wc -l < "$work/paths" | tr -d ' ') files; $(wc -l < "$work/needed" | tr -d ' ') packages are needed and are kept (marked manual):"
sed 's/^/  needed: /' "$work/needed"
if [ -s "$work/unowned" ]; then say "files that belong to no package (not touched by apt):"; sed 's/^/  /' "$work/unowned"; fi

# --- 3. CANDIDATES ---
echo "$installed" | grep -E "$CAND" | sort -u > "$work/cand.all"
comm -23 "$work/cand.all" "$work/needed" > "$work/cand"
comm -12 "$work/cand.all" "$work/needed" > "$work/cand.kept"
if [ -s "$work/cand.kept" ]; then
  say "matches the removal patterns but a program needs it, so it STAYS:"
  sed 's/^/  kept: /' "$work/cand.kept"
fi
if [ ! -s "$work/cand" ]; then
  say "no compiler, cmake, -dev or Debian OpenCV package is installed: nothing to remove"
  if [ -d "$ocv" ]; then say "$ocv is still there ($(du -sh "$ocv" 2>/dev/null | cut -f1)); this script does not remove it"; fi
  exit 0
fi
say "$(wc -l < "$work/cand" | tr -d ' ') packages to remove, as asked:"
sed 's/^/  remove: /' "$work/cand"

# --- 4. the simulation, and what it may and may not touch ---
simulate() {
  opt=""
  emulated=0
  if [ "$apply" != 1 ] && [ -r "$ext" ]; then
    # What `apt-mark manual` would do, without doing it: apt reads its auto-installed list from a copy
    # without the needed packages.
    awk -v list="$(cat "$work/needed")" 'BEGIN { RS = ""; FS = "\n"; n = split(list, a, "\n"); for (i = 1; i <= n; i++) skip[a[i]] = 1 }
      { name = ""; for (i = 1; i <= NF; i++) if ($i ~ /^Package: /) name = substr($i, 10); if (!(name in skip)) print $0 "\n" }' "$ext" > "$work/extended_states"
    opt="-o Dir::State::extended_states=$work/extended_states"
    emulated=1
  fi
  # shellcheck disable=SC2046,SC2086
  "$apt_get" -s remove --autoremove $opt $(cat "$work/cand") < /dev/null > "$work/sim.txt" 2>&1 || return 1
  grep '^Remv ' "$work/sim.txt" | awk '{ print $2 }' | sed 's/:.*//' | sort -u > "$work/sim.remv"
}
verdict() {   # fills sim.bad (needed) and sim.out (not allowed); true when both are empty
  : > "$work/sim.bad"; : > "$work/sim.out"; : > "$work/sim.os"
  while read -r r; do
    [ -n "$r" ] || continue
    if grep -qx "$r" "$work/needed"; then echo "$r" >> "$work/sim.bad"
    elif echo "$r" | grep -Eq "$OS_GROUP"; then echo "$r" >> "$work/sim.os"
    elif ! echo "$r" | grep -Eq "$CAND" && ! echo "$r" | grep -Eq "$ALLOW_EXTRA"; then echo "$r" >> "$work/sim.out"; fi
  done < "$work/sim.remv"
  [ ! -s "$work/sim.bad" ] && [ ! -s "$work/sim.out" ] && [ ! -s "$work/sim.os" ]
}

if [ "$apply" = 1 ]; then
  say "marking the needed packages manual, so nothing prunes them"
  # shellcheck disable=SC2046
  $sudo "$apt_mark" manual $(cat "$work/needed") < /dev/null || die "apt-mark manual failed: nothing removed"
fi
simulate || { cat "$work/sim.txt" >&2; die "apt-get -s failed: nothing removed"; }
say "the simulation (apt-get -s remove --autoremove) would remove $(wc -l < "$work/sim.remv" | tr -d ' ') packages:"
sed 's/^/  would remove: /' "$work/sim.remv"
grep -E 'disk space' "$work/sim.txt" | sed 's/^/  /'

refuse=0
exact=0
{ [ "$apply" = 1 ] || [ "$emulated" = 1 ]; } && exact=1
[ "$emulated" = 0 ] || say "(dry run: simulated as if the needed packages were already marked manual, which is what --apply does first; nothing is marked now)"
if ! verdict; then
  # Without the emulation a dry run cannot tell a needed package from a removable one: only the others refuse.
  if [ "$exact" = 1 ] || [ -s "$work/sim.out" ] || [ -s "$work/sim.os" ]; then refuse=1; fi
  if [ -s "$work/sim.bad" ]; then
    if [ "$exact" = 1 ]; then
      say "REFUSED: the simulation would remove packages the programs need:"; sed 's/^/  needed: /' "$work/sim.bad"
    else
      say "the simulation lists packages the programs need (the apply marks them manual first, then simulates again):"; sed 's/^/  protected: /' "$work/sim.bad"
    fi
  fi
  if [ -s "$work/sim.os" ]; then
    say "REFUSED: the simulation would remove packages of the Raspberry Pi OS image (its toolchain and firmware tools), which this script never removes:"; sed 's/^/  OS image: /' "$work/sim.os"
  fi
  if [ -s "$work/sim.out" ]; then
    say "REFUSED: the simulation would remove packages that are not on this script's allow-list:"; sed 's/^/  not allowed: /' "$work/sim.out"
  fi
fi

if [ -d "$ocv" ]; then say "$ocv is still there ($(du -sh "$ocv" 2>/dev/null | cut -f1)): the Pi-built OpenCV tree is not removed by this script"; fi

if [ "$apply" != 1 ]; then
  if [ "$refuse" = 1 ]; then say "dry run: --apply would REFUSE (above); nothing was changed"; exit 2; fi
  say "dry run: nothing was changed; --apply marks the needed packages manual, simulates again, then removes exactly the candidates above"
  exit 0
fi
[ "$refuse" = 0 ] || die "refused; nothing was removed"

# --- 5. apply, then check ---
say "removing"
# shellcheck disable=SC2046
$sudo "$apt_get" remove --autoremove -y $(cat "$work/cand") < /dev/null || die "apt-get remove failed (see above); run the check by hand"
say "checking again"
fail=0
if ldd_check > "$work/ldd.after"; then say "every program still links"; else cat "$work/ldd.after"; say "FAILED: a program lacks a library now (above)"; fail=1; fi
for s in roverd rovercam; do
  if "$systemctl" is-active --quiet "$s" < /dev/null; then say "$s: active"; else say "FAILED: $s is not active"; fail=1; fi
done
[ "$fail" = 0 ] || die "the removal went through but a check failed: restore from the apt log (/var/log/apt/history.log) and make deploy"
say "done"
