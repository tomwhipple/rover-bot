#!/bin/sh
# Runs INSIDE the cross-build image, started by pi/cross/cross.sh (`make cross-build`). Compiles the
# Pi's programs for the Pi 4 and writes them, with a manifest, to /out. Never run it on the host.
#
# Mounts (all read-only but /work and /out): /src this checkout, /rc/core and /rc/schemas
# robo-control's, /dl the verified zenoh release zips. Environment: ROVER_COMMIT ROVER_DIRTY
# RC_COMMIT RC_DIRTY (from git, on the host), JOBS, CROSS_WERROR (0|1, default 0 as on the Pi),
# CROSS_VISION (0|1, default 1: pi/vision's self-test and benchmark against /out/opencv-5.1.0),
# CROSS_IMAGE.
#
# Builds, in this order, each in /work and only on a clean exit copied to /out:
#   rover, rovercam      g++ with the repo's flags, as `make deploy` builds them on the Pi
#   roverd, roverd_units CMake, Release, against robo-control's core/ and schemas/, the Debian arm64
#                        protobuf 3.21.12 and zenoh-c/zenoh-cpp 1.10.2
#   cv_selftest, bench   pi/vision against the cross-built OpenCV (make cross-opencv first)
# then checks every file (check-binaries.sh) and writes /out/manifest last.
set -eu

here=$(cd "$(dirname "$0")" && pwd)
src=/src; rc=/rc; dl=/dl; out=/out; work=/work
die() { echo "cross-build: $*" >&2; exit 1; }
say() { echo "cross-build: $*"; }

# No network: the container is started with --network none, and this says so if it was not.
nics=$(sed 1,2d /proc/net/dev | cut -d: -f1 | tr -d ' ' | tr '\n' ' ')
[ "$nics" = "lo " ] || die "this container has network interfaces other than lo ($nics): run it through pi/cross/cross.sh"
[ -f "$src/pi/roverd/CMakeLists.txt" ] || die "no checkout at $src"
[ -f "$rc/core/CMakeLists.txt" ] && [ -f "$rc/schemas/robo_v1.proto" ] || die "no robo-control core/ and schemas/ at $rc"
: "${ROVER_COMMIT:?}" "${RC_COMMIT:?}"
jobs=${JOBS:-4}
case $jobs in ''|*[!0-9]*) die "JOBS must be a number" ;; esac
[ "$jobs" -ge 1 ] && [ "$jobs" -le 8 ] || die "JOBS must be 1 to 8, not $jobs"
werror=OFF; [ "${CROSS_WERROR:-0}" = 1 ] && werror=ON
vision=${CROSS_VISION:-1}

# The repo's flags (Makefile CXXFLAGS, README "Pi" flags): -march=armv8-a+crc -mtune=cortex-a72, no
# CPU feature past the A72's. The prefix map keeps the container's paths out of the binaries.
cpu='-march=armv8-a+crc -mtune=cortex-a72'
maps='-ffile-prefix-map=/src=src -ffile-prefix-map=/rc=robo-control -ffile-prefix-map=/work=work'
cxxflags="-std=c++17 -O2 -Wall $cpu $maps"
cxx=/usr/bin/aarch64-linux-gnu-g++
tc=$here/aarch64.cmake
export PATH=/usr/bin:/bin
b=$work/stage
rm -rf "$b"
mkdir -p "$b" "$work/tmp"
export TMPDIR=$work/tmp

# --- zenoh-c and zenoh-cpp: the release's .debs, checked against the pins, unpacked, not installed ---
zroot=$work/zenoh-root
rm -rf "$zroot"; mkdir -p "$zroot" "$work/zenoh-zips"
while read -r sha name _url; do
  case $sha in ''|'#'*) continue ;; esac
  [ -f "$dl/$name" ] || die "$dl/$name is missing (make cross-fetch downloads it, once the review of it is recorded)"
  [ "$(sha256sum "$dl/$name" | cut -d' ' -f1)" = "$sha" ] || die "$name does not have the pinned sha256 $sha"
  unzip -q -o "$dl/$name" -d "$work/zenoh-zips"
done < "$here/zenoh.pins"
n=0
for deb in "$work"/zenoh-zips/*.deb "$work"/zenoh-zips/*/*.deb; do
  [ -f "$deb" ] || continue
  ver=$(dpkg-deb -f "$deb" Version); arch=$(dpkg-deb -f "$deb" Architecture); pkg=$(dpkg-deb -f "$deb" Package)
  case $ver in 1.10.2*) ;; *) die "$pkg is version $ver, not 1.10.2" ;; esac
  case $arch in arm64|all) ;; *) die "$pkg is for $arch, not arm64" ;; esac
  dpkg-deb -x "$deb" "$zroot"
  say "unpacked $pkg $ver ($arch)"
  n=$((n + 1))
done
[ "$n" -ge 2 ] || die "expected the zenoh-c and zenoh-cpp .debs in the zips, found $n"
zc=$(find "$zroot" -name 'zenohcConfig.cmake' | head -n 1)
zcxx=$(find "$zroot" -name 'zenohcxxConfig.cmake' | head -n 1)
[ -n "$zc" ] && [ -n "$zcxx" ] || die "no zenohcConfig.cmake or zenohcxxConfig.cmake under $zroot: the package layout is not what this script expects"
zlib=$(find "$zroot" -name 'libzenohc.so*' | head -n 1)
[ -n "$zlib" ] || die "no libzenohc.so under $zroot"

# --- rover and rovercam, as pi/deploy.sh builds them ---
say "rover, rovercam"
# shellcheck disable=SC2086
"$cxx" $cxxflags -o "$b/rover" "$src/pi/rover.cpp"
# shellcheck disable=SC2086
"$cxx" $cxxflags -pthread -o "$b/rovercam" "$src/pi/rovercam.cpp"

# --- roverd and its unit tests ---
say "roverd (CMake, Release, -j$jobs)"
cmake -S "$src/pi/roverd" -B "$work/roverd" -G Ninja -DCMAKE_TOOLCHAIN_FILE="$tc" -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_CXX_FLAGS="$cpu $maps" -DROBO_CONTROL_DIR="$rc" -DROBO_WERROR="$werror" \
  -DCMAKE_PREFIX_PATH="$zroot/usr" -DCMAKE_FIND_USE_PACKAGE_REGISTRY=OFF -DCMAKE_SKIP_RPATH=ON >/dev/null
cmake --build "$work/roverd" --target roverd roverd_units --parallel "$jobs"
cp "$work/roverd/roverd" "$work/roverd/roverd_units" "$b/"

# --- pi/vision: the OpenCV self-test and benchmark ---
files="rover rovercam roverd roverd_units"
if [ "$vision" = 1 ]; then
  [ -f "$out/opencv-5.1.0/lib/cmake/opencv5/OpenCVConfig.cmake" ] || \
    die "no cross-built OpenCV at $out/opencv-5.1.0: run make cross-opencv first (or CROSS_VISION=0)"
  say "pi/vision (cv_selftest, bench) against the cross-built OpenCV"
  # pi/vision sets its own -O3 -mcpu=cortex-a72 -flto on aarch64; no -march beside it.
  cmake -S "$src/pi/vision" -B "$work/vision" -G Ninja -DCMAKE_TOOLCHAIN_FILE="$tc" -DCMAKE_BUILD_TYPE=Release \
    -DCMAKE_CXX_FLAGS="$maps" -DCMAKE_SKIP_RPATH=ON -DOPENCV_PREFIX="$out/opencv-5.1.0" >/dev/null
  cmake --build "$work/vision" --parallel "$jobs"
  cp "$work/vision/cv_selftest" "$work/vision/bench" "$b/"
  files="$files cv_selftest bench"
fi

# --- check, then publish: the files first, the manifest last ---
say "checking the binaries"
# shellcheck disable=SC2086
(cd "$b" && sh "$here/check-binaries.sh" $files)
mkdir -p "$out"
rm -f "$out/manifest"
for f in $files; do cp "$b/$f" "$out/$f.new"; mv -f "$out/$f.new" "$out/$f"; done
# The libzenohc the programs were linked against, for the Pi's copy to be compared with.
cp "$zlib" "$out/libzenohc.so.built-against"
files="$files libzenohc.so.built-against"
# shellcheck disable=SC2086
ROVER_DIRTY=${ROVER_DIRTY:-0} RC_DIRTY=${RC_DIRTY:-0} \
CROSS_IMAGE=${CROSS_IMAGE:-unknown} CROSS_TOOLCHAIN="$(sed -n 1p /usr/share/rover-cross/compiler.txt 2>/dev/null || echo unknown)" \
CROSS_FLAGS="$cxxflags; cmake Release; ROBO_WERROR=$werror" \
  sh "$here/manifest.sh" "$out" $files
