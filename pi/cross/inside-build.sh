#!/bin/sh
# Runs INSIDE the cross-build image, started by pi/cross/cross.sh (`make cross-build`). Compiles the
# Pi's programs for the Pi 4 and writes them, with a manifest, to /out. Never run it on the host.
#
# Mounts (all read-only but /work and /out): /src this checkout, /rc/core and /rc/schemas
# robo-control's, /dl the verified zenoh release zips. Environment: ROVER_COMMIT ROVER_DIRTY
# RC_COMMIT RC_DIRTY (from git, on the host), JOBS, CROSS_WERROR (0|1, default 0 as on the Pi),
# CROSS_VISION (0|1, default 1: pi/vision's self-test and benchmark against /out/opencv-5.1.0),
# CROSS_IMAGE, OPENCV_DIR (where the cross-built OpenCV is mounted; default $out/opencv-5.1.0).
#
# Builds, in this order, each in /work and only on a clean exit copied to /out:
#   rover, rovercam, imu_dump  g++ with the repo's flags (what `make deploy` ships to the Pi)
#   test_capture_stamps, test_mjpeg_reader, test_grid, test_recording, test_bno08x, test_spsc_ring,
#   test_frame_source, test_recorder  the host tests, plain
#   roverslam, test_tj_decoder  CMake, Release, -O3 -flto (pi/slam), with libturbojpeg; the decode test is run on the Pi
#   slam-replay, slam-cut, test_front_end, test_front_end_alloc, test_replay, test_odometry_twin, test_mapper_twin, test_map_live  the same CMake project, against the
#                        cross-built OpenCV (CROSS_VISION=1), which also gives roverslam its front end;
#                        test_geometry, test_inputs, test_odometry, test_pose_encode  plain host tests of the library's pieces
#                        (test_pose_encode run on the Pi also prints the pose encoder's cost there)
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
# Three exact .debs and the Pi's libzenohc.so by size and sha256, before any cmake (conditions 5, 6).
sh "$here/unpack-zenoh.sh" "$dl" "$work" "$zroot"
note=
[ "$(cat "$zroot.md5status")" = checked ] || note="NOT DEPLOYABLE: the zenoh packages' md5sums are not compared with the Pi's (condition 6)"

# --- rover and rovercam, as pi/deploy.sh builds them ---
say "rover, rovercam"
# shellcheck disable=SC2086
"$cxx" $cxxflags -o "$b/rover" "$src/pi/rover.cpp"
# shellcheck disable=SC2086
"$cxx" $cxxflags -pthread -o "$b/rovercam" "$src/pi/rovercam.cpp"
say "imu_dump"
# shellcheck disable=SC2086
"$cxx" $cxxflags -o "$b/imu_dump" "$src/pi/imu/imu_dump.cpp"
say "tof_dump (ST's VL53L8CX driver compiled as C, -fno-strict-aliasing, review conditions in pi/tof/vendor/README.md)"
# shellcheck disable=SC2086
"$cxx" -x c -std=gnu11 -O2 -w -fno-strict-aliasing $cpu $maps -c -o "$work/tmp/uld.o" "$src/pi/tof/uld.c"
# shellcheck disable=SC2086
"$cxx" $cxxflags -Wextra -I "$src/pi/tof/vendor" -o "$b/tof_dump" "$src/pi/tof/tof_dump.cpp" "$src/pi/tof/vl53l8cx_port.cpp" "$work/tmp/uld.o"

# --- the header-only host tests (make pi-test builds them with ASan/UBSan, which the image has no arm64
# runtime for): built here plain, for running on the Pi or under qemu ---
say "test_capture_stamps, test_mjpeg_reader, test_grid, test_recording, test_bno08x, test_spsc_ring, test_frame_source, test_recorder"
for t in test_capture_stamps:pi/test_capture_stamps.cpp test_mjpeg_reader:pi/vision/test_mjpeg_reader.cpp \
         test_grid:pi/vision/test_grid.cpp test_recording:pi/vision/test_recording.cpp \
         test_bno08x:pi/imu/test_bno08x.cpp test_spsc_ring:pi/slam/test_spsc_ring.cpp \
         test_frame_source:pi/slam/test_frame_source.cpp test_recorder:pi/slam/test_recorder.cpp; do
  # shellcheck disable=SC2086
  "$cxx" $cxxflags -Wextra -pthread -o "$b/${t%%:*}" "$src/${t#*:}"
done

# --- roverd and its unit tests ---
say "roverd (CMake, Release, -j$jobs)"
cmake -S "$src/pi/roverd" -B "$work/roverd" -G Ninja -DCMAKE_TOOLCHAIN_FILE="$tc" -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_CXX_FLAGS="$cpu $maps" -DROBO_CONTROL_DIR="$rc" -DROBO_WERROR="$werror" \
  -DCMAKE_PREFIX_PATH="$zroot/usr" -DCMAKE_FIND_USE_PACKAGE_REGISTRY=OFF -DCMAKE_SKIP_RPATH=ON >/dev/null
cmake --build "$work/roverd" --target roverd roverd_units --parallel "$jobs"
cp "$work/roverd/roverd" "$work/roverd/roverd_units" "$b/"

# --- pi/vision: the OpenCV self-test and benchmark ---
# --- roverslam and the turbojpeg decode test (the Pi runs it) ---
ocv=${OPENCV_DIR:-$out/opencv-5.1.0}
if [ "$vision" = 1 ]; then
  [ -f "$ocv/lib/cmake/opencv5/OpenCVConfig.cmake" ] || \
    die "no cross-built OpenCV at $ocv: run make cross-opencv first (or CROSS_VISION=0)"
fi
files="rover rovercam imu_dump tof_dump test_capture_stamps test_mjpeg_reader test_grid test_recording test_bno08x test_spsc_ring test_frame_source test_recorder roverd roverd_units roverslam test_tj_decoder"
say "roverslam (CMake, Release, -j$jobs)"
if [ "$vision" = 1 ]; then
  # With OpenCV roverslam has its camera front end, and slam-replay, slam-cut and the front end's tests
  # are built. pi/vision sets its own -O3 -mcpu=cortex-a72 -flto on aarch64 (no -march beside it).
  cmake -S "$src/pi/slam" -B "$work/roverslam" -G Ninja -DCMAKE_TOOLCHAIN_FILE="$tc" -DCMAKE_BUILD_TYPE=Release \
    -DCMAKE_CXX_FLAGS="$maps" -DROBO_CONTROL_DIR="$rc" -DROBO_WERROR="$werror" -DOPENCV_PREFIX="$ocv" \
    -DCMAKE_PREFIX_PATH="$zroot/usr" -DCMAKE_FIND_USE_PACKAGE_REGISTRY=OFF -DCMAKE_SKIP_RPATH=ON >/dev/null
  slam_targets="roverslam test_tj_decoder slam-replay slam-cut test_front_end test_front_end_alloc test_replay test_odometry_twin test_mapper_twin test_map_live"
else
  cmake -S "$src/pi/slam" -B "$work/roverslam" -G Ninja -DCMAKE_TOOLCHAIN_FILE="$tc" -DCMAKE_BUILD_TYPE=Release \
    -DCMAKE_CXX_FLAGS="$cpu $maps" -DROBO_CONTROL_DIR="$rc" -DROBO_WERROR="$werror" \
    -DCMAKE_PREFIX_PATH="$zroot/usr" -DCMAKE_FIND_USE_PACKAGE_REGISTRY=OFF -DCMAKE_SKIP_RPATH=ON >/dev/null
  slam_targets="roverslam test_tj_decoder"
fi
# shellcheck disable=SC2086
cmake --build "$work/roverslam" --target $slam_targets --parallel "$jobs"
for t in $slam_targets; do cp "$work/roverslam/$t" "$b/"; done
[ "$vision" != 1 ] || files="$files slam-replay slam-cut test_front_end test_front_end_alloc test_replay test_odometry_twin test_mapper_twin test_map_live"

# --- the host tests of the library's pieces, plain ---
say "test_geometry, test_inputs, test_odometry, test_pose_encode, test_single_owner"
for t in test_geometry:pi/slam/test_geometry.cpp test_inputs:pi/slam/test_inputs.cpp test_odometry:pi/slam/test_odometry.cpp \
         test_pose_encode:pi/slam/test_pose_encode.cpp test_single_owner:pi/slam/test_single_owner.cpp; do
  # shellcheck disable=SC2086
  "$cxx" $cxxflags -Wextra -pthread -o "$b/${t%%:*}" "$src/${t#*:}"
done
files="$files test_geometry test_inputs test_odometry test_pose_encode test_single_owner"

if [ "$vision" = 1 ]; then
  say "pi/vision (cv_selftest, bench) against the cross-built OpenCV"
  # pi/vision sets its own -O3 -mcpu=cortex-a72 -flto on aarch64; no -march beside it.
  cmake -S "$src/pi/vision" -B "$work/vision" -G Ninja -DCMAKE_TOOLCHAIN_FILE="$tc" -DCMAKE_BUILD_TYPE=Release \
    -DCMAKE_CXX_FLAGS="$maps" -DCMAKE_SKIP_RPATH=ON -DOPENCV_PREFIX="$ocv" >/dev/null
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
# (libzenohc.so is not shipped: the Pi has the library, and the build proved it is the same file.)
# shellcheck disable=SC2086
CROSS_NOTE="$note" ROVERSLAM_FRONT_END="$vision" ROVER_DIRTY=${ROVER_DIRTY:-0} RC_DIRTY=${RC_DIRTY:-0} \
CROSS_IMAGE=${CROSS_IMAGE:-unknown} CROSS_TOOLCHAIN="$(sed -n 1p /usr/share/rover-cross/compiler.txt 2>/dev/null || echo unknown)" \
CROSS_FLAGS="$cxxflags; cmake Release; ROBO_WERROR=$werror" \
  sh "$here/manifest.sh" "$out" $files
