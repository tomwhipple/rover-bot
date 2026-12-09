#!/bin/bash
# Builds OpenCV 5.1.0 from the reviewed source tarball, static and minimal, for `roverslam` (#37).
# Runs on either host: the Pi (a Pi build is retired, #56; `make cross-opencv` builds for the Pi) or this machine
# (`make opencv`).
#
#   usage: build-opencv.sh [-j N] [--configure-only] TARBALL PREFIX pi|host
#          build-opencv.sh [-j N] --out DIR TARBALL PREFIX pi-cross
#          build-opencv.sh --print-key pi|host|pi-cross   the prefix's directory name: 5.1.0-<flags hash>-<target>
#          build-opencv.sh --inputs pi|host|pi-cross      the manifest lines that decide "already built"
#
# pi-cross (rover-bot#56): the Pi's build, cross-compiled on the lab server inside the cross-build
# image (pi/cross/, `make cross-opencv`). The same flags as pi (their sha256 is the same), the same
# checks, the compiler is Debian's aarch64-linux-gnu-g++ 14.2 through pi/cross/aarch64.cmake. PREFIX is
# where the tree will live on the Pi (/opt/rover/opencv-5.1.0); the tree itself is written to DIR, to
# be copied there (root's, not writable by anyone else). No sudo, no private network namespace: the
# container runs with --network none, which this checks the same way. The build runs nothing it built.
#
# What it does, in order. Every check is a hard failure with a message; nothing is weakened silently.
#   1. The tarball's sha256 must be the reviewed one (condition 1) -- checked first, before anything
#      else is read from it. If PREFIX already holds a build with the same manifest inputs it says so
#      and stops (the fast path).
#   2. It extracts to a fresh private directory (mode 700, under $OPENCV_BUILD_ROOT, default
#      /var/tmp) outside any git repository, checks the tree digest against the pins, applies
#      pi/opencv-5.1.0-yaml-dash-line.patch (sha256 checked; CVE-2026-135290), checks the patched
#      file and the patched tree digest, then makes the source read-only (conditions 2 and 4).
#   3. It configures with the review's command line for the target (condition 3, section 9 of
#      rover-bot-37-opencv-5.1.0-source.review.md) under `env -i PATH=/usr/bin:/bin HOME=$BUILD/home
#      LANG=C.UTF-8` (condition 4), inside a private network namespace (loopback only) where
#      `unshare` allows one, so even a missed download cannot reach anything.
#   4. It proves the configure, or stops (conditions 5 and 7): no `#do_` line in CMakeDownloadLog.txt,
#      no download_with_*.sh, dl-cache holding only .gitignore, no .cache in the source, the source
#      tree digest unchanged; the module list is exactly the six; pthreads, built-in LAPACK, Eigen,
#      and no OpenCL, ITT, IPP, protobuf, HarfBuzz or custom HAL; custom_hal.hpp has no #include;
#      the baseline and (empty) dispatch for the target, cv_cpu_config.h and CMakeCache.txt flags.
#   5. It builds and installs into a staging directory (DESTDIR) as the invoking user, repeats the
#      source-tree check, and checks `nm` over the installed archives (condition 6): undefined
#      dlopen/dlsym may appear only in core's filesystem.cpp.o (the plugin loader class, which none of
#      the six modules calls: that is checked too), nowhere else; and no shared or plugin library is
#      installed.
#   6. It writes the manifest and the configure status into PREFIX/rover-build/ and copies the staged
#      tree into place. sudo is used for that step only, when the user cannot write PREFIX's parent
#      (the Pi: /opt/rover is root's); the installed tree is then root-owned and not writable by
#      anyone else, so the `robot` service account cannot change it.
#
# Prefixes. This machine: ~/.cache/rover-bot/opencv/5.1.0-<flags hash>-host (the Makefile's
# OPENCV_PREFIX), where the pre-push gate's sandbox can read it; the Pi: /opt/rover/opencv-5.1.0.
#
# Differences from the review's command line, and why: none, except the following.
#   * -DOPENCV_DOWNLOAD_PATH, the source and build paths and the prefix are filled in.
#   * (record any flag turned OFF because ENABLE_CONFIG_VERIFICATION failed -- condition 3 -- here,
#     with the exact error. None so far.)
#
# Environment: CMAKE (default: the Pi's /usr/bin/cmake; here ESP-IDF's 3.30.2, because
# ~/.local/bin/cmake is broken), OPENCV_BUILD_ROOT, OPENCV_JOBS, OPENCV_UNSHARE=0 (no network
# namespace), OPENCV_KEEP_BUILD=1 (keep the build directory). OPENCV_TEST_TARBALL_SHA256 replaces
# the reviewed sha256 for the shell test (pi/test_build_opencv.sh) only; a build still has to match the
# reviewed tree digests, so a different tarball cannot get through it.
set -euo pipefail

VERSION=5.1.0
TARBALL_SHA256=${OPENCV_TEST_TARBALL_SHA256:-638c1dae7e37e45afea21aa217dc667ad7cf57acc66cdf652c074f1e0e5ad6d2}
PATCH_SHA256=2b9e300c1a3685d21913c4b5b52d4a67b982486c10485ebbc9f150fa5c14ff02
UNPATCHED_TREE_DIGEST=becfee70470e0b22a9e0061a2d24fb383be18dabea1b2ba880ffb97ca9f8e98d
PATCHED_TREE_DIGEST=c1c5f6d2fb81417321a051908d961f2adf4b5069e571c78f0b0f649dea20a423
PATCHED_FILE=modules/core/src/persistence_yml.cpp
UNPATCHED_FILE_SHA256=3140396a8bf286e920c890559a18a9de1774db34278b0475d14cfc1054a46427
PATCHED_FILE_SHA256=0ebf2866ab598ad767f383d95a0f5c089f6d9d1207af6bb8ad4b617b1c9c2a68
MODULES="core,flann,geometry,imgproc,features,video"

here=$(cd "$(dirname "$0")" && pwd)
PATCH=$here/opencv-5.1.0-yaml-dash-line.patch

die() { echo "build-opencv: $*" >&2; exit 1; }
say() { echo "build-opencv: $*"; }
usage() {
  echo "usage: build-opencv.sh [-j N] [--configure-only] TARBALL PREFIX pi|host" >&2
  echo "       build-opencv.sh [-j N] [--configure-only] --out DIR TARBALL PREFIX pi-cross" >&2
  echo "       build-opencv.sh --print-key pi|host|pi-cross | --inputs pi|host|pi-cross" >&2
  exit 64
}

# --- the flags: shared once, then per target ----------------------------------------------------
# The review's section 9 command line, less the cmake path, -S/-B/-G, the install prefix and
# OPENCV_DOWNLOAD_PATH (placed by the caller) and the four CPU lines (per target).
common_flags() {
  cat <<'EOF'
-DCMAKE_BUILD_TYPE=Release
-DCMAKE_INSTALL_LIBDIR=lib
-DBUILD_SHARED_LIBS=OFF
-DBUILD_LIST=core,flann,geometry,imgproc,features,video
-DOPENCV_VCSVERSION=5.1.0
-DCMAKE_DISABLE_FIND_PACKAGE_Git=ON
-DCMAKE_FIND_USE_PACKAGE_REGISTRY=OFF
-DCMAKE_FIND_USE_SYSTEM_PACKAGE_REGISTRY=OFF
-DOpenCV_HAL=
-DOPENCV_PYTHON_SKIP_DETECTION=ON
-DENABLE_CONFIG_VERIFICATION=ON
-DENABLE_CCACHE=OFF
-DENABLE_PRECOMPILED_HEADERS=OFF
-DENABLE_BUILD_HARDENING=ON
-DENABLE_FAST_MATH=OFF
-DCV_TRACE=OFF
-DWITH_ITT=OFF
-DBUILD_ITT=OFF
-DPARALLEL_ENABLE_PLUGINS=OFF
-DVIDEOIO_ENABLE_PLUGINS=OFF
-DHIGHGUI_ENABLE_PLUGINS=OFF
-DDNN_ENABLE_PLUGINS=OFF
-DOPENCV_DISABLE_ENV_SUPPORT=ON
-DBUILD_TESTS=OFF
-DBUILD_PERF_TESTS=OFF
-DBUILD_EXAMPLES=OFF
-DBUILD_DOCS=OFF
-DBUILD_opencv_apps=OFF
-DBUILD_JAVA=OFF
-DBUILD_opencv_python3=OFF
-DBUILD_opencv_js=OFF
-DBUILD_OBJC=OFF
-DBUILD_PACKAGE=OFF
-DBUILD_opencv_world=OFF
-DINSTALL_TESTS=OFF
-DINSTALL_C_EXAMPLES=OFF
-DINSTALL_PYTHON_EXAMPLES=OFF
-DOPENCV_GENERATE_SETUPVARS=OFF
-DOPENCV_GENERATE_PKGCONFIG=OFF
-DOPENCV_ENABLE_NONFREE=OFF
-DBUILD_ZLIB=ON
-DWITH_ZLIB_NG=OFF
-DWITH_LAPACK=ON
-DBUILD_CLAPACK=ON
-DWITH_EIGEN=ON
-DEigen3_DIR=/usr/share/eigen3/cmake
-DWITH_PTHREADS_PF=ON
-DWITH_TBB=OFF
-DBUILD_TBB=OFF
-DWITH_OPENMP=OFF
-DWITH_HPX=OFF
-DWITH_OPENCL=OFF
-DWITH_OPENCL_SVM=OFF
-DWITH_OPENCLAMDFFT=OFF
-DWITH_OPENCLAMDBLAS=OFF
-DWITH_VA=OFF
-DWITH_VA_INTEL=OFF
-DWITH_OPENGL=OFF
-DWITH_VULKAN=OFF
-DWITH_CUDA=OFF
-DWITH_CUFFT=OFF
-DWITH_CUBLAS=OFF
-DWITH_CUDNN=OFF
-DWITH_NVCUVID=OFF
-DWITH_NVCUVENC=OFF
-DWITH_IPP=OFF
-DBUILD_IPP_IW=OFF
-DWITH_KLEIDICV=OFF
-DWITH_CAROTENE=OFF
-DWITH_FASTCV=OFF
-DWITH_ARMPL=OFF
-DWITH_NDSRVP=OFF
-DWITH_HAL_RVV=OFF
-DWITH_PROTOBUF=OFF
-DBUILD_PROTOBUF=OFF
-DWITH_FLATBUFFERS=OFF
-DWITH_ONNXRUNTIME=OFF
-DDOWNLOAD_ONNXRUNTIME=OFF
-DWITH_OPENVINO=OFF
-DWITH_TIMVX=OFF
-DWITH_CANN=OFF
-DWITH_WEBNN=OFF
-DWITH_HARFBUZZ=OFF
-DBUILD_HARFBUZZ=OFF
-DWITH_UNIFONT=OFF
-DWITH_ITALICFONT=OFF
-DWITH_JPEG=OFF
-DWITH_PNG=OFF
-DWITH_SPNG=OFF
-DWITH_TIFF=OFF
-DWITH_WEBP=OFF
-DWITH_AVIF=OFF
-DWITH_JASPER=OFF
-DWITH_OPENJPEG=OFF
-DWITH_JPEGXL=OFF
-DWITH_OPENEXR=OFF
-DWITH_GDAL=OFF
-DWITH_GDCM=OFF
-DWITH_IMGCODEC_GIF=OFF
-DWITH_IMGCODEC_HDR=OFF
-DWITH_IMGCODEC_SUNRASTER=OFF
-DWITH_IMGCODEC_PXM=OFF
-DWITH_IMGCODEC_PFM=OFF
-DBUILD_JPEG=OFF
-DBUILD_PNG=OFF
-DBUILD_TIFF=OFF
-DBUILD_WEBP=OFF
-DBUILD_OPENJPEG=OFF
-DBUILD_JASPER=OFF
-DWITH_FFMPEG=OFF
-DWITH_GSTREAMER=OFF
-DWITH_V4L=OFF
-DWITH_1394=OFF
-DWITH_ARAVIS=OFF
-DWITH_GPHOTO2=OFF
-DWITH_MFX=OFF
-DWITH_OPENNI=OFF
-DWITH_OPENNI2=OFF
-DWITH_PVAPI=OFF
-DWITH_LIBREALSENSE=OFF
-DWITH_UEYE=OFF
-DWITH_XIMEA=OFF
-DWITH_XINE=OFF
-DWITH_OBSENSOR=OFF
-DOBSENSOR_USE_ORBBEC_SDK=OFF
-DWITH_GTK=OFF
-DWITH_GTK_2_X=OFF
-DWITH_QT=OFF
-DWITH_WAYLAND=OFF
-DWITH_FRAMEBUFFER=OFF
-DWITH_FRAMEBUFFER_XVFB=OFF
-DWITH_VTK=OFF
-DWITH_CLP=OFF
-DWITH_CPUFEATURES=OFF
EOF
}

# The CPU lines. Pi 4 (Cortex-A72): armv8.0 + NEON only, no dispatch. This machine: SSE3 baseline
# (not DETECT: mira's AVX-512 must not leak in), no dispatch, no -march.
cpu_flags() {
  case $1 in
    pi) cat <<'EOF'
-DCPU_BASELINE=DETECT
-DCPU_DISPATCH=
-DCMAKE_C_FLAGS=-march=armv8-a+crc -mtune=cortex-a72
-DCMAKE_CXX_FLAGS=-march=armv8-a+crc -mtune=cortex-a72
EOF
    ;;
    host) cat <<'EOF'
-DCPU_BASELINE=SSE3
-DCPU_DISPATCH=
EOF
    ;;
  esac
}

# pi-cross is the Pi's build: the same flags, so the same flags hash.
flags_target() { case $1 in pi-cross) echo pi ;; *) echo "$1" ;; esac; }
all_flags() { common_flags; cpu_flags "$(flags_target "$1")"; }
flags_sha() { all_flags "$1" | { sha256sum 2>/dev/null || shasum -a 256; } | cut -d' ' -f1; }   # --print-key also runs on a Mac
key() { echo "$VERSION-$(flags_sha "$1" | cut -c1-12)-$1"; }

cc_version() {
  if [ "$1" = pi-cross ]; then /usr/bin/aarch64-linux-gnu-g++ --version | head -n 1
  else /usr/bin/c++ --version | head -n 1; fi
}

# The manifest lines that decide whether a build can be reused.
inputs() {
  echo "opencv=$VERSION"
  echo "tarball_sha256=$TARBALL_SHA256"
  echo "patch_sha256=$PATCH_SHA256"
  echo "flags_sha256=$(flags_sha "$1")"
  echo "target=$1"
  echo "compiler=$(cc_version "$1")"
  [ "$1" != pi-cross ] || echo "toolchain_sha256=$(sha256sum "$here/cross/aarch64.cmake" | cut -d' ' -f1)"
}

target_ok() { case $1 in pi|host|pi-cross) ;; *) usage ;; esac; }

# --- arguments ----------------------------------------------------------------------------------
jobs=
out=
configure_only=0
while [ $# -gt 0 ]; do
  case $1 in
    --print-key) [ $# -eq 2 ] || usage; target_ok "$2"; key "$2"; exit 0 ;;
    --inputs) [ $# -eq 2 ] || usage; target_ok "$2"; inputs "$2"; exit 0 ;;
    -j) [ $# -ge 2 ] || usage; jobs=$2; shift 2 ;;
    --out) [ $# -ge 2 ] || usage; out=$2; shift 2 ;;
    --configure-only) configure_only=1; shift ;;
    -*) usage ;;
    *) break ;;
  esac
done
[ $# -eq 3 ] || usage
tarball=$1 prefix=$2 target=$3
target_ok "$target"
if [ "$target" = pi-cross ]; then
  [ -n "$out" ] || usage
  case $out in /*) ;; *) die "--out must be an absolute path: $out" ;; esac
  out=${out%/}
  [ "$(printf '%s' "$out" | tr -cd / | wc -c)" -ge 2 ] || die "--out $out is too shallow"
elif [ -n "$out" ]; then usage; fi
case $prefix in /*) ;; *) die "PREFIX must be an absolute path: $prefix" ;; esac
prefix=${prefix%/}
[ "$(printf '%s' "$prefix" | tr -cd / | wc -c)" -ge 2 ] || die "PREFIX $prefix is too shallow"
if [ -z "$jobs" ]; then
  jobs=${OPENCV_JOBS:-}
  if [ -z "$jobs" ]; then
    if [ "$target" = pi ]; then jobs=3                       # leaves a core to the services
    else jobs=$(nproc); [ "$jobs" -le 8 ] || jobs=8; fi      # this machine's OOM rule: at most 8
  fi
fi
[ "$jobs" -ge 1 ] 2>/dev/null && [ "$jobs" -le 8 ] || die "jobs must be 1 to 8, not $jobs"

# --- 1. the tarball; the fast path --------------------------------------------------------------
[ -f "$tarball" ] || die "no tarball at $tarball"
got=$(sha256sum "$tarball" | cut -d' ' -f1)
[ "$got" = "$TARBALL_SHA256" ] || die "$tarball has sha256 $got; the reviewed OpenCV $VERSION tarball has $TARBALL_SHA256. Refusing to build it."
[ "$(sha256sum "$PATCH" | cut -d' ' -f1)" = "$PATCH_SHA256" ] || die "$PATCH is not the reviewed patch (sha256 $PATCH_SHA256)"

# Where the tree is written: PREFIX, or for pi-cross --out DIR (PREFIX is then its place on the Pi).
dest=$prefix
[ "$target" != pi-cross ] || dest=$out
manifest=$dest/rover-build/manifest
if [ -f "$manifest" ] && [ -f "$dest/lib/cmake/opencv5/OpenCVConfig.cmake" ]; then
  want=$(inputs "$target")
  have=$(grep -E '^(opencv|tarball_sha256|patch_sha256|flags_sha256|target|compiler|toolchain_sha256)=' "$manifest" || true)
  if [ "$want" = "$have" ]; then
    say "OpenCV $VERSION is already built at $dest with these inputs; nothing to do"
    sed 's/^/  /' "$manifest"
    exit 0
  fi
  say "$dest holds a build with other inputs; rebuilding"
fi

# --- tools and place ----------------------------------------------------------------------------
if [ -n "${CMAKE:-}" ]; then cmake=$CMAKE
elif [ "$target" = host ] && [ -x /home/claw/.espressif/tools/cmake/3.30.2/bin/cmake ]; then
  cmake=/home/claw/.espressif/tools/cmake/3.30.2/bin/cmake    # ~/.local/bin/cmake is broken on mira
else cmake=$(command -v cmake || true); fi
[ -n "$cmake" ] && [ -x "$cmake" ] || die "no cmake (set CMAKE=path)"
if [ "$target" = pi-cross ]; then
  NM=/usr/bin/aarch64-linux-gnu-nm
  tools="/usr/bin/aarch64-linux-gnu-gcc /usr/bin/aarch64-linux-gnu-g++ /usr/bin/make /usr/bin/patch $NM /usr/bin/tar"
  [ -f "$here/cross/aarch64.cmake" ] || die "no $here/cross/aarch64.cmake"
else
  NM=/usr/bin/nm
  tools="/usr/bin/c++ /usr/bin/make /usr/bin/patch $NM /usr/bin/tar"
fi
for t in $tools; do
  [ -x "$t" ] || die "$t is missing"
done
eigen=/usr/share/eigen3/cmake
[ -f "$eigen/Eigen3Config.cmake" ] || die "no Eigen at $eigen (apt install libeigen3-dev)"

# Nothing of ours may sit inside a git repository.
in_git() {
  d=$(cd "$1" && pwd -P)
  while :; do
    [ ! -e "$d/.git" ] || return 0
    [ "$d" != / ] || return 1
    d=$(dirname "$d")
  done
}
mkdir -p "${OPENCV_BUILD_ROOT:-/var/tmp}"
root=$(cd "${OPENCV_BUILD_ROOT:-/var/tmp}" && pwd -P)
in_git "$root" && die "the build root $root is inside a git repository (OPENCV_BUILD_ROOT)"
# (pi-cross: PREFIX is a place on the Pi, not here, and --out is the build/ directory of the checkout
# that mounts it; the build root, which this checks, is the only place sources and objects live.)
SUDO=
parent=$(dirname "$prefix")
if [ "$target" != pi-cross ]; then
  d=$prefix; while [ ! -d "$d" ]; do d=$(dirname "$d"); done
  in_git "$d" && die "PREFIX $prefix is inside a git repository"
  # sudo only for the install step, and only where the user cannot write.
  if mkdir -p "$parent" 2>/dev/null && [ -w "$parent" ]; then
    [ ! -e "$prefix" ] || [ -w "$prefix" ] || SUDO=sudo
  else
    SUDO=sudo
  fi
fi
if [ -n "$SUDO" ] && [ "$configure_only" = 0 ]; then
  sudo -n true 2>/dev/null || die "installing to $prefix needs passwordless sudo, and it is not available"
fi

# A private network namespace (loopback only) around configure, build and install.
netns() {
  unshare -rn sh -c 'u=$1; g=$2; shift 2; exec unshare -U --map-user="$u" --map-group="$g" "$@"' sh "$(id -u)" "$(id -g)" "$@"
}
isolate=()
if [ "$target" = pi-cross ]; then
  # In the cross-build image, started with --network none: the same proof, from inside.
  nics=$(sed 1,2d /proc/net/dev | cut -d: -f1 | tr -d ' ' | tr '\n' ' ')
  [ "$nics" = "lo " ] || die "pi-cross runs only where there is no network (docker run --network none, as pi/cross/cross.sh does); this has: $nics"
  say "network: none (container without network, loopback only)"
elif [ "${OPENCV_UNSHARE:-1}" != 0 ] && command -v unshare >/dev/null 2>&1 && unshare -rn true 2>/dev/null; then
  isolate=(netns)
  nics=$("${isolate[@]}" sh -c "sed 1,2d /proc/net/dev | cut -d: -f1 | tr -d ' ' | tr '\n' ' '")
  [ "$nics" = "lo " ] || die "the private network namespace has interfaces other than lo: $nics"
  say "network: none (private namespace, loopback only)"
else
  say "network: no private namespace available; the checks below are what stops a download"
fi

work=$(mktemp -d "$root/opencv-build.XXXXXX")
chmod 700 "$work"
SRC=$work/src/opencv-$VERSION
BUILD=$work/build
STAGE=$work/stage
mkdir -p "$work/src" "$BUILD/home" "$STAGE"
cleanup() {
  rc=$?
  if [ "$rc" -ne 0 ]; then
    say "FAILED (exit $rc). The build directory is kept: $work"
  elif [ "${OPENCV_KEEP_BUILD:-0}" = 1 ]; then
    say "kept $work"
  else
    chmod -R u+w "$work" 2>/dev/null || true
    rm -rf "$work"
  fi
}
trap cleanup EXIT
trap 'exit 130' INT TERM HUP
LOG=$work/build.log
say "building OpenCV $VERSION for $target; source and build in $work (log: $LOG)"
t_start=$(date +%s)

tree_digest() {   # the pins file's recipe
  (cd "$work/src" && find "opencv-$VERSION" -type f -print0 | LC_ALL=C sort -z | xargs -0 sha256sum | sha256sum | cut -d' ' -f1)
}

# --- 2. extract, verify, patch, make read-only --------------------------------------------------
bad=$(tar -tzf "$tarball" | grep -v "^opencv-$VERSION/" | grep -v "^opencv-$VERSION\$" || true)
[ -z "$bad" ] || die "the tarball has entries outside opencv-$VERSION/: $(echo "$bad" | head -3 | tr '\n' ' ')"
dots=$(tar -tzf "$tarball" | grep -E '(^|/)\.\.(/|$)' || true)
[ -z "$dots" ] || die "the tarball has a .. path"
tar -xzf "$tarball" -C "$work/src" --no-same-owner --no-same-permissions
[ -d "$SRC" ] || die "the tarball did not extract to opencv-$VERSION/"
chmod -R u+rwX,go-rwx "$work/src"
[ "$(tree_digest)" = "$UNPATCHED_TREE_DIGEST" ] || die "the extracted tree is not the reviewed one (digest $(tree_digest), want $UNPATCHED_TREE_DIGEST)"
[ "$(sha256sum "$SRC/$PATCHED_FILE" | cut -d' ' -f1)" = "$UNPATCHED_FILE_SHA256" ] || die "$PATCHED_FILE is not the reviewed unpatched file"
patch --batch -p1 --no-backup-if-mismatch -d "$SRC" < "$PATCH" >/dev/null
[ "$(sha256sum "$SRC/$PATCHED_FILE" | cut -d' ' -f1)" = "$PATCHED_FILE_SHA256" ] || die "$PATCHED_FILE after the patch has the wrong sha256 (want $PATCHED_FILE_SHA256)"
[ "$(tree_digest)" = "$PATCHED_TREE_DIGEST" ] || die "the patched tree digest is $(tree_digest), want $PATCHED_TREE_DIGEST"
chmod -R a-w "$work/src"
say "source verified and patched (tree digest $PATCHED_TREE_DIGEST); now read-only"

# --- 3. configure -------------------------------------------------------------------------------
cmake_flags=()
while IFS= read -r l; do cmake_flags+=("$l"); done < <(all_flags "$target")
cmake_flags+=("-DCMAKE_INSTALL_PREFIX=$prefix" "-DOPENCV_DOWNLOAD_PATH=$BUILD/dl-cache")
[ "$target" != pi-cross ] || cmake_flags+=("-DCMAKE_TOOLCHAIN_FILE=$here/cross/aarch64.cmake")
cenv=(env -i PATH=/usr/bin:/bin "HOME=$BUILD/home" LANG=C.UTF-8)

say "configure"
"${isolate[@]}" "${cenv[@]}" "$cmake" -S "$SRC" -B "$BUILD" -G "Unix Makefiles" "${cmake_flags[@]}" 2>&1 | tee "$LOG.configure" >>"$LOG" \
  || { tail -n 40 "$LOG.configure" >&2; die "configure failed. If ENABLE_CONFIG_VERIFICATION named a feature, turn that one feature OFF in common_flags and record it in this script's header (condition 3); never drop the verification or add a module."; }
tail -n 3 "$LOG.configure"

# --- 4. the post-configure proof (conditions 5 and 7) --------------------------------------------
fails=()
fail() { fails+=("$1"); echo "build-opencv: CHECK FAILED: $1" >&2; }

# The status block, "-- " stripped.
status=$work/configure-status.txt
sed -n '/^-- General configuration for OpenCV/,/^-- -----/p' "$LOG.configure" | sed 's/^-- \{0,1\}//' > "$status"
[ -s "$status" ] || die "no General configuration block in the configure output"
st() { sed -n "s/^ *$1: *//p" "$status" | head -n 1; }   # value of a "Key:" line, exact key

check_configure() {
  local n
  n=$(grep -c '#do_' "$BUILD/CMakeDownloadLog.txt" 2>/dev/null || true)
  [ "${n:-0}" = 0 ] || fail "CMakeDownloadLog.txt has $n '#do_' (download) lines"
  ls "$BUILD"/download_with_*.sh >/dev/null 2>&1 && fail "a download script exists in the build directory"
  if [ -d "$BUILD/dl-cache" ]; then
    other=$(find "$BUILD/dl-cache" -mindepth 1 ! -name .gitignore | head -n 3 | tr '\n' ' ')
    [ -z "$other" ] || fail "dl-cache holds more than .gitignore: $other"
  fi
  [ ! -e "$SRC/.cache" ] || fail "configure created $SRC/.cache"
  [ "$(tree_digest)" = "$PATCHED_TREE_DIGEST" ] || fail "the source tree changed (digest $(tree_digest))"

  built=$(st "To be built" | tr ' ' '\n' | grep . | sort | tr '\n' ' ')
  [ "$built" = "core features flann geometry imgproc video " ] || fail "modules to be built are '$built', not the six: core features flann geometry imgproc video"
  [ "$(st 'Parallel framework')" = pthreads ] || fail "parallel framework is '$(st 'Parallel framework')', not pthreads"
  grep -qE '^ *Eigen: +YES' "$status" || fail "Eigen is not YES"
  [ "$(st Lapack)" = "YES (Built-In libclapack)" ] || fail "Lapack is '$(st Lapack)', not the built-in libclapack"
  # Each of these must read NO when the status has the line at all.
  for k in OpenCL ITT 'Intel ITT' 'Intel IPP' HarfBuzz 'Custom HAL' Protobuf 'Use protobuf' 'Use OpenCL' 'ONNX Runtime'; do
    v=$(sed -n "s/^ *$k[^:]*: *//p" "$status" | head -n 1)
    case $v in NO|"") ;; *) fail "'$k' is '$v' in the status, must be NO" ;; esac
  done
  [ "$(st 'Built as dynamic libs?')" = NO ] || fail "the build is not static"
  if [ -f "$BUILD/custom_hal.hpp" ]; then
    ! grep -q '#include' "$BUILD/custom_hal.hpp" || fail "custom_hal.hpp has an #include (a custom HAL is on)"
  fi

  # CPU (condition 7)
  cfg=$BUILD/cv_cpu_config.h
  [ -f "$cfg" ] || fail "no cv_cpu_config.h"
  ! grep -q 'CV_CPU_DISPATCH_COMPILE_' "$cfg" || fail "cv_cpu_config.h has CV_CPU_DISPATCH_COMPILE_ lines"
  [ -z "$(st 'Dispatched code generation')" ] || fail "'Dispatched code generation' is not empty: $(st 'Dispatched code generation')"
  comp=$(sed -n 's/^#define CV_CPU_COMPILE_\([A-Z0-9_]*\) .*/\1/p' "$cfg" | sort | tr '\n' ' ')
  base=$(st Baseline | sed 's/ *(.*//' | tr ' ' '\n' | grep . | sort | tr '\n' ' ')
  if [ "$(flags_target "$target")" = pi ]; then
    [ "$(st Baseline | tr -s ' ')" = "NEON FP16" ] || fail "Baseline is '$(st Baseline)', not 'NEON FP16'"
    [ "$comp" = "FP16 NEON " ] || fail "cv_cpu_config.h has CV_CPU_COMPILE_ for '$comp', not only NEON and FP16"
  else
    [ "$(st Baseline | tr -s ' ')" = "SSE SSE2 SSE3" ] || fail "Baseline is '$(st Baseline)', not 'SSE SSE2 SSE3'"
    case " $comp " in *" AVX"*|*" FMA3 "*|*" SSE4"*|*" SSSE3 "*|*" POPCNT "*) fail "cv_cpu_config.h compiles in more than SSE3: $comp" ;; esac
  fi
  bad=$(grep -E '^CMAKE_(C|CXX)_FLAGS[A-Z_]*:' "$BUILD/CMakeCache.txt" \
    | grep -E -- '-march=native|-mcpu=native|armv8\.[1-9]|\+sve|\+dotprod|\+fp16|\+bf16|-mavx|-mfma|-msse4|-mtune=native' || true)
  [ -z "$bad" ] || fail "CMakeCache.txt has a CPU flag the review forbids: $bad"
  grep -qE '^ENABLE_(SVE|FP16|DOTPROD|BF16|AVX[0-9A-Z]*):.*=ON' "$BUILD/CMakeCache.txt" && fail "an ENABLE_SVE/FP16/DOTPROD/BF16/AVX option is ON"
  return 0
}
check_configure
if [ "${#fails[@]}" -gt 0 ]; then
  sed 's/^/  | /' "$status" >&2
  die "${#fails[@]} post-configure check(s) failed (above); not building"
fi
say "post-configure checks: ok (no downloads, source unchanged, six modules, pthreads, built-in LAPACK, Eigen, no OpenCL/ITT/IPP/protobuf/HarfBuzz/HAL, CPU as reviewed)"
if [ "$configure_only" = 1 ]; then cat "$status"; say "configure only: stopping"; exit 0; fi

# --- 5. build, stage, check ---------------------------------------------------------------------
say "build (-j$jobs)"
"${isolate[@]}" "${cenv[@]}" "$cmake" --build "$BUILD" -j "$jobs" >>"$LOG" 2>&1 \
  || { tail -n 40 "$LOG" >&2; die "build failed (log: $LOG)"; }
say "install into the staging directory"
"${isolate[@]}" "${cenv[@]}" "DESTDIR=$STAGE" "$cmake" --install "$BUILD" >>"$LOG" 2>&1 \
  || { tail -n 40 "$LOG" >&2; die "install failed (log: $LOG)"; }
staged=$STAGE$prefix
[ -f "$staged/lib/cmake/opencv5/OpenCVConfig.cmake" ] || die "no OpenCVConfig.cmake in lib/cmake/opencv5 after install"

fails=()
[ "$(tree_digest)" = "$PATCHED_TREE_DIGEST" ] || fail "the source tree changed during the build (digest $(tree_digest))"
[ ! -e "$SRC/.cache" ] || fail "the build created $SRC/.cache"
n=$(grep -c '#do_' "$BUILD/CMakeDownloadLog.txt" 2>/dev/null || true)
[ "${n:-0}" = 0 ] || fail "CMakeDownloadLog.txt has download lines after the build"
ls "$BUILD"/download_with_*.sh >/dev/null 2>&1 && fail "a download script exists after the build"

# Condition 6: no dynamic loading in what gets linked (our archives and the bundled 3rdparty ones).
libs=$(find "$staged/lib" -name '*.a' | sort)
[ -n "$libs" ] || fail "no static libraries installed"
# shellcheck disable=SC2086
dl=$($NM -A $libs 2>/dev/null | grep -E ' U (dlopen|dlsym|dlmopen|dlclose)(@.*)?$' || true)
# Traced on the first build (5.1.0, both targets' source is the same): the only hits are
# libopencv_core.a:filesystem.cpp.o, which includes utils/plugin_loader.impl.hpp, the DynamicLib class
# that loads plugins. Its callers are the parallel-backend, VA, highgui, dnn and videoio plugin
# wrappers, none of which is built with these flags (PARALLEL_ENABLE_PLUGINS=OFF, WITH_VA=OFF, the
# other modules absent), so nothing can construct a DynamicLib. That is checked here, not assumed:
# any hit outside that one object, or any undefined reference to cv::plugin::impl::DynamicLib from
# any installed archive, fails the build.
if [ -n "$dl" ]; then
  stray=$(echo "$dl" | grep -vE 'libopencv_core\.a:filesystem\.cpp\.o: +U (dlopen|dlsym|dlclose)$' || true)
  [ -z "$stray" ] || fail "undefined dlopen/dlsym outside core's filesystem.cpp.o (trace each hit to a site in the review's section 5 and show it unreachable before use): $(echo "$stray" | head -n 5 | tr '\n' ';')"
  # shellcheck disable=SC2086
  users=$($NM -A -C $libs 2>/dev/null | grep -E ' U .*cv::plugin::impl::DynamicLib' || true)
  [ -z "$users" ] || fail "an installed archive uses cv::plugin::impl::DynamicLib, so core's dlopen is reachable: $(echo "$users" | head -n 3 | tr '\n' ';')"
  [ -n "$stray$users" ] || say "dlopen/dlsym: only in core's filesystem.cpp.o (DynamicLib, the plugin loader), which nothing in the six modules calls"
fi
# And no plugin, OpenCL or VA library next to them.
plug=$(find "$staged" \( -name 'libopencv_core_parallel_*' -o -name '*OpenCL*' -o -name '*.so' -o -name '*.so.*' \) | head -n 3 | tr '\n' ' ')
[ -z "$plug" ] || fail "shared or plugin libraries were installed: $plug"
if [ "${#fails[@]}" -gt 0 ]; then die "${#fails[@]} post-build check(s) failed (above)"; fi
say "post-build checks: ok (source unchanged, no downloads, dlopen/dlsym only in the unreferenced plugin loader, no shared or plugin libraries; $(echo "$libs" | wc -l) archives)"

# --- 6. manifest, status, install ---------------------------------------------------------------
mkdir -p "$staged/rover-build"
{
  inputs "$target"
  echo "cmake=$("$cmake" --version | head -n 1)"
  echo "jobs=$jobs"
  echo "built_at=$(date -u +%Y-%m-%dT%H:%M:%SZ)"
  echo "build_seconds=$(( $(date +%s) - t_start ))"
  echo "prefix=$prefix"
} > "$staged/rover-build/manifest"
cp "$status" "$staged/rover-build/configure-status.txt"
cp "$LOG.configure" "$staged/rover-build/configure.log"
cp "$PATCH" "$staged/rover-build/"
chmod -R go-w,a+rX "$staged"

# pi-cross: the tree is written to --out, owned by whoever ran the build; the Pi's install step makes it
# root's (pi/deploy.sh, once it takes binaries). Elsewhere it goes to PREFIX, with sudo where needed.
dparent=$(dirname "$dest")
say "installing to $dest${SUDO:+ (with sudo)}"
$SUDO mkdir -p "$dparent"
$SUDO rm -rf "$dest.new" "$dest.old"
$SUDO cp -a "$staged" "$dest.new"
if [ -n "$SUDO" ]; then $SUDO chown -R root:root "$dest.new"; fi
$SUDO chmod -R go-w,a+rX "$dest.new"
[ ! -e "$dest" ] || $SUDO mv "$dest" "$dest.old"
$SUDO mv "$dest.new" "$dest"
$SUDO rm -rf "$dest.old"
say "done in $(( $(date +%s) - t_start )) s: OpenCV $VERSION at $dest${out:+ (for $prefix on the Pi)}"
sed 's/^/  /' "$dest/rover-build/manifest"
