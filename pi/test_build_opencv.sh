#!/bin/sh
# pi/build-opencv.sh's checks and fast paths, with a fake tarball (never the real one, so this takes
# a second and builds nothing): a tarball with the wrong sha256 is refused; a prefix whose manifest
# matches the inputs exits early; a manifest with other inputs does not; a tarball laid out
# differently is refused before anything is extracted into the build. OPENCV_TEST_TARBALL_SHA256
# stands in for the reviewed hash (the only use the script allows it). Nothing here needs cmake,
# root or the network, and everything lives in a scratch directory outside the repository.
set -eu
# The script needs GNU coreutils (sha256sum), GNU tar and /usr/bin/c++: the Pi and the lab server. A
# Mac has none of them, and builds nothing here (the Pi builds it).
if ! command -v sha256sum >/dev/null 2>&1 || ! tar --version 2>/dev/null | grep -q GNU || [ ! -x /usr/bin/c++ ]; then
  echo "build-opencv: SKIPPED: needs sha256sum, GNU tar and /usr/bin/c++ (a Linux machine)"
  exit 0
fi
t=$(cd "$(mktemp -d "${TMPDIR:-/tmp}/build-opencv-test.XXXXXX")" && pwd)
trap 'rm -rf "$t"' EXIT
trap 'exit 1' HUP INT TERM
script=pi/build-opencv.sh
mkdir -p "$t/fake/opencv-5.1.0" "$t/other/not-opencv"
echo "not opencv" > "$t/fake/opencv-5.1.0/CMakeLists.txt"
echo "not opencv" > "$t/other/not-opencv/CMakeLists.txt"
tar -czf "$t/fake.tar.gz" -C "$t/fake" opencv-5.1.0
tar -czf "$t/other.tar.gz" -C "$t/other" not-opencv
fake_sha=$(sha256sum "$t/fake.tar.gz" | cut -d' ' -f1)
other_sha=$(sha256sum "$t/other.tar.gz" | cut -d' ' -f1)

fail() { echo "FAIL: build-opencv: $1"; [ ! -s "$t/out" ] || sed 's/^/  output: /' "$t/out"; exit 1; }
# run [VAR=value...] -- args: the script's output into $t/out, its status into $rc.
run() { rc=0; env "$@" > "$t/out" 2>&1 || rc=$?; }
say_has() { grep -Fq -- "$1" "$t/out" || fail "$2: output lacks '$1'"; }
say_lacks() { ! grep -Fq -- "$1" "$t/out" || fail "$2: output has '$1'"; }

# 1. The real script refuses a tarball that is not the reviewed one.
run bash "$script" "$t/fake.tar.gz" "$t/prefix/opencv" host
[ "$rc" = 1 ] || fail "wrong sha256: exit $rc, wanted 1"
say_has "Refusing to build it" "wrong sha256"
say_has "638c1dae7e37e45afea21aa217dc667ad7cf57acc66cdf652c074f1e0e5ad6d2" "wrong sha256"
[ ! -e "$t/prefix" ] || fail "wrong sha256: something was created at the prefix"

# 2. A missing tarball, a relative prefix, a bad target, no arguments.
run bash "$script" "$t/nothing.tar.gz" "$t/prefix/opencv" host
[ "$rc" = 1 ] || fail "missing tarball: exit $rc, wanted 1"
run bash "$script" "$t/fake.tar.gz" prefix/opencv host
[ "$rc" = 1 ] || fail "relative prefix: exit $rc, wanted 1"
run bash "$script" "$t/fake.tar.gz" "$t/prefix/opencv" laptop
[ "$rc" = 64 ] || fail "bad target: exit $rc, wanted 64"
run bash "$script"
[ "$rc" = 64 ] || fail "no arguments: exit $rc, wanted 64"

# 3. The prefix keys: stable, and different per target.
k1=$(bash "$script" --print-key host); k2=$(bash "$script" --print-key host); kp=$(bash "$script" --print-key pi); k_cross=$(bash "$script" --print-key pi-cross)
[ "$k1" = "$k2" ] || fail "--print-key is not stable"
[ "$k1" != "$kp" ] || fail "--print-key is the same for host and pi"
case $k1 in 5.1.0-*-host) ;; *) fail "--print-key host: $k1" ;; esac
case $kp in 5.1.0-*-pi) ;; *) fail "--print-key pi: $kp" ;; esac

# 4. A manifest that matches exits early, before touching anything else.
p=$t/prefix/opencv
mkdir -p "$p/lib/cmake/opencv5" "$p/rover-build"
: > "$p/lib/cmake/opencv5/OpenCVConfig.cmake"
{ OPENCV_TEST_TARBALL_SHA256=$fake_sha bash "$script" --inputs host; echo "built_at=2026-01-01T00:00:00Z"; } > "$p/rover-build/manifest"
run OPENCV_TEST_TARBALL_SHA256="$fake_sha" bash "$script" "$t/fake.tar.gz" "$p" host
[ "$rc" = 0 ] || fail "matching manifest: exit $rc, wanted 0"
say_has "already built" "matching manifest"
say_lacks "building OpenCV" "matching manifest"
# 5. A manifest for another target, flags, tarball or compiler does not: it goes on to rebuild (and the
# fake tree then fails the digest check, which is what stops it here).
cp "$p/rover-build/manifest" "$t/manifest.good"
for edit in 's/^target=host/target=pi/' 's/^flags_sha256=.*/flags_sha256=0/' 's/^tarball_sha256=.*/tarball_sha256=0/' 's/^compiler=.*/compiler=other/'; do
  sed "$edit" "$t/manifest.good" > "$p/rover-build/manifest"
  cmp -s "$t/manifest.good" "$p/rover-build/manifest" && fail "the edit $edit changed nothing"
  run OPENCV_TEST_TARBALL_SHA256="$fake_sha" OPENCV_BUILD_ROOT="$t/build" OPENCV_UNSHARE=0 CMAKE=/bin/true bash "$script" "$t/fake.tar.gz" "$p" host
  say_lacks "already built" "manifest edited by $edit"
  [ "$rc" != 0 ] || fail "manifest edited by $edit: a fake tarball built"
done
cp "$t/manifest.good" "$p/rover-build/manifest"

# 6. No OpenCVConfig.cmake: the manifest alone is not a build.
rm "$p/lib/cmake/opencv5/OpenCVConfig.cmake"
run OPENCV_TEST_TARBALL_SHA256="$fake_sha" OPENCV_BUILD_ROOT="$t/build" OPENCV_UNSHARE=0 CMAKE=/bin/true bash "$script" "$t/fake.tar.gz" "$p" host
say_lacks "already built" "no config file"

# 7. A tarball laid out differently is refused (the reviewed one has only opencv-5.1.0/).
run OPENCV_TEST_TARBALL_SHA256="$other_sha" OPENCV_BUILD_ROOT="$t/build" OPENCV_UNSHARE=0 CMAKE=/bin/true bash "$script" "$t/other.tar.gz" "$t/prefix/fresh" host
[ "$rc" != 0 ] || fail "a tarball with another top directory was accepted"
say_has "outside opencv-5.1.0/" "other layout"

# 8. A fake opencv-5.1.0 is refused by the tree digest, not built.
run OPENCV_TEST_TARBALL_SHA256="$fake_sha" OPENCV_BUILD_ROOT="$t/build" OPENCV_UNSHARE=0 CMAKE=/bin/true bash "$script" "$t/fake.tar.gz" "$t/prefix/fresh" host
[ "$rc" != 0 ] || fail "a fake tree was accepted"
say_has "not the reviewed one" "fake tree"
[ ! -e "$t/prefix/fresh" ] || fail "a refused build left a prefix"

# 9. pi-cross (#56): the Pi's flags, so the Pi's flags hash, under its own key; --out is required for it
# and only for it; the reviewed-tarball check comes first and writes nothing to --out.
[ "${kp%-pi}" = "${k_cross%-pi-cross}" ] || fail "pi-cross has another flags hash than pi: $k_cross vs $kp"
case $k_cross in 5.1.0-*-pi-cross) ;; *) fail "--print-key pi-cross: $k_cross" ;; esac
run bash "$script" "$t/fake.tar.gz" /opt/rover/opencv-5.1.0 pi-cross
[ "$rc" = 64 ] || fail "pi-cross without --out: exit $rc, wanted 64"
run bash "$script" --out "$t/cross/opencv" "$t/fake.tar.gz" "$t/prefix/opencv" host
[ "$rc" = 64 ] || fail "--out with host: exit $rc, wanted 64"
run bash "$script" --out cross/opencv "$t/fake.tar.gz" /opt/rover/opencv-5.1.0 pi-cross
[ "$rc" = 1 ] || fail "a relative --out: exit $rc, wanted 1"
run bash "$script" --out "$t/cross/opencv" "$t/fake.tar.gz" /opt/rover/opencv-5.1.0 pi-cross
[ "$rc" = 1 ] || fail "pi-cross, wrong sha256: exit $rc, wanted 1"
say_has "Refusing to build it" "pi-cross, wrong sha256"
[ ! -e "$t/cross" ] || fail "pi-cross, wrong sha256: something was created at --out"

echo "build-opencv: ok"
