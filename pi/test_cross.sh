#!/bin/sh
# The cross-build's logic that needs no Docker (rover-bot#56): the install-plan check, the manifest
# writer, the ELF checks (with a stand-in readelf), cross.sh's argument handling and the docker
# commands it would run (CROSS_DRY_RUN=1: nothing runs, nothing is downloaded), and the pins: the
# base image by digest, every package at an exact version and in the plan, nothing in the Dockerfile
# that fetches code. Whatever needs the image (the compilers, the build of the programs) is not here.
# Everything lives in a scratch directory under build/test.
set -eu
LC_ALL=C; export LC_ALL
if ! command -v sha256sum >/dev/null 2>&1 || ! date -u -d @0 >/dev/null 2>&1; then
  echo "cross: SKIPPED: needs sha256sum and GNU date (a Linux machine)"
  exit 0
fi
mkdir -p build/test
t=$(cd "$(mktemp -d build/test/cross.XXXXXX)" && pwd)
trap 'rm -rf "$t"' EXIT
trap 'exit 1' HUP INT TERM
d=pi/cross

fail() { echo "FAIL: cross: $1"; [ ! -s "$t/out" ] || sed 's/^/  output: /' "$t/out"; exit 1; }
# run CMD...: the output into $t/out, the exit status into $rc.
run() { rc=0; "$@" > "$t/out" 2>&1 || rc=$?; }
expect_rc() { [ "$rc" = "$1" ] || fail "$2: exit $rc, wanted $1"; }
has() { grep -Fq -- "$1" "$t/out" || fail "$2: output lacks '$1'"; }
lacks() { ! grep -Fq -- "$1" "$t/out" || fail "$2: output has '$1'"; }

# --- 1. check-plan.sh -----------------------------------------------------------------------------
cat > "$t/plan" <<'EOS'
# a comment
cmake=3.31.6-2
libc6:arm64=2.41-12+deb13u5
libprotobuf32t64=3.21.12-11+deb13u1
libprotobuf32t64:arm64=3.21.12-11+deb13u1
libstdc++6:arm64=14.2.0-19
EOS
cat > "$t/sim.ok" <<'EOS'
Reading package lists...
Inst cmake (3.31.6-2 Debian:13.8/stable [amd64])
Inst libc6:arm64 (2.41-12+deb13u5 Debian:13.8/stable [arm64])
Inst libprotobuf32t64 [3.21.12-10] (3.21.12-11+deb13u1 Debian:13.8/stable [amd64])
Conf cmake (3.31.6-2 Debian:13.8/stable [amd64])
EOS
run sh $d/check-plan.sh sim "$t/sim.ok" "$t/plan"
expect_rc 0 "plan: a subset, with an upgrade line"
has "all in the reviewed plan" "plan: ok"
cp "$t/sim.ok" "$t/sim.extra"; echo "Inst curl (8.14.1-2 Debian:13.8/stable [amd64])" >> "$t/sim.extra"
run sh $d/check-plan.sh sim "$t/sim.extra" "$t/plan"
expect_rc 1 "plan: a package that is not in it"
has "curl=8.14.1-2" "plan: extra named"
sed 's/3.31.6-2/3.31.6-3/' "$t/sim.ok" > "$t/sim.ver"
run sh $d/check-plan.sh sim "$t/sim.ver" "$t/plan"
expect_rc 1 "plan: another version"
printf 'Reading package lists...\n' > "$t/sim.none"
run sh $d/check-plan.sh sim "$t/sim.none" "$t/plan"
expect_rc 1 "plan: an empty simulation"
run sh $d/check-plan.sh sim "$t/sim.ok"
expect_rc 64 "plan: missing argument"
run sh $d/check-plan.sh bogus
expect_rc 64 "plan: bad mode"
printf 'cmake:amd64=3.31.6-2\nlibc6:arm64=2.41-12+deb13u5\nlibprotobuf32t64:amd64=3.21.12-11+deb13u1\nlibprotobuf32t64:arm64=3.21.12-11+deb13u1\nlibstdc++6:arm64=14.2.0-19\nbash:amd64=5.2\n' > "$t/inst.ok"
run sh -c "sh $d/check-plan.sh installed '$t/plan' < '$t/inst.ok'"
expect_rc 0 "plan: installed, with the architectures dpkg prints"
grep -v cmake "$t/inst.ok" > "$t/inst.short"
run sh -c "sh $d/check-plan.sh installed '$t/plan' < '$t/inst.short'"
expect_rc 1 "plan: a planned package missing"
has "cmake=3.31.6-2" "plan: missing named"

# --- 2. manifest.sh -------------------------------------------------------------------------------
c1=0123456789abcdef0123456789abcdef01234567
c2=fedcba9876543210fedcba9876543210fedcba98
mkdir "$t/o"
printf 'rover' > "$t/o/rover"; printf 'roverd bytes' > "$t/o/roverd"
run env ROVER_COMMIT=$c1 RC_COMMIT=$c2 ROVER_DIRTY=1 CROSS_IMAGE=rover-cross:abc SOURCE_DATE_EPOCH=0 sh $d/manifest.sh "$t/o" rover roverd
expect_rc 0 "manifest: written"
[ -f "$t/o/manifest" ] || fail "manifest: no file"
grep -qx "rover_commit=$c1" "$t/o/manifest" || fail "manifest: rover_commit"
grep -qx "rover_dirty=1" "$t/o/manifest" || fail "manifest: rover_dirty"
grep -qx "robo_control_commit=$c2" "$t/o/manifest" || fail "manifest: robo_control_commit"
grep -qx "robo_control_dirty=0" "$t/o/manifest" || fail "manifest: robo_control_dirty default"
grep -qx "image=rover-cross:abc" "$t/o/manifest" || fail "manifest: image"
grep -qx "built_at=1970-01-01T00:00:00Z" "$t/o/manifest" || fail "manifest: SOURCE_DATE_EPOCH"
want=$(printf 'rover' | sha256sum | cut -d' ' -f1)
grep -qx "file=rover sha256=$want size=5" "$t/o/manifest" || fail "manifest: the rover line"
grep -q '^file=roverd sha256=[0-9a-f]\{64\} size=12$' "$t/o/manifest" || fail "manifest: the roverd line"
has "rover 0123456-dirty" "manifest: summary"
ls "$t/o" | grep -q manifest.tmp && fail "manifest: a temporary file was left"
rm -f "$t/o/manifest"
run env ROVER_COMMIT=nothex RC_COMMIT=$c2 sh $d/manifest.sh "$t/o" rover
expect_rc 1 "manifest: a bad commit"
run env ROVER_COMMIT=$c1 sh $d/manifest.sh "$t/o" rover
expect_rc 1 "manifest: no robo-control commit"
run env ROVER_COMMIT=$c1 RC_COMMIT=$c2 ROVER_DIRTY=2 sh $d/manifest.sh "$t/o" rover
expect_rc 1 "manifest: a bad dirty flag"
run env ROVER_COMMIT=$c1 RC_COMMIT=$c2 sh $d/manifest.sh "$t/o" nothing
expect_rc 1 "manifest: a file that is not there"
run env ROVER_COMMIT=$c1 RC_COMMIT=$c2 sh $d/manifest.sh "$t/o" ../o/rover
expect_rc 1 "manifest: a path that climbs"
run env ROVER_COMMIT=$c1 RC_COMMIT=$c2 CROSS_IMAGE="$(printf 'a\nb')" sh $d/manifest.sh "$t/o" rover
expect_rc 1 "manifest: a multi-line value"
[ ! -e "$t/o/manifest" ] || fail "manifest: a failed run left a manifest"
run sh $d/manifest.sh "$t/o"
expect_rc 64 "manifest: no files"

# --- 3. check-binaries.sh, with a readelf that answers from files -----------------------------------
mkdir "$t/fake" "$t/lists"
cat > "$t/fake/readelf" <<'EOS'
#!/bin/sh
# Stand-in: the answer for FILE comes from FILE.h (-h), FILE.d (-d) and FILE.s (--dyn-syms).
for a; do f=$a; done
case $1 in
  -h) cat "$f.h" ;;
  -d) cat "$f.d" ;;
  --dyn-syms) cat "$f.s" ;;
esac
EOS
chmod +x "$t/fake/readelf"
cp $d/allowed-needed.txt $d/pi-abi.txt "$t/lists/"
elf() {   # elf NAME MACHINE "NEEDED..." "SYMBOLS..."
  printf '  Class:                             ELF64\n  Machine:                           %s\n' "$2" > "$t/fake/$1.h"
  : > "$t/fake/$1.d"
  for n in $3; do printf ' 0x0000000000000001 (NEEDED)             Shared library: [%s]\n' "$n" >> "$t/fake/$1.d"; done
  : > "$t/fake/$1.s"
  for s in $4; do printf '     1: 0000000000000000     0 FUNC    GLOBAL DEFAULT  UND %s\n' "$s" >> "$t/fake/$1.s"; done
  : > "$t/fake/$1"
}
chk() { run env READELF="$t/fake/readelf" CROSS_DIR="$t/lists" sh $d/check-binaries.sh "$@"; }
elf good AArch64 "libc.so.6 libstdc++.so.6 libprotobuf.so.32" "memcpy@GLIBC_2.17 exit@GLIBC_2.41 _ZSt@GLIBCXX_3.4.33 __cxa@CXXABI_1.3.15"
chk "$t/fake/good"
expect_rc 0 "elf: a good one"
elf x86 "Advanced_Micro_Devices_X86-64" "libc.so.6" "memcpy@GLIBC_2.17"
chk "$t/fake/x86"
expect_rc 1 "elf: the wrong machine"
has "not an AArch64" "elf: machine"
elf lib AArch64 "libc.so.6 libgfortran.so.5" "memcpy@GLIBC_2.17"
chk "$t/fake/lib"
expect_rc 1 "elf: a library the Pi lacks"
has "libgfortran.so.5" "elf: library named"
elf newc AArch64 "libc.so.6" "memcpy@GLIBC_2.42"
chk "$t/fake/newc"
expect_rc 1 "elf: a newer glibc symbol"
has "GLIBC_2.42" "elf: glibc named"
elf newcxx AArch64 "libc.so.6" "x@GLIBCXX_3.4.34"
chk "$t/fake/newcxx"
expect_rc 1 "elf: a newer libstdc++ symbol"
elf tenvs2 AArch64 "libc.so.6" "x@GLIBC_2.9 y@GLIBC_2.100"
chk "$t/fake/tenvs2"
expect_rc 1 "elf: versions compare as numbers (2.100 is newer than 2.41)"
elf rp AArch64 "libc.so.6" "memcpy@GLIBC_2.17"
printf ' 0x000000000000001d (RUNPATH)            Library runpath: [/work/zenoh-root/usr/lib]\n' >> "$t/fake/rp.d"
chk "$t/fake/rp"
expect_rc 1 "elf: a RUNPATH"
chk "$t/fake/nothing"
expect_rc 1 "elf: a missing file"
run sh $d/check-binaries.sh
expect_rc 64 "elf: no arguments"

# --- 4. cross.sh: arguments, and the docker commands it would run ---------------------------------------
run sh $d/cross.sh
expect_rc 64 "cross: no arguments"
run sh $d/cross.sh bogus
expect_rc 64 "cross: an unknown command"
run sh $d/cross.sh build extra
expect_rc 64 "cross: a stray argument"
run sh $d/cross.sh tag
expect_rc 0 "cross: tag"
grep -Eq '^rover-cross:[0-9a-f]{12}$' "$t/out" || fail "cross: the tag is not rover-cross:<12 hex>"
tag=$(cat "$t/out")
run sh $d/cross.sh tag
[ "$(cat "$t/out")" = "$tag" ] || fail "cross: the tag is not stable"

run env CROSS_DRY_RUN=1 sh $d/cross.sh image
expect_rc 0 "cross: image (dry run)"
has "docker build" "cross: image"
has "-t $tag" "cross: image tag"
has "-f $PWD/$d/Dockerfile" "cross: image Dockerfile"

# A fake zenoh release and robo-control checkout.
mkdir -p "$t/dl" "$t/rc/core" "$t/rc/schemas"
: > "$t/rc/core/CMakeLists.txt"; : > "$t/rc/schemas/robo_v1.proto"
git init -q "$t/rc" && git -C "$t/rc" add -A && git -C "$t/rc" -c user.name=t -c user.email=t@t commit -q -m t
printf 'zip a' > "$t/dl/a.zip"; printf 'zip b' > "$t/dl/b.zip"
sa=$(sha256sum "$t/dl/a.zip" | cut -d' ' -f1); sb=$(sha256sum "$t/dl/b.zip" | cut -d' ' -f1)
printf '# pins\n%s  a.zip  https://github.com/eclipse-zenoh/x/a.zip\n%s  b.zip  https://github.com/eclipse-zenoh/x/b.zip\n' "$sa" "$sb" > "$t/pins"
cenv="CROSS_DRY_RUN=1 CROSS_OUT=$t/out-dir CROSS_WORK=$t/work CROSS_DL=$t/dl CROSS_ZENOH_PINS=$t/pins ROBO_CONTROL_DIR=$t/rc JOBS=3"
run env $cenv sh $d/cross.sh build
expect_rc 0 "cross: build (dry run)"
for want in "docker run --rm --network none" "--cap-drop ALL" "--security-opt no-new-privileges" "--read-only" \
            "--user $(id -u):$(id -g)" ":/src:ro" "$t/rc/core:/rc/core:ro" "$t/rc/schemas:/rc/schemas:ro" "$t/dl:/dl:ro" \
            "$t/out-dir:/out" "$t/work:/work" "-e JOBS=3" "-e ROVER_COMMIT=$(git rev-parse HEAD)" "-e RC_COMMIT=$(git -C "$t/rc" rev-parse HEAD)" \
            "-e RC_DIRTY=0" "$tag sh /src/pi/cross/inside-build.sh"; do
  has "$want" "cross: build command"
done
lacks "--network host" "cross: build command"
lacks "--privileged" "cross: build command"
lacks ":/src:rw" "cross: build command"
# The zenoh zips are checked before anything runs: a wrong one, a missing one.
printf 'zip a, changed' > "$t/dl/a.zip"
run env $cenv sh $d/cross.sh build
expect_rc 1 "cross: a zenoh file with the wrong sha256"
has "does not have the pinned sha256" "cross: wrong zenoh sha256"
rm -f "$t/dl/a.zip"
run env $cenv sh $d/cross.sh build
expect_rc 1 "cross: a missing zenoh file"
has "make cross-fetch" "cross: missing zenoh file"
mv "$t/rc/core/CMakeLists.txt" "$t/rc/core/CMakeLists.off"
run env $cenv sh $d/cross.sh build
expect_rc 1 "cross: no robo-control checkout"
mv "$t/rc/core/CMakeLists.off" "$t/rc/core/CMakeLists.txt"

printf 'x' > "$t/ocv.tar.gz"
run env $cenv OPENCV_TARBALL="$t/ocv.tar.gz" sh $d/cross.sh opencv
expect_rc 0 "cross: opencv (dry run)"
has "docker run --rm --network none" "cross: opencv"
has "$t/ocv.tar.gz:/dl/opencv-5.1.0.tar.gz:ro" "cross: opencv tarball mount"
has "bash /src/pi/build-opencv.sh -j 3 --out /out/opencv-5.1.0 /dl/opencv-5.1.0.tar.gz /opt/rover/opencv-5.1.0 pi-cross" "cross: opencv command"
run env $cenv OPENCV_TARBALL="$t/nothing.tar.gz" sh $d/cross.sh opencv
expect_rc 1 "cross: opencv without a tarball"

# fetch-zenoh: only from the zenoh organisation, only https, to the dl directory, then the sha256.
rm -rf "$t/dl"
run env $cenv sh $d/cross.sh fetch-zenoh
expect_rc 0 "cross: fetch-zenoh (dry run)"
has "curl --proto =https --tlsv1.2 -fsSL" "cross: fetch-zenoh curl"
has "https://github.com/eclipse-zenoh/x/a.zip" "cross: fetch-zenoh URL"
printf '%s  a.zip  https://example.com/a.zip\n' "$sa" > "$t/pins.bad"
run env $cenv CROSS_ZENOH_PINS="$t/pins.bad" sh $d/cross.sh fetch-zenoh
expect_rc 1 "cross: fetch-zenoh from another host"
has "outside github.com/eclipse-zenoh" "cross: fetch-zenoh host"

# --- 5. the pins -----------------------------------------------------------------------------------
grep -Eq '^FROM docker\.io/library/debian@sha256:[0-9a-f]{64}$' $d/Dockerfile || fail "pins: the base image is not pinned by digest"
[ "$(grep -c '^FROM ' $d/Dockerfile)" = 1 ] || fail "pins: more than one FROM"
grep -v '^[[:space:]]*#' $d/Dockerfile > "$t/Dockerfile.code"
! grep -Eq '(^|[^a-z-])(curl|wget|pip3?|npm|cargo|rustup|git clone)([^a-z-]|$)' "$t/Dockerfile.code" || fail "pins: the Dockerfile fetches code (curl, wget, pip...)"
! grep -Eq '\| *(ba)?sh' "$t/Dockerfile.code" || fail "pins: the Dockerfile pipes into a shell"
grep -v '^[[:space:]]*#' $d/snapshot.sources > "$t/sources.code"
! grep -Eqi 'allow-unauthenticated|AllowUnauthenticated|trusted=yes|AllowInsecure[A-Za-z]* *\\*"?true|apt-key|force-yes' "$t/Dockerfile.code" "$t/sources.code" || fail "pins: signature checking is weakened"
grep -q 'AllowInsecureRepositories "false"' $d/Dockerfile || fail "pins: apt signature checking is not stated"
! grep -Eq '^URIs:.*(deb\.debian\.org|security\.debian\.org)' $d/snapshot.sources || fail "pins: a live archive, not a snapshot, is a source"
[ "$(grep -c '^URIs: http://snapshot.debian.org/archive/debian\(-security\)\?/[0-9]\{8\}T[0-9]\{6\}Z/$' $d/snapshot.sources)" = 2 ] || fail "pins: the sources are not two dated snapshots"
[ "$(grep -c '^Signed-By: ' $d/snapshot.sources)" = 2 ] || fail "pins: a source without Signed-By"
grep -Fq 'USER builder' $d/Dockerfile || fail "pins: no unprivileged build user"
bad=$(grep -Ev '^[a-z0-9][a-z0-9+.-]*(:arm64)?=[0-9A-Za-z.+~:-]+$' $d/packages.txt || true)
[ -z "$bad" ] || fail "pins: a package in packages.txt without an exact version: $bad"
bad=$(grep -Ev '^[a-z0-9][a-z0-9+.-]*(:arm64)?=[0-9A-Za-z.+~:-]+$' $d/install-plan.txt || true)
[ -z "$bad" ] || fail "pins: a line of install-plan.txt without an exact version: $bad"
[ -z "$(sort $d/install-plan.txt | uniq -d)" ] || fail "pins: duplicate lines in install-plan.txt"
[ "$(LC_ALL=C sort $d/install-plan.txt)" = "$(cat $d/install-plan.txt)" ] || fail "pins: install-plan.txt is not sorted"
LC_ALL=C sort -u $d/install-plan.txt > "$t/plan.sorted"
missing=$(LC_ALL=C sort $d/packages.txt | comm -23 - "$t/plan.sorted" || true)
[ -z "$missing" ] || fail "pins: a package of packages.txt is not in install-plan.txt at that version: $missing"
# zenoh: the pins are sha256s of https URLs in the zenoh organisation.
bad=$(grep -Ev '^[[:space:]]*(#|$)' $d/zenoh.pins | grep -Ev '^[0-9a-f]{64}  [A-Za-z0-9._-]+  https://github\.com/eclipse-zenoh/[A-Za-z0-9._/-]+$' || true)
[ -z "$bad" ] || fail "pins: a zenoh pin that is not 'sha256  name  https://github.com/eclipse-zenoh/...': $bad"

echo "cross: ok"
