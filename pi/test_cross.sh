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
Inst libprotobuf32t64:arm64 (3.21.12-11+deb13u1 Debian:13.8/stable [arm64])
Inst libstdc++6:arm64 (14.2.0-19 Debian:13.8/stable [arm64])
Conf cmake (3.31.6-2 Debian:13.8/stable [amd64])
EOS
run sh $d/check-plan.sh sim "$t/sim.ok" "$t/plan"
expect_rc 0 "plan: exactly the plan, with an upgrade line"
has "exactly the reviewed plan" "plan: ok"
grep -v 'Inst libstdc' "$t/sim.ok" > "$t/sim.short"
run sh $d/check-plan.sh sim "$t/sim.short" "$t/plan"
expect_rc 1 "plan: a package of the plan that apt would not install"
has "libstdc++6:arm64=14.2.0-19" "plan: short named"
cp "$t/sim.ok" "$t/sim.remv"; echo "Remv bash [5.2-1]" >> "$t/sim.remv"
run sh $d/check-plan.sh sim "$t/sim.remv" "$t/plan"
expect_rc 1 "plan: a Remv line"
has "remove" "plan: Remv named"
cp "$t/sim.ok" "$t/sim.odd"; echo "Inst weird-line-without-version" >> "$t/sim.odd"
run sh $d/check-plan.sh sim "$t/sim.odd" "$t/plan"
expect_rc 1 "plan: an Inst line that does not parse"
has "could not be parsed" "plan: unparsed named"
cp "$t/sim.ok" "$t/sim.dup"; echo "Inst cmake (3.31.6-2 Debian:13.8/stable [amd64])" >> "$t/sim.dup"
run sh $d/check-plan.sh sim "$t/sim.dup" "$t/plan"
expect_rc 1 "plan: a repeated Inst line"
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
# Stand-in: the answer for FILE comes from FILE.h (-h), FILE.l (-l), FILE.d (-d) and FILE.v (-V).
for a; do f=$a; done
case $1 in
  -h) cat "$f.h" ;;
  -l) cat "$f.l" ;;
  -d) cat "$f.d" ;;
  -V) cat "$f.v" ;;
esac
EOS
chmod +x "$t/fake/readelf"
cp $d/allowed-needed.txt $d/pi-abi.txt "$t/lists/"
mkdir "$t/lists/pi-verdef"; cp $d/pi-verdef/*.verdef.txt "$t/lists/pi-verdef/"
elf() {   # elf NAME MACHINE "NEEDED..." "SYMBOL@VERSION..." (only the version is looked at)
  printf '  Class:                             ELF64\n  Machine:                           %s\n' "$2" > "$t/fake/$1.h"
  printf 'Program Headers:\n  Type           Offset   VirtAddr           PhysAddr           FileSiz  MemSiz   Flg Align\n  INTERP         0x000238 0x0000000000000238 0x0000000000000238 0x00001b 0x00001b R   0x1\n      [Requesting program interpreter: /lib/ld-linux-aarch64.so.1]\n  GNU_STACK      0x000000 0x0000000000000000 0x0000000000000000 0x000000 0x000000 RW  0x10\n' > "$t/fake/$1.l"
  : > "$t/fake/$1.d"
  for n in $3; do printf ' 0x0000000000000001 (NEEDED)             Shared library: [%s]\n' "$n" >> "$t/fake/$1.d"; done
  printf "Version symbols section '.gnu.version' contains 2 entries:\n\nVersion needs section '.gnu.version_r' contains 1 entry:\n Addr: 0x0000000000000500  Offset: 0x000500  Link: 6 (.dynstr)\n" > "$t/fake/$1.v"
  for s in $4; do
    v=${s#*@}
    case $v in GLIBCXX_*|CXXABI_*) lib=libstdc++.so.6 ;; *) lib=libc.so.6 ;; esac
    printf '  000000: Version: 1  File: %s  Cnt: 1\n  0x0010:   Name: %s  Flags: none  Version: 3\n' "$lib" "$v" >> "$t/fake/$1.v"
  done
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
elf undef AArch64 "libc.so.6" "x@GLIBC_2.17 y@GLIBC_2.37"
chk "$t/fake/undef"
expect_rc 1 "elf: a version below the ceiling that the Pi's libc does not define (GLIBC_2.37)"
has "does not define" "elf: undefined version named"
elf bad1 Advanced_Micro_Devices_X86-64 "libc.so.6" "memcpy@GLIBC_2.17"
chk "$t/fake/bad1" "$t/fake/good" "$t/fake/undef"
expect_rc 1 "elf: several files, two failing"
has "bad1" "elf: first failure named"
has "undef" "elf: a failure after a passing file is still reported"
has "2 of 3 file(s) failed" "elf: the count of failures"
elf nolib AArch64 "libc.so.6" "x@GLIBC_2.17"
sed 's/libc.so.6  Cnt/libfoo.so.1  Cnt/' "$t/fake/nolib.v" > "$t/fake/nolib.v.new"; mv "$t/fake/nolib.v.new" "$t/fake/nolib.v"
chk "$t/fake/nolib"
expect_rc 1 "elf: a needed library with no Pi version definitions"
has "no Pi version definitions" "elf: fixture named"
elf priv AArch64 "libc.so.6" "x@GLIBC_2.17 y@GLIBC_PRIVATE"
chk "$t/fake/priv"
expect_rc 1 "elf: GLIBC_PRIVATE"
has "GLIBC_PRIVATE" "elf: private named"
elf interp AArch64 "libc.so.6" "x@GLIBC_2.17"
sed 's|/lib/ld-linux-aarch64.so.1|/lib/ld-musl-aarch64.so.1|' "$t/fake/interp.l" > "$t/fake/interp.l.new"; mv "$t/fake/interp.l.new" "$t/fake/interp.l"
chk "$t/fake/interp"
expect_rc 1 "elf: another program interpreter"
has "ld-musl" "elf: interpreter named"
elf stack AArch64 "libc.so.6" "x@GLIBC_2.17"
sed 's/ RW  0x10/ RWE 0x10/' "$t/fake/stack.l" > "$t/fake/stack.l.new"; mv "$t/fake/stack.l.new" "$t/fake/stack.l"
chk "$t/fake/stack"
expect_rc 1 "elf: an executable stack"
elf nostack AArch64 "libc.so.6" "x@GLIBC_2.17"
grep -v GNU_STACK "$t/fake/nostack.l" > "$t/fake/nostack.l.new"; mv "$t/fake/nostack.l.new" "$t/fake/nostack.l"
chk "$t/fake/nostack"
expect_rc 1 "elf: no GNU_STACK header"
elf textrel AArch64 "libc.so.6" "x@GLIBC_2.17"
printf ' 0x0000000000000016 (TEXTREL)            0x0\n' >> "$t/fake/textrel.d"
chk "$t/fake/textrel"
expect_rc 1 "elf: TEXTREL"
elf link AArch64 "libc.so.6" "x@GLIBC_2.17"
ln -s good "$t/fake/linked"
chk "$t/fake/linked"
expect_rc 1 "elf: a symlink"
has "symlink" "elf: symlink named"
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
has "--builder default" "cross: image builder (condition 9)"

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
has "-e CROSS_IMAGE=$tag sha256:" "cross: the image id goes into the manifest (condition 8)"
lacks "built-against" "cross: libzenohc is not shipped"
lacks "--network host" "cross: build command"
lacks "--privileged" "cross: build command"
lacks ":/src:rw" "cross: build command"
# Nothing under the output directory may be a symlink (condition 8).
ln -s /etc/passwd "$t/out-dir/evil"
run env $cenv sh $d/cross.sh build
expect_rc 1 "cross: a symlink in the output directory"
has "symlink" "cross: symlink named"
rm -f "$t/out-dir/evil"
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
# Review conditions 2, 3 and 5: the reviewed 92-line plan, the three InRelease hashes the build checks, the Pi's libzenohc.so.
[ "$(wc -l < $d/install-plan.txt | tr -d ' ')" = 92 ] || fail "pins: install-plan.txt is not the reviewed 92 lines"
[ "$(LC_ALL=C sort $d/index-pins.txt | cut -c1-64 | tr '\n' ' ')" = "35bffe866a585bed8be2c801e5b84a84dedb7e8a9d87c37aef7f2f001dafcab1 417b4600953dd0cdcdce61867657c4016dc41158dcb9e28aa0f4891e14be4595 bfacad4ca61899ce20d4a0d439f29339f66541561b67506364efb88e27dee870 " ] || fail "pins: index-pins.txt is not the three reviewed InRelease hashes"
[ "$(grep -c '_InRelease$' $d/index-pins.txt)" = 3 ] || fail "pins: index-pins.txt names other than three InRelease files"
grep -Fq 'sha256sum -c "$d/index-pins.txt"' "$t/Dockerfile.code" || fail "pins: the Dockerfile does not check the InRelease hashes"
grep -Fq 'check-install.sh" compare' "$t/Dockerfile.code" || fail "pins: the Dockerfile does not check for new setuid/cron/systemd files"
grep -Fq 'maintscripts.sha256' "$t/Dockerfile.code" || fail "pins: the Dockerfile does not record the maintainer scripts"
grep -Ev '^[[:space:]]*(#|$)' $d/image.pin > "$t/image.pin.code"
grep -Eq '^image sha256:[0-9a-f]{64}$' "$t/image.pin.code" || fail "pins: image.pin has no 'image sha256:ID' line"
[ "$(grep -Ec '^(plan|all) [0-9a-f]{64} [0-9]+$' "$t/image.pin.code")" = 2 ] || fail "pins: image.pin lacks a 'plan HASH COUNT' or an 'all HASH COUNT' line"
run env CROSS_DRY_RUN=1 sh $d/cross.sh verify
expect_rc 0 "cross: verify under a dry run"
has "maintscripts.sha256 is" "cross: verify names the reviewed hash"
run env CROSS_DRY_RUN=1 sh $d/cross.sh verify extra
expect_rc 64 "cross: verify takes no arguments"
grep -Fq '16792256  33d9deb105caa7352fa84722720f5ec1859fe1ed4300da6d30ee2699b8bd02f1  usr/lib/libzenohc.so' $d/zenoh-lib.pins || fail "pins: zenoh-lib.pins is not the Pi's libzenohc.so"
grep -q 'toolchain_sha256)=' pi/build-opencv.sh || fail "pins: the OpenCV fast path ignores toolchain_sha256 (condition 10)"
grep -q 'cat Dockerfile.*index-pins.txt.*check-install.sh' $d/cross.sh || fail "pins: the image tag does not hash index-pins.txt and check-install.sh"

# --- 6. check-install.sh, on a made-up root -----------------------------------------------------------
r=$t/root
mkdir -p "$r/etc/cron.d" "$r/usr/bin" "$r/var/lib/dpkg/info"
: > "$r/usr/bin/su"; chmod 4755 "$r/usr/bin/su"
: > "$r/etc/cron.d/base"
export ROOT=$r
sh $d/check-install.sh record "$t/base" > "$t/out" 2>&1 || fail "install: record"
run sh $d/check-install.sh compare "$t/base"
expect_rc 0 "install: nothing added"
: > "$r/usr/bin/newtool"; chmod 755 "$r/usr/bin/newtool"
run sh $d/check-install.sh compare "$t/base"
expect_rc 0 "install: a plain new file"
: > "$r/usr/bin/sneaky"; chmod 2755 "$r/usr/bin/sneaky"
run sh $d/check-install.sh compare "$t/base"
expect_rc 1 "install: a new setgid file"
has "sneaky" "install: setgid named"
rm -f "$r/usr/bin/sneaky"
mkdir -p "$r/etc/systemd/system"; : > "$r/etc/systemd/system/x.service"
run sh $d/check-install.sh compare "$t/base"
expect_rc 1 "install: a new systemd file"
rm -f "$r/etc/systemd/system/x.service"
: > "$r/etc/cron.d/new"
run sh $d/check-install.sh compare "$t/base"
expect_rc 1 "install: a new cron file"
rm -f "$r/etc/cron.d/new"
: > "$r/etc/ld.so.preload"
run sh $d/check-install.sh compare "$t/base"
expect_rc 1 "install: ld.so.preload"
rm -f "$r/etc/ld.so.preload"
run sh $d/check-install.sh compare "$t/nowhere"
expect_rc 1 "install: no recorded base"
i=$r/var/lib/dpkg/info
printf '#!/bin/sh\nldconfig\n' > "$i/libc6:arm64.postinst"; printf 'activate-noawait ldconfig\n' > "$i/libc6:arm64.triggers"
printf '#!/bin/sh\nexit 0\n' > "$i/cmake.postinst"; printf '#!/bin/sh\nexit 0\n' > "$i/unrelated.postinst"
printf 'cmake=3.31.6-2\nlibc6:arm64=2.41-12\nzlib1g=1.3\n' > "$t/p"
run sh $d/check-install.sh maint "$t/p" "$t/maint.sha"
expect_rc 0 "install: maint"
[ "$(wc -l < "$t/maint.sha" | tr -d ' ')" = 3 ] || fail "install: maint hashed $(wc -l < "$t/maint.sha") files, wanted 3 (cmake.postinst, libc6:arm64.postinst, .triggers)"
grep -q 'libc6:arm64.triggers$' "$t/maint.sha" || fail "install: the triggers file is not hashed"
! grep -q unrelated "$t/maint.sha" || fail "install: a package not in the plan was hashed"
run sh $d/check-install.sh dump "$t/p"
has "=== libc6:arm64.postinst ===" "install: dump header"
has "activate-noawait ldconfig" "install: dump text"
unset ROOT

# --- 7. unpack-zenoh.sh, with made-up debs ---------------------------------------------------------------
if command -v dpkg-deb >/dev/null 2>&1 && command -v zip >/dev/null 2>&1 && command -v unzip >/dev/null 2>&1; then
  z=$t/z; mkdir -p "$z/pins/zenoh-md5sums" "$z/dl"
  mkdeb() {   # mkdeb PACKAGE VERSION ARCH [FILE...]: $z/debs/PACKAGE.deb with those files (path:content)
    p=$1 v=$2 a=$3; shift 3
    rm -rf "$z/pkg"; mkdir -p "$z/pkg/DEBIAN" "$z/debs"
    printf 'Package: %s\nVersion: %s\nArchitecture: %s\nMaintainer: t <t@t>\nDescription: test\n' "$p" "$v" "$a" > "$z/pkg/DEBIAN/control"
    for fc in "$@"; do mkdir -p "$z/pkg/$(dirname "${fc%%:*}")"; printf '%s' "${fc#*:}" > "$z/pkg/${fc%%:*}"; done
    chmod 755 "$z/pkg/DEBIAN"; chmod g-s "$z/pkg" "$z/pkg/DEBIAN"
    : > "$z/pkg/DEBIAN/md5sums"
    for fc in "$@"; do (cd "$z/pkg" && md5sum "${fc%%:*}" >> DEBIAN/md5sums); done
    dpkg-deb -b "$z/pkg" "$z/debs/$p.deb" > /dev/null
  }
  build_zips() {   # the three packages, in two zips; $1 = the libzenohc.so content
    mkdeb libzenohc 1.10.2 arm64 "usr/lib/libzenohc.so:$1"
    mkdeb libzenohc-dev 1.10.2 arm64 "usr/lib/cmake/zenohc/zenohcConfig.cmake:c"
    mkdeb libzenohcpp-dev 1.10.2 all "usr/lib/cmake/zenohcxx/zenohcxxConfig.cmake:cxx"
    rm -f "$z/dl/c.zip" "$z/dl/cpp.zip"
    (cd "$z/debs" && zip -q "$z/dl/c.zip" libzenohc.deb libzenohc-dev.deb && zip -q "$z/dl/cpp.zip" libzenohcpp-dev.deb)
    printf '%s  c.zip  https://github.com/eclipse-zenoh/x/c.zip\n%s  cpp.zip  https://github.com/eclipse-zenoh/x/cpp.zip\n' \
      "$(sha256sum "$z/dl/c.zip" | cut -d' ' -f1)" "$(sha256sum "$z/dl/cpp.zip" | cut -d' ' -f1)" > "$z/pins/zenoh.pins"
  }
  pin_lib() { printf '%s  %s  usr/lib/libzenohc.so\n' "$(printf '%s' "$1" | wc -c | tr -d ' ')" "$(printf '%s' "$1" | sha256sum | cut -d' ' -f1)" > "$z/pins/zenoh-lib.pins"; }
  unz() { run env PINS_DIR="$z/pins" sh $d/unpack-zenoh.sh "$z/dl" "$z/work" "$z/root"; }
  build_zips "the library"; pin_lib "the library"
  mkdir -p "$z/work/zenoh-zips"; : > "$z/work/zenoh-zips/stale.deb"
  unz
  expect_rc 0 "zenoh: three exact packages and the pinned library (a stale .deb in the work directory is cleared)"
  [ "$(cat "$z/root.md5status")" = unchecked ] || fail "zenoh: md5status without committed md5sums"
  has "must not be deployed" "zenoh: unchecked warning"
  # The Pi's md5sums, committed: equal ones pass, a differing one fails.
  for p in libzenohc libzenohc-dev libzenohcpp-dev; do dpkg-deb --ctrl-tarfile "$z/debs/$p.deb" | tar -xO ./md5sums > "$z/pins/zenoh-md5sums/$p.md5sums"; done
  unz
  expect_rc 0 "zenoh: md5sums equal to the Pi's"
  [ "$(cat "$z/root.md5status")" = checked ] || fail "zenoh: md5status with committed md5sums"
  printf 'd41d8cd98f00b204e9800998ecf8427e  usr/include/zenoh.h\n' > "$z/pins/zenoh-md5sums/libzenohc-dev.md5sums"
  unz
  expect_rc 1 "zenoh: md5sums that are not the Pi's"
  has "not the Pi's" "zenoh: md5 named"
  rm -f "$z/pins/zenoh-md5sums/libzenohc.md5sums" "$z/pins/zenoh-md5sums/libzenohc-dev.md5sums" "$z/pins/zenoh-md5sums/libzenohcpp-dev.md5sums"
  pin_lib "the librarz"
  unz
  expect_rc 1 "zenoh: a libzenohc.so that is not the Pi's"
  has "Pi's sha256" "zenoh: library hash named"
  pin_lib "the library"
  mkdeb libzenohc 1.10.2-1 arm64 "usr/lib/libzenohc.so:the library"
  (cd "$z/debs" && rm -f "$z/dl/c.zip" && zip -q "$z/dl/c.zip" libzenohc.deb libzenohc-dev.deb)
  printf '%s  c.zip  https://github.com/eclipse-zenoh/x/c.zip\n%s  cpp.zip  https://github.com/eclipse-zenoh/x/cpp.zip\n' \
    "$(sha256sum "$z/dl/c.zip" | cut -d' ' -f1)" "$(sha256sum "$z/dl/cpp.zip" | cut -d' ' -f1)" > "$z/pins/zenoh.pins"
  unz
  expect_rc 1 "zenoh: another version string"
  has "not 1.10.2" "zenoh: version named"
  build_zips "the library"
  mkdeb libzenohc-extra 1.10.2 arm64 "usr/share/x:x"
  (cd "$z/debs" && rm -f "$z/dl/cpp.zip" && zip -q "$z/dl/cpp.zip" libzenohcpp-dev.deb libzenohc-extra.deb)
  printf '%s  c.zip  https://github.com/eclipse-zenoh/x/c.zip\n%s  cpp.zip  https://github.com/eclipse-zenoh/x/cpp.zip\n' \
    "$(sha256sum "$z/dl/c.zip" | cut -d' ' -f1)" "$(sha256sum "$z/dl/cpp.zip" | cut -d' ' -f1)" > "$z/pins/zenoh.pins"
  unz
  expect_rc 1 "zenoh: a fourth .deb"
  has "exactly three" "zenoh: count named"
  # The library as a symlink.
  mkdeb libzenohc 1.10.2 arm64 "usr/lib/libzenohc.so.1:the library"
  ln -s libzenohc.so.1 "$z/pkg/usr/lib/libzenohc.so"; dpkg-deb -b "$z/pkg" "$z/debs/libzenohc.deb" > /dev/null
  mkdeb libzenohc-dev 1.10.2 arm64 "usr/lib/cmake/zenohc/zenohcConfig.cmake:c"
  mkdeb libzenohcpp-dev 1.10.2 all "usr/lib/cmake/zenohcxx/zenohcxxConfig.cmake:cxx"
  rm -f "$z/dl/c.zip" "$z/dl/cpp.zip"
  (cd "$z/debs" && zip -q -y "$z/dl/c.zip" libzenohc.deb libzenohc-dev.deb && zip -q "$z/dl/cpp.zip" libzenohcpp-dev.deb)
  printf '%s  c.zip  https://github.com/eclipse-zenoh/x/c.zip\n%s  cpp.zip  https://github.com/eclipse-zenoh/x/cpp.zip\n' \
    "$(sha256sum "$z/dl/c.zip" | cut -d' ' -f1)" "$(sha256sum "$z/dl/cpp.zip" | cut -d' ' -f1)" > "$z/pins/zenoh.pins"
  unz
  expect_rc 1 "zenoh: libzenohc.so a symlink"
  has "regular file" "zenoh: symlink named"
else
  echo "cross: zenoh unpack tests SKIPPED: need dpkg-deb, zip and unzip"
fi

# --- 8. the manifest's note ------------------------------------------------------------------------------
mkdir "$t/o2"; printf 'x' > "$t/o2/rover"
run env ROVER_COMMIT=$c1 RC_COMMIT=$c2 CROSS_NOTE="NOT DEPLOYABLE: test" sh $d/manifest.sh "$t/o2" rover
expect_rc 0 "manifest: a note"
grep -qx "note=NOT DEPLOYABLE: test" "$t/o2/manifest" || fail "manifest: the note line"

echo "cross: ok"
