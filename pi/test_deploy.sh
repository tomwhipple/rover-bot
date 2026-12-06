#!/bin/sh
# pi/deploy.sh (the Pi's half of `make deploy`) and pi/deployed.sh against a fake root: a scratch
# $HOME, prefix, unit directory and rover.conf, with stand-ins for sudo, systemctl, id and ldd on PATH,
# and a fake c++, g++, cc, gcc, cmake, make, ninja and protoc that fail the test if anything calls
# them (the Pi compiles nothing). Also pi/deploy-send.sh as a dry run (nothing runs: no docker, rsync
# or ssh) and `cross.sh gate` with no image. Nothing here touches the machine or any Pi.
set -eu
repo=$(pwd)
mkdir -p build/test
t=$(cd "$(mktemp -d build/test/deploy.XXXXXX)" && pwd)
trap 'rm -rf "$t"' EXIT
trap 'exit 1' HUP INT TERM

fail() { echo "FAIL: deploy: $1"; [ ! -s "$t/out" ] || sed 's/^/  output: /' "$t/out"; exit 1; }
expect_rc() { [ "$rc" = "$1" ] || fail "$2: exit $rc, wanted $1"; }
has() { grep -Fq -- "$1" "$t/out" || fail "$2: output lacks '$1'"; }
lacks() { ! grep -Fq -- "$1" "$t/out" || fail "$2: output has '$1'"; }
calls() { grep -Fq -- "$1" "$t/systemctl.log" || fail "$2: systemctl was not called with '$1'"; }
nocalls() { ! grep -Fq -- "$1" "$t/systemctl.log" || fail "$2: systemctl was called with '$1'"; }
nocompiler() { [ ! -e "$t/compiler-called" ] || fail "$1: a compiler was called: $(cat "$t/compiler-called")"; }

# --- the fake world ---
home=$t/home
pi=$home/rover-cam
mkdir -p "$t/bin" "$pi/pi" "$pi/deploy-in" "$t/running" "$t/units" "$t/ts"
for f in roverd.service rovercam.service rover.conf timesyncd-lab.conf; do cp "pi/$f" "$pi/pi/$f"; done
# The board scripts are the repo's own elsewhere (their own tests); here they record the call.
for s in board-clock board-imu; do
  printf '#!/bin/sh\necho "%s ran" >> "%s"\n' "$s" "$t/board.log" > "$pi/pi/$s.sh"
done
: > "$t/board.log"
for c in c++ g++ cc gcc clang clang++ cmake make ninja protoc; do
  printf '#!/bin/sh\necho "%s $*" >> "%s"\nexit 99\n' "$c" "$t/compiler-called" > "$t/bin/$c"
  chmod +x "$t/bin/$c"
done
cat > "$t/bin/sudo" <<EOS
#!/bin/sh
echo "sudo \$*" >> "$t/sudo.log"
exec "\$@"
EOS
cat > "$t/bin/systemctl" <<EOS
#!/bin/sh
echo "\$*" >> "$t/systemctl.log"
case "\$1" in
  is-enabled) exit 1 ;;
  is-active) shift; [ "\$1" = --quiet ] && shift; [ -e "$t/running/\$1" ] ;;
  start|restart) shift; [ "\$1" = --quiet ] && shift; : > "$t/running/\$1" ;;
  *) exit 0 ;;
esac
EOS
cat > "$t/bin/id" <<EOS
#!/bin/sh
[ ! -e "$t/no-robot" ]
EOS
cat > "$t/bin/fake-ldd" <<'EOS'
#!/bin/sh
if grep -q NEEDS_MISSING_LIB "$1"; then echo "	libzenohc.so => not found"; else echo "	libc.so.6 => /lib/aarch64-linux-gnu/libc.so.6 (0x1)"; fi
EOS
chmod +x "$t/bin/sudo" "$t/bin/systemctl" "$t/bin/id" "$t/bin/fake-ldd"
: > "$t/systemctl.log"; : > "$t/sudo.log"

c1=1111111111111111111111111111111111111111
c2=2222222222222222222222222222222222222222
rc1=3333333333333333333333333333333333333333

# mkprog NAME VERSION: a stand-in program (a shell script) whose content is its version.
mkprog() {
  printf '#!/bin/sh\n# %s %s\n[ "$1" = --version ] && echo "roverd stub %s (turbojpeg yes, opencv %s, bus yes)"\nexit 0\n' "$1" "$2" "$2" "${SLAM_CV:-yes}" > "$pi/deploy-in/$1"
  chmod +x "$pi/deploy-in/$1"
}
# manifest [FILE...]: the real manifest writer over the files in deploy-in; the environment sets the rest.
manifest() {
  [ $# -gt 0 ] || set -- rover rovercam imu_dump roverd roverslam
  rm -f "$pi/deploy-in/manifest"
  ROVER_COMMIT=${MC:-$c1} RC_COMMIT=$rc1 ROVER_DIRTY=${MD:-0} RC_DIRTY=${MRD:-0} CROSS_NOTE=${MNOTE:-} ROVERSLAM_FRONT_END=${MFE:-1} \
    CROSS_IMAGE="rover-cross:test sha256:feedface" SOURCE_DATE_EPOCH=${MEPOCH:-1800000000} \
    sh pi/cross/manifest.sh "$pi/deploy-in" "$@" > /dev/null
}
# deploy [VAR=value...]: pi/deploy.sh as the Pi would run it, with the fake world.
deploy() {
  rc=0
  env HOME="$home" PATH="$t/bin:$PATH" PI_DIR=rover-cam PREFIX="$t/prefix" CONF="$t/rover.conf" \
    UNIT_DIR="$t/units" TIMESYNC_DIR="$t/ts" SUDO=sudo DEPLOY_LDD="$t/bin/fake-ldd" DEPLOY_SETTLE=0 \
    OPENCV_PREFIX="$t/no-opencv" "$@" sh "$repo/pi/deploy.sh" < /dev/null > "$t/out" 2>&1 || rc=$?
}
reset_logs() { : > "$t/systemctl.log"; : > "$t/sudo.log"; : > "$t/board.log"; }
installed() { [ "$(sha256sum "$t/prefix/bin/$1" | cut -d' ' -f1)" = "$(sha256sum "$pi/deploy-in/$1" | cut -d' ' -f1)" ]; }

# --- a first deploy on a Pi with nothing installed (and no compiler on it) ---
for p in rover rovercam imu_dump roverd roverslam; do mkprog "$p" v1; done
manifest
deploy
expect_rc 0 "first deploy"
for p in rover rovercam imu_dump roverd roverslam; do installed "$p" || fail "first deploy: $p is not installed as sent"; done
for u in roverd.service rovercam.service; do cmp -s "pi/$u" "$t/units/$u" || fail "first deploy: $u not installed"; done
cmp -s "$pi/deploy-in/manifest" "$t/prefix/share/rover/manifest" || fail "first deploy: the manifest is not kept beside the record"
grep -Fq "\"rover_commit\": \"$c1\"" "$t/prefix/share/rover/deployed.json" || fail "first deploy: the record lacks the rover commit"
grep -Fq '"image": "rover-cross:test sha256:feedface"' "$t/prefix/share/rover/deployed.json" || fail "first deploy: the record lacks the image"
grep -Fq '"rover_dirty": false' "$t/prefix/share/rover/deployed.json" || fail "first deploy: dirty flag"
grep -Fqx 'ROVER_DESCRIPTION_COMMIT=1111111' "$t/prefix/share/rover/deployed.env" || fail "first deploy: description commit"
[ -e "$t/rover.conf" ] || fail "first deploy: rover.conf not installed"
calls "daemon-reload" "first deploy"; calls "restart roverd" "first deploy"; calls "restart rovercam" "first deploy"
grep -Fq 'board-clock ran' "$t/board.log" && grep -Fq 'board-imu ran' "$t/board.log" || fail "first deploy: board-clock.sh and board-imu.sh did not both run"
nocompiler "first deploy"

# --- the same again: nothing differs, nothing installs, nothing restarts ---
reset_logs
deploy
expect_rc 0 "second deploy"
lacks "installed " "second deploy installs nothing"
nocalls "restart" "second deploy"; nocalls "daemon-reload" "second deploy"
has "roverd unchanged, left running" "second deploy"; has "rovercam unchanged, left running" "second deploy"
grep -Fq 'board-clock ran' "$t/board.log" || fail "second deploy: the board scripts are idempotent checks and still run"
nocompiler "second deploy"

# --- the same programs built again (another built_at): the record is left alone, nothing is "installed" ---
old_built=$(sed -n 's/^built_at=//p' "$t/prefix/share/rover/manifest")
cp "$t/prefix/share/rover/deployed.json" "$t/deployed.json.before"
MEPOCH=1800000999 manifest
[ "$(sed -n 's/^built_at=//p' "$pi/deploy-in/manifest")" != "$old_built" ] || fail "the test's rebuilt manifest has the same built_at"
reset_logs
deploy
expect_rc 0 "a rebuild of the same programs"
lacks "installed" "a rebuild of the same programs prints nothing as installed"
nocalls "restart" "a rebuild of the same programs"; nocalls "daemon-reload" "a rebuild of the same programs"
[ "$(sed -n 's/^built_at=//p' "$t/prefix/share/rover/manifest")" = "$old_built" ] || fail "a rebuild of the same programs replaced the installed manifest"
cmp -s "$t/deployed.json.before" "$t/prefix/share/rover/deployed.json" || fail "a rebuild of the same programs rewrote deployed.json"
manifest

# --- only rover changes: installed, nothing restarted ---
mkprog rover v2; manifest
reset_logs
deploy
expect_rc 0 "rover changed"
has "installed $t/prefix/bin/rover" "rover changed"
lacks "installed $t/prefix/bin/roverd" "rover changed: roverd untouched"
lacks "installed $t/prefix/bin/rovercam" "rover changed: rovercam untouched"
nocalls "restart" "rover changed"
installed rover || fail "rover changed: not installed"
grep -Fq "\"rover_sha256\": \"$(sha256sum "$pi/deploy-in/rover" | cut -d' ' -f1)\"" "$t/prefix/share/rover/deployed.json" || fail "rover changed: the record has the old rover"

# --- only imu_dump changes: installed, no service restarted ---
mkprog imu_dump v2; manifest
reset_logs
deploy
expect_rc 0 "imu_dump changed"
has "installed $t/prefix/bin/imu_dump" "imu_dump changed"
nocalls "restart" "imu_dump changed"

# --- only rovercam changes: only rovercam restarts ---
mkprog rovercam v2; manifest
reset_logs
deploy
expect_rc 0 "rovercam changed"
calls "restart rovercam" "rovercam changed"; nocalls "restart roverd" "rovercam changed"

# --- only roverd changes: only roverd restarts ---
mkprog roverd v2; manifest
reset_logs
deploy
expect_rc 0 "roverd changed"
calls "restart roverd" "roverd changed"; nocalls "restart rovercam" "roverd changed"
nocompiler "changes"

# --- a new commit with identical programs: the record changes (roverd restarts, as a changed description always did) ---
MC=$c2 manifest
reset_logs
deploy
expect_rc 0 "new commit"
grep -Fqx 'ROVER_DESCRIPTION_COMMIT=2222222' "$t/prefix/share/rover/deployed.env" || fail "new commit: description commit"
calls "restart roverd" "new commit"
lacks "installed $t/prefix/bin/rover" "new commit: identical programs are not reinstalled"

# --- refusals: nothing is installed ---
cp "$t/prefix/bin/roverd" "$t/roverd.before"
mkprog roverd v3; manifest
printf '# tampered after the manifest\n' >> "$pi/deploy-in/roverd"
reset_logs
deploy
expect_rc 1 "a program that is not the manifest's"
has "not the manifest's" "hash mismatch"
cmp -s "$t/roverd.before" "$t/prefix/bin/roverd" || fail "hash mismatch: roverd was installed anyway"
nocalls "restart" "hash mismatch"

mkprog roverd v3; manifest rover rovercam roverd
deploy
expect_rc 1 "a program that is not in the manifest"
has "imu_dump is not in the manifest" "not in manifest"

manifest
mv "$pi/deploy-in/imu_dump" "$t/imu_dump.moved"
deploy
expect_rc 1 "a program that was not sent"
has "imu_dump was not sent" "not sent"
mv "$t/imu_dump.moved" "$pi/deploy-in/imu_dump"

rm -f "$pi/deploy-in/manifest"
deploy
expect_rc 1 "no manifest"
has "no manifest" "no manifest"

MD=1 manifest
deploy
expect_rc 1 "a dirty tree"
has "dirty tree" "dirty"
cmp -s "$t/roverd.before" "$t/prefix/bin/roverd" || fail "dirty: roverd was installed anyway"
MRD=1 manifest
deploy
expect_rc 1 "a dirty robo-control tree"
has "dirty tree" "robo-control dirty"

MNOTE="NOT DEPLOYABLE: test" manifest
deploy
expect_rc 1 "a manifest with a note"
has "NOT DEPLOYABLE" "note"

# a roverslam without the camera front end is not installed: by the manifest, and by its own --version
MFE=0 manifest
deploy
expect_rc 1 "a manifest of a roverslam without the front end"
has "roverslam_front_end=1" "front end manifest"
cmp -s "$t/roverd.before" "$t/prefix/bin/roverd" || fail "no front end: roverd was installed anyway"
SLAM_CV=no mkprog roverslam v1
manifest
deploy
expect_rc 1 "a roverslam whose --version says no OpenCV"
has "no OpenCV" "front end version"
mkprog roverslam v1
manifest

printf 'NEEDS_MISSING_LIB\n' >> "$pi/deploy-in/roverd"
manifest
deploy
expect_rc 1 "a library the Pi lacks"
has "needs a library this Pi lacks" "ldd"
has "libzenohc.so" "ldd names it"
mkprog roverd v3

: > "$t/no-robot"
manifest
deploy
expect_rc 1 "no robot account"
has "no robot account" "robot"
rm -f "$t/no-robot"
nocompiler "refusals"

# --- the override: a dirty tree installs and the record says so ---
MD=1 manifest
reset_logs
deploy ALLOW_DIRTY=1
expect_rc 0 "ALLOW_DIRTY=1"
grep -Fq '"rover_dirty": true' "$t/prefix/share/rover/deployed.json" || fail "ALLOW_DIRTY: the record is not marked dirty"
grep -Fqx 'ROVER_DESCRIPTION_COMMIT=1111111-dirty' "$t/prefix/share/rover/deployed.env" || fail "ALLOW_DIRTY: -dirty"
nocompiler "dirty override"

# --- the script itself never names a compiler ---
grep -Ev '^[[:space:]]*#' pi/deploy.sh > "$t/deploy.code"
cmdword='(^|[;&|`(]|then|do|else)[[:space:]]*(sudo[[:space:]]+)?(g\+\+|c\+\+|gcc|clang|cmake|protoc|ninja|make|dpkg|apt|apt-get)([[:space:]]|$)'
! grep -Eq "$cmdword" "$t/deploy.code" || fail "pi/deploy.sh calls a compiler or package tool: $(grep -En "$cmdword" "$t/deploy.code" | head -3)"

# --- pi/deployed.sh: the commit of each program and whether the installed file is the manifest's ---
mkprog rover v1; mkprog rovercam v1; mkprog imu_dump v1; mkprog roverd v1; mkprog roverslam v1; manifest
deploy
expect_rc 0 "deploy for deployed.sh"
status() { rc=0; env PREFIX="$t/prefix" sh pi/deployed.sh > "$t/out" 2>&1 || rc=$?; }
status
expect_rc 0 "deployed"
for p in rover rovercam imu_dump roverd roverslam; do has "$p: commit 1111111 (clean)" "deployed names the commit of $p"; done
has "installed file matches the manifest" "deployed"
has "image: rover-cross:test sha256:feedface" "deployed names the image"
printf '# edited by hand\n' >> "$t/prefix/bin/rover"
status
expect_rc 1 "an installed file that is not the manifest's"
has "rover: DIFFERS from the manifest" "deployed"
has "rovercam: commit 1111111" "deployed: the others still match"
rm -f "$t/prefix/bin/imu_dump"
status
has "imu_dump: NOT INSTALLED" "deployed"
rm -f "$t/prefix/share/rover/manifest"
status
expect_rc 1 "no manifest on the Pi"
has "no manifest" "deployed"

# --- pi/deploy-send.sh as a dry run: the order of the steps, and the refusals before anything is sent ---
send() {
  rc=0
  env DEPLOY_DRY_RUN=1 PI_HOST=rover.test PI_DIR=rover-cam PI_PREFIX=/usr/local PI_CONF=/etc/rover.conf \
    DEPLOY_OUT="$t/sendout" ROBO_CONTROL_DIR="$t/none" "$@" sh pi/deploy-send.sh > "$t/out" 2>&1 || rc=$?
}
send
expect_rc 0 "deploy-send dry run"
n_verify=$(grep -n 'cross.sh verify' "$t/out" | head -n 1 | cut -d: -f1)
n_build=$(grep -n 'cross.sh build' "$t/out" | head -n 1 | cut -d: -f1)
n_prog=$(grep -n 'rsync -c .*/rover .*deploy-in/' "$t/out" | head -n 1 | cut -d: -f1)
n_man=$(grep -n 'rsync -c .*/manifest ' "$t/out" | head -n 1 | cut -d: -f1)
n_ssh=$(grep -n '^+ ssh rover.test "PI_DIR=' "$t/out" | head -n 1 | cut -d: -f1)
[ -n "$n_verify" ] && [ -n "$n_build" ] && [ -n "$n_prog" ] && [ -n "$n_man" ] && [ -n "$n_ssh" ] || fail "deploy-send: a step is missing from the dry run"
[ "$n_verify" -lt "$n_build" ] && [ "$n_build" -lt "$n_prog" ] && [ "$n_prog" -lt "$n_man" ] && [ "$n_man" -lt "$n_ssh" ] || fail "deploy-send: the steps are not in the order verify, build, programs, manifest, install"
has "CROSS_VISION=1" "deploy-send builds with the vision set on"
lacks "CROSS_VISION=0" "deploy-send"
has "cross.sh opencv-cache" "deploy-send fills or finds the cached cross OpenCV"
has "CROSS_OPENCV_ROOT=" "deploy-send builds against the cached cross OpenCV"
has "CROSS_VERIFIED=1" "deploy-send: the build does not verify twice"
has "sh -s\" < pi/deploy.sh" "deploy-send runs pi/deploy.sh"
lacks "g++" "deploy-send"; lacks "cmake" "deploy-send"
mkdir "$t/sendout"
for p in rover rovercam imu_dump roverd roverslam; do : > "$t/sendout/$p"; done
printf 'rover_commit=%s\nrover_dirty=1\nrobo_control_commit=%s\nrobo_control_dirty=0\nroverslam_front_end=1\nfile=rover sha256=x size=0\nfile=rovercam sha256=x size=0\nfile=imu_dump sha256=x size=0\nfile=roverd sha256=x size=0\nfile=roverslam sha256=x size=0\n' "$c1" "$rc1" > "$t/sendout/manifest"
send
expect_rc 1 "deploy-send: a dirty manifest"
has "dirty tree" "deploy-send dirty"
lacks "rsync" "deploy-send: nothing is sent when the tree is dirty"
send ALLOW_DIRTY=1
expect_rc 0 "deploy-send: ALLOW_DIRTY=1"
has "ALLOW_DIRTY=1" "deploy-send passes the override on"
send ALLOW_DIRTY=2
expect_rc 64 "deploy-send: a bad ALLOW_DIRTY"
printf 'rover_commit=%s\nrover_dirty=0\nnote=NOT DEPLOYABLE: x\nfile=rover sha256=x size=0\n' "$c1" > "$t/sendout/manifest"
send
expect_rc 1 "deploy-send: a manifest with a note"
has "NOT DEPLOYABLE" "deploy-send note"
# a roverslam built without OpenCV (a clean manifest otherwise) is not sent
printf 'rover_commit=%s\nrover_dirty=0\nrobo_control_commit=%s\nrobo_control_dirty=0\nroverslam_front_end=0\nfile=rover sha256=x size=0\nfile=rovercam sha256=x size=0\nfile=imu_dump sha256=x size=0\nfile=roverd sha256=x size=0\nfile=roverslam sha256=x size=0\n' "$c1" "$rc1" > "$t/sendout/manifest"
send
expect_rc 1 "deploy-send: roverslam without the front end"
has "without OpenCV" "deploy-send front end"
lacks "rsync" "deploy-send: nothing is sent without the front end"
grep -v '^roverslam_front_end=' "$t/sendout/manifest" > "$t/sendout/m2"; mv -f "$t/sendout/m2" "$t/sendout/manifest"
send
expect_rc 1 "deploy-send: a manifest that does not say"
has "without OpenCV" "deploy-send front end missing"

# --- the gate with no image: skipped, and not a failure ---
printf '#!/bin/sh\nexit 1\n' > "$t/bin/docker-none"; chmod +x "$t/bin/docker-none"
for dk in "$t/bin/docker-none" "$t/bin/no-such-docker"; do
  rc=0; DOCKER=$dk sh pi/cross/cross.sh gate > "$t/out" 2>&1 || rc=$?
  expect_rc 0 "the gate without an image ($dk)"
  has "skipped: no cross image" "the gate says so"
  rc=0; DOCKER=$dk sh pi/cross/cross.sh have-image > "$t/out" 2>&1 || rc=$?
  expect_rc 1 "have-image without an image ($dk)"
done
printf '#!/bin/sh\nexit 0\n' > "$t/bin/docker-yes"; chmod +x "$t/bin/docker-yes"
rc=0; DOCKER="$t/bin/docker-yes" sh pi/cross/cross.sh have-image > "$t/out" 2>&1 || rc=$?
expect_rc 0 "have-image with one"
rc=0; sh pi/cross/cross.sh gate extra > "$t/out" 2>&1 || rc=$?
expect_rc 64 "gate takes no arguments"

# --- the pre-push check lists the step and the skip ---
grep -Fq 'cross-gate' tools/prepush.sh || fail "tools/prepush.sh has no cross-gate step"
grep -Fq 'skipped: no cross image' tools/prepush.sh || fail "tools/prepush.sh does not say 'skipped: no cross image'"
grep -Fq 'cross-gate:' mk/cross.mk || fail "mk/cross.mk has no cross-gate target"

echo "deploy: ok"
