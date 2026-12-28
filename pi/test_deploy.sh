#!/bin/sh
# pi/deploy.sh (the Pi's half of `make deploy`) and pi/deployed.sh against a fake root: a scratch
# $HOME, prefix, unit directory and rover.conf, with stand-ins for sudo, systemctl, id and ldd on PATH,
# and a fake c++, g++, cc, gcc, cmake, make, ninja and protoc that fail the test if anything calls
# them (the Pi compiles nothing). Also pi/deploy-send.sh as a dry run (nothing runs: no docker, rsync
# or ssh) and `cross.sh gate` with no image. Nothing here touches the machine or any Pi.
set -eu
repo=$(pwd)
real_make=$(command -v make || true)  # the fake make below is for the Pi's side only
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
mkdir -p "$t/bin" "$pi/pi" "$pi/deploy-in" "$t/running" "$t/units" "$t/ts" "$t/udev"
for f in roverd.service rovercam.service roverslam.service rover.conf timesyncd-lab.conf 60-rover-i2c-tof.rules; do cp "pi/$f" "$pi/pi/$f"; done
# The board scripts are the repo's own elsewhere (their own tests); here they record the call.
for s in board-reset board-clock board-imu board-tof board-journal; do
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
  is-active) shift; q=; [ "\$1" = --quiet ] && { q=1; shift; }
    if [ -e "$t/running/\$1" ]; then [ -n "\$q" ] || echo active; else [ -n "\$q" ] || echo inactive; exit 3; fi ;;
  start|restart) shift; [ "\$1" = --quiet ] && shift; : > "$t/running/\$1" ;;
  stop) shift; rm -f "$t/running/\$1" ;;
  *) exit 0 ;;
esac
EOS
cat > "$t/bin/id" <<EOS
#!/bin/sh
case "\$1" in -nG) cat "$t/groups"; exit 0 ;; esac
[ ! -e "$t/no-robot" ]
EOS
# the i2c group: roverslam reads the IMU, so deploy puts robot in it (once); usermod here only records
cat > "$t/bin/getent" <<EOS
#!/bin/sh
[ "\$1" = group ] && [ "\$2" = i2c ] && [ ! -e "$t/no-i2c-group" ]
EOS
cat > "$t/bin/usermod" <<EOS
#!/bin/sh
echo "\$*" >> "$t/usermod.log"
case "\$*" in *i2c*) echo "robot video i2c" > "$t/groups" ;; esac
EOS
echo "robot video" > "$t/groups"; : > "$t/usermod.log"
chmod +x "$t/bin/getent" "$t/bin/usermod"
# the saved-maps directory: deploy makes it and gives it to robot (chown here only records)
printf '#!/bin/sh\necho "$*" >> "%s"\n' "$t/chown.log" > "$t/bin/chown"
chmod +x "$t/bin/chown"
: > "$t/chown.log"
# udev: only records what it is told, and fails when the test says so
printf '#!/bin/sh\necho "$*" >> "%s"\n[ ! -e "%s" ]\n' "$t/udevadm.log" "$t/udev-fails" > "$t/bin/udevadm"
chmod +x "$t/bin/udevadm"
: > "$t/udevadm.log"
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
  [ $# -gt 0 ] || set -- rover rovercam imu_dump tof_dump roverd roverslam
  rm -f "$pi/deploy-in/manifest"
  ROVER_COMMIT=${MC:-$c1} RC_COMMIT=$rc1 ROVER_DIRTY=${MD:-0} RC_DIRTY=${MRD:-0} CROSS_NOTE=${MNOTE:-} ROVERSLAM_FRONT_END=${MFE:-1} \
    CROSS_IMAGE="rover-cross:test sha256:feedface" SOURCE_DATE_EPOCH=${MEPOCH:-1800000000} \
    sh pi/cross/manifest.sh "$pi/deploy-in" "$@" > /dev/null
}
# deploy [VAR=value...]: pi/deploy.sh as the Pi would run it, with the fake world.
deploy() {
  rc=0
  env HOME="$home" PATH="$t/bin:$PATH" PI_DIR=rover-cam PREFIX="$t/prefix" CONF="$t/rover.conf" \
    UNIT_DIR="$t/units" TIMESYNC_DIR="$t/ts" UDEV_DIR="$t/udev" MAPS_DIR="$t/var/lib/rover/maps" RECORDINGS_DIR="$t/var/lib/rover/recordings" SUDO=sudo DEPLOY_LDD="$t/bin/fake-ldd" DEPLOY_SETTLE=0 DEPLOY_MAP_WAIT=0 \
    OPENCV_PREFIX="$t/no-opencv" "$@" sh "$repo/pi/deploy.sh" < /dev/null > "$t/out" 2>&1 || rc=$?
}
reset_logs() { : > "$t/udevadm.log"; : > "$t/systemctl.log"; : > "$t/sudo.log"; : > "$t/board.log"; }
installed() { [ "$(sha256sum "$t/prefix/bin/$1" | cut -d' ' -f1)" = "$(sha256sum "$pi/deploy-in/$1" | cut -d' ' -f1)" ]; }

# --- a first deploy on a Pi with nothing installed (and no compiler on it) ---
for p in rover rovercam imu_dump tof_dump roverd roverslam; do mkprog "$p" v1; done
manifest
deploy
expect_rc 0 "first deploy"
for p in rover rovercam imu_dump tof_dump roverd roverslam; do installed "$p" || fail "first deploy: $p is not installed as sent"; done
for u in roverd.service rovercam.service roverslam.service; do cmp -s "pi/$u" "$t/units/$u" || fail "first deploy: $u not installed"; done
cmp -s "$pi/deploy-in/manifest" "$t/prefix/share/rover/manifest" || fail "first deploy: the manifest is not kept beside the record"
grep -Fq "\"rover_commit\": \"$c1\"" "$t/prefix/share/rover/deployed.json" || fail "first deploy: the record lacks the rover commit"
grep -Fq '"image": "rover-cross:test sha256:feedface"' "$t/prefix/share/rover/deployed.json" || fail "first deploy: the record lacks the image"
grep -Fq '"rover_dirty": false' "$t/prefix/share/rover/deployed.json" || fail "first deploy: dirty flag"
grep -Fqx 'ROVER_DESCRIPTION_COMMIT=1111111' "$t/prefix/share/rover/deployed.env" || fail "first deploy: description commit"
[ -e "$t/rover.conf" ] || fail "first deploy: rover.conf not installed"
cmp -s "$pi/pi/rover.conf" "$t/prefix/share/rover/rover.conf.shipped" || fail "first deploy: the shipped settings copy is not installed beside the record"
[ -d "$t/var/lib/rover/maps" ] || fail "first deploy: the saved-maps directory was not made"
grep -Fqx "robot:robot $t/var/lib/rover/maps" "$t/chown.log" || fail "first deploy: the saved-maps directory is not given to robot"
printf 'x' > "$t/var/lib/rover/maps/keep"
has "deploy: map: roverslam has not said how it started" "first deploy: no start line from roverslam: said so, did not fail"
# the run recordings' directory: the same, so a rover that boots records every exploring run with no step by hand
[ -d "$t/var/lib/rover/recordings" ] || fail "first deploy: the recordings directory was not made"
grep -Fqx "robot:robot $t/var/lib/rover/recordings" "$t/chown.log" || fail "first deploy: the recordings directory is not given to robot"
printf 'x' > "$t/var/lib/rover/recordings/keep"
calls "daemon-reload" "first deploy"; calls "restart roverd" "first deploy"; calls "restart rovercam" "first deploy"
# roverslam is a service like the other two: enabled at boot, started after them, in the i2c group for the IMU, records through slam_record_dir (no --record)
calls "restart roverslam" "first deploy"
for s in roverd rovercam roverslam; do calls "enable --quiet $s" "first deploy enables $s at boot"; done
n_cam=$(grep -n '^restart rovercam' "$t/systemctl.log" | head -n 1 | cut -d: -f1)
n_slam=$(grep -n '^restart roverslam' "$t/systemctl.log" | head -n 1 | cut -d: -f1)
[ "$n_cam" -lt "$n_slam" ] || fail "first deploy: roverslam is not started after rovercam"
grep -Fqx -- '-aG i2c robot' "$t/usermod.log" || fail "first deploy: robot was not added to the i2c group: $(cat "$t/usermod.log")"
has "added robot to the i2c group" "first deploy"
# the unit: after roverd and rovercam, restarts on failure, no whole-process --record (a run's recording is slam_record_dir's), needs the bus
for want in 'After=network-online.target roverd.service rovercam.service' 'Restart=on-failure' 'User=robot' 'WantedBy=multi-user.target' \
            'ExecStart=/usr/local/bin/roverslam --require-bus' 'PartOf=roverd.service' 'StartLimitIntervalSec=0'; do
  grep -Fq -- "$want" "$t/units/roverslam.service" || fail "roverslam.service lacks '$want'"
done
! grep -Eq -- '--record( |$)' "$t/units/roverslam.service" || fail "roverslam.service records"
grep -Fq 'board-reset ran' "$t/board.log" && grep -Fq 'board-clock ran' "$t/board.log" && grep -Fq 'board-imu ran' "$t/board.log" && grep -Fq 'board-tof ran' "$t/board.log" && grep -Fq 'board-journal ran' "$t/board.log" || fail "first deploy: board-clock.sh, board-imu.sh, board-tof.sh and board-journal.sh did not all run"
nocompiler "first deploy"
# the udev rule that names the time-of-flight sensor's USB bus: installed, and udev told of it, rules read before the nodes are looked at again
udevrule=$t/udev/60-rover-i2c-tof.rules
cmp -s pi/60-rover-i2c-tof.rules "$udevrule" || fail "first deploy: the udev rule is not installed"
printf 'control --reload\ntrigger --action=change --subsystem-match=i2c-dev\nsettle --timeout=5\n' | cmp -s - "$t/udevadm.log" || fail "first deploy: udev was told: $(cat "$t/udevadm.log")"

# --- the same again: nothing differs, nothing installs, nothing restarts ---
reset_logs
deploy
expect_rc 0 "second deploy"
lacks "installed " "second deploy installs nothing"
[ "$(cat "$t/var/lib/rover/maps/keep")" = x ] || fail "second deploy: the saved maps were touched"
[ "$(cat "$t/var/lib/rover/recordings/keep")" = x ] || fail "second deploy: the recordings were touched"
nocalls "restart" "second deploy"; nocalls "daemon-reload" "second deploy"
has "roverd unchanged, left running" "second deploy"; has "rovercam unchanged, left running" "second deploy"
has "roverslam unchanged, left running" "second deploy"
[ "$(wc -l < "$t/usermod.log")" = 1 ] || fail "second deploy: robot was added to the i2c group again: $(cat "$t/usermod.log")"
grep -Fq 'board-clock ran' "$t/board.log" || fail "second deploy: the board scripts are idempotent checks and still run"
nocompiler "second deploy"
[ ! -s "$t/udevadm.log" ] || fail "second deploy: udev was told again of a rule that did not change: $(cat "$t/udevadm.log")"

# --- a udev rule that differs is put back, no service restarts for it, and a udev that fails does not stop the deploy ---
printf '# edited\n' >> "$udevrule"
: > "$t/udev-fails"
reset_logs
deploy
rm -f "$t/udev-fails"
expect_rc 0 "a changed udev rule, udev failing"
cmp -s pi/60-rover-i2c-tof.rules "$udevrule" || fail "a changed udev rule was not put back"
has "udev did not take the new rule now" "udev failing is said"
grep -Fq 'board-tof ran' "$t/board.log" || fail "the deploy did not go on after udev failed"
nocalls "restart" "a changed udev rule"

# --- the temporary drop-in of 2026-12-07 (--imu-dev /dev/i2c-3 by hand, #43) is removed, by its exact path, and nothing else in its directory ---
mkdir -p "$t/units/roverslam.service.d"
printf '[Service]\nExecStart=\nExecStart=/usr/local/bin/roverslam --no-record --require-bus --imu-dev /dev/i2c-3\n' > "$t/units/roverslam.service.d/imu-bus-temp.conf"
printf '[Service]\nNice=5\n' > "$t/units/roverslam.service.d/other.conf"
reset_logs
deploy
expect_rc 0 "a deploy with the temporary IMU drop-in on the Pi"
[ ! -e "$t/units/roverslam.service.d/imu-bus-temp.conf" ] || fail "the temporary IMU drop-in was not removed"
[ -e "$t/units/roverslam.service.d/other.conf" ] || fail "another drop-in was removed"
has "removed $t/units/roverslam.service.d/imu-bus-temp.conf" "the removal is reported"
calls "daemon-reload" "after the drop-in's removal"; calls "restart roverslam" "after the drop-in's removal"
rm -f "$t/units/roverslam.service.d/other.conf"
printf '[Service]\n' > "$t/units/roverslam.service.d/imu-bus-temp.conf"
reset_logs
deploy
expect_rc 0 "a deploy with only the temporary IMU drop-in"
[ ! -e "$t/units/roverslam.service.d" ] || fail "the emptied drop-in directory was left"
reset_logs
deploy
expect_rc 0 "a deploy with no drop-in"
nocalls "daemon-reload" "no drop-in: nothing to reload"; nocalls "restart" "no drop-in: nothing to restart"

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
calls "restart rovercam" "rovercam changed"; nocalls "restart roverd" "rovercam changed"; nocalls "restart roverslam" "rovercam changed"

# --- only roverslam changes: only roverslam restarts (its program, then its unit) ---
mkprog roverslam v2; manifest
reset_logs
deploy
expect_rc 0 "roverslam changed"
has "installed $t/prefix/bin/roverslam" "roverslam changed"
calls "restart roverslam" "roverslam changed"; nocalls "restart roverd" "roverslam changed"; nocalls "restart rovercam" "roverslam changed"
nocalls "daemon-reload" "roverslam's program only"
cp "pi/roverslam.service" "$t/roverslam.service.orig"
printf '# changed\n' >> "$t/units/roverslam.service"
reset_logs
deploy
expect_rc 0 "roverslam unit changed"
cmp -s "pi/roverslam.service" "$t/units/roverslam.service" || fail "roverslam unit changed: not put back"
calls "daemon-reload" "roverslam unit changed"; calls "restart roverslam" "roverslam unit changed"; nocalls "restart roverd" "roverslam unit changed"

# --- a Pi with no i2c group: said, and the deploy goes on; a Pi whose robot account lost the group gets it again ---
: > "$t/no-i2c-group"; echo "robot video" > "$t/groups"; : > "$t/usermod.log"
reset_logs
deploy
expect_rc 0 "no i2c group"
has "no i2c group" "no i2c group is said"
[ ! -s "$t/usermod.log" ] || fail "no i2c group: usermod was called"
rm -f "$t/no-i2c-group"
reset_logs
deploy
expect_rc 0 "robot lost the i2c group"
grep -Fqx -- '-aG i2c robot' "$t/usermod.log" || fail "robot was not added to the i2c group again"
calls "restart roverslam" "the group was added, so roverslam starts again"
nocalls "restart roverd" "the group was added"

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
mkprog rover v1; mkprog rovercam v1; mkprog imu_dump v1; mkprog tof_dump v1; mkprog roverd v1; mkprog roverslam v1; manifest
deploy
expect_rc 0 "deploy for deployed.sh"
status() { rc=0; env PREFIX="$t/prefix" CONF="$t/rover.conf" MAPS_DIR="$t/var/lib/rover/maps" sh pi/deployed.sh > "$t/out" 2>&1 || rc=$?; }
status
expect_rc 0 "deployed"
has "map: roverslam has not said how it started" "deployed: no start line yet"
printf 'continuing map map-x, pose verified (test)\n' > "$t/var/lib/rover/maps/start-status.txt"
status
has "map: continuing map map-x, pose verified (test)" "deployed says how the mapper started"
deploy
has "deploy: map: continuing map map-x, pose verified (test)" "deploy ends with how the mapper started"
rm -f "$t/var/lib/rover/maps/start-status.txt"
status
for p in rover rovercam imu_dump tof_dump roverd roverslam; do has "$p: commit 1111111 (clean)" "deployed names the commit of $p"; done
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

# --- pi/deployed.sh's settings section: the rover's file against the shipped copy the deploy keeps ---
# The world above ended with the manifest and imu_dump removed; put them back, as a deploy would.
mkprog rover v1; mkprog rovercam v1; mkprog imu_dump v1; mkprog tof_dump v1; mkprog roverd v1; mkprog roverslam v1; manifest
deploy
expect_rc 0 "settings: a deploy for the settings tests"
# the deploy installs the shipped copy and leaves an existing installed file untouched, however
# many times it deploys again
cp "$t/rover.conf" "$t/rover.conf.orig"
printf 'edited by hand\nstream_fps = 10\n' > "$t/rover.conf"
cp "$t/rover.conf" "$t/rover.conf.edited"
deploy
expect_rc 0 "settings: a deploy with the rover's own file"
cmp -s "$t/rover.conf.edited" "$t/rover.conf" || fail "settings: the deploy rewrote the rover's file"
cmp -s "$pi/pi/rover.conf" "$t/prefix/share/rover/rover.conf.shipped" || fail "settings: the shipped copy is not the repo's"
lacks "installed $t/rover.conf" "settings: the rover's file is never named as installed"
deploy
expect_rc 0 "settings: a second deploy with the same file"
cmp -s "$t/rover.conf.edited" "$t/rover.conf" || fail "settings: a second deploy rewrote the rover's file"
# each kind of line, for a file made to show it, and the summary's three counts: spaces and a
# trailing comment around a value, a value containing '=' and ';', a key the shipped file has only
# as a commented default, a key it knows nowhere, and keys the installed file lacks
cat > "$t/rover.conf" <<'EOS'
# the rover's file, with the awkward bits the programs read the same way here
  camera_rotation = 0  # trailing comment; differs from the shipped 180
stream_fps = 10  # differs
slam_imu_hz = 120
slam_stream_url = http://127.0.0.1:8080/mast.mjpg?x=1;y=2
slam_off_limits = 1.2,-0.5,2.0,0.4;-0.3,0.8,0.5,1.5
typo_key = 1
# drive_trim = 7
EOS
status
expect_rc 0 "settings: the report does not change the exit status"
has "settings: camera_rotation = 0 (shipped: 180)" "settings: a value that differs from the shipped file"
has "settings: stream_fps = 10 (shipped: 15)" "settings: spaces and a trailing comment are read as the programs read them"
has "settings: slam_imu_hz = 120 (shipped default: 100)" "settings: a key the shipped file has only as a commented default"
has "settings: slam_stream_url = http://127.0.0.1:8080/mast.mjpg?x=1;y=2 (shipped default: http://127.0.0.1:8080/mast.mjpg)" "settings: a value containing = and ;"
has "settings: typo_key is not a setting the shipped file knows (a typo, or one that was removed): the programs ignore it" "settings: a key the shipped file knows nowhere"
has "settings: snap_width is not in the installed file: the program's default applies (shipped: 1296)" "settings: a key the installed file lacks"
has "settings: 4 differ from the shipped file, 1 unknown, 12 not in the installed file" "settings: the summary's three counts"
lacks "drive_trim" "settings: a key commented in both files is not reported"
lacks "slam_off_limits" "settings: a key active against an equal commented default is not reported"
# the matching case: the repo's own file, as the first deploy left it
cp "$t/rover.conf.orig" "$t/rover.conf"
status
expect_rc 0 "settings: the matching file"
has "settings: $t/rover.conf matches the shipped file" "settings: the matching case"
lacks "differ from the shipped file" "settings: the matching case says only that"
# a key set twice: the last one wins, as the programs read it (pi/rover_conf.hpp), and the report says so
printf 'stream_fps = 15\nstream_fps = 10\n' > "$t/rover.conf"
status
has "settings: stream_fps is set twice in the installed file" "settings: the key set twice is said"
has "settings: stream_fps = 10 (shipped: 15)" "settings: the last of the two wins"
# no shipped copy: a Pi deployed before this change; the next deploy brings it
rm -f "$t/prefix/share/rover/rover.conf.shipped"
status
expect_rc 0 "settings: no shipped copy"
has "settings: no shipped copy at $t/prefix/share/rover/rover.conf.shipped yet (a Pi deployed before this change): the next make deploy brings it" "settings: no shipped copy is said"
deploy
expect_rc 0 "settings: the next deploy brings the shipped copy"
cmp -s "$pi/pi/rover.conf" "$t/prefix/share/rover/rover.conf.shipped" || fail "settings: the deploy did not bring the shipped copy"
has "installed $t/prefix/share/rover/rover.conf.shipped" "settings: the deploy says it installed the shipped copy"
# no installed file
rm -f "$t/rover.conf"
status
expect_rc 0 "settings: no installed file"
has "settings: no installed file at $t/rover.conf: the programs use their built-in defaults" "settings: the missing installed file is said"
cp "$t/rover.conf.orig" "$t/rover.conf"

# --- make slam-record steps the roverslam service aside and puts it back, however the recording ends ---
# ssh is a stand-in that runs the remote command here; so are sudo and systemctl (above); SLAM_BIN is a stub
# roverslam that notes whether the service was stopped while it ran and exits as the test says.
if [ -n "$real_make" ]; then
  cat > "$t/bin/ssh" <<'EOS'
#!/bin/sh
for a in "$@"; do cmd=$a; done
exec sh -c "$cmd"
EOS
  cat > "$t/roverslam-stub" <<EOS
#!/bin/sh
echo "roverslam \$*" >> "$t/rec.log"
[ -e "$t/running/roverslam" ] && echo "SERVICE WAS RUNNING" >> "$t/rec.log"
exit \$(cat "$t/rec-exit")
EOS
  chmod +x "$t/bin/ssh" "$t/roverslam-stub"
  record() {
    rc=0
    : > "$t/rec.log"; : > "$t/systemctl.log"; : > "$t/sudo.log"
    PATH="$t/bin:$PATH" "$real_make" --no-print-directory slam-record PI_HOST=rover.test REC=r1 SLAM_BIN="$t/roverslam-stub" \
      SLAM_REC_DIR="$t/recs" ARGS="--seconds 1" > "$t/out" 2>&1 < /dev/null || rc=$?
  }
  echo 0 > "$t/rec-exit"
  : > "$t/running/roverslam"
  record
  expect_rc 0 "slam-record with the service running"
  grep -Fq -- "roverslam --record $t/recs/r1 --seconds 1" "$t/rec.log" || fail "slam-record: the recording run was not started as asked: $(cat "$t/rec.log")"
  ! grep -Fq "SERVICE WAS RUNNING" "$t/rec.log" || fail "slam-record: the service was still running during the recording"
  calls "stop roverslam" "slam-record stops the service"
  calls "start roverslam" "slam-record starts the service again"
  [ "$(grep -n '^stop roverslam' "$t/systemctl.log" | cut -d: -f1)" -lt "$(grep -n '^start roverslam' "$t/systemctl.log" | cut -d: -f1)" ] || fail "slam-record: the service started before it stopped"
  [ -e "$t/running/roverslam" ] || fail "slam-record: the service is not running afterwards"
  # a recording that fails still puts the service back, and its exit status is the recording's
  echo 4 > "$t/rec-exit"
  : > "$t/running/roverslam"
  record
  expect_rc 2 "slam-record when the recording fails (make reports its own 2)"
  [ -e "$t/running/roverslam" ] || fail "slam-record: the service was not started again after a failed recording"
  # a service that was not running is not started by a recording
  echo 0 > "$t/rec-exit"
  rm -f "$t/running/roverslam"
  record
  expect_rc 0 "slam-record with the service stopped"
  nocalls "stop roverslam" "slam-record with the service stopped"; nocalls "start roverslam" "slam-record leaves a stopped service stopped"
  grep -Fq -- "roverslam --record" "$t/rec.log" || fail "slam-record with the service stopped did not record"
  : > "$t/running/roverslam"
else
  echo "deploy: slam-record test skipped: no make on PATH"
fi

# --- pi/deploy-send.sh as a dry run: the order of the steps, and the refusals before anything is sent ---
send() {
  rc=0
  env DEPLOY_DRY_RUN=1 PI_HOST=rover.local PI_DIR=rover-cam PI_PREFIX=/usr/local PI_CONF=/etc/rover.conf \
    ROBO_IMAGE_EGRESS_APPROVED_FILE="$t/no-approvals" \
    DEPLOY_OUT="$t/sendout" ROBO_CONTROL_DIR="$t/none" "$@" sh pi/deploy-send.sh > "$t/out" 2>&1 || rc=$?
}
# pi/ carries real recordings' frames: a host that is not on the local network gets nothing (docs/privacy.md)
send PI_HOST=pictures.example.com
expect_rc 2 "deploy-send to a host outside the local network"
has "not on the local network" "deploy-send says why"
has "host pictures.example.com" "deploy-send says the line the operator would add"
lacks "rsync" "deploy-send ran nothing for a refused host"
send
expect_rc 0 "deploy-send dry run"
n_verify=$(grep -n 'cross.sh verify' "$t/out" | head -n 1 | cut -d: -f1)
n_build=$(grep -n 'cross.sh build' "$t/out" | head -n 1 | cut -d: -f1)
n_prog=$(grep -n 'rsync -c .*/rover .*deploy-in/' "$t/out" | head -n 1 | cut -d: -f1)
n_man=$(grep -n 'rsync -c .*/manifest ' "$t/out" | head -n 1 | cut -d: -f1)
n_ssh=$(grep -n '^+ ssh rover.local "PI_DIR=' "$t/out" | head -n 1 | cut -d: -f1)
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
for p in rover rovercam imu_dump tof_dump roverd roverslam; do : > "$t/sendout/$p"; done
printf 'rover_commit=%s\nrover_dirty=1\nrobo_control_commit=%s\nrobo_control_dirty=0\nroverslam_front_end=1\nfile=rover sha256=x size=0\nfile=rovercam sha256=x size=0\nfile=imu_dump sha256=x size=0\nfile=tof_dump sha256=x size=0\nfile=roverd sha256=x size=0\nfile=roverslam sha256=x size=0\n' "$c1" "$rc1" > "$t/sendout/manifest"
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
printf 'rover_commit=%s\nrover_dirty=0\nrobo_control_commit=%s\nrobo_control_dirty=0\nroverslam_front_end=0\nfile=rover sha256=x size=0\nfile=rovercam sha256=x size=0\nfile=imu_dump sha256=x size=0\nfile=tof_dump sha256=x size=0\nfile=roverd sha256=x size=0\nfile=roverslam sha256=x size=0\n' "$c1" "$rc1" > "$t/sendout/manifest"
send
expect_rc 1 "deploy-send: roverslam without the front end"
has "without OpenCV" "deploy-send front end"
lacks "rsync" "deploy-send: nothing is sent without the front end"
grep -v '^roverslam_front_end=' "$t/sendout/manifest" > "$t/sendout/m2"; mv -f "$t/sendout/m2" "$t/sendout/manifest"
send
expect_rc 1 "deploy-send: a manifest that does not say"
has "without OpenCV" "deploy-send front end missing"

# --- the Pi-built OpenCV tree is removed when present, once, and only by its exact name ---
mkdir -p "$t/old/opencv-5.1.0/lib" "$t/old/other-tree"
printf 'x' > "$t/old/opencv-5.1.0/lib/f"; printf 'x' > "$t/old/other-tree/f"
deploy OPENCV_PREFIX="$t/old/other-tree"
expect_rc 0 "deploy with OPENCV_PREFIX not named opencv-5.1.0"
[ -e "$t/old/other-tree/f" ] || fail "a tree not named opencv-5.1.0 was removed"
lacks "removing the Pi-built OpenCV" "other tree"
deploy OPENCV_PREFIX="$t/old/opencv-5.1.0"
expect_rc 0 "deploy with a Pi-built OpenCV tree"
has "removing the Pi-built OpenCV tree $t/old/opencv-5.1.0" "removal is announced"
[ ! -e "$t/old/opencv-5.1.0" ] || fail "the Pi-built OpenCV tree is still there"
deploy OPENCV_PREFIX="$t/old/opencv-5.1.0"
expect_rc 0 "deploy again, no tree"
lacks "removing the Pi-built OpenCV" "second deploy removes nothing"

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
