#!/bin/sh
# The Pi's half of `make deploy`, run there over ssh (`sh -s < pi/deploy.sh`) once the programs
# and their manifest have arrived in ~/$IN and the sources (units, scripts, rover.conf) in ~/$PI_DIR.
#
# Nothing is compiled here (rover-bot#56): `make deploy` built rover, rovercam, imu_dump and roverd on
# the lab server, for this CPU, and sent them with the manifest of the commits and sha256 sums they
# were built from. This installs them. It needs no compiler, cmake or protoc, and never calls one.
#
# What it refuses, before it installs anything:
#   * no manifest, a manifest that names no rover/robo-control commit, or one with a note (such as
#     "NOT DEPLOYABLE": the build says itself that it must not be deployed);
#   * a manifest of a dirty tree (sources that differed from the commit), unless ALLOW_DIRTY=1 (the
#     record then says "-dirty", as it always has);
#   * a program that is not in the manifest, was not sent, or whose sha256 is not the manifest's;
#   * a roverslam built without OpenCV (no roverslam_front_end=1 in the manifest, or `--version` without "opencv yes");
#   * a program the loader cannot link on this Pi (a library missing: ldd says "not found").
#
# Then: installs each program, unit file, the time-source drop-in, the udev rule of the time-of-flight sensor's USB bus, the manifest, the deployed
# record and the shipped settings copy ($PREFIX/share/rover/rover.conf.shipped, which `make deployed`
# compares the rover's $CONF with; an existing $CONF is never touched) only where it differs from what
# is installed (programs by their sha256 against the manifest);
# sets up the aLaMode's battery-backed clock (pi/board-clock.sh), the IMU's I2C bus (pi/board-imu.sh)
# and the journal kept on the SD card across power cycles (pi/board-journal.sh); restarts a service only
# when its program, unit or record changed. The services are
# roverd, rovercam and roverslam (the rover's pose from camera, wheels and IMU, published on the bus; no
# recording; started after the other two), all enabled at boot.
#
# The services run as the Pi's `robot` account, which must exist; whoever deploys needs sudo. roverslam
# reads the IMU, so `robot` joins the i2c group (once; the service then starts again).
#
# Environment: PI_DIR (under ~), PREFIX, CONF; IN (where the programs arrived, under ~; default
# $PI_DIR/deploy-in); ALLOW_DIRTY (0 or 1); OPENCV_PREFIX (default /opt/rover/opencv-5.1.0; the
# Pi-built tree there is removed when present, see the end). For tests only: SUDO (default sudo; may be empty), UNIT_DIR, TIMESYNC_DIR, UDEV_DIR,
# DEPLOY_LDD (default ldd), DEPLOY_SETTLE (seconds to wait before checking the services, default 2), DEPLOY_MAP_WAIT (seconds to wait for
# roverslam's line about the map it started with, default 35).
set -eu
cd "$HOME"

: "${PI_DIR:?}" "${PREFIX:?}" "${CONF:?}"
in=${IN:-$PI_DIR/deploy-in}
src=$PI_DIR/pi
man=$in/manifest
share=$PREFIX/share/rover
units=${UNIT_DIR:-/etc/systemd/system}
tsdir=${TIMESYNC_DIR:-/etc/systemd/timesyncd.conf.d}
udevdir=${UDEV_DIR:-/etc/udev/rules.d}
sudo=${SUDO-sudo}
ldd=${DEPLOY_LDD:-ldd}
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT

die() { echo "deploy: $*" >&2; exit 1; }

id -u robot >/dev/null 2>&1 || die "the Pi has no robot account, which the services run as (the lab's Ansible play robot-pi.yml creates it)"

# --- the manifest, and every program against it, before anything is installed ---
[ -r "$man" ] || die "no manifest at ~/$man: run make deploy on the lab server, which builds and sends the programs"
field() { sed -n "s/^$1=//p" "$man" | head -n 1; }
hex40() { case $1 in *[!0-9a-f]*|'') return 1 ;; esac; [ ${#1} -eq 40 ]; }
ROVER_COMMIT=$(field rover_commit); ROVER_DIRTY=$(field rover_dirty)
RC_COMMIT=$(field robo_control_commit); RC_DIRTY=$(field robo_control_dirty)
hex40 "$ROVER_COMMIT" || die "the manifest names no rover commit (rover_commit=$ROVER_COMMIT)"
hex40 "$RC_COMMIT" || die "the manifest names no robo-control commit (robo_control_commit=$RC_COMMIT)"
case $ROVER_DIRTY$RC_DIRTY in [01][01]) ;; *) die "the manifest's dirty flags are not 0 or 1" ;; esac
note=$(field note)
[ -z "$note" ] || die "the manifest says: $note"
if [ "$ROVER_DIRTY" = 1 ] || [ "$RC_DIRTY" = 1 ]; then
  [ "${ALLOW_DIRTY:-0}" = 1 ] || die "the programs were built from a dirty tree (rover dirty=$ROVER_DIRTY, robo-control dirty=$RC_DIRTY): commit first, or make deploy ALLOW_DIRTY=1"
fi

progs="rover rovercam imu_dump tof_dump roverd roverslam"
# want PROGRAM: its sha256 in the manifest (empty if it is not there).
want() { sed -n "s/^file=$1 sha256=\([0-9a-f]\{64\}\) size=.*/\1/p" "$man" | head -n 1; }
for p in $progs; do
  w=$(want "$p")
  [ -n "$w" ] || die "$p is not in the manifest"
  [ -f "$in/$p" ] && [ ! -L "$in/$p" ] || die "$p was not sent (~/$in/$p)"
  got=$(sha256sum "$in/$p" | cut -d' ' -f1)
  [ "$got" = "$w" ] || die "$p has sha256 $got, not the manifest's $w: nothing installed"
  [ -x "$in/$p" ] || die "$p is not executable"
  if "$ldd" "$in/$p" 2>&1 | grep -q 'not found'; then
    die "$p needs a library this Pi lacks: $("$ldd" "$in/$p" 2>&1 | grep 'not found' | tr -s ' \t' ' ' | tr '\n' ';')"
  fi
done
"$in/roverd" --version >/dev/null || die "roverd --version fails"
"$in/roverslam" --version > "$tmp/slam-version" || die "roverslam --version fails"
[ "$(field roverslam_front_end)" = 1 ] || die "the manifest does not say roverslam has its camera front end (roverslam_front_end=1): built without OpenCV, nothing installed"
grep -q 'opencv yes' "$tmp/slam-version" || die "roverslam --version says it has no OpenCV ($(cat "$tmp/slam-version")): nothing installed"

# --- install what differs ---
# put SRC DST MODE: install SRC as DST unless identical; true if it installed. Called as a
# condition, where set -e does not reach: a failed install exits explicitly.
put() {
  if cmp -s "$1" "$2"; then return 1; fi
  $sudo install -D -m "$3" "$1" "$2" || exit 1
  echo "deploy: installed $2"
}
# put_prog NAME: install ~/$in/NAME as $PREFIX/bin/NAME unless the installed file has the manifest's sha256.
put_prog() {
  cur=$(sha256sum "$PREFIX/bin/$1" 2>/dev/null | cut -d' ' -f1 || true)
  if [ "$cur" = "$(want "$1")" ]; then return 1; fi
  $sudo install -D -m 755 "$in/$1" "$PREFIX/bin/$1" || exit 1
  echo "deploy: installed $PREFIX/bin/$1"
}

roverd_changed=0
rovercam_changed=0
roverslam_changed=0
units_changed=0
any_changed=0
put_prog rover && any_changed=1 || true
put_prog imu_dump && any_changed=1 || true   # a tool, not a service: nothing to restart
put_prog tof_dump && any_changed=1 || true   # the same: the time-of-flight sensor's tool (#143)
if put_prog rovercam; then rovercam_changed=1; any_changed=1; fi
if put_prog roverd; then roverd_changed=1; any_changed=1; fi
if put_prog roverslam; then roverslam_changed=1; any_changed=1; fi
if put "$src/roverd.service" "$units/roverd.service" 644; then roverd_changed=1; units_changed=1; fi
if put "$src/rovercam.service" "$units/rovercam.service" 644; then rovercam_changed=1; units_changed=1; fi
if put "$src/roverslam.service" "$units/roverslam.service" 644; then roverslam_changed=1; units_changed=1; fi

# The temporary drop-in of 2026-12-07 (#43), made by hand while the IMU moved to its own bus: it added
# --imu-dev /dev/i2c-3, which is now the default (slam_imu_dev). Removed here by its exact path (and its
# directory, only if that is then empty), so the unit is the repo's alone; the service restarts below.
tmpdrop="$units/roverslam.service.d/imu-bus-temp.conf"
if [ -e "$tmpdrop" ]; then
  $sudo rm -f "$tmpdrop"
  $sudo rmdir "$units/roverslam.service.d" 2>/dev/null || true
  echo "deploy: removed $tmpdrop"
  roverslam_changed=1
  units_changed=1
fi

# roverslam reads the IMU through /dev/i2c-3 (the IMU's own bus, pi/board-imu.sh), which belongs to the i2c group (0660): the service account
# joins it, here, so that the rover boots with its IMU in use and no step by hand. The service starts again
# below when the membership was added (a running process keeps the groups it started with).
if getent group i2c >/dev/null 2>&1; then
  if ! id -nG robot | tr ' ' '\n' | grep -qx i2c; then
    $sudo usermod -aG i2c robot || die "could not add robot to the i2c group"
    echo "deploy: added robot to the i2c group (for roverslam's IMU)"
    roverslam_changed=1
  fi
else
  echo "deploy: this Pi has no i2c group: roverslam reaches the IMU only if /dev/i2c-3 is open to robot" >&2
fi
test -e "$CONF" || $sudo install -m 644 "$src/rover.conf" "$CONF"
# The shipped settings beside the record, so `make deployed` can say how the rover's file differs from
# this repo's. An existing $CONF is still never touched; the shipped copy is replaced only when it
# differs. put returns 1 when the two files are identical and exits the script itself when an install
# fails, so the `|| true` swallows only the "identical" return (as the deployed.json's below does).
put "$src/rover.conf" "$share/rover.conf.shipped" 644 || true

# roverslam's saved maps (docs/2026-12-06-stations-keyframes-saving.md): a directory the service account owns, so that
# the rover boots able to save its map with no step by hand. Made once; its contents (the maps) are never touched here.
maps=${MAPS_DIR:-/var/lib/rover/maps}
$sudo mkdir -p "$maps" || die "could not make $maps"
$sudo chown robot:robot "$maps" || die "could not give $maps to robot"
$sudo chmod 755 "$maps" || die "could not set the mode of $maps"

# The recordings of exploring runs (roverslam, slam_record_dir; pi/slam/run_recording.hpp): the same, made once and given to the
# service account. Its contents (recordings) are never touched here. The value is roverslam's own default (rover_conf.hpp), so it
# holds on a Pi whose /etc/rover.conf is older than the setting.
recs=${RECORDINGS_DIR:-/var/lib/rover/recordings}
$sudo mkdir -p "$recs" || die "could not make $recs"
$sudo chown robot:robot "$recs" || die "could not give $recs to robot"
$sudo chmod 755 "$recs" || die "could not set the mode of $recs"

# Time from the lab server (robo-control#44), through systemd-timesyncd, Raspberry Pi OS's own client,
# once the lab server answers with synchronised time (SNTP: leap indicator not 3, stratum 1-15): a Pi
# pointed at a server that does not serve would have no time source. A Pi running another NTP client
# (chrony, ntpd) is left alone. Either way it says so.
lab_ntp=192.168.2.5
serves_time() {
  python3 -c 'import socket, sys
s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
s.settimeout(2)
try:
    s.sendto(b"\x23" + 47 * b"\0", (sys.argv[1], 123))
    d = s.recvfrom(48)[0]
except OSError:
    sys.exit(1)
sys.exit(0 if len(d) >= 48 and d[0] >> 6 != 3 and 1 <= d[1] <= 15 else 1)' "$1"
}
if ! systemctl is-enabled --quiet systemd-timesyncd 2>/dev/null; then
  echo "deploy: systemd-timesyncd is not this Pi's NTP client; point its client at $lab_ntp by hand" >&2
elif ! serves_time "$lab_ntp"; then
  echo "deploy: $lab_ntp does not serve synchronised time yet; the Pi keeps its NTP servers" >&2
elif put "$src/timesyncd-lab.conf" "$tsdir/50-lab.conf" 644; then
  $sudo systemctl restart systemd-timesyncd
fi

# The ATmega's reset line (GPIO18, header pin 12) held high, now and at every boot (#46; pi/board-reset.sh
# says why). It runs first: nothing below should find the line floating. It never stops a deploy.
sh "$src/board-reset.sh" || echo "deploy: the reset line is not held high yet (above); the deploy goes on" >&2

# The aLaMode's battery-backed clock as the Pi's boot clock (#40; pi/board-clock.sh says how). It
# reports what is wrong with the clock and never stops a deploy.
sh "$src/board-clock.sh" || echo "deploy: the board's clock is not right yet (above); the deploy goes on" >&2

# The rover's IMU on its own software I2C bus 3 (a BNO085 at 0x4B, #43; pi/board-imu.sh says how). It puts
# the bus in config.txt for every boot, loads it now, makes i2c-dev load at boot and reports whether the IMU
# answers; it never stops a deploy. It runs before the services restart, so roverslam finds the bus.
sh "$src/board-imu.sh" || echo "deploy: the IMU is not reachable yet (above); the deploy goes on" >&2

# The name /dev/i2c-tof for a time-of-flight sensor on a bus of its own behind a USB adapter (#143, option C;
# pi/60-rover-i2c-tof.rules says how it matches). With no such adapter the rule matches nothing. udev reads the rules at every boot;
# for the running one it is told now, and gives the name to an adapter that is already plugged in. It never stops a deploy.
if put "$src/60-rover-i2c-tof.rules" "$udevdir/60-rover-i2c-tof.rules" 644; then
  { $sudo udevadm control --reload && $sudo udevadm trigger --action=change --subsystem-match=i2c-dev && $sudo udevadm settle --timeout=5; } ||
    echo "deploy: udev did not take the new rule now; it does at the next boot" >&2
fi

# The time-of-flight sensor (a VL53L8CX at 0x29 on the bus slam_tof_dev names, the IMU's bus 3 by default, #143; pi/board-tof.sh). It
# changes no bus: it only looks for the sensor and says whether it is fitted; no sensor is not an error. It never stops a deploy.
sh "$src/board-tof.sh" || echo "deploy: the time-of-flight sensor is not right yet (above); the deploy goes on" >&2

# The journal kept on the SD card across power cycles (pi/board-journal.sh says how): the Pi's journal
# is in memory only, so every power cycle erases it; this never stops a deploy.
sh "$src/board-journal.sh" || echo "deploy: the journal is not kept across power cycles yet (above); the deploy goes on" >&2

# The record. description_commit is the short hash, as a simulated run's; "-dirty" when the deployed
# programs were built from sources that differed from it. The manifest itself is kept beside it:
# `make deployed` compares each installed program with it.
desc=$(printf '%s' "$ROVER_COMMIT" | cut -c1-7)
[ "$ROVER_DIRTY" = 1 ] && desc="$desc-dirty"
printf 'ROVER_DESCRIPTION_COMMIT=%s\n' "$desc" > "$tmp/deployed.env"
if put "$tmp/deployed.env" "$share/deployed.env" 644; then roverd_changed=1; fi
manifest_changed=0
# built_at differs on every build: an installed manifest that is the same without that line is kept,
# so an unchanged build leaves the record alone.
if [ -r "$share/manifest" ] && [ "$(grep -v '^built_at=' "$share/manifest")" = "$(grep -v '^built_at=' "$man")" ]; then
  :
elif put "$man" "$share/manifest" 644; then
  manifest_changed=1
fi
if [ "$roverd_changed" = 1 ] || [ "$rovercam_changed" = 1 ] || [ "$any_changed" = 1 ] || [ "$manifest_changed" = 1 ] || [ ! -e "$share/deployed.json" ]; then
  tf() { [ "$1" = 1 ] && echo true || echo false; }
  cat > "$tmp/deployed.json" <<EOF
{
  "rover_commit": "$ROVER_COMMIT",
  "rover_dirty": $(tf "$ROVER_DIRTY"),
  "robo_control_commit": "$RC_COMMIT",
  "robo_control_dirty": $(tf "$RC_DIRTY"),
  "description_commit": "$desc",
  "image": "$(field image)",
  "built_at": "$(field built_at)",
  "roverd": "$("$PREFIX/bin/roverd" --version)",
  "roverd_sha256": "$(sha256sum "$PREFIX/bin/roverd" | cut -d' ' -f1)",
  "rovercam_sha256": "$(sha256sum "$PREFIX/bin/rovercam" | cut -d' ' -f1)",
  "rover_sha256": "$(sha256sum "$PREFIX/bin/rover" | cut -d' ' -f1)",
  "imu_dump_sha256": "$(sha256sum "$PREFIX/bin/imu_dump" | cut -d' ' -f1)",
  "tof_dump_sha256": "$(sha256sum "$PREFIX/bin/tof_dump" | cut -d' ' -f1)",
  "roverslam_sha256": "$(sha256sum "$PREFIX/bin/roverslam" | cut -d' ' -f1)",
  "deployed_at": "$(date -u +%Y-%m-%dT%H:%M:%SZ)"
}
EOF
  put "$tmp/deployed.json" "$share/deployed.json" 644 || true
fi

if [ "$units_changed" = 1 ]; then $sudo systemctl daemon-reload; fi
for s in roverd rovercam roverslam; do
  $sudo systemctl enable --quiet "$s"
  eval changed=\$${s}_changed
  if [ "$changed" = 1 ]; then
    echo "deploy: restarting $s"
    $sudo systemctl restart "$s"
  elif ! systemctl is-active --quiet "$s"; then
    echo "deploy: starting $s"
    $sudo systemctl start "$s"
  else
    echo "deploy: $s unchanged, left running"
  fi
done
sleep "${DEPLOY_SETTLE:-2}"
for s in roverd rovercam roverslam; do
  systemctl is-active --quiet "$s" || { echo "deploy: $s is not running" >&2; systemctl status --no-pager "$s" >&2; exit 1; }
done
echo "deploy: $("$PREFIX/bin/roverd" --version), description commit $desc"
echo "deploy: $("$PREFIX/bin/roverslam" --version), running as a service, not recording"
# The map (rover-bot#46): the restart above stopped roverslam with SIGTERM, which saves the map and the view at rest (a clean shutdown,
# within the unit's TimeoutStopSec); the new roverslam continues it when its first frame at rest agrees with that view, else begins a new
# map and says why. Its line is in $maps/start-status.txt; the check runs for up to 30 s after the start, so wait for its verdict.
# Nothing here ever fails a deploy: the line is information.
status="$maps/start-status.txt"
waited=0
while [ "$waited" -lt "${DEPLOY_MAP_WAIT:-35}" ] && { [ ! -r "$status" ] || grep -q "pose check is pending" "$status"; }; do
  sleep 1
  waited=$((waited + 1))
done
if [ -r "$status" ]; then
  echo "deploy: map: $(head -n 1 "$status")"
else
  echo "deploy: map: roverslam has not said how it started (no $status)"
fi
# OpenCV: the programs link it statically from the cross-build (rover-bot#56), so the Pi-built tree
# (33 MB, only the old on-Pi `make pi-bench` used it) is dead weight: remove it, only when it is there.
# The guard requires the directory to be named opencv-5.1.0.
ocv=${OPENCV_PREFIX:-/opt/rover/opencv-5.1.0}
if [ -d "$ocv" ] && [ "${ocv##*/}" = opencv-5.1.0 ]; then
  echo "deploy: removing the Pi-built OpenCV tree $ocv (programs link OpenCV statically)"
  $sudo rm -rf "$ocv" || die "could not remove $ocv"
fi
