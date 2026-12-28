#!/bin/sh
# pi/60-rover-i2c-tof.rules (rover-bot#143, option C): its syntax by `udevadm verify`, and what it matches by `udevadm test` on a
# made-up /sys: an i2c-dev node behind a USB interface bound to i2c-tiny-usb gets the name i2c-tof, and no other bus does (the IMU's
# software bus; an I2C bus behind a USB device of another driver). The made-up /sys and the rules are bind-mounted in a user and mount
# namespace of the test's own: the machine's udev, its rules and its devices are not touched, and no root is needed. A part this
# machine cannot run (no udevadm, one without `verify`, no user namespaces) is skipped and says so.
#
# The tree is written from the kernel's source (i2c-tiny-usb.c, i2c-dev.c), not copied from a Pi with an adapter in it.
set -eu
rules=pi/60-rover-i2c-tof.rules
name=60-rover-i2c-tof.rules
PATH=$PATH:/usr/sbin:/sbin
mkdir -p build/test
t=$(cd "$(mktemp -d build/test/tof-udev.XXXXXX)" && pwd)
trap 'rm -rf "$t"' EXIT
trap 'exit 1' HUP INT TERM
fail() { echo "FAIL: tof-udev: $1"; [ ! -s "$t/out" ] || sed 's/^/  output: /' "$t/out"; exit 1; }

n=$(grep -cvE '^[[:space:]]*(#|$)' "$rules")
[ "$n" = 1 ] || fail "the file has $n rules, wanted one"
command -v udevadm >/dev/null 2>&1 || { echo "test_tof_udev: SKIPPED: no udevadm on this machine"; exit 0; }

if udevadm verify --help >/dev/null 2>&1; then
  udevadm verify --resolve-names=never "$rules" > "$t/out" 2>&1 || fail "udevadm verify refuses the rule"
else
  echo "test_tof_udev: syntax check SKIPPED: this udevadm has no verify"
fi

# --- the made-up /sys ---
sys=$t/sys
mkdir -p "$sys/bus/usb/drivers/i2c-tiny-usb" "$sys/bus/usb/drivers/usb" "$sys/bus/usb/drivers/other" "$sys/bus/i2c" "$sys/bus/platform" "$sys/class/i2c-dev" "$t/rules" "$t/empty" "$t/dev"
cp "$rules" "$t/rules/$name"
# bus_node PARENT_DIR N: an I2C adapter N under PARENT_DIR with its i2c-dev node
bus_node() {
  mkdir -p "$1/i2c-$2/i2c-dev/i2c-$2"
  : > "$1/i2c-$2/uevent"
  ln -s "$sys/bus/i2c" "$1/i2c-$2/subsystem"
  printf 'MAJOR=89\nMINOR=%s\nDEVNAME=i2c-%s\n' "$2" "$2" > "$1/i2c-$2/i2c-dev/i2c-$2/uevent"
  printf '89:%s\n' "$2" > "$1/i2c-$2/i2c-dev/i2c-$2/dev"
  ln -s "$sys/class/i2c-dev" "$1/i2c-$2/i2c-dev/i2c-$2/subsystem"
}
# usb_bus PORT DRIVER N: a USB device on PORT, its interface bound to DRIVER, an I2C adapter N under it
usb_bus() {
  d=$sys/devices/usb1/$1
  mkdir -p "$d/$1:1.0"
  printf 'DEVTYPE=usb_device\n' > "$d/uevent"
  printf '0403\n' > "$d/idVendor"; printf 'c631\n' > "$d/idProduct"
  ln -s "$sys/bus/usb" "$d/subsystem"; ln -s "$sys/bus/usb/drivers/usb" "$d/driver"
  printf 'DEVTYPE=usb_interface\nDRIVER=%s\n' "$2" > "$d/$1:1.0/uevent"
  ln -s "$sys/bus/usb" "$d/$1:1.0/subsystem"; ln -s "$sys/bus/usb/drivers/$2" "$d/$1:1.0/driver"
  bus_node "$d/$1:1.0" "$3"
}
usb_bus 1-1 i2c-tiny-usb 22
usb_bus 1-2 other 23
mkdir -p "$sys/devices/platform/i2c-gpio"
: > "$sys/devices/platform/i2c-gpio/uevent"
ln -s "$sys/bus/platform" "$sys/devices/platform/i2c-gpio/subsystem"
bus_node "$sys/devices/platform/i2c-gpio" 3
# The links above are absolute under $t; inside the namespace the tree is /sys, so they are made to say so.
find "$sys" -type l | while IFS= read -r l; do
  to=$(readlink "$l"); ln -sfn "/sys${to#"$sys"}" "$l"
done

# in_ns DEVPATH: udevadm test of an add event on DEVPATH, with the made-up /sys, only our rule and an empty /dev (udevadm 255 sets modes and
# makes links for real where it may)
in_ns() {
  # shellcheck disable=SC2016
  SYSTEMD_DEVICE_VERIFY_SYSFS=0 unshare -rm sh -c '
    mount --bind "$1/sys" /sys && mount --bind "$1/rules" /usr/lib/udev/rules.d && mount --bind "$1/empty" /etc/udev && mount --bind "$1/dev" /dev || exit 77
    [ ! -d /run/udev ] || mount --bind "$1/empty" /run/udev || exit 77
    exec udevadm test --action=add --resolve-names=never "$2"' ns "$t" "$1" > "$t/out" 2>&1
}
rc=0
in_ns /sys/devices/usb1/1-1/1-1:1.0/i2c-22/i2c-dev/i2c-22 || rc=$?
if [ "$rc" = 77 ] || grep -q '^unshare:' "$t/out"; then
  echo "test_tof_udev: ok (syntax only: matching SKIPPED: no user namespace here)"
  exit 0
fi
[ "$rc" = 0 ] || fail "udevadm test exits $rc"
grep -Eq '^DEVLINKS=.*/dev/i2c-tof( |$)' "$t/out" || fail "a bus behind i2c-tiny-usb does not get the name /dev/i2c-tof"
for d in /sys/devices/usb1/1-2/1-2:1.0/i2c-23/i2c-dev/i2c-23 /sys/devices/platform/i2c-gpio/i2c-3/i2c-dev/i2c-3; do
  in_ns "$d" || fail "udevadm test of $d fails"
  grep -Fq "DEVPATH=${d#/sys}" "$t/out" || fail "udevadm test did not read $d"
  ! grep -q "^DEVLINKS=" "$t/out" || fail "$d gets a name too"
done
echo "test_tof_udev: ok"
