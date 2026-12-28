#!/bin/sh
# pi/board-tof.sh as it is, against stand-ins for the I2C device nodes (BOARD_TOF_BUS3, BOARD_TOF_USB_DEV, BOARD_TOF_OLD_DEV) and
# a probe that answers or not by the device it is given (BOARD_TOF_PROBE). It must change nothing: no sudo on
# PATH at all (a call to it would fail the run), and nothing written beside the output. Needs no root and
# touches none of the machine's own buses.
set -eu
mkdir -p build/test
t=$(cd "$(mktemp -d build/test/board-tof.XXXXXX)" && pwd)
trap 'rm -rf "$t"' EXIT
trap 'exit 1' HUP INT TERM
export BOARD_TOF_BUS3="$t/i2c-3" BOARD_TOF_USB_DEV="$t/i2c-tof" BOARD_TOF_OLD_DEV="$t/i2c-1" CONF="$t/rover.conf" BOARD_TOF_SYS="$t/sys" BOARD_TOF_RULE="$t/rule"
script=pi/board-tof.sh

fail() { echo "FAIL: board-tof: $1"; [ ! -s "$t/out" ] || sed 's/^/  output: /' "$t/out"; exit 1; }
# run [ARG]: the output into $t/out, the exit status into $rc, with $probe as the probe.
run() { rc=0; BOARD_TOF_PROBE=$probe sh "$script" "$@" > "$t/out" 2>&1 || rc=$?; }
expect_rc() { [ "$rc" = "$1" ] || fail "$2: exit $rc, wanted $1"; }
says() { grep -Fq -- "$1" "$t/out" || fail "$2: the output lacks '$1'"; }

# no bus 3
probe=true
rm -f "$t/i2c-3" "$t/i2c-1"
run; expect_rc 2 "no bus 3"
says "no $t/i2c-3" "no bus 3"
says "board-imu.sh" "no bus 3"

# bus 3 there, nothing answers: today's rover. Not an error.
: > "$t/i2c-3"
probe=false
run; expect_rc 0 "no sensor"
says "no time-of-flight sensor fitted" "no sensor"
says "not an error" "no sensor"
run --check; expect_rc 0 "no sensor, --check"
says "no time-of-flight sensor fitted" "no sensor, --check"

# the sensor answers on bus 3 (the probe answers for the node it is given)
probe='[ "$1" = "'"$t"'/i2c-3" ] && [ "$2" = 0x29 ]'
run; expect_rc 0 "the sensor answers"
says "the VL53L8CX answers at 0x29 on I2C bus 3" "the sensor answers"
says "tof_dump" "the sensor answers"

# it answers on bus 1 only: the wrong wiring, said
: > "$t/i2c-1"
probe='[ "$1" = "'"$t"'/i2c-1" ]'
run; expect_rc 3 "wired to bus 1"
says "on I2C bus 1" "wired to bus 1"
says "pin 7" "wired to bus 1"

# nothing on either: still fine
probe=false
run; expect_rc 0 "nothing on either bus"

# the address is passed to the probe as given
probe='[ "$2" = 0x29 ]'
run; expect_rc 0 "the default address"
export BOARD_TOF_ADDR=0x30
run; expect_rc 0 "another address, nothing answers (the probe wants 0x29)"
says "0x30" "another address is the one reported"
unset BOARD_TOF_ADDR

# a bad argument
rc=0; sh "$script" --apply > "$t/out" 2>&1 || rc=$?
expect_rc 64 "a bad argument"
rc=0; sh "$script" --check extra > "$t/out" 2>&1 || rc=$?
expect_rc 64 "two arguments"

# --- a bus of the sensor's own: slam_tof_dev names it (#143, option C) ---
# the setting is read as the programs read it: a comment is none, blanks and a trailing comment go, the last line wins
printf '# slam_tof_dev = /dev/no-such\nslam_tof_hz = 5\n' > "$t/rover.conf"
probe='[ "$1" = "'"$t"'/i2c-3" ]'
run; expect_rc 0 "a commented setting: bus 3"
says "answers at 0x29 on I2C bus 3" "a commented setting: bus 3"
printf 'slam_tof_dev = /dev/no-such\n  slam_tof_dev =  %s  # its own bus\n' "$t/i2c-tof" > "$t/rover.conf"

# the name is absent: said with what is missing, and nothing is probed
probe='touch "'"$t"'/probed"'
run; expect_rc 2 "no USB bus"
says "no $t/i2c-tof, the bus slam_tof_dev names: the time-of-flight sensor is absent" "no USB bus"
says "udev rule that makes the name is not installed" "no USB bus, no rule"
says "no USB I2C adapter is plugged in" "no USB bus, no adapter"
[ ! -e "$t/probed" ] || fail "no USB bus: something was probed"
: > "$t/rule"
u=$t/sys/bus/usb/devices/1-1
mkdir -p "$u" "$t/sys/bus/usb/devices/1-1:1.0"
printf '0403\n' > "$u/idVendor"; printf '6001\n' > "$u/idProduct"
run; expect_rc 2 "another USB device"
says "no USB I2C adapter is plugged in" "another USB device"
! grep -Fq "udev rule" "$t/out" || fail "the rule is there, and said to be missing"
for id in 0403:c631 1c40:0534; do
  printf '%s\n' "${id%:*}" > "$u/idVendor"; printf '%s\n' "${id#*:}" > "$u/idProduct"
  run; expect_rc 2 "adapter $id, no driver"
  says "i2c_tiny_usb driver is not loaded" "adapter $id, no driver"
done
mkdir -p "$t/sys/bus/usb/drivers/i2c-tiny-usb"
run; expect_rc 2 "adapter, no i2c-dev"
says "i2c-dev is not loaded" "adapter, no i2c-dev"
mkdir -p "$t/sys/class/i2c-dev"
run; expect_rc 2 "adapter, driver, no name"
says "its bus has no name" "adapter, driver, no name"

# the name is there (a symlink, as udev makes it): the sensor answers, does not, or is still on the old bus
: > "$t/i2c-22"; ln -s i2c-22 "$t/i2c-tof"
probe='[ "$1" = "'"$t"'/i2c-tof" ]'
run; expect_rc 0 "the sensor on its own bus"
says "the VL53L8CX answers at 0x29 on its own bus ($t/i2c-tof, now $t/i2c-22)" "the sensor on its own bus"
probe=false
run; expect_rc 0 "the USB bus with no sensor"
says "no time-of-flight sensor fitted (nothing answers at 0x29 on its own bus" "the USB bus with no sensor"
probe='[ "$1" = "'"$t"'/i2c-3" ]'
run; expect_rc 3 "the setting changed, the wires not"
says "on I2C bus 3 ($t/i2c-3), not on its own bus" "the setting changed, the wires not"
rm -f "$t/rover.conf"
probe='[ "$1" = "'"$t"'/i2c-tof" ]'
run; expect_rc 3 "the wires moved, the setting not"
says "set slam_tof_dev = $t/i2c-tof" "the wires moved, the setting not"

# nothing was written beside the output and the stand-ins
extra=$(ls "$t" | grep -vxE 'out|i2c-1|i2c-3|i2c-22|i2c-tof|sys|rule' || true)
[ -z "$extra" ] || fail "the script left files behind: $extra"

echo "test_board_tof: ok"
