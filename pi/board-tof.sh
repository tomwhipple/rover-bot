#!/bin/sh
# The rover's time-of-flight sensor, a Pololu VL53L8CX carrier (ST VL53L8CX, 7-bit address 0x29), run ON THE PI: by
# pi/deploy.sh, or alone with `make board-tof`. It looks on the bus that slam_tof_dev in /etc/rover.conf names: by default the
# IMU's software I2C bus 3 (/dev/i2c-3: GPIO4 and GPIO17, header pins 7 and 11), or /dev/i2c-tof, a bus of the sensor's own behind
# a USB adapter. docs/2026-12-09-tof-pi-side.md says why and how each is wired (#143).
#
# What this script does: it LOOKS, and changes nothing on the Pi, in either mode: no config.txt line, no overlay, no module, no
# sudo. What the sensor needs is made true elsewhere: bus 3 and i2c-dev at boot by pi/board-imu.sh; the name /dev/i2c-tof by
# pi/60-rover-i2c-tof.rules, which pi/deploy.sh installs. It exists so that `make deploy` and `make deployed` say, every time,
# whether the sensor is fitted and answers, and so that the day it is fitted needs no step by hand.
#
# What it reports:
#   * no sensor fitted (nothing answers at 0x29 on its bus): one clear line, exit 0.
#   * the sensor answers: it is there; `tof_dump --stats` is the next step (the firmware upload and the
#     first frame take a few seconds).
#   * its bus is not there at all: said, exit 2. For bus 3, the IMU's own script is what makes it (board-imu.sh); for a USB
#     adapter's bus, what is missing: the adapter itself, the kernel's driver, i2c-dev or the udev rule.
#   * something answers at 0x29 on another bus of the three (bus 3, /dev/i2c-tof, bus 1): said, exit 3. Bus 1 is the clock's, where
#     the sensor must NOT be: the motors' noise broke the IMU's link there, docs/2026-12-07-imu-own-bus.md. The other buses are
#     probed only when the sensor's own is silent, one read at 0x29 each; nothing else there has that address.
#
# The probe is one read of one byte at 0x29 (I2C_SLAVE 0x0703, then a read): the sensor acknowledges its
# address whenever it is powered and its LPn pin is high, with or without firmware, and the read leaves its
# state alone. On the shared bus it is a short transaction between the IMU's polls.
# The probe needs no i2c-tools: a few lines of python3, which is on the Pi.
#
# Usage: board-tof.sh           report
#        board-tof.sh --check   the same (this script changes nothing either way; --check is what
#                               `make deployed` runs, and is accepted so the board scripts all take it)
#
# Exit status: 0 the sensor answers, or none is fitted; 2 no device node for its bus; 3 it answers on another bus;
# 64 unknown argument.
#
# Environment: CONF (default /etc/rover.conf). For the test (pi/test_board_tof.sh) only:
# BOARD_TOF_BUS3 (default /dev/i2c-3), BOARD_TOF_USB_DEV (default /dev/i2c-tof), BOARD_TOF_OLD_DEV
# (default /dev/i2c-1), BOARD_TOF_ADDR (default 0x29), BOARD_TOF_PROBE (a command run with the device path as
# $1 and the address as $2 instead of the python probe; its exit status is the answer), BOARD_TOF_SYS (default /sys),
# BOARD_TOF_RULE (default /etc/udev/rules.d/60-rover-i2c-tof.rules).
set -eu

conf=${CONF:-/etc/rover.conf}
bus3=${BOARD_TOF_BUS3:-/dev/i2c-3}
usbdev=${BOARD_TOF_USB_DEV:-/dev/i2c-tof}
olddev=${BOARD_TOF_OLD_DEV:-/dev/i2c-1}
addr=${BOARD_TOF_ADDR:-0x29}
sys=${BOARD_TOF_SYS:-/sys}
rule=${BOARD_TOF_RULE:-/etc/udev/rules.d/60-rover-i2c-tof.rules}
case "${1:-}" in
  ""|--check) ;;
  *) echo "usage: board-tof.sh [--check]" >&2; exit 64 ;;
esac
[ $# -le 1 ] || { echo "usage: board-tof.sh [--check]" >&2; exit 64; }

# The setting as the programs read it (pi/rover_conf.hpp): '#' starts a comment, blanks trimmed, the last line of a key wins.
set_dev=""
if [ -r "$conf" ]; then
  set_dev=$(sed -n 's/#.*//; s/^[[:space:]]*slam_tof_dev[[:space:]]*=[[:space:]]*//p' "$conf" | sed 's/[[:space:]]*$//' | tail -n 1)
fi
dev=${set_dev:-$bus3}

# answers DEV: the address acknowledges and a one-byte read succeeds.
answers() {
  if [ -n "${BOARD_TOF_PROBE:-}" ]; then
    sh -c "$BOARD_TOF_PROBE" probe "$1" "$addr" >/dev/null 2>&1
  else
    python3 -c "import fcntl, sys
fd = open(sys.argv[1], 'rb', buffering=0)
fcntl.ioctl(fd, 0x0703, int(sys.argv[2], 0))
sys.exit(0 if len(fd.read(1)) == 1 else 1)" "$1" "$addr" >/dev/null 2>&1
  fi
}

# bus_name DEV: what the reports call it ("I2C bus 3 (/dev/i2c-3)"; a symlink with the node it leads to).
bus_name() {
  if [ "$1" = "$bus3" ]; then echo "I2C bus 3 ($1)"
  elif [ "$1" = "$olddev" ]; then echo "I2C bus 1 ($1)"
  elif [ -L "$1" ]; then echo "its own bus ($1, now $(readlink -f "$1"))"
  else echo "$1"
  fi
}

# why_no_usb_bus: which link of adapter, driver, i2c-dev, udev rule is missing. The ids are the two that the kernel's i2c-tiny-usb
# driver binds (drivers/i2c/busses/i2c-tiny-usb.c, i2c_tiny_usb_table).
why_no_usb_bus() {
  [ -e "$rule" ] || echo "board-tof: the udev rule that makes the name is not installed ($rule): make deploy" >&2
  found=""
  for d in "$sys"/bus/usb/devices/*; do
    [ -r "$d/idVendor" ] && [ -r "$d/idProduct" ] || continue
    case "$(cat "$d/idVendor"):$(cat "$d/idProduct")" in 0403:c631|1c40:0534) found=$d ;; esac
  done
  if [ -z "$found" ]; then
    echo "board-tof: no USB I2C adapter is plugged in (no USB device 0403:c631 or 1c40:0534)" >&2
  elif [ ! -d "$sys/bus/usb/drivers/i2c-tiny-usb" ]; then
    echo "board-tof: the USB I2C adapter is plugged in, but the kernel's i2c_tiny_usb driver is not loaded (modinfo i2c_tiny_usb says whether this kernel has it)" >&2
  elif [ ! -d "$sys/class/i2c-dev" ]; then
    echo "board-tof: the USB I2C adapter is plugged in, but i2c-dev is not loaded: make board-imu" >&2
  else
    echo "board-tof: the USB I2C adapter is plugged in and its driver loaded, but its bus has no name: see journalctl -k, and plug it in again" >&2
  fi
}

if [ ! -e "$dev" ]; then
  if [ "$dev" = "$bus3" ]; then
    echo "board-tof: no $dev: the IMU's bus 3 is not there (pi/board-imu.sh makes it); the time-of-flight sensor was not looked for" >&2
  else
    echo "board-tof: no $dev, the bus slam_tof_dev names: the time-of-flight sensor is absent" >&2
    [ "$dev" != "$usbdev" ] || why_no_usb_bus
  fi
  exit 2
fi
if answers "$dev"; then
  echo "board-tof: the VL53L8CX answers at $addr on $(bus_name "$dev"); tof_dump --stats reads it (its first start takes seconds: the firmware goes over the bus)"
  exit 0
fi
for other in "$bus3" "$usbdev"; do
  if [ "$other" != "$dev" ] && [ -e "$other" ] && answers "$other"; then
    echo "board-tof: something answers at $addr on $(bus_name "$other"), not on $(bus_name "$dev") where roverslam looks: set slam_tof_dev = $other in $conf, or move the sensor's wires" >&2
    exit 3
  fi
done
if [ "$olddev" != "$dev" ] && [ -e "$olddev" ] && answers "$olddev"; then
  echo "board-tof: something answers at $addr on I2C bus 1 ($olddev), the clock's bus, not on $(bus_name "$dev"): the sensor is wired to header pins 3 and 5; it belongs on pin 7 (SDA) and pin 11 (SCL), as the IMU is, or on its USB adapter" >&2
  exit 3
fi
echo "board-tof: no time-of-flight sensor fitted (nothing answers at $addr on $(bus_name "$dev")); that is not an error"
exit 0
