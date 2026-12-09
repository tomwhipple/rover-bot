#!/bin/sh
# The rover's time-of-flight sensor, a Pololu VL53L8CX carrier (ST VL53L8CX, 7-bit address 0x29) on the
# IMU's software I2C bus 3 (GPIO4 and GPIO17, header pins 7 and 11), run ON THE PI: by pi/deploy.sh, or
# alone with `make board-tof`. docs/2026-12-09-tof-pi-side.md says why that bus and how it is wired (#143).
#
# What this script does: it LOOKS. The sensor shares bus 3 with the IMU, so everything it needs (the bus,
# its speed, i2c-dev at boot, the pull-ups) is what pi/board-imu.sh already makes true, and this script
# changes nothing on the Pi: no config.txt line, no overlay, no module, no sudo, in either mode. It
# exists so that `make deploy` and `make deployed` say, every time, whether the sensor is fitted and
# answers, and so that the day it is fitted needs no step by hand.
#
# What it reports:
#   * no sensor fitted (nothing answers at 0x29 on bus 3): one clear line, exit 0. That is today's rover.
#   * the sensor answers: it is there; `tof_dump --stats` is the next step (the firmware upload and the
#     first frame take a few seconds on this bus).
#   * bus 3 is not there at all: the IMU's own script is what makes it (board-imu.sh); said, exit 2.
#   * something answers at 0x29 on bus 1 (the clock's bus, where the sensor must NOT be: the motors' noise
#     broke the IMU's link there, docs/2026-12-07-imu-own-bus.md): said, exit 3. Bus 1 is probed only for
#     that, one read at 0x29; it has the DS3231 at 0x68 and nothing else, so nothing there is disturbed.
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
# Exit status: 0 the sensor answers, or none is fitted; 2 no device node for bus 3; 3 it answers on bus 1;
# 64 unknown argument.
#
# Environment, for the test (pi/test_board_tof.sh) only: BOARD_TOF_DEV (default /dev/i2c-3), BOARD_TOF_OLD_DEV
# (default /dev/i2c-1), BOARD_TOF_ADDR (default 0x29), BOARD_TOF_PROBE (a command run with the device path as
# $1 and the address as $2 instead of the python probe; its exit status is the answer).
set -eu

dev=${BOARD_TOF_DEV:-/dev/i2c-3}
olddev=${BOARD_TOF_OLD_DEV:-/dev/i2c-1}
addr=${BOARD_TOF_ADDR:-0x29}
case "${1:-}" in
  ""|--check) ;;
  *) echo "usage: board-tof.sh [--check]" >&2; exit 64 ;;
esac
[ $# -le 1 ] || { echo "usage: board-tof.sh [--check]" >&2; exit 64; }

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

if [ ! -e "$dev" ]; then
  echo "board-tof: no $dev: the IMU's bus 3 is not there (pi/board-imu.sh makes it); the time-of-flight sensor was not looked for" >&2
  exit 2
fi
if answers "$dev"; then
  echo "board-tof: the VL53L8CX answers at $addr on I2C bus 3 ($dev); tof_dump --stats reads it (its first start takes seconds: the firmware goes over the bus)"
  exit 0
fi
if [ -e "$olddev" ] && answers "$olddev"; then
  echo "board-tof: something answers at $addr on I2C bus 1 ($olddev), the clock's bus, not on bus 3: the sensor is wired to header pins 3 and 5; it belongs on pin 7 (SDA) and pin 11 (SCL), as the IMU is" >&2
  exit 3
fi
echo "board-tof: no time-of-flight sensor fitted (nothing answers at $addr on I2C bus 3); that is not an error"
exit 0
