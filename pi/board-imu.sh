#!/bin/sh
# The rover's IMU, a BNO085 on the Pi's I2C bus 1 at address 0x4B (#43), run ON THE PI: by
# pi/deploy.sh, or alone with `make board-imu`.
#
# User programs reach I2C through /dev/i2c-1, which the kernel creates only while the i2c-dev module
# is loaded, and nothing loads it at boot. This script makes the module load at every boot (the
# single line `i2c-dev` in /etc/modules-load.d/rover-i2c.conf, which the kernel reads at boot), loads
# it now when the device node is missing, and reports whether the IMU answers. It needs no
# i2c-tools: the probe is a few lines of python3, which is on the Pi.
#
# Usage: board-imu.sh           set up and report: add the line to the modules file where missing,
#                               load i2c-dev for the running boot if there is no device node, then
#                               report
#        board-imu.sh --check   report only; no sudo, no changes. Also says whether the modules file
#                               has the line, so a Pi that works now but would lose the bus at a
#                               reboot shows.
# Sudo is used only for the modules file when it is not writable, and for modprobe.
#
# Exit status: 0 the IMU answers; 1 the bus is there but nothing answers at 0x4B; 2 there is no
# device node; 64 unknown argument.
#
# Environment, for the test (pi/test_board_imu.sh) only: BOARD_IMU_MODULES (default
# /etc/modules-load.d/rover-i2c.conf), BOARD_IMU_DEV (default /dev/i2c-1), BOARD_IMU_PROBE (a command
# run instead of the python probe; its exit status is the answer). With BOARD_IMU_DEV set the script
# never calls modprobe.
set -eu

mods=${BOARD_IMU_MODULES:-/etc/modules-load.d/rover-i2c.conf}
dev=${BOARD_IMU_DEV:-/dev/i2c-1}
check=0
case "${1:-}" in
  "") ;;
  --check) check=1 ;;
  *) echo "usage: board-imu.sh [--check]" >&2; exit 64 ;;
esac
[ $# -le 1 ] || { echo "usage: board-imu.sh [--check]" >&2; exit 64; }

# True where the file can be written without sudo: the file itself, or its directory when it does
# not exist yet. The modules file is root's on the Pi; the test's stand-in is the writable case.
writable() {
  if [ -e "$1" ]; then [ -w "$1" ]; else [ -w "$(dirname "$1")" ]; fi
}

# The IMU answers when the node opens, address 0x4B is selected (I2C_SLAVE is 0x0703) and a 4-byte
# read succeeds (the start of the BNO085's next packet header). BOARD_IMU_PROBE replaces the probe.
answers() {
  if [ -n "${BOARD_IMU_PROBE:-}" ]; then
    sh -c "$BOARD_IMU_PROBE" >/dev/null 2>&1
  else
    python3 -c "import fcntl, sys
fd = open(sys.argv[1], 'rb', buffering=0)
fcntl.ioctl(fd, 0x0703, 0x4B)
sys.exit(0 if len(fd.read(4)) == 4 else 1)" "$dev" >/dev/null 2>&1
  fi
}

# The line must be there for the bus to load at the next boot; append it where it is missing.
missing=0
if [ -f "$mods" ]; then
  grep -qx i2c-dev "$mods" || missing=1
else
  missing=1
fi
if [ "$missing" = 1 ] && [ "$check" = 0 ]; then
  if writable "$mods"; then
    printf 'i2c-dev\n' >> "$mods"
  else
    printf 'i2c-dev\n' | sudo tee -a "$mods" >/dev/null
  fi
  echo "board-imu: added i2c-dev to $mods"
fi

# Load the module for the running boot when the device node is missing. BOARD_IMU_DEV is the test's
# stand-in for the node, so a run against it never reaches modprobe.
if [ "$check" = 0 ] && [ ! -e "$dev" ] && [ -z "${BOARD_IMU_DEV:-}" ]; then
  sudo modprobe i2c-dev >/dev/null 2>&1 || true
  for _ in 1 2 3 4 5 6; do [ -e "$dev" ] && break; sleep 0.5; done
fi

if [ -f "$mods" ] && grep -qx i2c-dev "$mods"; then
  echo "board-imu: $mods has i2c-dev"
else
  echo "board-imu: $mods lacks i2c-dev; the bus is not loaded at the next boot" >&2
fi

if [ ! -e "$dev" ]; then
  echo "board-imu: no $dev; i2c-dev is not loaded" >&2
  exit 2
fi
echo "board-imu: $dev is present"

if answers; then
  echo "board-imu: the IMU answers at 0x4B on I2C bus 1"
  exit 0
fi
echo "board-imu: nothing answers at 0x4B on I2C bus 1; check the IMU's wiring (SDA and SCL swapped holds the whole bus) and its 3.3 V supply" >&2
exit 1