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
# Environment: BOARD_IMU_BAUD, the I2C bus speed in Hz that config.txt asks for (default 400000;
# "off" removes the line, which leaves the kernel's 100000). The bus speed only changes at a reboot.
# For the test (pi/test_board_imu.sh) only: BOARD_IMU_CONFIG (default /boot/firmware/config.txt),
# BOARD_IMU_BUSFREQ (default the controller's clock-frequency in /proc/device-tree), BOARD_IMU_MODULES (default
# /etc/modules-load.d/rover-i2c.conf), BOARD_IMU_DEV (default /dev/i2c-1), BOARD_IMU_PROBE (a command
# run instead of the python probe; its exit status is the answer). With BOARD_IMU_DEV set the script
# never calls modprobe.
set -eu

mods=${BOARD_IMU_MODULES:-/etc/modules-load.d/rover-i2c.conf}
dev=${BOARD_IMU_DEV:-/dev/i2c-1}
cfg=${BOARD_IMU_CONFIG:-/boot/firmware/config.txt}
busfreq=${BOARD_IMU_BUSFREQ:-/proc/device-tree/soc/i2c@7e804000/clock-frequency}
baud=${BOARD_IMU_BAUD:-400000}
case "$baud" in off|[0-9]*) ;; *) echo "board-imu: BOARD_IMU_BAUD must be a number or off" >&2; exit 64 ;; esac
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

# The bus speed. The BNO085 corrupts packets and resets itself at the kernel's default 100 kHz
# (#43), so the bus is asked to run at $baud: the line dtparam=i2c_arm_baudrate=N in config.txt,
# which the firmware reads at boot (the DS3231 on the same bus supports 400 kHz). The line goes
# straight after the dtparam=i2c_arm=on line, in the [all] section where board-clock.sh put that;
# a line with another value is replaced, never doubled. BOARD_IMU_BAUD=off removes the line, which
# leaves the kernel's 100 kHz at the next boot. The running speed is the i2c controller's
# clock-frequency in the device tree, which the firmware sets from that line at boot.
baud_line() { grep -E '^dtparam=i2c_arm_baudrate=' "$cfg" 2>/dev/null | tail -n 1 || true; }

if [ -f "$cfg" ]; then
  want=""
  [ "$baud" = off ] || want="dtparam=i2c_arm_baudrate=$baud"
  have=$(baud_line)
  nlines=$(grep -cE '^dtparam=i2c_arm_baudrate=' "$cfg" || true)
  if [ "$have" != "$want" ] || [ "$nlines" -gt 1 ]; then
    if [ "$check" = 1 ]; then
      echo "board-imu: $cfg has '${have:-no baudrate line}', wanted '${want:-no baudrate line}'" >&2
    else
      new=$(mktemp)
      if [ -z "$want" ]; then
        grep -vE '^dtparam=i2c_arm_baudrate=' "$cfg" > "$new" || true
      elif grep -qx 'dtparam=i2c_arm=on' "$cfg"; then
        # Drop the old baudrate lines, then put the new one after the last i2c_arm=on line.
        last=$(grep -vE '^dtparam=i2c_arm_baudrate=' "$cfg" | grep -nx 'dtparam=i2c_arm=on' | tail -n 1 | cut -d: -f1)
        grep -vE '^dtparam=i2c_arm_baudrate=' "$cfg" | awk -v n="$last" -v l="$want" '{ print } NR == n { print l }' > "$new"
      else
        { grep -vE '^dtparam=i2c_arm_baudrate=' "$cfg"; printf '\n# The rover'"'"'s I2C bus speed, added by make deploy\n[all]\ndtparam=i2c_arm=on\n%s\n' "$want"; } > "$new"
      fi
      if writable "$cfg"; then cat "$new" > "$cfg"; else sudo tee "$cfg" < "$new" >/dev/null; fi
      rm -f "$new"
      echo "board-imu: $cfg now has '${want:-no baudrate line}'"
    fi
  else
    echo "board-imu: $cfg has '${have:-no baudrate line}'"
  fi
else
  echo "board-imu: no $cfg; the bus speed is not set" >&2
fi
if [ -r "$busfreq" ]; then
  running=$(od -An -tu1 -N4 "$busfreq" | awk '{ print $1 * 16777216 + $2 * 65536 + $3 * 256 + $4 }')
  echo "board-imu: the bus runs at $running Hz"
  fileval=$(baud_line | sed 's/^.*=//')
  [ -n "$fileval" ] || fileval=100000
  if [ "$running" != "$fileval" ]; then
    echo "board-imu: config.txt says $fileval Hz (100000 where it has no line); that takes effect at the next boot"
  fi
else
  echo "board-imu: cannot read the bus speed ($busfreq)" >&2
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