#!/bin/sh
# The rover's IMU, a BNO085 at address 0x4B on its OWN I2C bus, a software one on GPIO4 and GPIO17
# (#43), run ON THE PI: by pi/deploy.sh, or alone with `make board-imu`.
#
# Why not bus 1. The IMU first sat on the Pi's hardware bus 1 (header pins 3 and 5), which it shared with
# the aLaMode board's clock chip. Whenever the motors ran, its reads failed and the hub restarted, with a
# short shielded twisted cable too; the clock chip on the same bus returned corrupted bytes only while the
# motors ran: the noise is on bus 1 itself (docs/2026-12-07-imu-own-bus.md). On its own bus, the same two
# pivots gave no failed read and no restart. The clock chip stays on bus 1 (pi/board-clock.sh).
#
# The wiring: SDA to header pin 7 (GPIO4), SCL to header pin 11 (GPIO17). GPIO18 (header pin 12) is
# never used: it is the ATmega's reset line (pi/flash-alamode.sh).
#
# What this script makes true, at every boot and now:
#   * config.txt, under [all], once each: the line
#         dtoverlay=i2c-gpio,bus=3,i2c_gpio_sda=4,i2c_gpio_scl=17,i2c_gpio_delay_us=<delay>
#     (the kernel's bit-banged I2C bus, number 3: /dev/i2c-3) and the line gpio=4,17=pu (the firmware
#     pulls both pins up at boot; the i2c-gpio overlay has no pull-up parameter of its own, and the
#     bit-banged bus drives the pins open-drain). A stale i2c-gpio line for bus 3 (another delay) is
#     replaced, never doubled.
#   * the running boot gets the same without a reboot: the overlay is loaded when the bus is not there
#     (`dtoverlay i2c-gpio bus=3 ...`), and the pull-ups are set (`pinctrl set 4 pu`, `pinctrl set 17 pu`).
#   * the i2c-dev module loads at every boot (the line `i2c-dev` in /etc/modules-load.d/rover-i2c.conf),
#     and now, so that /dev/i2c-3 exists for user programs.
#   * bus 1's speed. Its 400 kHz setting (dtparam=i2c_arm_baudrate=400000) existed only for the IMU, and
#     it is dropped: bus 1 now carries the clock chip alone, which needs no speed, and a slower bus is
#     the less noise-sensitive one, so the kernel's 100 kHz is kept (BOARD_IMU_BAUD=400000 sets it back).
#     Bus 1 stays enabled (dtparam=i2c_arm=on, board-clock.sh's line, is not touched here).
#   * it reports whether the IMU answers at 0x4B on bus 3, says plainly when it answers on bus 1 instead
#     (the old wiring: move SDA to pin 7 and SCL to pin 11) or nowhere.
#
# The delay. i2c_gpio_delay_us is the kernel's busy-wait per half bit: 2 is what the IMU ran on without a
# failed read (2026-12-07). The bit-banged bus costs CPU in proportion to the time on the wire, so 1
# (about 200 kHz, half the busy-wait per bit) would halve that cost; it has not been tried on the
# rover. Change it only with a test on the rover: the one variable DELAY_US below, or BOARD_IMU_DELAY_US=1;
# the change takes effect at the next boot, or after `sudo dtoverlay -r i2c-gpio` and a new run of this script.
#
# Usage: board-imu.sh           set up and report
#        board-imu.sh --check   report only; no sudo, no changes. Also says whether each config line and
#                               the modules file are right, so a Pi that works now but would lose the bus
#                               at a reboot shows.
# Sudo is used only for config.txt and the modules file when not writable, for modprobe, dtoverlay and
# pinctrl. The probe needs no i2c-tools: it is a few lines of python3, which is on the Pi.
#
# Exit status: 0 the IMU answers on bus 3; 1 bus 3 is there but nothing answers at 0x4B on it (nor on
# bus 1); 2 there is no device node for bus 3; 3 the IMU answers on bus 1, not on bus 3 (old wiring);
# 64 unknown argument.
#
# Environment: BOARD_IMU_DELAY_US (default 2), BOARD_IMU_BAUD (bus 1's speed in Hz that config.txt asks for;
# default "off": no line, the kernel's 100000). For the test (pi/test_board_imu.sh) only: BOARD_IMU_CONFIG
# (default /boot/firmware/config.txt), BOARD_IMU_BUSFREQ (default bus 1's controller clock-frequency in
# /proc/device-tree), BOARD_IMU_MODULES (default /etc/modules-load.d/rover-i2c.conf), BOARD_IMU_DEV (default
# /dev/i2c-3), BOARD_IMU_ADAPTER (default /sys/class/i2c-adapter/i2c-3: it exists while the overlay's bus
# is registered), BOARD_IMU_OLD_DEV (default /dev/i2c-1), BOARD_IMU_PROBE (a command run with the device
# path as $1 instead of the python probe; its exit status is the answer). With BOARD_IMU_DEV set the script
# never calls modprobe.
set -eu

BUS=3
SDA=4      # header pin 7
SCL=17     # header pin 11 (GPIO18, pin 12, is the ATmega's reset: never here)
DELAY_US=${BOARD_IMU_DELAY_US:-2}

mods=${BOARD_IMU_MODULES:-/etc/modules-load.d/rover-i2c.conf}
dev=${BOARD_IMU_DEV:-/dev/i2c-$BUS}
adapter=${BOARD_IMU_ADAPTER:-/sys/class/i2c-adapter/i2c-$BUS}
olddev=${BOARD_IMU_OLD_DEV:-/dev/i2c-1}
cfg=${BOARD_IMU_CONFIG:-/boot/firmware/config.txt}
busfreq=${BOARD_IMU_BUSFREQ:-/proc/device-tree/soc/i2c@7e804000/clock-frequency}
baud=${BOARD_IMU_BAUD:-off}
case "$baud" in off|[0-9]*) ;; *) echo "board-imu: BOARD_IMU_BAUD must be a number or off" >&2; exit 64 ;; esac
case "$DELAY_US" in ''|*[!0-9]*) echo "board-imu: BOARD_IMU_DELAY_US must be a whole number" >&2; exit 64 ;; esac
[ "$DELAY_US" -ge 1 ] && [ "$DELAY_US" -le 50 ] || { echo "board-imu: BOARD_IMU_DELAY_US must be 1 to 50" >&2; exit 64; }
overlay_line="dtoverlay=i2c-gpio,bus=$BUS,i2c_gpio_sda=$SDA,i2c_gpio_scl=$SCL,i2c_gpio_delay_us=$DELAY_US"
pull_line="gpio=$SDA,$SCL=pu"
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

# Replaces the file $1 with the contents of $2, through sudo where it is not writable.
put_file() {
  if writable "$1"; then cat "$2" > "$1"; else sudo tee "$1" < "$2" >/dev/null; fi
}

# The IMU answers when the node opens, address 0x4B is selected (I2C_SLAVE is 0x0703) and a 4-byte
# read succeeds (the start of the BNO085's next packet header). BOARD_IMU_PROBE replaces the probe; it
# gets the device as $1.
answers() {
  if [ -n "${BOARD_IMU_PROBE:-}" ]; then
    sh -c "$BOARD_IMU_PROBE" probe "$1" >/dev/null 2>&1
  else
    python3 -c "import fcntl, sys
fd = open(sys.argv[1], 'rb', buffering=0)
fcntl.ioctl(fd, 0x0703, 0x4B)
sys.exit(0 if len(fd.read(4)) == 4 else 1)" "$1" >/dev/null 2>&1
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

# Bus 1's speed: the line dtparam=i2c_arm_baudrate=N in config.txt, which the firmware reads at boot.
# $baud = off (the default) removes it, which leaves the kernel's 100 kHz at the next boot; a number
# puts it straight after the dtparam=i2c_arm=on line, in the [all] section where board-clock.sh put that.
# A line with another value is replaced, never doubled. The running speed is the i2c controller's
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
      put_file "$cfg" "$new"
      rm -f "$new"
      echo "board-imu: $cfg now has '${want:-no baudrate line}'"
    fi
  else
    echo "board-imu: $cfg has '${have:-no baudrate line}'"
  fi
else
  echo "board-imu: no $cfg; the bus speed and the IMU's own bus are not set" >&2
fi
if [ -r "$busfreq" ]; then
  running=$(od -An -tu1 -N4 "$busfreq" | awk '{ print $1 * 16777216 + $2 * 65536 + $3 * 256 + $4 }')
  echo "board-imu: bus 1 runs at $running Hz"
  fileval=$(baud_line | sed 's/^.*=//')
  [ -n "$fileval" ] || fileval=100000
  if [ "$running" != "$fileval" ]; then
    echo "board-imu: config.txt says $fileval Hz (100000 where it has no line); that takes effect at the next boot"
  fi
else
  echo "board-imu: cannot read bus 1's speed ($busfreq)" >&2
fi

# The IMU's own bus in config.txt: the overlay line and the pull-up line, each exactly once under [all].
# Any other i2c-gpio line for bus 3 (a stale delay) and any other gpio=4,17 line go; lines for other
# pins or buses are never touched.
over_re='^dtoverlay=i2c-gpio,.*bus=3(,|$)'
pull_re="^gpio=$SDA,$SCL="
if [ -f "$cfg" ]; then
  ok=1
  for pair in "$overlay_line|$over_re" "$pull_line|$pull_re"; do
    line=${pair%%|*}; re=${pair#*|}
    exact=$(grep -cxF "$line" "$cfg" || true)
    anyn=$(grep -cE "$re" "$cfg" || true)
    if [ "$exact" = 1 ] && [ "$anyn" = 1 ]; then
      echo "board-imu: $cfg has $line"
    else
      ok=0
      echo "board-imu: $cfg lacks exactly one $line; the IMU's bus is lost at the next boot" >&2
    fi
  done
  if [ "$ok" = 0 ] && [ "$check" = 0 ]; then
    new=$(mktemp)
    { grep -vE "$over_re" "$cfg" | grep -vE "$pull_re" || true
      printf '\n# The rover'"'"'s IMU on its own software I2C bus (SDA pin 7, SCL pin 11), added by make deploy\n[all]\n%s\n%s\n' "$overlay_line" "$pull_line"
    } > "$new"
    put_file "$cfg" "$new"
    rm -f "$new"
    echo "board-imu: $cfg now has $overlay_line and $pull_line"
  fi
fi

# For the running boot (no reboot after a deploy): the module for the device node, then the bus from the
# overlay when it is not registered, then the pull-ups. BOARD_IMU_DEV is the test's stand-in for the node,
# so a run against it never reaches modprobe (the test's sudo is a stub, which is what runs dtoverlay and
# pinctrl there).
if [ "$check" = 0 ]; then
  if [ ! -e "$dev" ] && [ -z "${BOARD_IMU_DEV:-}" ]; then
    sudo modprobe i2c-dev >/dev/null 2>&1 || true
  fi
  if [ ! -e "$adapter" ]; then
    sudo dtoverlay i2c-gpio "bus=$BUS" "i2c_gpio_sda=$SDA" "i2c_gpio_scl=$SCL" "i2c_gpio_delay_us=$DELAY_US" >/dev/null 2>&1 || true
    echo "board-imu: loaded the i2c-gpio overlay for bus $BUS (delay $DELAY_US us)"
    # The pull-ups for this boot too (config.txt's gpio= line sets them only at the next boot).
    if command -v pinctrl >/dev/null 2>&1; then
      sudo pinctrl set "$SDA" pu >/dev/null 2>&1 || true
      sudo pinctrl set "$SCL" pu >/dev/null 2>&1 || true
    else
      echo "board-imu: no pinctrl; the pull-ups on GPIO$SDA and GPIO$SCL come from config.txt at the next boot" >&2
    fi
  fi
  for _ in 1 2 3 4 5 6; do [ -e "$dev" ] && break; sleep 0.5; done
fi

if [ -f "$mods" ] && grep -qx i2c-dev "$mods"; then
  echo "board-imu: $mods has i2c-dev"
else
  echo "board-imu: $mods lacks i2c-dev; the bus is not loaded at the next boot" >&2
fi

if [ ! -e "$adapter" ]; then
  echo "board-imu: I2C bus $BUS is not there (no $adapter); the i2c-gpio overlay is not loaded" >&2
fi
if [ ! -e "$dev" ]; then
  echo "board-imu: no $dev; i2c-dev is not loaded or the IMU's bus is not" >&2
  exit 2
fi
echo "board-imu: $dev is present"

if answers "$dev"; then
  echo "board-imu: the IMU answers at 0x4B on I2C bus $BUS ($dev)"
  exit 0
fi
if [ -e "$olddev" ] && answers "$olddev"; then
  echo "board-imu: the IMU answers at 0x4B on I2C bus 1 ($olddev), not on bus $BUS: it is still wired the old way; move SDA to header pin 7 (GPIO4) and SCL to pin 11 (GPIO17), which roverslam reads (slam_imu_dev = $dev)" >&2
  exit 3
fi
echo "board-imu: nothing answers at 0x4B on I2C bus $BUS (nor on bus 1); check the IMU's wiring (SDA to pin 7, SCL to pin 11; SDA and SCL swapped holds the whole bus), its 3.3 V supply and the pull-ups" >&2
exit 1
