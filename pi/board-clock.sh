#!/bin/sh
# The aLaMode's battery-backed clock as the Pi's boot clock (#40), run ON THE PI: by pi/deploy.sh, or
# alone with `make board-clock`.
#
# The aLaMode board carries a DS3231 clock chip with a CR1632 cell. It sits on the Pi's I2C bus 1 at
# address 0x68, behind the board's level translator. Without it the Pi starts with the time of its last
# shutdown, and frames captured before NTP synchronises carry that time. Once I2C and the i2c-rtc
# overlay are on, the kernel sets the system clock from the chip when the driver loads (it refuses a
# chip whose oscillator-stopped flag is set, so a dead cell is ignored, not believed) and writes
# NTP-synchronised time back to it every 11 minutes. `hwclock` is not needed and not used.
#
# Usage: board-clock.sh           set up and report: add the two lines to config.txt where missing,
#                                 load them for the running boot if there is no rtc0, then report
#        board-clock.sh --check   report only; no sudo, no changes. Also says whether each config.txt
#                                 line is present, so a Pi that works now but would lose the clock at
#                                 a reboot shows.
# Sudo is used only for the config.txt append and for dtparam/dtoverlay. config.txt only ever gets
# lines appended, under an `[all]` so they apply whatever section the file ended in.
#
# Exit status: 0 the chip answers and is within 2 s of the Pi's clock; 1 it answers but has lost its
# time or is more than 2 s off (the kernel corrects it from network time within 11 minutes of the Pi
# synchronising); 2 it does not answer; 64 unknown argument.
#
# Environment, for the test (pi/test_board_clock.sh) only: BOARD_CLOCK_CONFIG (default
# /boot/firmware/config.txt), BOARD_CLOCK_RTC (default /sys/class/rtc/rtc0).
set -eu

cfg=${BOARD_CLOCK_CONFIG:-/boot/firmware/config.txt}
rtc=${BOARD_CLOCK_RTC:-/sys/class/rtc/rtc0}
wanted="dtparam=i2c_arm=on dtoverlay=i2c-rtc,ds3231"

check=0
case "${1:-}" in
  "") ;;
  --check) check=1 ;;
  *) echo "usage: board-clock.sh [--check]" >&2; exit 64 ;;
esac
[ $# -le 1 ] || { echo "usage: board-clock.sh [--check]" >&2; exit 64; }

missing=""
if [ -f "$cfg" ]; then
  for l in $wanted; do
    if grep -qx "$l" "$cfg"; then
      [ "$check" = 0 ] || echo "board-clock: $cfg has $l"
    else
      missing="$missing$l
"
      [ "$check" = 0 ] || echo "board-clock: $cfg lacks $l; the clock is lost at the next reboot" >&2
    fi
  done
else
  echo "board-clock: no $cfg; the board's clock is not set up" >&2
fi

if [ "$check" = 0 ] && [ -f "$cfg" ]; then
  if [ -n "$missing" ]; then
    printf '\n# The rover'"'"'s aLaMode clock, added by make deploy\n[all]\n%s' "$missing" | sudo tee -a "$cfg" >/dev/null
    echo "board-clock: added to $cfg: $(echo $missing)"
  fi
  if [ ! -e "$rtc" ]; then
    sudo dtparam i2c_arm=on >/dev/null 2>&1 || true
    sudo dtoverlay i2c-rtc ds3231 >/dev/null 2>&1 || true
    for _ in 1 2 3 4 5 6; do [ -e "$rtc" ] && break; sleep 0.5; done
  fi
fi

if [ ! -e "$rtc" ]; then
  echo "board-clock: the board's clock does not answer (DS3231 at 0x68 on I2C bus 1); check the CR1632 cell and the board's U6_OE jumper (the level translator's enable)" >&2
  exit 2
fi
if ! chip=$(cat "$rtc/since_epoch" 2>/dev/null) || [ -z "$chip" ]; then
  echo "board-clock: the board's clock has lost its time; the kernel sets it from network time within 11 minutes of the Pi synchronising; if it is lost again after a power-off, the CR1632 is flat" >&2
  exit 1
fi
diff=$((chip - $(date +%s)))
echo "board-clock: the board's clock is $diff s from the Pi's clock"
if [ "$diff" -gt 2 ] || [ "$diff" -lt -2 ]; then
  echo "board-clock: the kernel corrects the board's clock from network time within 11 minutes of synchronising" >&2
  exit 1
fi
