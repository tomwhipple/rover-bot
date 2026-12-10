#!/bin/sh
# The aLaMode's reset line, Pi GPIO18 (header pin 12), held in the one state that cannot reset the
# ATmega while the rover runs, at every boot and now. Run ON THE PI: by pi/deploy.sh, or alone with
# `make board-reset`.
#
# Why. The ATmega's reset is capacitor-coupled to GPIO18 like an Uno's DTR line (pi/flash-alamode.sh):
# only a CHANGE of the pin's voltage reaches the reset pin, a level never does. So what matters at run
# time is how easily the pin can be moved by noise.
#   * An input with the Pi's pull-down (the state after a boot) or a pull-up is a 50 kOhm node: motor
#     brush noise coupled onto the wire or its neighbours (the IMU's cable runs to pins 7 and 11, next
#     to pin 12) moves it, and each movement crosses the capacitor as a pulse on RESET.
#   * An output driven high is a 3.3 V source of a few tens of ohms: noise cannot move it, and the
#     capacitor sees a fixed voltage. It is also where pi/flash-alamode.sh leaves the pin (after its
#     low pulse), so the state that has been used to run the rover for hours. A driven low would hold
#     the chip in reset the moment the capacitor leaked; driven high cannot.
# That is "op dh" (output, driven high). Measured on the rover, 2026-12-10: with the pin an input,
# 22 restarts in two minutes of hand driving; set to op dh, 0 in three minutes of the same driving. The
# line is edge-sensitive: the switch itself reset the ATmega once. So the pin is set by config.txt, which the
# Pi's firmware applies before Linux and so before roverd starts, and a running pin that is right is not
# touched again. What is not known from this repo: whether the board has a
# series resistor or a diode between the capacitor and RESET, and the capacitor's value (the board's
# public schematic is WyoLum's aLaMode; the repo holds no copy), so this cannot be checked from here.
#
# What this script makes true:
#   * config.txt, under [all], once: the line  gpio=18=op,dh  (the Pi's firmware drives the pin high
#     before Linux starts). Any other gpio=18= line goes. Lines for other pins are never touched.
#   * the running boot gets the same without a reboot: pinctrl set 18 op dh.
#   * it reports the pin's state from `pinctrl get 18`.
#
# Usage: board-reset.sh           set up and report
#        board-reset.sh --check   report only; no sudo, no changes
# Sudo is used only for config.txt when not writable and for pinctrl.
#
# Exit status: 0 the pin is output high now and config.txt says so; 1 it is not (the report says which);
# 64 unknown argument.
#
# Environment, for the test (pi/test_board_reset.sh) only: BOARD_RESET_CONFIG (default
# /boot/firmware/config.txt).
set -eu

PIN=18     # header pin 12
cfg=${BOARD_RESET_CONFIG:-/boot/firmware/config.txt}
line="gpio=$PIN=op,dh"
re="^gpio=$PIN="
check=0
case "${1:-}" in
  "") ;;
  --check) check=1 ;;
  *) echo "usage: board-reset.sh [--check]" >&2; exit 64 ;;
esac
[ $# -le 1 ] || { echo "usage: board-reset.sh [--check]" >&2; exit 64; }

writable() {
  if [ -e "$1" ]; then [ -w "$1" ]; else [ -w "$(dirname "$1")" ]; fi
}
put_file() {
  if writable "$1"; then cat "$2" > "$1"; else sudo tee "$1" < "$2" >/dev/null; fi
}

rc=0

# config.txt: exactly one such line, and it is ours.
if [ -f "$cfg" ]; then
  exact=$(grep -cxF "$line" "$cfg" || true)
  anyn=$(grep -cE "$re" "$cfg" || true)
  if [ "$exact" = 1 ] && [ "$anyn" = 1 ]; then
    echo "board-reset: $cfg has $line"
  elif [ "$check" = 1 ]; then
    echo "board-reset: $cfg lacks exactly one $line; GPIO$PIN floats as an input after the next boot until something sets it" >&2
    rc=1
  else
    new=$(mktemp)
    { grep -vE "$re" "$cfg" || true
      printf '\n# The ATmega'"'"'s reset line (header pin 12) held high at every boot, added by make deploy\n[all]\n%s\n' "$line"
    } > "$new"
    put_file "$cfg" "$new"
    rm -f "$new"
    echo "board-reset: $cfg now has $line"
  fi
else
  echo "board-reset: no $cfg; the reset line is not held at boot" >&2
  rc=1
fi

# This boot.
if ! command -v pinctrl >/dev/null 2>&1; then
  echo "board-reset: no pinctrl; the state of GPIO$PIN is not known and not set now (config.txt sets it at the next boot)" >&2
  exit 1
fi
# `pinctrl get 18` prints, on a Pi 4: `18: op -- pu | hi // GPIO18 = output` (set with `op dh`: the drive
# is not shown, the level after the bar is) or `18: ip    pd | hi // GPIO18 = input`. The mode is the first
# word after the pin number, the level the word after the bar.
out_high() {
  printf '%s\n' "$1" | awk -F'|' 'NR == 1 { split($1, a, " "); split($2, b, " "); exit !(a[2] == "op" && b[1] == "hi") }'
}
state=$(pinctrl get "$PIN" 2>/dev/null || true)
# Only when it is not already output high: the change itself is an edge on the reset line and restarts the
# ATmega once (measured 2026-12-10 15:15), so a pin that is right is never touched. With config.txt right,
# that change happens at most once, at the first deploy; the firmware sets the pin before Linux, and so before
# roverd, at every boot after it.
if ! out_high "$state" && [ "$check" = 0 ]; then
  sudo pinctrl set "$PIN" op dh >/dev/null 2>&1 || echo "board-reset: pinctrl could not set GPIO$PIN" >&2
  state=$(pinctrl get "$PIN" 2>/dev/null || true)
fi
if out_high "$state"; then
  echo "board-reset: GPIO$PIN is output, driven high ($state)"
else
  echo "board-reset: GPIO$PIN is not output high now (${state:-no answer from pinctrl}): the ATmega's reset can follow noise on the pin" >&2
  rc=1
fi
exit $rc
