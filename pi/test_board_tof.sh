#!/bin/sh
# pi/board-tof.sh as it is, against stand-ins for the I2C device nodes (BOARD_TOF_DEV, BOARD_TOF_OLD_DEV) and
# a probe that answers or not by the device it is given (BOARD_TOF_PROBE). It must change nothing: no sudo on
# PATH at all (a call to it would fail the run), and nothing written beside the output. Needs no root and
# touches none of the machine's own buses.
set -eu
mkdir -p build/test
t=$(cd "$(mktemp -d build/test/board-tof.XXXXXX)" && pwd)
trap 'rm -rf "$t"' EXIT
trap 'exit 1' HUP INT TERM
export BOARD_TOF_DEV="$t/i2c-3" BOARD_TOF_OLD_DEV="$t/i2c-1"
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

# nothing was written beside the output and the stand-in nodes
extra=$(ls "$t" | grep -vxE 'out|i2c-1|i2c-3' || true)
[ -z "$extra" ] || fail "the script left files behind: $extra"

echo "test_board_tof: ok"
