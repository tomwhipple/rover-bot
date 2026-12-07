#!/bin/sh
# pi/board-imu.sh as it is, against a scratch modules file and a scratch stand-in for /dev/i2c-1
# (BOARD_IMU_MODULES, BOARD_IMU_DEV) and a probe that answers or not (BOARD_IMU_PROBE), with a `sudo`
# on PATH that records its calls and runs `tee` for real. Nothing here needs root or touches the
# machine's own modules or I2C bus.
set -eu
mkdir -p build/test
t=$(cd "$(mktemp -d build/test/board-imu.XXXXXX)" && pwd)
trap 'rm -rf "$t"' EXIT
trap 'exit 1' HUP INT TERM
mkdir "$t/bin"
cat > "$t/bin/sudo" <<'EOS'
#!/bin/sh
echo "$*" >> "$SUDO_LOG"
case "$1" in
  # The script uses sudo only where the file is not writable; the stand-in's tee replaces the file,
  # which needs the directory's write permission and not the file's.
  tee) shift; [ "$1" = -a ] && shift; out=$1; cat > "$out.new" && rm -f "$out" && mv "$out.new" "$out" ;;
  modprobe) exit 0 ;;
  # The overlay load: the bus registers and, i2c-dev being loaded, its node appears (unless the test
  # says the load fails).
  dtoverlay) [ -z "${STUB_DTOVERLAY_FAIL:-}" ] || exit 1; mkdir -p "$BOARD_IMU_ADAPTER"; : > "$BOARD_IMU_DEV"; exit 0 ;;
  pinctrl) exit 0 ;;
  *) echo "sudo stub: unexpected $*" >&2; exit 99 ;;
esac
EOS
chmod +x "$t/bin/sudo"
printf '#!/bin/sh\nexit 0\n' > "$t/bin/pinctrl"
chmod +x "$t/bin/pinctrl"
export PATH="$t/bin:$PATH" SUDO_LOG="$t/sudo.log" BOARD_IMU_MODULES="$t/modules" BOARD_IMU_DEV="$t/i2c-3"
export BOARD_IMU_ADAPTER="$t/adapter" BOARD_IMU_OLD_DEV="$t/i2c-1"
# The machine's own config.txt and bus speed are never touched.
export BOARD_IMU_CONFIG="$t/none.txt" BOARD_IMU_BUSFREQ="$t/none-freq"
script=pi/board-imu.sh

fail() { echo "FAIL: board-imu: $1"; [ ! -s "$t/out" ] || sed 's/^/  output: /' "$t/out"; exit 1; }
# run [ARG]: the script's output into $t/out, its exit status into $rc, with $probe as BOARD_IMU_PROBE.
run() { rc=0; BOARD_IMU_PROBE=$probe sh "$script" "$@" > "$t/out" 2>&1 || rc=$?; }
expect_rc() { [ "$rc" = "$1" ] || fail "$2: exit $rc, wanted $1"; }
has() { grep -Fqx "$1" "$t/modules" || fail "modules lacks $1"; }
count() { [ "$(grep -Fcx "$1" "$t/modules")" = "$2" ] || fail "modules has $1 other than $2 times"; }
reset() { printf '%s\n' "$@" > "$t/modules"; : > "$SUDO_LOG"; }
fresh() { rm -f "$t/modules"; : > "$SUDO_LOG"; }
node() { : > "$t/i2c-3"; mkdir -p "$t/adapter"; }
absent() { rm -f "$t/i2c-3"; rmdir "$t/adapter" 2>/dev/null || true; }

probe=true
node
fresh
run; expect_rc 0 "a missing modules file"
count i2c-dev 1
[ ! -s "$SUDO_LOG" ] || fail "a writable modules file called sudo"
run; expect_rc 0 "a second run"
count i2c-dev 1

reset '[modules-load]' 'x=1'
run; expect_rc 0 "other lines"
count i2c-dev 1
grep -q '^\[modules-load\]$' "$t/modules" || fail "an existing line was lost"
grep -q '^x=1$' "$t/modules" || fail "an existing line was lost"

reset 'i2c-dev'
run; expect_rc 0 "the line already there"
count i2c-dev 1
[ ! -s "$SUDO_LOG" ] || fail "the line already there called sudo"

reset '[modules-load]' 'x=1'
before=$(cat "$t/modules")
run --check; expect_rc 0 "--check"
[ "$(cat "$t/modules")" = "$before" ] || fail "--check changed the modules file"
[ ! -s "$SUDO_LOG" ] || fail "--check called sudo"
grep -q "lacks i2c-dev" "$t/out" || fail "--check does not say i2c-dev is missing"
grep -q "$t/i2c-3 is present" "$t/out" || fail "--check does not say the device node is present"
reset 'i2c-dev'
run --check; expect_rc 0 "--check with the line"
grep -q "has i2c-dev" "$t/out" || fail "--check does not say i2c-dev is present"

probe=false
reset 'i2c-dev'
run; expect_rc 1 "nothing answers"
grep -q "nothing answers at 0x4B" "$t/out" || fail "no hint about 0x4B"

probe=true
absent; reset 'i2c-dev'
run; expect_rc 0 "no bus yet: the overlay is loaded for the running boot"
grep -q "^dtoverlay i2c-gpio bus=3 i2c_gpio_sda=4 i2c_gpio_scl=17 i2c_gpio_delay_us=2$" "$SUDO_LOG" || fail "the overlay was not loaded with the owner's parameters"
grep -q "^pinctrl set 4 pu$" "$SUDO_LOG" && grep -q "^pinctrl set 17 pu$" "$SUDO_LOG" || fail "the pull-ups were not set"
! grep -q "modprobe\|18" "$SUDO_LOG" || fail "BOARD_IMU_DEV was set and modprobe was called, or GPIO18 was named"
# a bus that is there is not loaded again
: > "$SUDO_LOG"
run; expect_rc 0 "the bus is there"
! grep -q "^dtoverlay" "$SUDO_LOG" || fail "the overlay was loaded a second time"
# a load that fails: no node
absent; : > "$SUDO_LOG"
STUB_DTOVERLAY_FAIL=1 run; expect_rc 2 "the overlay does not load"
grep -q "no $t/i2c-3" "$t/out" || fail "no hint about the device node"
# --check loads nothing
: > "$SUDO_LOG"
run --check; expect_rc 2 "--check with no bus"
[ ! -s "$SUDO_LOG" ] || fail "--check called sudo"

# the old wiring: nothing on bus 3, the IMU on bus 1
node; : > "$t/i2c-1"
probe='[ "$1" = "'$t'/i2c-1" ]'
run; expect_rc 3 "the IMU is on bus 1"
grep -q "bus 1" "$t/out" && grep -q "pin 7" "$t/out" || fail "no word on the old wiring"
rm -f "$t/i2c-1"
probe=true

node; reset 'i2c-dev'
run --bogus; expect_rc 64 "unknown argument"

probe=true
printf 'x=1\n' > "$t/modules"; chmod 444 "$t/modules"
run; expect_rc 0 "a modules file that is not writable"
count i2c-dev 1
grep -q "^tee -a $t/modules$" "$SUDO_LOG" || fail "a non-writable modules file did not use sudo"
chmod 644 "$t/modules"

# The bus speed: BOARD_IMU_CONFIG is a scratch config.txt, BOARD_IMU_BUSFREQ the controller's
# clock-frequency (four big-endian bytes).
cfgf="$t/config.txt"
export BOARD_IMU_CONFIG="$cfgf" BOARD_IMU_BUSFREQ="$t/freq"
printf '\000\001\206\240' > "$t/freq"   # 100000
cfgreset() { printf '%s\n' "$@" > "$cfgf"; : > "$SUDO_LOG"; }
cfgcount() { [ "$(grep -c '^dtparam=i2c_arm_baudrate=' "$cfgf")" = "$1" ] || fail "config has other than $1 baudrate lines"; }
reset 'i2c-dev'; probe=true; node
export BOARD_IMU_BAUD=400000   # the speed setting, asked for; the default (none) is tested below

# a missing line: added right after dtparam=i2c_arm=on, once, nothing else lost
cfgreset '[all]' 'dtparam=i2c_arm=on' 'dtoverlay=i2c-rtc,ds3231'
run; expect_rc 0 "a missing baudrate line"
cfgcount 1
[ "$(sed -n 3p "$cfgf")" = "dtparam=i2c_arm_baudrate=400000" ] || fail "the line is not right after i2c_arm=on"
grep -qx 'dtoverlay=i2c-rtc,ds3231' "$cfgf" || fail "an existing config line was lost"
grep -q "bus 1 runs at 100000 Hz" "$t/out" || fail "the running speed is not reported"
grep -q "takes effect at the next boot" "$t/out" || fail "no hint that the change waits for a boot"
grep -q "^tee $cfgf$" "$SUDO_LOG" || true

# the same value again: no change, no second line
before=$(cat "$cfgf"); : > "$SUDO_LOG"
run; expect_rc 0 "the same value"
cfgcount 1
[ "$(cat "$cfgf")" = "$before" ] || fail "the same value changed the file"
[ ! -s "$SUDO_LOG" ] || fail "the same value called sudo"

# a different value is replaced, not doubled
cfgreset '[all]' 'dtparam=i2c_arm=on' 'dtparam=i2c_arm_baudrate=100000' 'dtoverlay=i2c-rtc,ds3231'
run; expect_rc 0 "a different value"
cfgcount 1
grep -qx 'dtparam=i2c_arm_baudrate=400000' "$cfgf" || fail "the value was not replaced"
BOARD_IMU_BAUD=250000 run; expect_rc 0 "an env value"
grep -qx 'dtparam=i2c_arm_baudrate=250000' "$cfgf" || fail "BOARD_IMU_BAUD was not used"
cfgcount 1

# running speed equals the file: no "next boot" note
printf '\000\006\032\200' > "$t/freq"   # 400000
cfgreset '[all]' 'dtparam=i2c_arm=on' 'dtparam=i2c_arm_baudrate=400000'
run; expect_rc 0 "running at the wanted speed"
grep -q "bus 1 runs at 400000 Hz" "$t/out" || fail "the running speed is not reported"
! grep -q "takes effect at the next boot" "$t/out" || fail "a next-boot note where nothing differs"

# off removes the line
BOARD_IMU_BAUD=off run; expect_rc 0 "off"
cfgcount 0
grep -qx 'dtparam=i2c_arm=on' "$cfgf" || fail "off removed another line"
BOARD_IMU_BAUD=fast run; expect_rc 64 "a bad BOARD_IMU_BAUD"

# --check changes nothing and says what differs
cfgreset '[all]' 'dtparam=i2c_arm=on'
before=$(cat "$cfgf"); : > "$SUDO_LOG"
run --check; expect_rc 0 "--check on the bus speed"
[ "$(cat "$cfgf")" = "$before" ] || fail "--check changed config.txt"
[ ! -s "$SUDO_LOG" ] || fail "--check on the bus speed called sudo"
grep -q "no baudrate line" "$t/out" || fail "--check does not say the line is missing"
grep -q "next boot" "$t/out" || fail "--check does not say what takes effect at the next boot"

# no i2c_arm=on at all: the block is appended
printf 'x=1\n' > "$cfgf"
printf '\000\001\206\240' > "$t/freq"
run; expect_rc 0 "a config without i2c_arm=on"
grep -qx 'dtparam=i2c_arm=on' "$cfgf" || fail "i2c_arm=on not added"
cfgcount 1

# a config.txt that is not writable goes through sudo
cfgreset '[all]' 'dtparam=i2c_arm=on'; chmod 444 "$cfgf"
run; expect_rc 0 "a config.txt that is not writable"
grep -q "^tee $cfgf$" "$SUDO_LOG" || fail "a non-writable config.txt did not use sudo"
grep -qx 'dtparam=i2c_arm_baudrate=400000' "$cfgf" || fail "the sudo path did not write the line"
chmod 644 "$cfgf"

# By default there is no bus-1 speed line: a Pi that has the old 400 kHz line loses it.
unset BOARD_IMU_BAUD
cfgreset '[all]' 'dtparam=i2c_arm=on' 'dtparam=i2c_arm_baudrate=400000'
run; expect_rc 0 "the default drops the 400 kHz line"
cfgcount 0
grep -qx 'dtparam=i2c_arm=on' "$cfgf" || fail "the default removed bus 1's enable line"

# The IMU's own bus in config.txt: both lines, under [all], once; the pins are 4 and 17, never 18.
ov='dtoverlay=i2c-gpio,bus=3,i2c_gpio_sda=4,i2c_gpio_scl=17,i2c_gpio_delay_us=2'
cfgreset '[all]' 'dtparam=i2c_arm=on' 'dtoverlay=i2c-rtc,ds3231'
run; expect_rc 0 "a config without the IMU's bus"
[ "$(grep -cxF "$ov" "$cfgf")" = 1 ] || fail "the overlay line is not there exactly once"
[ "$(grep -cxF 'gpio=4,17=pu' "$cfgf")" = 1 ] || fail "the pull-up line is not there exactly once"
grep -qx 'dtoverlay=i2c-rtc,ds3231' "$cfgf" || fail "an existing line was lost"
! grep -q '18' "$cfgf" || fail "GPIO18 appears in config.txt"
# the lines come after an [all] header
[ "$(awk -v o="$ov" '$0 == "[all]" { a = NR } $0 == o { print (a && a < NR) ? "yes" : "no" }' "$cfgf" | tail -n 1)" = yes ] || fail "the overlay line is not under [all]"
# again: nothing changes, sudo is not called, nothing is doubled
before=$(cat "$cfgf"); : > "$SUDO_LOG"
run; expect_rc 0 "a second run"
[ "$(cat "$cfgf")" = "$before" ] || fail "a second run changed config.txt"
[ ! -s "$SUDO_LOG" ] || fail "a second run called sudo: $(cat "$SUDO_LOG")"
# a stale delay is replaced, other i2c-gpio buses are left
cfgreset '[all]' 'dtparam=i2c_arm=on' 'dtoverlay=i2c-gpio,bus=3,i2c_gpio_sda=4,i2c_gpio_scl=17,i2c_gpio_delay_us=5' 'dtoverlay=i2c-gpio,bus=7,i2c_gpio_sda=22,i2c_gpio_scl=23' 'gpio=4,17=pd'
run; expect_rc 0 "a stale overlay line"
[ "$(grep -c '^dtoverlay=i2c-gpio,bus=3,' "$cfgf")" = 1 ] || fail "the stale line was not replaced"
grep -qxF "$ov" "$cfgf" || fail "the new line is not there"
grep -qx 'dtoverlay=i2c-gpio,bus=7,i2c_gpio_sda=22,i2c_gpio_scl=23' "$cfgf" || fail "another bus's line was touched"
[ "$(grep -c '^gpio=4,17=' "$cfgf")" = 1 ] && grep -qx 'gpio=4,17=pu' "$cfgf" || fail "the pull line was not replaced"
# the delay is the one variable
BOARD_IMU_DELAY_US=1 run; expect_rc 0 "a delay of 1"
grep -qx 'dtoverlay=i2c-gpio,bus=3,i2c_gpio_sda=4,i2c_gpio_scl=17,i2c_gpio_delay_us=1' "$cfgf" || fail "BOARD_IMU_DELAY_US was not used"
BOARD_IMU_DELAY_US=x run; expect_rc 64 "a bad delay"
# --check changes nothing and says what is missing
cfgreset '[all]' 'dtparam=i2c_arm=on'
before=$(cat "$cfgf"); : > "$SUDO_LOG"
run --check; expect_rc 0 "--check on the IMU's bus"
[ "$(cat "$cfgf")" = "$before" ] || fail "--check changed config.txt"
[ ! -s "$SUDO_LOG" ] || fail "--check called sudo"
grep -q "lacks exactly one dtoverlay=i2c-gpio" "$t/out" || fail "--check does not say the overlay line is missing"

# The bus check must look where the rover's kernel actually has the bus: /sys/class/i2c-adapter/i2c-3
# does not exist there even while the bus works (2026-12-07), so the name must never come back.
! grep -q '/sys/class/i2c-adapter' "$script" || fail "the script looks at /sys/class/i2c-adapter, which is not the bus's directory on the rover"

echo "pi/board-imu.sh: ok"