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
  *) echo "sudo stub: unexpected $*" >&2; exit 99 ;;
esac
EOS
chmod +x "$t/bin/sudo"
export PATH="$t/bin:$PATH" SUDO_LOG="$t/sudo.log" BOARD_IMU_MODULES="$t/modules" BOARD_IMU_DEV="$t/i2c-1"
script=pi/board-imu.sh

fail() { echo "FAIL: board-imu: $1"; [ ! -s "$t/out" ] || sed 's/^/  output: /' "$t/out"; exit 1; }
# run [ARG]: the script's output into $t/out, its exit status into $rc, with $probe as BOARD_IMU_PROBE.
run() { rc=0; BOARD_IMU_PROBE=$probe sh "$script" "$@" > "$t/out" 2>&1 || rc=$?; }
expect_rc() { [ "$rc" = "$1" ] || fail "$2: exit $rc, wanted $1"; }
has() { grep -Fqx "$1" "$t/modules" || fail "modules lacks $1"; }
count() { [ "$(grep -Fcx "$1" "$t/modules")" = "$2" ] || fail "modules has $1 other than $2 times"; }
reset() { printf '%s\n' "$@" > "$t/modules"; : > "$SUDO_LOG"; }
fresh() { rm -f "$t/modules"; : > "$SUDO_LOG"; }
node() { : > "$t/i2c-1"; }
absent() { rm -f "$t/i2c-1"; }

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
grep -q "$t/i2c-1 is present" "$t/out" || fail "--check does not say the device node is present"
reset 'i2c-dev'
run --check; expect_rc 0 "--check with the line"
grep -q "has i2c-dev" "$t/out" || fail "--check does not say i2c-dev is present"

probe=false
reset 'i2c-dev'
run; expect_rc 1 "nothing answers"
grep -q "nothing answers at 0x4B" "$t/out" || fail "no hint about 0x4B"

probe=true
absent; reset 'i2c-dev'
run; expect_rc 2 "no device node"
[ ! -s "$SUDO_LOG" ] || fail "a missing node called sudo (BOARD_IMU_DEV was set)"
grep -q "no $t/i2c-1" "$t/out" || fail "no hint about the device node"

node; reset 'i2c-dev'
run --bogus; expect_rc 64 "unknown argument"

probe=true
printf 'x=1\n' > "$t/modules"; chmod 444 "$t/modules"
run; expect_rc 0 "a modules file that is not writable"
count i2c-dev 1
grep -q "^tee -a $t/modules$" "$SUDO_LOG" || fail "a non-writable modules file did not use sudo"
chmod 644 "$t/modules"

echo "pi/board-imu.sh: ok"