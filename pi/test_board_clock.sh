#!/bin/sh
# pi/board-clock.sh as it is, against a scratch config.txt and a scratch stand-in for
# /sys/class/rtc/rtc0 (BOARD_CLOCK_CONFIG, BOARD_CLOCK_RTC), with a `sudo` on PATH that records its
# calls, runs `tee -a` for real and succeeds at dtparam and dtoverlay. Nothing here needs root or
# touches the machine's own config or clock.
set -eu
mkdir -p build/test
t=$(cd "$(mktemp -d build/test/board-clock.XXXXXX)" && pwd)
trap 'rm -rf "$t"' EXIT
trap 'exit 1' HUP INT TERM
mkdir "$t/bin"
cat > "$t/bin/sudo" <<'EOS'
#!/bin/sh
echo "$*" >> "$SUDO_LOG"
case "$1" in
  tee) exec "$@" ;;
  dtparam|dtoverlay) exit 0 ;;
  *) echo "sudo stub: unexpected $*" >&2; exit 99 ;;
esac
EOS
chmod +x "$t/bin/sudo"
export PATH="$t/bin:$PATH" SUDO_LOG="$t/sudo.log" BOARD_CLOCK_CONFIG="$t/config.txt"
script=pi/board-clock.sh

fail() { echo "FAIL: board-clock: $1"; [ ! -s "$t/out" ] || sed 's/^/  output: /' "$t/out"; exit 1; }
# run [ARG]: the script's output into $t/out, its exit status into $rc.
run() { rc=0; BOARD_CLOCK_RTC=$rtc sh "$script" "$@" > "$t/out" 2>&1 || rc=$?; }
expect_rc() { [ "$rc" = "$1" ] || fail "$2: exit $rc, wanted $1"; }
has() { grep -Fqx "$1" "$t/config.txt" || fail "config.txt lacks $1"; }
count() { [ "$(grep -Fcx "$1" "$t/config.txt")" = "$2" ] || fail "config.txt has $1 other than $2 times"; }
reset() { printf '%s\n' "$@" > "$t/config.txt"; : > "$SUDO_LOG"; }
chip() { rm -rf "$t/rtc0"; mkdir "$t/rtc0"; printf '%s\n' "$1" > "$t/rtc0/since_epoch"; rtc=$t/rtc0; }
absent() { rm -rf "$t/rtc0"; rtc=$t/rtc0; }
P=dtparam=i2c_arm=on
O=dtoverlay=i2c-rtc,ds3231

chip "$(date +%s)"
reset '[pi5]' 'x=1'
run; expect_rc 0 "neither line"
count $P 1; count $O 1; count '[all]' 1
grep -q '^\[pi5\]$' "$t/config.txt" || fail "an existing line was lost"
run; expect_rc 0 "second run"
count $P 1; count $O 1; count '[all]' 1

reset $P
run; expect_rc 0 "only dtparam"
count $P 1; count $O 1
reset '#dtparam=i2c_arm=on' "$O"
run; expect_rc 0 "commented dtparam"
count $P 1; count $O 1; has '#dtparam=i2c_arm=on'

reset $P $O
run; expect_rc 0 "both lines"
[ "$(wc -l < "$t/config.txt")" = 2 ] || fail "both lines present, yet the file changed"
[ ! -s "$SUDO_LOG" ] || fail "both lines and rtc0 present, yet sudo was called"

reset 'x=1'
run --check; expect_rc 0 "--check"
[ "$(cat "$t/config.txt")" = x=1 ] || fail "--check changed config.txt"
[ ! -s "$SUDO_LOG" ] || fail "--check called sudo"
grep -q "lacks $P" "$t/out" || fail "--check does not say $P is missing"
reset $P $O
run --check; grep -q "has $O" "$t/out" || fail "--check does not say $O is present"
absent; reset 'x=1'
run --check; expect_rc 2 "--check without rtc0"
[ ! -s "$SUDO_LOG" ] || fail "--check without rtc0 called sudo"

absent; reset $P $O
run; expect_rc 2 "rtc absent"
grep -q "dtoverlay i2c-rtc ds3231" "$SUDO_LOG" || fail "rtc absent, yet the overlay was not loaded"
grep -q "U6_OE" "$t/out" || fail "no hint about U6_OE"
chip "$(( $(date +%s) + 1 ))"; run; expect_rc 0 "1 s off"
chip "$(( $(date +%s) + 100 ))"; run; expect_rc 1 "100 s off"
chip "$(( $(date +%s) - 100 ))"; run; expect_rc 1 "100 s behind"
chip ""; run; expect_rc 1 "empty since_epoch"
grep -q "lost its time" "$t/out" || fail "empty since_epoch: no lost-time message"

reset; run --bogus; expect_rc 64 "unknown argument"
echo "pi/board-clock.sh: ok"
