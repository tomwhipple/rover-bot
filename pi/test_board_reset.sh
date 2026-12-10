#!/bin/sh
# pi/board-reset.sh as it is, against a scratch config.txt (BOARD_RESET_CONFIG) and a `pinctrl` stand-in
# that keeps the pin's state in a file, with a `sudo` on PATH that records its calls and runs what it is
# given. Nothing here needs root or touches the machine's config or GPIO.
set -eu
mkdir -p build/test
t=$(cd "$(mktemp -d build/test/board-reset.XXXXXX)" && pwd)
trap 'rm -rf "$t"' EXIT
trap 'exit 1' HUP INT TERM
mkdir "$t/bin"
cat > "$t/bin/sudo" <<'EOS'
#!/bin/sh
echo "$*" >> "$SUDO_LOG"
case "$1" in
  tee) shift; [ "$1" = -a ] && shift; out=$1; cat > "$out.new" && rm -f "$out" && mv "$out.new" "$out" ;;
  pinctrl) shift; exec pinctrl "$@" ;;
  *) echo "sudo stub: unexpected $*" >&2; exit 99 ;;
esac
EOS
cat > "$t/bin/pinctrl" <<'EOS'
#!/bin/sh
# `pinctrl set 18 op dh` / `pinctrl set 18 ip pd`; `pinctrl get 18` prints the real tool's format.
case "$1" in
  set) shift; pin=$1; shift; echo "$*" > "$PIN_STATE" ;;
  get)
    s=$(cat "$PIN_STATE")
    case "$s" in
      # The strings of a Pi 4's pinctrl: no "dh" in the output, the level is after the bar.
      "op dh") echo "18: op -- pu | hi // GPIO18 = output" ;;
      "op dl") echo "18: op -- pu | lo // GPIO18 = output" ;;
      "ip pu") echo "18: ip    pu | hi // GPIO18 = input" ;;
      *) echo "18: ip    pd | hi // GPIO18 = input" ;;
    esac ;;
esac
EOS
chmod +x "$t/bin/sudo" "$t/bin/pinctrl"
export PATH="$t/bin:$PATH" SUDO_LOG="$t/sudo.log" PIN_STATE="$t/pin" BOARD_RESET_CONFIG="$t/config.txt"
script=pi/board-reset.sh

fail() { echo "FAIL: board-reset: $1"; [ ! -s "$t/out" ] || sed 's/^/  output: /' "$t/out"; exit 1; }
run() { rc=0; sh "$script" "$@" > "$t/out" 2>&1 || rc=$?; }
expect_rc() { [ "$rc" = "$1" ] || fail "$2: exit $rc, wanted $1"; }
lines() { [ "$(grep -cxF 'gpio=18=op,dh' "$t/config.txt")" = "$1" ] || fail "config.txt has gpio=18=op,dh other than $1 times"; }
only_one() { [ "$(grep -cE '^gpio=18=' "$t/config.txt")" = 1 ] || fail "config.txt has other than one gpio=18= line"; }
pin() { [ "$(cat "$PIN_STATE")" = "$1" ] || fail "the pin is '$(cat "$PIN_STATE")', wanted '$1'"; }
reset_cfg() { printf '%s\n' "$@" > "$t/config.txt"; : > "$SUDO_LOG"; }

# A fresh Pi: the pin is an input with the pull-down, config.txt has no line.
echo "ip pd" > "$PIN_STATE"
reset_cfg 'dtparam=i2c_arm=on' '[all]' 'gpio=4,17=pu'
run; expect_rc 0 "a first run"
lines 1; only_one; pin "op dh"
grep -qx 'gpio=4,17=pu' "$t/config.txt" || fail "another pin's gpio line was lost"
grep -qx 'dtparam=i2c_arm=on' "$t/config.txt" || fail "an existing line was lost"
grep -q 'output, driven high' "$t/out" || fail "the report does not say the pin is output high"

# Idempotent: a second run changes nothing, in the file or the pin.
cp "$t/config.txt" "$t/config.before"
: > "$SUDO_LOG"
run; expect_rc 0 "a second run"
cmp -s "$t/config.txt" "$t/config.before" || fail "a second run changed config.txt"
lines 1; only_one; pin "op dh"
# The switch to output high is an edge that resets the ATmega: a pin that is right is not set again.
[ ! -s "$SUDO_LOG" ] || fail "a pin already output high was set again: $(cat "$SUDO_LOG")"

# The flash script's low pulse leaves the pin high; a flash that was cut off leaves it low; a boot leaves
# an input. Each is put right.
echo "op dl" > "$PIN_STATE"
run; expect_rc 0 "a pin left low"
pin "op dh"
echo "ip pu" > "$PIN_STATE"
run; expect_rc 0 "an input with a pull-up"
pin "op dh"

# Another gpio=18 line (the pull-up experiment) is replaced, not doubled.
reset_cfg '[all]' 'gpio=18=ip,pu' 'gpio=4,17=pu'
run; expect_rc 0 "a stale gpio=18 line"
lines 1; only_one
grep -qx 'gpio=4,17=pu' "$t/config.txt" || fail "another pin's gpio line was lost"
grep -q 'gpio=18=ip,pu' "$t/config.txt" && fail "the stale line stayed"

# --check reports and changes nothing, and says so when the line or the pin is wrong.
reset_cfg '[all]' 'gpio=4,17=pu'
echo "ip pd" > "$PIN_STATE"
cp "$t/config.txt" "$t/config.before"
run --check; expect_rc 1 "--check on a Pi without the line"
cmp -s "$t/config.txt" "$t/config.before" || fail "--check changed config.txt"
pin "ip pd"
[ ! -s "$SUDO_LOG" ] || fail "--check called sudo"
grep -q 'lacks exactly one gpio=18=op,dh' "$t/out" || fail "--check does not say the line is missing"
grep -q 'not output high' "$t/out" || fail "--check does not say the pin is not high"
run; expect_rc 0 "the setup after --check"
: > "$SUDO_LOG"
run --check; expect_rc 0 "--check on a Pi that is right"
[ ! -s "$SUDO_LOG" ] || fail "--check called sudo"

# No config.txt: the pin is still set for this boot, and the exit status says the boot is not covered.
rm -f "$t/config.txt"
echo "ip pd" > "$PIN_STATE"
run; expect_rc 1 "no config.txt"
pin "op dh"
grep -q 'no .*config.txt' "$t/out" || fail "a missing config.txt is not said"

# A writable config.txt never needs sudo for the file; the pin always does.
reset_cfg '[all]'
echo "ip pd" > "$PIN_STATE"
run; expect_rc 0 "sudo use"
[ "$(grep -c '^tee' "$SUDO_LOG")" = 0 ] || fail "a writable config.txt went through sudo tee"
grep -qx 'pinctrl set 18 op dh' "$SUDO_LOG" || fail "the pin was not set through sudo pinctrl"

run --bogus; expect_rc 64 "an unknown argument"
run --check extra; expect_rc 64 "too many arguments"

echo "board-reset: all checks passed"
