#!/bin/sh
# pi/board-journal.sh as it is, against a scratch drop-in directory and a scratch journal directory
# (BOARD_JOURNAL_DROPIN_DIR, BOARD_JOURNAL_DIR), with a `sudo` on PATH that records its calls and
# runs its arguments (so mkdir and install act inside the temporary directory), and stubs for
# systemctl, systemd-tmpfiles and journalctl that record their calls and print canned output.
# Nothing here needs root or touches the machine's own journal.
set -eu
mkdir -p build/test
t=$(cd "$(mktemp -d build/test/board-journal.XXXXXX)" && pwd)
[ -n "$t" ] || { echo "FAIL: board-journal: mktemp gave no directory"; exit 1; }
trap 'rm -rf "$t"' EXIT
trap 'exit 1' HUP INT TERM
mkdir "$t/bin"
cat > "$t/bin/sudo" <<'EOS'
#!/bin/sh
echo "$*" >> "$SUDO_LOG"
exec "$@"
EOS
cat > "$t/bin/systemctl" <<'EOS'
#!/bin/sh
echo "systemctl $*" >> "$CALLS_LOG"
exit 0
EOS
cat > "$t/bin/systemd-tmpfiles" <<'EOS'
#!/bin/sh
echo "systemd-tmpfiles $*" >> "$CALLS_LOG"
exit 0
EOS
cat > "$t/bin/journalctl" <<'EOS'
#!/bin/sh
echo "journalctl $*" >> "$CALLS_LOG"
case "$*" in
  *--disk-usage*)
    [ -z "${STUB_DISK_FAIL:-}" ] || exit 1
    echo "Archived and active journals take up 12.3M in the file system."
    ;;
  *--list-boots*)
    [ -z "${STUB_BOOT_FAIL:-}" ] || exit 1
    [ -n "${STUB_BOOT_HEADER:-}" ] || echo "IDX ab000000000046bb8a43b9d8db633f2db4 Mon 2026-12-07 09:58:12 CET 1d 0h 0m 0s"
    n=${STUB_BOOTS:-3}
    i=1
    while [ "$i" -le "$n" ]; do
      echo "$i ab000000000046bb8a43b9d8db633f2db4 Mon 2026-12-07 10:00:0$i CET 0d 0h 0m 0s"
      i=$((i + 1))
    done
    ;;
  *) echo "journalctl stub: unexpected $*" >&2; exit 99 ;;
esac
EOS
chmod +x "$t/bin/sudo" "$t/bin/systemctl" "$t/bin/systemd-tmpfiles" "$t/bin/journalctl"
export PATH="$t/bin:$PATH"
export SUDO_LOG="$t/sudo.log" CALLS_LOG="$t/calls.log"
dirdrop=$t/etc/journald.conf.d
jdir=$t/var/log/journal
drop=$dirdrop/50-rover.conf
export BOARD_JOURNAL_DROPIN_DIR="$dirdrop" BOARD_JOURNAL_DIR="$jdir"
script=pi/board-journal.sh

fail() { echo "FAIL: board-journal: $1"; [ ! -s "$t/out" ] || sed 's/^/  output: /' "$t/out"; exit 1; }
# run [ARG]: the script's output into $t/out, its exit status into $rc.
run() { rc=0; sh "$script" "$@" > "$t/out" 2>&1 || rc=$?; }
expect_rc() { [ "$rc" = "$1" ] || fail "$2: exit $rc, wanted $1"; }
# wipe: back to a fresh Pi (no drop-in, no journal directory), the logs emptied. The rmdir failures
# do not matter: the checks below say what is there.
wipe() {
  rm -f "$drop"
  rmdir "$dirdrop" "$t/etc" "$jdir" "$t/var/log" "$t/var" 2>/dev/null || true
  : > "$SUDO_LOG"; : > "$CALLS_LOG"
}
# three_called WHAT: systemd-tmpfiles, systemctl restart and journalctl --flush were each called
# once, in that order.
three_called() {
  [ "$(grep -Fc -- "systemd-tmpfiles --create --prefix $jdir" "$CALLS_LOG")" = 1 ] || fail "$1: systemd-tmpfiles was not called once"
  [ "$(grep -Fc -- "systemctl restart systemd-journald" "$CALLS_LOG")" = 1 ] || fail "$1: systemctl restart was not called once"
  [ "$(grep -Fc -- "journalctl --flush" "$CALLS_LOG")" = 1 ] || fail "$1: journalctl --flush was not called once"
  a=$(grep -n -F -- "systemd-tmpfiles --create --prefix $jdir" "$CALLS_LOG" | head -n 1 | cut -d: -f1)
  b=$(grep -n -F -- "systemctl restart systemd-journald" "$CALLS_LOG" | head -n 1 | cut -d: -f1)
  c=$(grep -n -F -- "journalctl --flush" "$CALLS_LOG" | head -n 1 | cut -d: -f1)
  [ "$a" -lt "$b" ] && [ "$b" -lt "$c" ] || fail "$1: the three were not called in order"
}
report_says() { grep -Fq -- "$1" "$t/out" || fail "$2: the report lacks '$1'"; }

# --- a fresh Pi, set-up mode ---
run; expect_rc 0 "a fresh Pi"
[ -f "$drop" ] || fail "a fresh Pi: the drop-in was not written"
[ "$(wc -l < "$drop")" = 7 ] || fail "a fresh Pi: the drop-in is not the comment and six lines"
sed -n 1p "$drop" | grep -q '^#.*board-journal' || fail "a fresh Pi: the first line is not a comment naming the script"
printf '%s\n' '[Journal]' 'Storage=persistent' 'SystemMaxUse=200M' 'SystemKeepFree=1G' 'MaxRetentionSec=1month' 'SyncIntervalSec=30s' > "$t/want"
awk 'NR > 1' "$drop" > "$t/got"
cmp -s "$t/want" "$t/got" || fail "a fresh Pi: the six lines are not exactly right"
[ -d "$jdir" ] || fail "a fresh Pi: the journal directory was not made"
three_called "a fresh Pi"
report_says "board-journal: $drop is installed and matches" "a fresh Pi"
report_says "board-journal: $jdir exists" "a fresh Pi"
report_says "board-journal: disk usage: Archived and active journals take up 12.3M in the file system." "a fresh Pi"
report_says "board-journal: the journal holds 3 boot(s)" "a fresh Pi"

# --- the second run: nothing is written, none of the three commands is called ---
cp "$drop" "$t/drop.copy"
: > "$SUDO_LOG"; : > "$CALLS_LOG"
run; expect_rc 0 "the second run"
cmp -s "$drop" "$t/drop.copy" || fail "the second run rewrote the drop-in"
[ ! -s "$SUDO_LOG" ] || fail "the second run called sudo: $(cat "$SUDO_LOG")"
# the report's journalctl --disk-usage and --list-boots are in CALLS_LOG too; the three set-up
# commands are not
! grep -Fq -- "systemd-tmpfiles" "$CALLS_LOG" || fail "the second run called systemd-tmpfiles"
! grep -Fq -- "systemctl restart" "$CALLS_LOG" || fail "the second run called systemctl restart"
! grep -Fq -- "journalctl --flush" "$CALLS_LOG" || fail "the second run called journalctl --flush"

# --- the drop-in present but different (an older SystemMaxUse): replaced ---
printf '# written by pi/board-journal.sh: the journal kept on the SD card across power cycles\n[Journal]\nStorage=persistent\nSystemMaxUse=50M\nSystemKeepFree=1G\nMaxRetentionSec=1month\nSyncIntervalSec=30s\n' > "$drop"
run; expect_rc 0 "an older drop-in"
grep -Fq 'SystemMaxUse=200M' "$drop" || fail "an older drop-in: the new line is not there"
! grep -Fq 'SystemMaxUse=50M' "$drop" || fail "an older drop-in: the old line is still there"
three_called "an older drop-in"

# --- --check on a set-up Pi: exit 0, sudo never called ---
: > "$SUDO_LOG"; : > "$CALLS_LOG"
run --check; expect_rc 0 "--check on a set-up Pi"
[ ! -s "$SUDO_LOG" ] || fail "--check on a set-up Pi called sudo"
report_says "board-journal: $drop is installed and matches" "--check on a set-up Pi"
report_says "board-journal: $jdir exists" "--check on a set-up Pi"

# --- --check on a fresh Pi: exit 1, nothing created, sudo never called ---
wipe
run --check; expect_rc 1 "--check on a fresh Pi"
[ ! -e "$drop" ] || fail "--check on a fresh Pi created the drop-in"
[ ! -d "$jdir" ] || fail "--check on a fresh Pi created the journal directory"
[ ! -s "$SUDO_LOG" ] || fail "--check on a fresh Pi called sudo"
report_says "board-journal: $drop is missing" "--check on a fresh Pi"
report_says "board-journal: $jdir does not exist" "--check on a fresh Pi"

# set the world up again for the cases below
run; expect_rc 0 "the set-up again"

# --- journalctl --disk-usage failing: the report says so, the exit status is unaffected ---
export STUB_DISK_FAIL=1
run; expect_rc 0 "--disk-usage failing"
unset STUB_DISK_FAIL
report_says "board-journal: disk usage unknown" "--disk-usage failing"

# --- the boots count, with and without a header line ---
export STUB_BOOT_HEADER=1 STUB_BOOTS=3
run --check; expect_rc 0 "the boots with a header"
report_says "board-journal: the journal holds 3 boot(s)" "the boots with a header"
unset STUB_BOOT_HEADER
export STUB_BOOTS=2
run --check; expect_rc 0 "the boots without a header"
report_says "board-journal: the journal holds 2 boot(s)" "the boots without a header"
unset STUB_BOOTS

# --- an unknown argument and two arguments: exit 64, nothing created ---
wipe
run --bogus; expect_rc 64 "an unknown argument"
[ ! -e "$drop" ] || fail "an unknown argument created the drop-in"
[ ! -d "$jdir" ] || fail "an unknown argument created the journal directory"
[ ! -s "$SUDO_LOG" ] || fail "an unknown argument called sudo"
run --check extra; expect_rc 64 "two arguments"
[ ! -e "$drop" ] || fail "two arguments created the drop-in"
[ ! -d "$jdir" ] || fail "two arguments created the journal directory"
[ ! -s "$SUDO_LOG" ] || fail "two arguments called sudo"

echo "pi/board-journal.sh: ok"