#!/bin/sh
# The Pi's journal kept on the SD card across power cycles, run ON THE PI: by pi/deploy.sh, or alone
# with `make board-journal`.
#
# Why. On 2026-12-07 a sensor on the rover burned and the Pi lost power. The journal of that boot was
# gone by the next one: Raspberry Pi OS keeps the journal in memory only (/run/log/journal), so every
# power cycle erases what the services and the kernel said, and the rover is switched off at the
# battery after every session. With Storage=persistent the journal is written to /var/log/journal on
# the card, and `journalctl -b -1` shows the previous boot. The limits protect the card: at most 200M
# of journal, at least 1G free on the filesystem, and nothing older than a month. The rover loses
# power without a shutdown, so journald would otherwise hold ordinary messages in memory for up to 5
# minutes; SyncIntervalSec=30s writes them to the card at most every 30 s, so at most about 30 s of
# them are lost at a power loss.
#
# Usage: board-journal.sh           set up and report: install the drop-in where it differs, make
#                                   /var/log/journal if missing, run systemd-tmpfiles, restart
#                                   journald and flush when either changed, then report
#        board-journal.sh --check   report only; no sudo, no changes; never writes a file
# Sudo is used only for the two mkdir -p, the install of the drop-in, systemd-tmpfiles, systemctl
# restart and journalctl --flush.
#
# Exit status: 0 the drop-in is installed and matches and /var/log/journal exists; 1 otherwise (in
# --check: a Pi that is not set up yet shows; in set-up mode: the set-up did not take); 64 unknown
# argument or more than one argument.
#
# Environment, for the test (pi/test_board_journal.sh) only: BOARD_JOURNAL_DROPIN_DIR (default
# /etc/systemd/journald.conf.d), BOARD_JOURNAL_DIR (default /var/log/journal).
set -eu

dirdrop=${BOARD_JOURNAL_DROPIN_DIR:-/etc/systemd/journald.conf.d}
jdir=${BOARD_JOURNAL_DIR:-/var/log/journal}
dropin=$dirdrop/50-rover.conf

check=0
case "${1:-}" in
  "") ;;
  --check) check=1 ;;
  *) echo "usage: board-journal.sh [--check]" >&2; exit 64 ;;
esac
[ $# -le 1 ] || { echo "usage: board-journal.sh [--check]" >&2; exit 64; }

# The drop-in we want: a one-line comment saying which script wrote it, then the settings. The size
# limits (SystemMaxUse, SystemKeepFree, MaxRetentionSec) protect the SD card; SyncIntervalSec keeps
# at most about 30 s of ordinary messages out of the reach of a power loss.
comment='# written by pi/board-journal.sh: the journal kept on the SD card across power cycles'
wanted='[Journal]
Storage=persistent
SystemMaxUse=200M
SystemKeepFree=1G
MaxRetentionSec=1month
SyncIntervalSec=30s'

new=
if [ "$check" = 0 ]; then
  new=$(mktemp)
  # removed when the script ends, however it ends
  trap 'rm -f "$new"' EXIT
  { printf '%s\n' "$comment"
    printf '%s\n' "$wanted"
  } > "$new"
  changed=0
  if cmp -s "$new" "$dropin"; then
    :
  else
    sudo mkdir -p "$dirdrop" >/dev/null 2>&1 || echo "board-journal: could not make $dirdrop" >&2
    sudo install -m 644 "$new" "$dropin" || echo "board-journal: could not install $dropin" >&2
    changed=1
  fi
  if [ ! -d "$jdir" ]; then
    sudo mkdir -p "$jdir" || echo "board-journal: could not make $jdir" >&2
    changed=1
  fi
  if [ "$changed" = 1 ]; then
    # A failure of any of these does not change what is on the card: the report and the exit status
    # below say what took, and a deploy that runs this goes on.
    sudo systemd-tmpfiles --create --prefix "$jdir" >/dev/null 2>&1 || true
    sudo systemctl restart systemd-journald >/dev/null 2>&1 || true
    sudo journalctl --flush >/dev/null 2>&1 || true
  fi
fi

# --- the report ---
if [ ! -f "$dropin" ]; then
  echo "board-journal: $dropin is missing"
  dropok=0
elif [ "$check" = 1 ]; then
  # --check never writes a file, so it compares the settings line by line (comments ignored).
  if [ "$(awk '!/^#/' "$dropin")" = "$wanted" ]; then
    echo "board-journal: $dropin is installed and matches"
    dropok=1
  else
    echo "board-journal: $dropin differs from what pi/board-journal.sh wants"
    dropok=0
  fi
else
  if cmp -s "$new" "$dropin"; then
    echo "board-journal: $dropin is installed and matches"
    dropok=1
  else
    echo "board-journal: $dropin differs from what pi/board-journal.sh wants"
    dropok=0
  fi
fi
if [ -d "$jdir" ]; then
  echo "board-journal: $jdir exists"
  jok=1
else
  echo "board-journal: $jdir does not exist; the journal is in memory only and every power cycle erases it"
  jok=0
fi
if usage=$(journalctl --disk-usage 2>/dev/null) && [ -n "$usage" ]; then
  echo "board-journal: disk usage: $(printf '%s' "$usage" | head -n 1 | sed 's/^[[:space:]]*//;s/[[:space:]]*$//')"
else
  echo "board-journal: disk usage unknown"
fi
if boots=$(journalctl --list-boots --no-pager 2>/dev/null); then
  n=$(printf '%s\n' "$boots" | awk 'NF && $1 != "IDX"' | wc -l)
  echo "board-journal: the journal holds $n boot(s)"
else
  echo "board-journal: boots unknown"
fi

if [ "$dropok" = 1 ] && [ "$jok" = 1 ]; then
  exit 0
fi
exit 1