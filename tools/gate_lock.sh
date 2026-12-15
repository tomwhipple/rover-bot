#!/bin/sh
# gate_lock.sh LOCKFILE COMMAND [ARGS...]: run COMMAND while holding the machine-wide gate lock (tools/prepush.sh, rover-bot#183).
#
# The lock is held by the flock process itself, which runs COMMAND with the lock's descriptor closed (`flock -o`): nothing COMMAND
# starts inherits it, so a process that outlives COMMAND (a leaked twin) does not keep the next gate waiting. It is released when
# COMMAND exits. The exit status is COMMAND's. When the lock is not free the first line says whose gate holds it (the pid its
# COMMAND wrote into LOCKFILE when it got the lock), and the wait is up to GATE_LOCK_WAIT seconds (default a day; 75 if no turn).
set -u
[ $# -ge 2 ] || { echo "usage: gate_lock.sh LOCKFILE COMMAND [ARGS...]" >&2; exit 2; }
lock=$1
shift
if ! flock -n "$lock" true; then
  echo "prepush: waiting for another gate (pid $(cat "$lock" 2>/dev/null))" >&2
fi
# (the shell below becomes COMMAND by exec: the pid it writes is COMMAND's)
flock -o -w "${GATE_LOCK_WAIT:-86400}" -E 75 "$lock" sh -c 'printf "%s\n" "$$" > "$0"; exec "$@"' "$lock" "$@"
rc=$?
if [ "$rc" = 75 ]; then
  echo "prepush: exit 75 (no turn within ${GATE_LOCK_WAIT:-86400} s, or the command's own 75)" >&2
fi
exit "$rc"
