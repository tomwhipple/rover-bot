#!/bin/sh
# say_priority.sh WHAT: prints the CPU priority this shell runs at, and a warning when it is below the ordinary one.
# The tests that run the twin and the bus in real time need the ordinary priority (nice 0, SCHED_OTHER). On the lab server (Pop!_OS)
# system76-scheduler puts every process named `make`, `cmake`, `gcc`, ... at nice 19 and SCHED_IDLE, at its start or at the scheduler's next
# round (once a minute), and what such a make starts from then on inherits it, for good: without a privilege nobody can go back up. So the
# recipes of these tests are ONE shell, which make starts at once, before anything is built, and the builds are a make of their own under
# that shell (mk/test.mk). This line in the gate's log says whether it held.
what=${1:-this}
[ -r /proc/$$/stat ] || exit 0   # not Linux
nice=$(cut -d' ' -f19 /proc/$$/stat)
policy=$(cut -d' ' -f41 /proc/$$/stat)
case $policy in 0) name=SCHED_OTHER ;; 3) name=SCHED_BATCH ;; 5) name=SCHED_IDLE ;; *) name="policy $policy" ;; esac
echo "$what: runs at nice $nice, $name"
if [ "$nice" -gt 0 ] || [ "$policy" = 5 ]; then
  echo "WARNING: $what runs in real time BELOW the ordinary priority: any other load on this machine can starve it (tools/say_priority.sh)" >&2
fi
exit 0
