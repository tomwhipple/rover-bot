#!/bin/sh
# imu_dump and tof_dump take their device's lock (pi/slam/single_owner.hpp, rover-bot#240 gap 11): each is refused while another
# program reads its device, and not while only the other device on its bus is read. test_single_owner --dumps holds the locks on a
# plain file that stands in for the bus's device node and runs the two tools against it; nothing touches a real bus.
set -eu
for f in build/test/test_single_owner pi/imu/imu_dump pi/tof/tof_dump; do
  [ -x "$f" ] || { echo "FAIL: test_dump_lock: $f is not built (make pi build/test/test_single_owner)"; exit 1; }
done
exec build/test/test_single_owner --dumps pi/imu/imu_dump pi/tof/tof_dump
