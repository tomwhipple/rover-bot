#!/bin/sh
# roverd on this machine, for the simulated stack robo-control launches (robo/robot.json, launch.sim):
# the roverd built for the robo-control checkout that launches it. Its launcher names that checkout's
# build directory in ROBO_CONTROL_BUILD, as it did to `make robo-control` (robo-control#67); a launcher
# that names none gets build/roverd.
here=$(cd "$(dirname "$0")/../.." && pwd)
exec "${ROBO_CONTROL_BUILD:-$here/build}/roverd/roverd" "$@"
