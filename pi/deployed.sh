#!/bin/sh
# The Pi's half of `make deployed`'s program report, run there over ssh (`sh -s < pi/deployed.sh`):
# for each program `make deploy` installs, the commit it was built from (the manifest that was
# deployed with it, kept at $PREFIX/share/rover/manifest) and whether the installed file is that
# program (its sha256 against the manifest's), then the image it was built in. It changes nothing.
#
# Environment: PREFIX (default /usr/local). Exit 1 when an installed program differs from the
# manifest or is missing, or when there is no manifest; 0 otherwise.
set -eu
prefix=${PREFIX:-/usr/local}
man=$prefix/share/rover/manifest
progs="rover rovercam imu_dump roverd roverslam"

if [ ! -r "$man" ]; then
  echo "programs: no manifest at $man: nothing was deployed from a cross-build yet (make deploy)"
  exit 1
fi
field() { sed -n "s/^$1=//p" "$man" | head -n 1; }
commit=$(field rover_commit)
short=$(printf '%s' "$commit" | cut -c1-7)
state=clean
[ "$(field rover_dirty)" = 0 ] || state=dirty
rc=$(field robo_control_commit | cut -c1-7)
rcstate=clean
[ "$(field robo_control_dirty)" = 0 ] || rcstate=dirty

bad=0
for p in $progs; do
  want=$(sed -n "s/^file=$p sha256=\([0-9a-f]\{64\}\) size=.*/\1/p" "$man" | head -n 1)
  if [ -z "$want" ]; then
    echo "$p: not in the manifest"; bad=1; continue
  fi
  if [ ! -f "$prefix/bin/$p" ]; then
    echo "$p: NOT INSTALLED (the manifest has commit $short)"; bad=1; continue
  fi
  have=$(sha256sum "$prefix/bin/$p" | cut -d' ' -f1)
  if [ "$have" = "$want" ]; then
    echo "$p: commit $short ($state), robo-control $rc ($rcstate); installed file matches the manifest ($(printf '%s' "$have" | cut -c1-12))"
  else
    echo "$p: DIFFERS from the manifest (commit $short): installed $(printf '%s' "$have" | cut -c1-12), manifest $(printf '%s' "$want" | cut -c1-12)"; bad=1
  fi
done
if [ "$(field roverslam_front_end)" = 1 ]; then
  echo "roverslam: camera front end built in (OpenCV)"
else
  echo "roverslam: NO camera front end (built without OpenCV)"; bad=1
fi
echo "image: $(field image)"
echo "built: $(field built_at), toolchain $(field toolchain)"
[ "$bad" = 0 ]
