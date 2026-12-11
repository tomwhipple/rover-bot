#!/bin/sh
# tools/pull_maps.sh against a directory that stands in for the Pi's /var/lib/rover/maps (no ssh, no Pi).
set -eu
cd "$(dirname "$0")/.."
t=$(mktemp -d "${TMPDIR:-/tmp}/pull-maps.XXXXXX")
fail() { echo "pull_maps test: FAIL: $*" >&2; exit 1; }
pi=$t/pi; lab=$t/lab
mkdir -p "$pi/map-a/objects" "$pi/map-b/objects" "$lab"

mkrev() {  # MAP N: a revision as roverslam commits it (tiles and a manifest)
  d=$pi/$1/rev-$(printf '%09d' "$2")
  mkdir -p "$d"
  printf 'tiles of %s revision %s\n' "$1" "$2" > "$d/tiles.rvmap"
  printf 'manifest %s\n' "$2" > "$d/manifest"
}
for n in 1 2 3 4 5; do mkrev map-a "$n"; done
printf 'st0' > "$pi/map-a/objects/st-000000.rvst"; printf 'jpeg0' > "$pi/map-a/objects/kf-000000.jpg"
mkrev map-b 1                                                # a second map
mkdir -p "$pi/map-a/rev-000000006.tmp"; printf 'half' > "$pi/map-a/rev-000000006.tmp/tiles.rvmap"   # a commit in progress
mkdir -p "$pi/map-empty/objects"                             # a map with no revision yet
mkdir -p "$pi/.hidden" "$pi/bad name"                        # not map ids

KEEP=3 sh tools/pull_maps.sh "$pi" "$lab" > "$t/out1" 2>&1 || { cat "$t/out1"; fail "first pull"; }
grep -q '2 map(s) checked, 4 new revision(s)' "$t/out1" || { cat "$t/out1"; fail "first pull's count"; }
[ ! -e "$lab/map-empty" ] && [ ! -e "$lab/.hidden" ] && [ ! -e "$lab/bad name" ] || fail "something that is not a saved map was copied"
[ -e "$lab/map-a/rev-000000006.tmp" ] && fail "a commit in progress was copied"
[ "$(ls "$lab/map-a" | grep -c '^rev-')" = 3 ] || fail "KEEP=3 left $(ls "$lab/map-a" | grep -c '^rev-') revisions of map-a"
for n in 3 4 5; do [ -f "$lab/map-a/rev-00000000$n/tiles.rvmap" ] || fail "revision $n is not here"; done
[ ! -e "$lab/map-a/rev-000000001" ] || fail "the oldest revision was not dropped"
[ "$(cat "$lab/map-a/objects/kf-000000.jpg")" = jpeg0 ] || fail "an object was not copied"
[ -e "$lab/map-b/rev-000000001/manifest" ] || fail "map-b not copied"
ls -a "$lab/map-a" | grep -q '\.tmp' && fail "a temporary copy was left"

# a later run: new revisions and objects arrive, the Pi has dropped its oldest; nothing here changes but what is new
rm -f "$pi/map-a/rev-000000006.tmp/tiles.rvmap"; rmdir "$pi/map-a/rev-000000006.tmp"
mkrev map-a 6; mkrev map-a 7
printf 'st1' > "$pi/map-a/objects/st-000000.rvst.new"; mv "$pi/map-a/objects/st-000000.rvst.new" "$pi/map-a/objects/st-000001.rvst"
for n in 1 2; do rm -f "$pi/map-a/rev-00000000$n/tiles.rvmap" "$pi/map-a/rev-00000000$n/manifest"; rmdir "$pi/map-a/rev-00000000$n"; done
printf 'changed on the Pi' > "$pi/map-a/rev-000000005/manifest"           # a revision is never rewritten on the Pi; if it were, no run here copies it again
KEEP=3 sh tools/pull_maps.sh "$pi" "$lab" > "$t/out2" 2>&1 || { cat "$t/out2"; fail "second pull"; }
grep -q '2 new revision(s)' "$t/out2" || { cat "$t/out2"; fail "second pull's count"; }
[ "$(ls "$lab/map-a" | grep '^rev-' | tr '\n' ' ')" = "rev-000000005 rev-000000006 rev-000000007 " ] || fail "second pull kept $(ls "$lab/map-a" | grep '^rev-' | tr '\n' ' ')"
[ "$(cat "$lab/map-a/rev-000000005/manifest")" = "manifest 5" ] || fail "a copied revision was changed by a later run"
[ -f "$lab/map-a/objects/st-000001.rvst" ] && [ -f "$lab/map-a/objects/st-000000.rvst" ] || fail "objects: the new one is missing or the old one was dropped"

# nothing new: a run copies nothing and changes nothing
KEEP=3 sh tools/pull_maps.sh "$pi" "$lab" > "$t/out3" 2>&1 || fail "third pull"
grep -q '0 new revision(s)' "$t/out3" || { cat "$t/out3"; fail "third pull copied something"; }
# the Pi's objects are never removed here, even when KEEP is 1; only one map when asked
KEEP=1 MAP_ID=map-a sh tools/pull_maps.sh "$pi" "$lab" > "$t/out4" 2>&1 || fail "fourth pull"
[ "$(ls "$lab/map-a" | grep -c '^rev-')" = 1 ] && [ -d "$lab/map-a/rev-000000007" ] || fail "KEEP=1 did not leave the newest revision alone"
[ -e "$lab/map-b/rev-000000001" ] || fail "MAP_ID=map-a touched map-b"
[ -f "$lab/map-a/objects/kf-000000.jpg" ] || fail "KEEP dropped an object"
# nothing on the Pi was changed by any of it
[ "$(cat "$pi/map-a/objects/kf-000000.jpg")" = jpeg0 ] && [ -d "$pi/map-a/rev-000000007" ] || fail "the source was changed"

# keyframe pictures come with the maps: a source host that is not on the local network is refused before ssh is started,
# unless the operator approved it (the approval file here is the test's own, never the real one)
ROBO_IMAGE_EGRESS_APPROVED_FILE=$t/no-such-file
export ROBO_IMAGE_EGRESS_APPROVED_FILE
if sh tools/pull_maps.sh nonexistent.invalid:/var/lib/rover/maps "$t/lab2" > "$t/out5" 2>&1; then fail "a host outside the local network was accepted"; fi
grep -q 'not on the local network' "$t/out5" && grep -q 'host nonexistent.invalid' "$t/out5" || { cat "$t/out5"; fail "no clear refusal"; }
grep -q 'cannot list' "$t/out5" && fail "ssh was started for a refused host"
[ ! -e "$t/lab2" ] || fail "something was made for a refused host"
printf '# the test'"'"'s approval\nhost nonexistent.invalid\n' > "$t/approved"
ROBO_IMAGE_EGRESS_APPROVED_FILE=$t/approved
# a Pi that is off: a clear failure, nothing made
if sh tools/pull_maps.sh nonexistent.invalid:/var/lib/rover/maps "$t/lab2" > "$t/out5" 2>&1; then fail "an unreachable Pi was not an error"; fi
grep -q 'cannot list' "$t/out5" || { cat "$t/out5"; fail "no clear message for an unreachable Pi"; }
# bad KEEP
if KEEP=0 sh tools/pull_maps.sh "$pi" "$lab" > /dev/null 2>&1; then fail "KEEP=0 was accepted"; fi
echo "pull_maps: ok"
