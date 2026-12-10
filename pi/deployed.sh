#!/bin/sh
# The Pi's half of `make deployed`'s program report, run there over ssh (`sh -s < pi/deployed.sh`):
# for each program `make deploy` installs, the commit it was built from (the manifest that was
# deployed with it, kept at $PREFIX/share/rover/manifest) and whether the installed file is that
# program (its sha256 against the manifest's), then the image it was built in, then how the rover's
# settings file ($CONF, default /etc/rover.conf) differs from the shipped copy `make deploy` keeps
# beside the record. It changes nothing.
#
# Environment: PREFIX (default /usr/local), CONF (default /etc/rover.conf). Exit 1 when an installed
# program differs from the manifest or is missing, or when there is no manifest; 0 otherwise (the
# settings are reported, never counted in the exit status).
set -eu
prefix=${PREFIX:-/usr/local}
man=$prefix/share/rover/manifest
progs="rover rovercam imu_dump tof_dump roverd roverslam"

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
status=${MAPS_DIR:-/var/lib/rover/maps}/start-status.txt
if [ -r "$status" ]; then
  echo "map: $(head -n 1 "$status")"
else
  echo "map: roverslam has not said how it started (no $status)"
fi
echo "image: $(field image)"
echo "built: $(field built_at), toolchain $(field toolchain)"

# The settings: how the rover's file differs from the shipped copy `make deploy` keeps beside the
# record. Both are read the way the programs read them (pi/rover_conf.hpp): everything from a '#' on
# is a comment, the key and the value are trimmed of spaces, tabs and carriage returns, a line
# without '=' sets its key to an empty value, and a key set twice keeps its last value. Reported
# only: this section changes nothing and does not touch the exit status below.
conf=${CONF:-/etc/rover.conf}
ship=$prefix/share/rover/rover.conf.shipped
if [ ! -f "$ship" ]; then
  echo "settings: no shipped copy at $ship yet (a Pi deployed before this change): the next make deploy brings it"
elif [ ! -f "$conf" ]; then
  echo "settings: no installed file at $conf: the programs use their built-in defaults"
else
  det=$(awk -v cfile="$conf" '
    FILENAME == cfile { src = "i" }
    FILENAME != cfile { src = "s" }
    {
      h = index($0, "#")
      if (h > 0) {
        pre = substr($0, 1, h - 1)
        gsub(/[ \t\r]/, "", pre)
        if (pre == "") {
          # a comment line: only the shipped one matters, for a default left commented out
          if (src == "s") {
            c = substr($0, h + 1)
            e = index(c, "=")
            if (e > 0) {
              k = substr(c, 1, e - 1); v = substr(c, e + 1)
              gsub(/^[ \t\r]+/, "", k); gsub(/[ \t\r]+$/, "", k)
              gsub(/^[ \t\r]+/, "", v); gsub(/[ \t\r]+$/, "", v)
              if (k ~ /^[A-Za-z_][A-Za-z0-9_]*$/) scmt[k] = v
            }
          }
          next
        }
        $0 = substr($0, 1, h - 1)
      }
      gsub(/^[ \t\r]+/, ""); gsub(/[ \t\r]+$/, "")
      if ($0 == "") next
      e = index($0, "=")
      if (e > 0) { k = substr($0, 1, e - 1); v = substr($0, e + 1) } else { k = $0; v = "" }
      gsub(/^[ \t\r]+/, "", k); gsub(/[ \t\r]+$/, "", k)
      gsub(/^[ \t\r]+/, "", v); gsub(/[ \t\r]+$/, "", v)
      if (src == "i") { if (k in iact) idup[k] = 1; iact[k] = v } else sact[k] = v
    }
    END {
      for (k in iact) {
        if (k in idup) print "settings: " k " is set twice in the installed file"
        if (!(k in sact) && !(k in scmt)) {
          print "settings: " k " is not a setting the shipped file knows (a typo, or one that was removed): the programs ignore it"
          u++
        } else if (k in sact) {
          if (sact[k] != iact[k]) { print "settings: " k " = " iact[k] " (shipped: " sact[k] ")"; d++ }
        } else if (scmt[k] != iact[k]) {
          print "settings: " k " = " iact[k] " (shipped default: " scmt[k] ")"; d++
        }
      }
      for (k in sact) {
        if (!(k in iact)) { print "settings: " k " is not in the installed file: the program'\''s default applies (shipped: " sact[k] ")"; m++ }
      }
    }
  ' "$conf" "$ship" | sort)
  if [ -n "$det" ]; then printf '%s\n' "$det"; fi
  # the summary's counts, from the lines above: every "differ" line and every "not in the installed
  # file" line carries "(shipped"; the unknown and twice lines do not. grep -c finds nothing in an
  # empty report and exits 1, so each is guarded.
  d=$(printf '%s\n' "$det" | grep -c "(shipped" || true)
  m=$(printf '%s\n' "$det" | grep -c "is not in the installed file" || true)
  u=$(printf '%s\n' "$det" | grep -c "is not a setting the shipped file knows" || true)
  n=$((d - m))
  if [ "$n" = 0 ] && [ "$u" = 0 ] && [ "$m" = 0 ]; then
    echo "settings: $conf matches the shipped file"
  else
    echo "settings: $n differ from the shipped file, $u unknown, $m not in the installed file"
  fi
fi

[ "$bad" = 0 ]
