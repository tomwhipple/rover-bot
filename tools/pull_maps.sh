#!/bin/sh
# Copies roverslam's saved maps from the rover to the lab server (`make pull-maps`; docs/2026-12-06-stations-keyframes-saving.md).
#
#   tools/pull_maps.sh [SRC] [DEST]
#
#   SRC   where the maps are: HOST:/var/lib/rover/maps over ssh (default $PI_HOST:/var/lib/rover/maps, PI_HOST default
#         rover.local), or a plain directory (the tests' stand-in for the Pi)
#   DEST  default ~/rover-data/maps (one directory per map_id below it, as on the Pi)
#
# Environment: KEEP (revisions kept per map here, default 20; the Pi keeps its newest 5), MAP_ID (only that map).
#
# What is copied, per map: objects/ (the stations and keyframes, written once and never changed or removed on the Pi, so a
# copy only ever adds) and the revisions rev-NNNNNNNNN/ (each committed on the Pi by one rename, so one that is listed is whole).
# The order makes a copy whole too: the Pi's revisions are listed FIRST, then objects/ is copied, then only the listed
# revisions: a revision that the Pi commits meanwhile is left for the next run, so no revision here names an object that is
# missing. A revision is copied once; a copy here is never changed by a later run. After the copy the oldest revisions beyond
# KEEP are removed here (never the newest, never anything that is not named rev-NNNNNNNNN). Nothing on the Pi is changed.
#
# Installing it to run by itself is not done by this repo: a cron line or systemd timer on the lab server that runs
# `make -C <rover-bot> pull-maps` every few minutes (the Pi is often off: the run then fails quickly and does nothing).
# POSIX sh and rsync; no GNU-only options.
set -eu

host=${PI_HOST:-rover.local}
src=${1:-$host:/var/lib/rover/maps}
dest=${2:-$HOME/rover-data/maps}
keep=${KEEP:-20}
only=${MAP_ID:-}

case $keep in ''|*[!0-9]*) echo "pull_maps: KEEP must be a number" >&2; exit 2 ;; esac
[ "$keep" -ge 1 ] || { echo "pull_maps: KEEP must be at least 1" >&2; exit 2; }
case $src in */) ;; *) src=$src/ ;; esac

# Keyframe pictures come with the maps: a remote source must be on the local network or approved by the operator
# (tools/local_host.py, docs/privacy.md), whatever PI_HOST or SRC says.
case $src in
  *:*) python3 -I "$(dirname "$0")/local_host.py" "${src%%:*}" pull-maps || exit 2 ;;
esac

# ssh as the repo's other targets do it, and no password prompts: a Pi that is off must fail, not wait.
rsh="ssh -o BatchMode=yes -o ConnectTimeout=8"
case $src in
  *:*) remote=1; ls_cmd() { ssh -o BatchMode=yes -o ConnectTimeout=8 "${src%%:*}" ls -1 "${src#*:}$1"; } ;;
  *) remote=0; ls_cmd() { ls -1 "$src$1"; } ;;
esac
rs() { if [ "$remote" = 1 ]; then rsync -rlt --partial -e "$rsh" "$@"; else rsync -rlt --partial "$@"; fi; }

is_map_id() { case $1 in ''|.*|*[!A-Za-z0-9._-]*) return 1 ;; esac; [ ${#1} -le 64 ]; }
is_rev() { case $1 in rev-[0-9][0-9][0-9][0-9][0-9][0-9][0-9][0-9][0-9]) return 0 ;; esac; return 1; }

maps=$(ls_cmd "") || { echo "pull_maps: cannot list $src (is the Pi on?)" >&2; exit 1; }
mkdir -p "$dest"
n_maps=0; n_new=0
for m in $maps; do
  is_map_id "$m" || continue
  [ -z "$only" ] || [ "$m" = "$only" ] || continue
  revs=
  for r in $(ls_cmd "$m" 2>/dev/null); do is_rev "$r" && revs="$revs $r"; done
  [ -n "$revs" ] || continue          # nothing committed yet
  revs=$(echo $revs | tr ' ' '\n' | sort | tail -n "$keep")   # only the newest KEEP: older ones would be copied to be dropped
  mkdir -p "$dest/$m"
  # 1. objects (added only: --ignore-existing, nothing deleted)
  if ls_cmd "$m/objects" >/dev/null 2>&1; then
    mkdir -p "$dest/$m/objects"
    rs --ignore-existing "$src$m/objects/" "$dest/$m/objects/"
  fi
  # 2. the revisions listed before the objects, each only if not here yet (a temporary copy beside it, renamed when whole)
  for r in $revs; do
    [ -d "$dest/$m/$r" ] && continue
    rm -f "$dest/$m/.$r.tmp" 2>/dev/null || true
    rs "$src$m/$r/" "$dest/$m/.$r.tmp/"
    mv "$dest/$m/.$r.tmp" "$dest/$m/$r"
    n_new=$((n_new + 1))
  done
  # 3. keep the newest KEEP revisions here
  have=
  for r in $(ls -1 "$dest/$m"); do is_rev "$r" && have="$have $r"; done
  total=$(echo $have | wc -w)
  drop=$((total - keep))
  if [ "$drop" -gt 0 ]; then
    for r in $(echo $have | tr ' ' '\n' | sort | head -n "$drop"); do
      is_rev "$r" && find "$dest/$m/$r" -depth -delete
    done
  fi
  n_maps=$((n_maps + 1))
done
echo "pull_maps: $n_maps map(s) checked, $n_new new revision(s) copied into $dest (keeping $keep per map)"
