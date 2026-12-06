#!/bin/sh
# What the package install added beyond files (review condition 4 of rover-bot-56-cross-build.review.md):
# setuid/setgid files, cron and systemd entries, an ld.so.preload, and the maintainer scripts of the
# plan's packages.
#
#   check-install.sh record DIR        save the base's setuid/setgid files and cron/systemd entries in DIR
#   check-install.sh compare DIR       fail if either list grew since `record`, or /etc/ld.so.preload exists
#   check-install.sh maint PLAN OUT    write OUT: the sha256 of every preinst, postinst, prerm, postrm,
#                                      config and triggers file dpkg holds for a package of PLAN
#   check-install.sh dump PLAN         print those files' text, each after a "=== name ===" line
#
# ROOT (default /) is the file system to look at, and DPKG_INFO (default $ROOT/var/lib/dpkg/info) where
# dpkg keeps its package files: both for the test. Exit 1 on a failure, 64 on a bad call.
set -eu
LC_ALL=C; export LC_ALL
root=${ROOT:-/}
root=${root%/}
info=${DPKG_INFO:-$root/var/lib/dpkg/info}

usage() { echo "usage: check-install.sh record DIR | compare DIR | maint PLAN OUT | dump PLAN" >&2; exit 64; }
die() { echo "check-install: $*" >&2; exit 1; }

setuid_list() { find "${root:-/}" -xdev -perm /6000 -type f 2>/dev/null | sort; }
cron_list() { find "$root"/etc/cron* "$root"/etc/systemd/system 2>/dev/null | sort; }

# The maintainer-script files of PLAN's packages (a name may be stored as name or name:arch).
scripts() {
  grep -Ev '^[[:space:]]*(#|$)' "$1" | sed -E 's/=.*//; s/:.*//' | sort -u | while read -r n; do
    for f in "$info/$n".preinst "$info/$n".postinst "$info/$n".prerm "$info/$n".postrm "$info/$n".config "$info/$n".triggers \
             "$info/$n":*.preinst "$info/$n":*.postinst "$info/$n":*.prerm "$info/$n":*.postrm "$info/$n":*.config "$info/$n":*.triggers; do
      [ -f "$f" ] && echo "$f"
    done
  done | sort -u
}

case ${1:-} in
  record)
    [ $# -eq 2 ] || usage
    mkdir -p "$2"
    setuid_list > "$2/base-setuid.txt"
    cron_list > "$2/base-cron.txt"
    ;;
  compare)
    [ $# -eq 2 ] || usage
    [ -f "$2/base-setuid.txt" ] && [ -f "$2/base-cron.txt" ] || die "no recorded base in $2"
    setuid_list > "$2/now-setuid.txt"
    cron_list > "$2/now-cron.txt"
    new=$(comm -13 "$2/base-setuid.txt" "$2/now-setuid.txt")
    [ -z "$new" ] || { echo "check-install: the install added setuid/setgid files:" >&2; echo "$new" | sed 's/^/  /' >&2; exit 1; }
    new=$(comm -13 "$2/base-cron.txt" "$2/now-cron.txt")
    [ -z "$new" ] || { echo "check-install: the install added cron or systemd files:" >&2; echo "$new" | sed 's/^/  /' >&2; exit 1; }
    [ ! -e "$root/etc/ld.so.preload" ] || die "$root/etc/ld.so.preload exists"
    echo "check-install: no new setuid/setgid, cron or systemd files; no ld.so.preload"
    ;;
  maint)
    [ $# -eq 3 ] || usage
    [ -r "$2" ] || die "cannot read $2"
    scripts "$2" | while read -r f; do
      printf '%s  %s\n' "$(sha256sum "$f" | cut -d' ' -f1)" "$(basename "$f")"
    done > "$3"
    echo "check-install: $(wc -l < "$3") maintainer-script files hashed into $3"
    ;;
  dump)
    [ $# -eq 2 ] || usage
    [ -r "$2" ] || die "cannot read $2"
    scripts "$2" | while read -r f; do
      echo "=== $(basename "$f") ==="
      cat "$f"
    done
    ;;
  *) usage ;;
esac
