#!/bin/sh
# The install plan of the cross-build image (install-plan.txt: name[:arch]=version, one per line,
# as `apt-get -s install` prints them) against what apt would do, or did.
#
#   check-plan.sh sim SIM PLAN       SIM is `apt-get -s install ...` output: its "Inst" lines (new
#                                    packages and upgrades) must be exactly PLAN, every one at its exact
#                                    version, every one parsed, none repeated, and no "Remv" line.
#   check-plan.sh installed PLAN     `dpkg-query -W -f '${Package}:${Architecture}=${Version}\n'` on
#                                    stdin: every package in PLAN must be installed at its version.
#
# Run in the image build, before apt downloads a .deb (sim) and after (installed). Exit 1 on a
# difference, with the lines; 64 on a bad call.
set -eu
LC_ALL=C; export LC_ALL

usage() { echo "usage: check-plan.sh sim SIM PLAN | installed PLAN (dpkg-query output on stdin)" >&2; exit 64; }
die() { echo "check-plan: $*" >&2; exit 1; }

tmp=$(mktemp -d "${TMPDIR:-/tmp}/check-plan.XXXXXX")
trap 'rm -rf "$tmp"' EXIT

plan_lines() { grep -Ev '^[[:space:]]*(#|$)' "$1" | sort -u; }

# "Inst libc6:arm64 (2.41-12 Debian:13.8/stable [arm64])" and the upgrade form
# "Inst libc6 [2.41-11] (2.41-12 Debian:13.8/stable [amd64])" both become name[:arch]=version.
case ${1:-} in
  sim)
    [ $# -eq 3 ] || usage
    [ -r "$2" ] && [ -r "$3" ] || die "cannot read $2 or $3"
    # Exactly the plan (review condition 3): the real base is the one the plan was computed against, so
    # a package fewer is as much a change as a package more. Never "fix" it by editing the plan.
    raw=$(grep -c '^Inst ' "$2" || true)
    ! grep -q '^Remv ' "$2" || die "apt would remove packages (a Remv line): $(grep '^Remv ' "$2" | head -n 3 | tr '\n' ';')"
    sed -nE 's/^Inst ([^ ]+)( \[[^]]*\])? \(([^ ]+) .*/\1=\3/p' "$2" > "$tmp/parsed"
    n=$(wc -l < "$tmp/parsed")
    [ "$raw" -gt 0 ] || die "apt would install nothing: the simulation in $2 has no Inst line"
    [ "$raw" = "$n" ] || die "$((raw - n)) of $raw Inst lines could not be parsed; refusing to guess what they install"
    sort -u "$tmp/parsed" > "$tmp/inst"
    [ "$(wc -l < "$tmp/inst")" = "$n" ] || die "an Inst line is repeated"
    plan_lines "$3" > "$tmp/plan"
    extra=$(comm -23 "$tmp/inst" "$tmp/plan")
    short=$(comm -13 "$tmp/inst" "$tmp/plan")
    if [ -n "$extra$short" ]; then
      echo "check-plan: apt's install is not the reviewed plan." >&2
      [ -z "$extra" ] || { echo " apt would install, not in the plan (or at another version):" >&2; echo "$extra" | sed 's/^/  /' >&2; }
      [ -z "$short" ] || { echo " in the plan, apt would not install:" >&2; echo "$short" | sed 's/^/  /' >&2; }
      exit 1
    fi
    echo "check-plan: apt's $n installs are exactly the reviewed plan"
    ;;
  installed)
    [ $# -eq 2 ] || usage
    [ -r "$2" ] || die "cannot read $2"
    # amd64 and architecture-independent packages are listed without their architecture.
    sed -E 's/:(amd64|all)=/=/' | sort -u > "$tmp/have"
    plan_lines "$2" > "$tmp/plan"
    missing=$(comm -13 "$tmp/have" "$tmp/plan")
    [ -z "$missing" ] || { echo "check-plan: planned packages not installed at the planned version:" >&2; echo "$missing" | sed 's/^/  /' >&2; exit 1; }
    echo "check-plan: every package of the plan is installed at its version"
    ;;
  *) usage ;;
esac
