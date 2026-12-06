#!/bin/sh
# The install plan of the cross-build image (install-plan.txt: name[:arch]=version, one per line,
# as `apt-get -s install` prints them) against what apt would do, or did.
#
#   check-plan.sh sim SIM PLAN       SIM is `apt-get -s install ...` output: every "Inst" line (a new
#                                    package or an upgrade) must be in PLAN with that exact version.
#                                    Packages PLAN lists that the base image already has are fine.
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
sim_lines() {
  sed -nE 's/^Inst ([^ ]+)( \[[^]]*\])? \(([^ ]+) .*/\1=\3/p' "$1" | sort -u
}

case ${1:-} in
  sim)
    [ $# -eq 3 ] || usage
    [ -r "$2" ] && [ -r "$3" ] || die "cannot read $2 or $3"
    sim_lines "$2" > "$tmp/inst"
    n=$(wc -l < "$tmp/inst")
    [ "$n" -gt 0 ] || die "apt would install nothing: the simulation in $2 has no Inst line"
    plan_lines "$3" > "$tmp/plan"
    extra=$(comm -23 "$tmp/inst" "$tmp/plan")
    if [ -n "$extra" ]; then
      echo "check-plan: apt would install packages the reviewed plan does not list (or at another version):" >&2
      echo "$extra" | sed 's/^/  /' >&2
      exit 1
    fi
    echo "check-plan: apt's $n installs are all in the reviewed plan"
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
