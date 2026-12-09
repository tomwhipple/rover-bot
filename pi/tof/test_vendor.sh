#!/bin/sh
# ST's vendored VL53L8CX driver (pi/tof/vendor/) is exactly what the dependency review approved
# (rover-bot#143; pi/tof/vendor/README.md): every file against SHA256SUMS, no file there that the sums do not
# name, and the review's build conditions held by the sources: the firmware arrays (vl53l8cx_buffers.h) are
# included by the driver's .c file and nowhere else, only that one ST .c file is compiled (through uld.c), and the
# driver's switches come from uld_config.h. Run by `make pi-test`.
set -eu
here=$(cd "$(dirname "$0")" && pwd)
v=$here/vendor
fail() { echo "FAIL: test_vendor: $1" >&2; exit 1; }

(cd "$v" && sha256sum -c --quiet SHA256SUMS) || fail "a vendored file differs from SHA256SUMS: the review covers only these bytes"

named=$(awk '{ print $2 }' "$v/SHA256SUMS" | sort)
present=$(ls "$v" | grep -vxE 'SHA256SUMS|README.md' | sort)
[ "$named" = "$present" ] || fail "the files in vendor/ and the files SHA256SUMS names differ: $(printf '%s\n%s\n' "$named" "$present" | sort | uniq -u | tr '\n' ' ')"

# who includes the 88 KB of firmware arrays: ST's vl53l8cx_api.c only
users=$(grep -l 'vl53l8cx_buffers.h' "$here"/*.c "$here"/*.cpp "$here"/*.hpp "$here"/*.h "$v"/*.c "$v"/*.h 2>/dev/null | xargs -n1 basename | sort | tr '\n' ' ')
[ "$users" = "vl53l8cx_api.c " ] || fail "vl53l8cx_buffers.h is included by: $users (only vl53l8cx_api.c may)"

# the one C file of ours includes the one ST .c file, after the switches
grep -q '#include "uld_config.h"' "$here/uld.c" || fail "uld.c does not include uld_config.h first"
grep -q '#include "vendor/vl53l8cx_api.c"' "$here/uld.c" || fail "uld.c does not include ST's driver"
others=$(grep -l '#include "vendor/.*\.c"' "$here"/*.c "$here"/*.cpp "$here"/*.hpp 2>/dev/null | xargs -n1 basename | sort | tr '\n' ' ')
[ "$others" = "uld.c " ] || fail "something besides uld.c includes ST's source: $others"

# licence and the version the review named
grep -q 'BSD 3-Clause\|BSD-3-Clause\|Redistribution and use' "$v/LICENSE.md" || fail "LICENSE.md is not a BSD licence text"
grep -q 'VL53L8CX_API_REVISION[[:space:]]*"VL53L8CX_2.0.0"' "$v/vl53l8cx_api.h" || fail "the driver is not ULD 2.0.0"

echo "test_vendor: ok"
