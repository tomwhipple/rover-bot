#!/bin/sh
# The patch to the Pico's USB-to-I2C firmware (rover-bot#143, option C; README.md here): upstream's files are the reviewed bytes, the
# patch applies to them without fuzz, and the patched main.c does what the patch is for, against a stand-in for the Pico SDK
# (test_firmware.c). The unpatched main.c must fail the same test. Nothing here builds firmware for a Pico. Run by `make pi-test`.
set -eu
here=firmware/pico_i2c
mkdir -p build/test
t=$(cd "$(mktemp -d build/test/pico-i2c.XXXXXX)" && pwd)
trap 'rm -rf "$t"' EXIT
trap 'exit 1' HUP INT TERM
fail() { echo "FAIL: pico_i2c: $1"; [ ! -s "$t/out" ] || sed 's/^/  output: /' "$t/out"; exit 1; }

(cd "$here/upstream" && sha256sum -c --quiet SHA256SUMS) || fail "a file in upstream/ differs from SHA256SUMS: the review covers only those bytes"
grep -q 'Permission is hereby granted, free of charge' "$here/upstream/LICENSE_MIT" || fail "upstream's licence text is gone"
grep -q 'Copyright (c) 2022 Nicolai Electronics' "$here/upstream/main.c.txt" || fail "upstream's copyright line is gone"

mkdir "$t/inc" "$t/new" "$t/old"
for h in $(sed -n 's/^#include "\(.*\)"$/\1/p' "$here/upstream/main.c.txt"); do
  [ "$h" = kernel_i2c_flags.h ] && continue
  mkdir -p "$t/inc/$(dirname "$h")"
  echo '#include "fake_sdk.h"' > "$t/inc/$h"
done

cp "$here/upstream/main.c.txt" "$t/old/main.c"
cp "$here/upstream/main.c.txt" "$t/new/main.c"
patch -d "$t/new" -p1 --fuzz=0 --no-backup-if-mismatch < "$here/rover-i2c.patch" > "$t/out" 2>&1 || fail "the patch does not apply"
! grep -qi 'offset\|fuzz' "$t/out" || fail "the patch applies only with an offset"
grep -q 'Copyright (c) 2022 Nicolai Electronics' "$t/new/main.c" || fail "the patch removes the copyright line"

build() {  # build <directory of main.c>
  ${CC:-cc} -std=gnu11 -g -Wall -Wextra -Wno-unused-parameter -Werror -fsanitize=address,undefined -fno-sanitize-recover=all \
    -I "$t/$1" -I "$t/inc" -I "$here" -I "$here/upstream" -o "$t/$1/test" "$here/test_firmware.c" > "$t/out" 2>&1 || fail "$1 does not compile"
}
build new
"$t/new/test" > "$t/out" 2>&1 || fail "the patched firmware's logic"
cat "$t/out"
build old
! "$t/old/test" > "$t/out" 2>&1 || fail "the unpatched firmware passes: the test does not see the faults"
grep -q '^FAIL: ' "$t/out" || fail "the unpatched firmware ended without a named failure"
echo "test_firmware.sh: ok"
