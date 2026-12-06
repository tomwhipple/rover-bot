#!/bin/sh
# pi/remove-build-tools.sh against stand-ins for dpkg-query, dpkg, apt-get, apt-mark, ldd, systemctl and
# sudo on PATH: a dry run changes nothing; --apply marks what the programs need manual, simulates, and
# refuses when the simulation would remove a needed package or one off the allow-list; and every check
# after the removal is reported. Nothing here touches a package database or a Pi.
set -eu
repo=$(pwd)
mkdir -p build/test
t=$(cd "$(mktemp -d build/test/rbt.XXXXXX)" && pwd)
trap 'rm -rf "$t"' EXIT
trap 'exit 1' HUP INT TERM

fail() { echo "FAIL: remove-build-tools: $1"; [ ! -s "$t/out" ] || sed 's/^/  output: /' "$t/out"; exit 1; }
expect_rc() { [ "$rc" = "$1" ] || fail "$2: exit $rc, wanted $1"; }
has() { grep -Fq -- "$1" "$t/out" || fail "$2: output lacks '$1'"; }
lacks() { ! grep -Fq -- "$1" "$t/out" || fail "$2: output has '$1'"; }
logged() { grep -Fq -- "$1" "$t/apt.log" || fail "$2: apt was not called with '$1'"; }
notlogged() { ! grep -Fq -- "$1" "$t/apt.log" || fail "$2: apt was called with '$1'"; }

mkdir -p "$t/bin" "$t/prefix/bin" "$t/ldd" "$t/active" "$t/opencv"
for p in rover rovercam roverd imu_dump; do : > "$t/prefix/bin/$p"; chmod +x "$t/prefix/bin/$p"; done
for p in rpicam-vid rpicam-still; do : > "$t/bin/$p"; chmod +x "$t/bin/$p"; done
printf 'x' > "$t/opencv/file"

cat > "$t/bin/dpkg-query" <<EOS
#!/bin/sh
cat "$t/installed.txt"
EOS
cat > "$t/bin/dpkg" <<EOS
#!/bin/sh
[ "\$1" = -S ] || exit 2
tab=\$(printf '\t')
grep -F "\$2\$tab" "$t/owners" | head -n 1 | awk -F'\t' '{ print \$2 ":arm64: " \$1 }'
grep -qF "\$2\$tab" "$t/owners"
EOS
cat > "$t/bin/ldd" <<EOS
#!/bin/sh
b=\$(basename "\$1")
cat "$t/ldd/\$b" 2>/dev/null || exit 1
EOS
cat > "$t/bin/apt-get" <<EOS
#!/bin/sh
echo "apt-get \$*" >> "$t/apt.log"
case "\$1" in
  -s) ext=""
      for a in "\$@"; do case "\$a" in Dir::State::extended_states=*) ext=\${a#*=} ;; esac; done
      if [ -n "\$ext" ]; then cp "\$ext" "$t/ext.seen"; fi
      # the marks, made for real or emulated by an extended_states without the needed packages
      if [ -e "$t/marked" ] || { [ -n "\$ext" ] && ! grep -q 'Package: libgbm1' "\$ext"; }; then cat "$t/sim.after"; else cat "$t/sim.before"; fi ;;
  remove) : > "$t/removed"; [ ! -e "$t/break-after" ] || printf '\tlibgbm.so.1 => not found\n' >> "$t/ldd/rpicam-vid" ;;
  *) exit 2 ;;
esac
EOS
cat > "$t/bin/apt-mark" <<EOS
#!/bin/sh
echo "apt-mark \$*" >> "$t/apt.log"
: > "$t/marked"
EOS
cat > "$t/bin/systemctl" <<EOS
#!/bin/sh
[ "\$1" = is-active ] || exit 2
shift; [ "\$1" = --quiet ] && shift
[ -e "$t/active/\$1" ]
EOS
cat > "$t/bin/sudo" <<EOS
#!/bin/sh
echo "sudo \$*" >> "$t/apt.log"
exec "\$@"
EOS
chmod +x "$t/bin/dpkg-query" "$t/bin/dpkg" "$t/bin/ldd" "$t/bin/apt-get" "$t/bin/apt-mark" "$t/bin/systemctl" "$t/bin/sudo"

# world: the state of a Pi like ours, before the script
world() {
  for p in rover rovercam roverd imu_dump; do : > "$t/prefix/bin/$p"; chmod +x "$t/prefix/bin/$p"; done
  for p in rpicam-vid rpicam-still; do : > "$t/bin/$p"; chmod +x "$t/bin/$p"; done
  rm -f "$t/marked" "$t/removed" "$t/break-after" "$t/apt.log" "$t/active/roverd" "$t/active/rovercam"
  : > "$t/apt.log"; : > "$t/active/roverd"; : > "$t/active/rovercam"
  : > "$t/installed.txt"
  for p in ${PKGS:-build-essential g++ gcc binutils make libc6-dev linux-libc-dev rpi-eeprom flashrom cmake libprotobuf-dev libzenohc-dev libzenohc libprotobuf32t64 libturbojpeg0 libc6 libstdc++6 libgcc-s1 zlib1g libopencv-core-dev libopencv-core410 libgbm1 bash libllvm19 libblas3 rpicam-apps libcamera0}; do
    printf 'install ok installed\t%s\n' "$p" >> "$t/installed.txt"
  done
  printf 'deinstall ok config-files\tlibold\n' >> "$t/installed.txt"
  for p in rover rovercam roverd imu_dump; do
    printf '\tlibc.so.6 => /lib/aarch64-linux-gnu/libc.so.6 (0x1)\n\tlibzenohc.so => /usr/lib/libzenohc.so (0x2)\n\t/lib/ld-linux-aarch64.so.1 (0x3)\n\tlinux-vdso.so.1 (0x4)\n' > "$t/ldd/$p"
  done
  for p in rpicam-vid rpicam-still; do
    printf '\tlibc.so.6 => /lib/aarch64-linux-gnu/libc.so.6 (0x1)\n\tlibgbm.so.1 => /usr/lib/aarch64-linux-gnu/libgbm.so.1 (0x5)\n' > "$t/ldd/$p"
  done
  printf '%s\t%s\n' "$t/bin/rpicam-vid" rpicam-apps "$t/bin/rpicam-still" rpicam-apps \
    /lib/aarch64-linux-gnu/libc.so.6 libc6 /lib/ld-linux-aarch64.so.1 libc6 /usr/lib/libzenohc.so libzenohc \
    /usr/lib/aarch64-linux-gnu/libgbm.so.1 libgbm1 > "$t/owners"
  printf 'Package: libgbm1\nArchitecture: arm64\nAuto-Installed: 1\n\nPackage: libblas3\nArchitecture: arm64\nAuto-Installed: 1\n\nPackage: libzenohc\nArchitecture: arm64\nAuto-Installed: 1\n\nPackage: gcc\nArchitecture: arm64\nAuto-Installed: 1\n' > "$t/extended_states"
  printf 'Remv cmake [3.31.6-2]\nRemv libprotoc32t64 [3.21]\nRemv libprotobuf-lite32t64 [3.21]\nRemv librhash1 [1.4]\nRemv zlib1g-dev [1.3]\nRemv libprotobuf-dev [3.21.12-11]\nRemv libzenohc-dev [1.10.2]\nRemv libopencv-core-dev [4.10.0]\nRemv libopencv-core410 [4.10.0]\nRemv libblas3 [3.12.1-6]\nRemv libllvm19 [19.1.7-3]\nRemv libgbm1 [26.2.7]\nAfter this operation, 410 MB disk space will be freed.\n' > "$t/sim.before"
  grep -v libgbm1 "$t/sim.before" > "$t/sim.after"
}
rbt() {
  rc=0
  env EXTENDED_STATES="${EXT:-$t/extended_states}" PREFIX="$t/prefix" OPENCV_TREE="$t/opencv" SUDO="$t/bin/sudo" PATH="$t/bin:$PATH" "$@" sh "$repo/pi/remove-build-tools.sh" ${ARG:-} > "$t/out" 2>&1 || rc=$?
}
run() { ARG=${1:-}; rbt X=1; }

# --- a dry run: it reports, and changes nothing ---
world
run
expect_rc 0 "dry run"
has "mode: dry-run" "dry run"
has "remove: cmake" "dry run lists the candidates"
has "remove: libzenohc-dev" "dry run lists the -dev packages"
has "remove: libopencv-core410" "dry run lists Debian's OpenCV"
for n in build-essential g++ gcc binutils make libc6-dev linux-libc-dev rpi-eeprom flashrom; do lacks "remove: $n" "the OS image's $n is not a candidate"; done
has "needed: libgbm1" "the library rpicam-vid loads is needed"
has "needed: libzenohc" "the zenoh runtime is needed"
has "simulated as if the needed packages were already marked manual" "the dry run says it emulates the marks"
lacks "protected:" "with the marks emulated nothing needed is listed"
[ -e "$t/ext.seen" ] || fail "the dry run did not pass apt an extended_states"
! grep -q 'Package: libgbm1' "$t/ext.seen" || fail "the emulated extended_states still lists a needed package as auto-installed"
grep -q 'Package: gcc' "$t/ext.seen" || fail "the emulated extended_states lost an unrelated package"
has "would remove: libllvm19" "dry run shows the simulation"
has "nothing was changed" "dry run"
has "$t/opencv is still there" "the Pi-built OpenCV tree is mentioned"
[ "$(grep -vc '^apt-get -s remove --autoremove ' "$t/apt.log")" = 0 ] || fail "dry run: something besides the simulation was called: $(cat "$t/apt.log")"
[ ! -e "$t/removed" ] && [ ! -e "$t/marked" ] || fail "dry run changed the packages"
lacks "remove: bash" "bash is not a candidate"
lacks "remove: libc6" "libc6 is not a candidate"

# --- apply ---
world
run --apply
expect_rc 0 "apply"
logged "apt-mark manual" "apply marks first"
for n in libc6 libzenohc libgbm1 rpicam-apps libturbojpeg0 libprotobuf32t64 libstdc++6 libgcc-s1 zlib1g; do
  grep -F "apt-mark manual" "$t/apt.log" | grep -Fq -- "$n" || fail "apply: $n was not marked manual"
done
logged "apt-get -s remove --autoremove" "apply simulates"
logged "apt-get remove --autoremove -y" "apply removes in one transaction"
notlogged "purge" "apply"
rem=$(grep '^apt-get remove' "$t/apt.log")
for n in cmake libprotobuf-dev libzenohc-dev libopencv-core-dev libopencv-core410; do
  case " $rem " in *" $n "*) ;; *) fail "apply: $n is not in the removal: $rem" ;; esac
done
for n in build-essential g++ gcc binutils make libc6-dev linux-libc-dev rpi-eeprom flashrom; do
  case " $rem " in *" $n "*) fail "apply: the OS image's $n is in the removal" ;; esac
done
for n in libzenohc libc6 libgbm1 bash libturbojpeg0 libprotobuf32t64; do
  case " $rem " in *" $n "*) fail "apply: $n is in the removal" ;; esac
done
n_marks=$(grep -n 'apt-mark manual' "$t/apt.log" | head -n 1 | cut -d: -f1)
n_rm=$(grep -n '^apt-get remove' "$t/apt.log" | head -n 1 | cut -d: -f1)
[ "$n_marks" -lt "$n_rm" ] || fail "apply: the marks come after the removal"
has "every program still links" "apply checks ldd after"
has "roverd: active" "apply checks the services"
has "rovercam: active" "apply checks the services"
has "$t/opencv is still there" "apply mentions the OpenCV tree"
[ -d "$t/opencv" ] || fail "apply removed the OpenCV tree"

# --- refusals: nothing is removed ---
world
printf 'Remv cmake [1]\nRemv libgbm1 [1]\n' > "$t/sim.after"
run --apply
expect_rc 1 "a needed package in the simulation"
has "REFUSED" "needed"
has "needed: libgbm1" "names it"
[ ! -e "$t/removed" ] || fail "needed: it removed anyway"
notlogged "apt-get remove" "needed"

world
printf 'Remv cmake [1]\nRemv bash [5.2]\n' > "$t/sim.after"
run --apply
expect_rc 1 "a package off the allow-list"
has "not allowed: bash" "names it"
[ ! -e "$t/removed" ] || fail "off-list: it removed anyway"
world
printf 'Remv cmake [1]\nRemv bash [5.2]\n' > "$t/sim.after"
run
expect_rc 2 "a dry run that would refuse"
has "would REFUSE" "dry run says it would refuse"
[ "$(grep -vc '^apt-get -s remove --autoremove ' "$t/apt.log")" = 0 ] || fail "refusing dry run called more than the simulation"

# --- the OS image's own packages in a simulation: refused, by name, dry run and apply ---
for os in build-essential gcc-14 binutils libc6-dev linux-libc-dev linux-headers-rpi-v8 rpi-eeprom rpi-update flashrom fakeroot pahole dpkg-dev; do
  world
  printf 'Remv cmake [1]\nRemv %s [1]\n' "$os" > "$t/sim.after"
  run --apply
  expect_rc 1 "$os in the simulation (apply)"
  has "OS image: $os" "$os is named as the OS image's"
  [ ! -e "$t/removed" ] || fail "$os: it removed anyway"
  run
  expect_rc 2 "$os in the simulation (dry run)"
  has "Raspberry Pi OS image" "$os dry run"
done

# --- the dependencies the real dry run showed are allowed; zlib1g-dev too ---
world
printf 'Remv cmake [1]\nRemv libprotoc32t64 [1]\nRemv libprotobuf-lite32t64 [1]\nRemv librhash1 [1]\nRemv libjsoncpp26 [1]\nRemv libuv1t64 [1]\nRemv libtbb12 [1]\nRemv libhwloc15 [1]\nRemv libblas3 [1]\nRemv liblapack3 [1]\nRemv libgfortran5 [1]\nRemv libgl1-mesa-dri [1]\nRemv zlib1g-dev [1]\n' > "$t/sim.after"
run
expect_rc 0 "the dependency libraries the candidates pull"

# --- no readable extended_states: the old wording, a needed package is only reported as protected ---
world
EXT="$t/no-such-file"
run
EXT=
expect_rc 0 "a dry run without extended_states"
has "protected: libgbm1" "a needed package in the simulation is reported as protected"
lacks "simulated as if" "no emulation without the file"

# --- a diverted file's "diversion by" lines are not packages ---
world
printf '%s\t%s\n' /lib/ld-linux-aarch64.so.1 libc6 >> "$t/owners"
printf '\t/lib/ld-linux-aarch64.so.1 (0x3)\n' >> "$t/ldd/rover"
cat > "$t/bin/dpkg" <<EOS
#!/bin/sh
case "\$2" in
  /lib/ld-linux-aarch64.so.1) printf 'diversion by libc6 from: /lib/ld-linux-aarch64.so.1\ndiversion by libc6 to: /lib/ld-linux-aarch64.so.1.usr-is-merged\nlibc6:arm64: /lib/ld-linux-aarch64.so.1\n' ;;
  *) tab=\$(printf '\t'); grep -F "\$2\$tab" "$t/owners" | head -n 1 | awk -F'\t' '{ print \$2 ":arm64: " \$1 }'; grep -qF "\$2\$tab" "$t/owners" ;;
esac
EOS
run
expect_rc 0 "a diverted loader"
lacks "needed: diversion" "diversion lines are not package names"
lacks "needed: libc6 from" "diversion lines are not package names"

# --- a package both wanted and needed stays ---
world
printf '\tlibc.so.6 => /lib/aarch64-linux-gnu/libc.so.6 (0x1)\n\tlibopencv_core.so.410 => /usr/lib/aarch64-linux-gnu/libopencv_core.so.410 (0x6)\n' > "$t/ldd/rpicam-vid"
printf '%s\t%s\n' /usr/lib/aarch64-linux-gnu/libopencv_core.so.410 libopencv-core410 >> "$t/owners"
grep -v libopencv-core410 "$t/sim.after" > "$t/sim.after.new"; mv "$t/sim.after.new" "$t/sim.after"
run --apply
expect_rc 0 "a candidate a program needs"
has "kept: libopencv-core410" "the needed OpenCV runtime is kept"
rem=$(grep '^apt-get remove' "$t/apt.log")
case " $rem " in *" libopencv-core410 "*) fail "the needed OpenCV runtime is in the removal" ;; esac
case " $rem " in *" libopencv-core-dev "*) ;; *) fail "its -dev package is not in the removal" ;; esac

# --- a failure after the removal is reported ---
world
: > "$t/break-after"
run --apply
expect_rc 1 "a library missing after the removal"
has "not found" "ldd failure shown"
has "FAILED: a program lacks a library" "ldd failure reported"

world
rm -f "$t/active/rovercam"
run --apply
expect_rc 1 "a service not active after"
has "FAILED: rovercam is not active" "service reported"

# --- a program that already lacks a library, or is missing: nothing is touched ---
world
printf '\tlibzenohc.so => not found\n' > "$t/ldd/roverd"
run --apply
expect_rc 1 "a program that already does not link"
has "not touching the packages" "already broken"
notlogged "apt-get remove" "already broken"

world
rm -f "$t/prefix/bin/imu_dump"
run
expect_rc 1 "a program that is not installed"
has "imu_dump is not installed" "missing program"
world
rm -f "$t/bin/rpicam-vid"
run
expect_rc 1 "no rpicam-vid"
has "rpicam-vid is not installed" "missing camera tool"

# --- nothing to remove ---
PKGS="libc6 libzenohc bash"
world
PKGS=
run --apply
expect_rc 0 "nothing installed"
has "nothing to remove" "nothing"
[ ! -s "$t/apt.log" ] || fail "nothing to remove, but apt was called"

# --- the bad calls ---
world
run --purge
expect_rc 64 "an unknown argument"

# --- the script itself: no purge, one autoremove, only in the shown transaction ---
grep -Ev '^[[:space:]]*#' pi/remove-build-tools.sh > "$t/code"
grep -v 'remove --autoremove' "$t/code" > "$t/code.rest"
! grep -Eiq 'purge|autoremove' "$t/code.rest" || fail "the script purges or autoremoves outside the shown transaction: $(grep -Ein 'purge|autoremove' "$t/code.rest" | head -3)"
[ "$(grep -c 'remove --autoremove -y' "$t/code")" = 1 ] || fail "the script removes in more than one place"

echo "remove-build-tools: ok"
