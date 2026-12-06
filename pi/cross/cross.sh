#!/bin/sh
# The host's side of the cross-build (rover-bot#56): builds the image, fetches the zenoh release,
# and runs the build in the container. `make cross-*` call it.
#
#   usage: cross.sh image          build the image (the only step with network: apt, from the dated
#                                  snapshot of Debian's archive, and the pull of the pinned base image)
#          cross.sh fetch-zenoh    download the pinned zenoh-c and zenoh-cpp release zips, check their
#                                  sha256 (the only other step with network; reviewed first)
#          cross.sh build          rover, rovercam, roverd, roverd_units and pi/vision's tests and
#                                  benchmark for the Pi, into CROSS_OUT, with a manifest
#          cross.sh opencv         OpenCV 5.1.0 for the Pi (pi/build-opencv.sh ... pi-cross) into
#                                  CROSS_OUT/opencv-5.1.0, the tree to copy to /opt/rover/opencv-5.1.0
#          cross.sh tag            print the image's tag
#          cross.sh inspect        the image's id and size, and the sha256 of its installed package list
#          cross.sh maint DIR      write the image's maintainer scripts (hashes and text) into DIR; files keep
#                                  the manifest's pkg:arch names, so `cd DIR/scripts && sha256sum -c ../maintscripts.sha256` works
#          cross.sh verify         the image is the one pinned in image.pin and holds the reviewed maintainer
#                                  scripts (build and opencv run this first, unless CROSS_VERIFIED=1)
#          cross.sh have-image     exit 0 when docker and this tag's image exist, else 1
#          cross.sh gate           for the pre-push check: "skipped: no cross image" (exit 0) without the image;
#                                  else verify, the OpenCV cross tree from the cache (CROSS_OPENCV_ROOT, default
#                                  ~/.cache/rover-bot/opencv, built once by its key), then build with check-binaries
#          cross.sh opencv-root    print the cache directory of the cross-built OpenCV (the gate's and `make deploy`'s)
#          cross.sh opencv-cache   build that cache's OpenCV tree once, when it is missing (gate and deploy run it)
#
# CROSS_OPENCV_ROOT: where the cross-built OpenCV lives, by key (opencv, build, gate use ROOT/<key>); unset: CROSS_OUT/opencv-5.1.0.
#
# Every run of the image is `docker run --network none`, as an unprivileged user, with a read-only
# root file system, no capabilities, and the checkout and robo-control mounted read-only.
#
# Environment: CROSS_OUT (default build/pi), CROSS_WORK (build/cross/work), CROSS_DL (~/.cache/rover-bot/cross-dl,
# shared by every checkout and worktree; each archive is checked against its pinned sha256 on every use),
# ROBO_CONTROL_DIR (default ../robo-control), OPENCV_TARBALL (the reviewed tarball), JOBS (default
# min(nproc, 8)), CROSS_WERROR, CROSS_VISION (see inside-build.sh), DOCKER (default docker),
# CROSS_ZENOH_PINS (default pi/cross/zenoh.pins), CROSS_DRY_RUN=1 (print the docker commands, run
# nothing: no docker, no network, and the zenoh files are still checked).
set -eu

here=$(cd "$(dirname "$0")" && pwd)
root=$(cd "$here/../.." && pwd)
docker=${DOCKER:-docker}
out=${CROSS_OUT:-$root/build/pi}
work=${CROSS_WORK:-$root/build/cross/work}
dl=${CROSS_DL:-$HOME/.cache/rover-bot/cross-dl}
pins=${CROSS_ZENOH_PINS:-$here/zenoh.pins}
rcdir=${ROBO_CONTROL_DIR:-$root/../robo-control}
opencv_tarball=${OPENCV_TARBALL:-$HOME/rover-data/opencv-src/5.1.0/opencv-5.1.0.tar.gz}
dry=${CROSS_DRY_RUN:-0}
# The cross-built OpenCV's directory name (version, flags hash, target), as for the host's.
opencv_key() { bash "$root/pi/build-opencv.sh" --print-key pi-cross; }
opencv_tree() { echo "$CROSS_OPENCV_ROOT/$(opencv_key)"; }
# The cache shared by the gate and `make deploy` (CROSS_OPENCV_ROOT, else OPENCV_ROOT, else the default).
opencv_root() { echo "${CROSS_OPENCV_ROOT:-${OPENCV_ROOT:-$HOME/.cache/rover-bot/opencv}}"; }
# docker takes a bind mount only as an absolute path (a relative one is a volume name).
for v in out work dl rcdir; do
  eval "p=\$$v"
  case $p in /*) ;; *) eval "$v=\"\$PWD/\${p#./}\"" ;; esac
done

usage() {
  echo "usage: cross.sh image | fetch-zenoh | build | opencv | tag | inspect | maint DIR | maint-all DIR | checks | verify | have-image | gate | opencv-root | opencv-cache" >&2
  exit 64
}
die() { echo "cross: $*" >&2; exit 1; }
say() { echo "cross: $*"; }

# Runs a command, or prints it under CROSS_DRY_RUN=1.
run() {
  if [ "$dry" = 1 ]; then
    printf '+'; for a in "$@"; do printf ' %s' "$a"; done; echo
  else
    "$@"
  fi
}

# The tag names exactly what the image is built from: change any input and the tag changes.
tag() {
  ( cd "$here" && cat Dockerfile packages.txt install-plan.txt snapshot.sources index-pins.txt check-plan.sh check-install.sh | sha256sum | cut -c1-12 ) | sed 's/^/rover-cross:/'
}

jobs() {
  if [ -n "${JOBS:-}" ]; then echo "$JOBS"; return; fi
  n=$(nproc 2>/dev/null || echo 4)
  [ "$n" -le 8 ] || n=8        # this machine's OOM rule: at most 8
  echo "$n"
}

# Every file of the pins is in $dl with its sha256 (a missing or wrong file is an error).
check_zenoh() {
  [ -r "$pins" ] || die "no pins file at $pins"
  while read -r sha name _url; do
    case $sha in ''|'#'*) continue ;; esac
    [ -f "$dl/$name" ] || die "$dl/$name is missing: make cross-fetch (it downloads the pinned zenoh release; its review must be recorded first)"
    [ "$(sha256sum "$dl/$name" | cut -d' ' -f1)" = "$sha" ] || die "$dl/$name does not have the pinned sha256 $sha"
  done < "$pins"
}

# The image's id; under a dry run a placeholder.
image_id() {
  if [ "$dry" = 1 ]; then echo "sha256:dry-run"; else "$docker" image inspect -f '{{.Id}}' "$1"; fi
}

# Nothing under CROSS_OUT may be a symlink or anything but a regular file or directory: the container
# wrote there as the user, and what is there is copied to the Pi (review condition 8).
check_out() {
  [ -d "$out" ] || return 0
  odd=$(find "$out" ! -type f ! -type d | head -n 5 | tr '\n' ' ')
  [ -z "$odd" ] || die "$out holds something that is not a regular file or directory (a symlink?): $odd"
}

dirty() {   # dirty DIR PATH...: 1 when those paths differ from the commit, else 0
  d=$1; shift
  if git -C "$d" status --porcelain -- "$@" | grep -q .; then echo 1; else echo 0; fi
}

# The docker run shared by build and opencv. Arguments after it are the container's command.
container() {
  mkdir -p "$out" "$work"
  run "$docker" run --rm --network none --user "$(id -u):$(id -g)" \
    --cap-drop ALL --security-opt no-new-privileges --read-only \
    --tmpfs /tmp:rw,exec,nosuid,size=512m --pids-limit 4096 --memory "${CROSS_MEMORY:-32g}" \
    -e HOME=/tmp -e JOBS="$(jobs)" \
    -v "$root:/src:ro" -v "$out:/out" -v "$work:/work" \
    "$@"
}

# Shell code run inside the image: the sha256 manifest (sorted, `sha256sum -c` form, run from that
# directory) of every maintainer script, triggers and config file in dpkg's info directory.
all_manifest=' cd /var/lib/dpkg/info && for f in *.preinst *.postinst *.prerm *.postrm *.triggers *.config; do [ -f "$f" ] && [ ! -L "$f" ] && echo "$f"; done | LC_ALL=C sort | while read -r f; do sha256sum "$f"; done'

# Refuses any image but the pinned one (image.pin), and checks, inside it with no network, that the
# maintainer-script manifest of the plan packages and the manifest of ALL the image's maintainer
# scripts are the ones that were read (count and hash of each).
verify_image() {
  t=$(tag)
  # `make deploy` and the gate verify once, then build: CROSS_VERIFIED=1 says that has just been done.
  [ "${CROSS_VERIFIED:-0}" != 1 ] || { say "verify: done by the caller"; return 0; }
  [ -r "$(pinfile)" ] || die "no readable $(pinfile)"
  pin_id=$(pin_line image 2); pin_sha=$(pin_line plan 2); pin_n=$(pin_line plan 3)
  all_sha=$(pin_line all 2); all_n=$(pin_line all 3)
  [ -n "$pin_id" ] && [ -n "$pin_n" ] && [ -n "$all_n" ] || die "$(pinfile) lacks an image, plan or all line"
  if [ "$dry" = 1 ]; then
    echo "+ verify $t is $pin_id; maintscripts.sha256 is $pin_sha with $pin_n lines; all $all_n files hash to $all_sha"
    return 0
  fi
  id=$(image_id "$t") || die "no image $t (make cross-image)"
  [ "$id" = "$pin_id" ] || die "image $t is $id, but $(pinfile) pins $pin_id: a rebuilt image needs its maintainer scripts read again, then a commit that changes the pin"
  got=$("$docker" run --rm --network none --cap-drop ALL --security-opt no-new-privileges --read-only "$t" sh -c '
    cd /usr/share/rover-cross || exit 1
    echo "sha $(sha256sum maintscripts.sha256 | cut -d" " -f1)"
    echo "listed $(wc -l < maintscripts.sha256 | tr -d " ")"
    echo "allsha $('"$all_manifest"' | sha256sum | cut -d" " -f1)"
    echo "allcount $('"$all_manifest"' | wc -l | tr -d " ")"
    echo "direct $(cd /var/lib/dpkg/info && sha256sum *.preinst *.postinst *.prerm *.postrm *.config *.triggers | LC_ALL=C sort -k2 | sha256sum | cut -d" " -f1)"') || die "could not inspect the image"
  say "verify: $(echo "$got" | tr '\n' ' ')"
  [ "$(echo "$got" | sed -n 's/^sha //p')" = "$pin_sha" ] || die "maintscripts.sha256 in the image is not the reviewed $pin_sha"
  [ "$(echo "$got" | sed -n 's/^listed //p')" = "$pin_n" ] || die "maintscripts.sha256 lists a different number of files than the $pin_n reviewed"
  [ "$(echo "$got" | sed -n 's/^allcount //p')" = "$all_n" ] || die "the image holds $(echo "$got" | sed -n 's/^allcount //p') maintainer-script, triggers and config files, not the $all_n reviewed"
  [ "$(echo "$got" | sed -n 's/^allsha //p')" = "$all_sha" ] || die "the hashes of all the image's maintainer scripts are not the reviewed $all_sha"
  [ "$(echo "$got" | sed -n 's/^direct //p')" = "$all_sha" ] || die "a direct sha256sum of every maintainer script, triggers and config file in /var/lib/dpkg/info, sorted by name, is not the reviewed manifest ($all_sha)"
  say "verify: image $id and all its maintainer scripts are the reviewed ones"
}
pinfile() { echo "$here/image.pin"; }
# pin_line KEY FIELD: field FIELD (1-based) of the image.pin line that starts with KEY.
pin_line() { grep -Ev '^[[:space:]]*(#|$)' "$(pinfile)" | awk -v k="$1" -v n="$2" '$1 == k { print $n; exit }'; }

[ $# -ge 1 ] || usage
cmd=$1; shift
case $cmd in
  tag) [ $# -eq 0 ] || usage; tag ;;

  image)
    [ $# -eq 0 ] || usage
    t=$(tag)
    say "building $t (network: the base image pull and apt, from snapshot.debian.org)"
    # --builder default: the docker driver, never a docker-container buildx builder (review condition 9).
    run "$docker" build --builder default --progress=plain --provenance=false --sbom=false -t "$t" -f "$here/Dockerfile" "$here"
    say "image $t: id $(image_id "$t")"
    ;;

  inspect)   # the image's id, size and the sha256 of its installed package list (noted on the issue)
    [ $# -eq 0 ] || usage
    t=$(tag)
    run "$docker" image inspect -f '{{.Id}} {{.Size}} bytes' "$t"
    run "$docker" run --rm --network none --cap-drop ALL --security-opt no-new-privileges --read-only "$t" sha256sum /usr/share/rover-cross/installed.txt
    ;;

  maint)     # maint DIR: the image's maintainer scripts, hashes and text, for the reviewer (condition 4)
    [ $# -eq 1 ] || usage
    m=$1
    t=$(tag)
    mkdir -p "$m/scripts"
    img="$docker run --rm --network none --cap-drop ALL --security-opt no-new-privileges --read-only $t"
    [ "$dry" != 1 ] || { echo "+ $img (installed.txt, compiler.txt, maintscripts.sha256, check-install.sh dump)"; exit 0; }
    # shellcheck disable=SC2086
    { echo "image $t id $(image_id "$t")"; $img cat /usr/share/rover-cross/compiler.txt; } > "$m/image.txt"
    # shellcheck disable=SC2086
    $img cat /usr/share/rover-cross/installed.txt > "$m/installed.txt"
    # shellcheck disable=SC2086
    $img cat /usr/share/rover-cross/maintscripts.sha256 > "$m/maintscripts.sha256"
    # shellcheck disable=SC2086
    $img sh /usr/share/rover-cross/check-install.sh dump /usr/share/rover-cross/install-plan.txt > "$m/all-scripts.txt"
    awk -v d="$m/scripts" '/^=== .* ===$/ { f = d "/" $2; printf "" > f; next } { print > f }' "$m/all-scripts.txt"
    say "$(wc -l < "$m/maintscripts.sha256") maintainer-script files in $m"
    ;;

  fetch-zenoh)
    [ $# -eq 0 ] || usage
    [ -r "$pins" ] || die "no pins file at $pins"
    mkdir -p "$dl"
    while read -r sha name url; do
      case $sha in ''|'#'*) continue ;; esac
      case $url in https://github.com/eclipse-zenoh/*) ;; *) die "the pins name a URL outside github.com/eclipse-zenoh: $url" ;; esac
      if [ -f "$dl/$name" ] && [ "$(sha256sum "$dl/$name" | cut -d' ' -f1)" = "$sha" ]; then
        say "$name is already here with the pinned sha256"
        continue
      fi
      say "downloading $name"
      run curl --proto '=https' --tlsv1.2 -fsSL --max-filesize 100000000 -o "$dl/$name.part" "$url"
      if [ "$dry" != 1 ]; then
        [ "$(sha256sum "$dl/$name.part" | cut -d' ' -f1)" = "$sha" ] || { rm -f "$dl/$name.part"; die "$name does not have the pinned sha256 $sha; deleted"; }
        mv -f "$dl/$name.part" "$dl/$name"
      fi
    done < "$pins"
    ;;

  build)
    [ $# -eq 0 ] || usage
    [ -f "$rcdir/core/CMakeLists.txt" ] && [ -f "$rcdir/schemas/robo_v1.proto" ] || die "ROBO_CONTROL_DIR=$rcdir has no core/ and schemas/"
    check_zenoh
    verify_image
    rover_commit=$(git -C "$root" rev-parse HEAD)
    rc_commit=$(git -C "$rcdir" rev-parse HEAD)
    t=$(tag)
    set -- -v "$rcdir/core:/rc/core:ro" -v "$rcdir/schemas:/rc/schemas:ro" -v "$dl:/dl:ro"
    # CROSS_OPENCV_ROOT: the cross-built OpenCV is cached there by its key, not in CROSS_OUT.
    if [ -n "${CROSS_OPENCV_ROOT:-}" ] && [ "${CROSS_VISION:-1}" != 0 ]; then
      set -- "$@" -v "$(opencv_tree):/opencv:ro" -e OPENCV_DIR=/opencv
    fi
    container "$@" \
      -e ROVER_COMMIT="$rover_commit" -e ROVER_DIRTY="$(dirty "$root" pi firmware robo)" \
      -e RC_COMMIT="$rc_commit" -e RC_DIRTY="$(dirty "$rcdir" core schemas)" \
      -e CROSS_IMAGE="$t $(image_id "$t")" -e CROSS_WERROR="${CROSS_WERROR:-0}" -e CROSS_VISION="${CROSS_VISION:-1}" \
      "$t" sh /src/pi/cross/inside-build.sh
    check_out
    ;;

  opencv)
    [ $# -eq 0 ] || usage
    [ -f "$opencv_tarball" ] || die "no OpenCV tarball at $opencv_tarball (OPENCV_TARBALL)"
    verify_image
    t=$(tag)
    if [ -n "${CROSS_OPENCV_ROOT:-}" ]; then   # the cache: ROOT/<key>, written by the container as the user
      k=$(opencv_key)
      mkdir -p "$CROSS_OPENCV_ROOT"
      ocv_root=$(cd "$CROSS_OPENCV_ROOT" && pwd)
      container \
        -v "$ocv_root:/ocv" -v "$opencv_tarball:/dl/opencv-5.1.0.tar.gz:ro" \
        -e OPENCV_BUILD_ROOT=/work/opencv -e OPENCV_JOBS="$(jobs)" -e CMAKE=/usr/bin/cmake \
        "$t" bash /src/pi/build-opencv.sh -j "$(jobs)" --out "/ocv/$k" /dl/opencv-5.1.0.tar.gz /opt/rover/opencv-5.1.0 pi-cross
    else
      container \
        -v "$opencv_tarball:/dl/opencv-5.1.0.tar.gz:ro" \
        -e OPENCV_BUILD_ROOT=/work/opencv -e OPENCV_JOBS="$(jobs)" -e CMAKE=/usr/bin/cmake \
        "$t" bash /src/pi/build-opencv.sh -j "$(jobs)" --out /out/opencv-5.1.0 /dl/opencv-5.1.0.tar.gz /opt/rover/opencv-5.1.0 pi-cross
    fi
    check_out
    ;;

  have-image) # exit 0 when docker and the image of this tag are here, else 1 (the gate skips without them)
    [ $# -eq 0 ] || usage
    command -v "$docker" >/dev/null 2>&1 || exit 1
    "$docker" image inspect "$(tag)" >/dev/null 2>&1
    ;;

  gate)      # the pre-push gate: the Pi's programs and tests cross-build and pass check-binaries.sh
    [ $# -eq 0 ] || usage
    if ! command -v "$docker" >/dev/null 2>&1 || ! "$docker" image inspect "$(tag)" >/dev/null 2>&1; then
      echo "cross-gate: skipped: no cross image ($(tag)); make cross-image builds it, after the reviews in pi/cross/image.pin"
      exit 0
    fi
    verify_image
    check_zenoh
    export CROSS_VERIFIED=1
    sh "$0" opencv-cache
    CROSS_OPENCV_ROOT=$(opencv_root) CROSS_VISION=1 sh "$0" build
    say "gate: the Pi's programs and tests built for the Pi, and check-binaries.sh passed"
    ;;

  opencv-root) # the cache directory the gate and `make deploy` share
    [ $# -eq 0 ] || usage
    opencv_root
    ;;

  opencv-cache) # the cross-built OpenCV in that cache: built once, by its key, when missing (the gate and `make deploy`)
    [ $# -eq 0 ] || usage
    CROSS_OPENCV_ROOT=$(opencv_root)
    export CROSS_OPENCV_ROOT
    tree=$(opencv_tree)
    if [ ! -f "$tree/lib/cmake/opencv5/OpenCVConfig.cmake" ]; then
      say "no cross-built OpenCV at $tree: building it once (cached by key, about 2 minutes)"
      sh "$0" opencv
    fi
    ;;

  maint-all) # maint-all DIR: EVERY maintainer script, triggers and config file of the image, unchanged, into DIR/scripts
    [ $# -eq 1 ] || usage
    m=$1
    t=$(tag)
    [ "$dry" != 1 ] || { echo "+ $docker run --network none ... $t (all maintainer scripts into $m/scripts, maintscripts-all.sha256, which-set.txt)"; exit 0; }
    verify_image
    [ ! -e "$m" ] || [ -z "$(ls -A "$m")" ] || die "$m exists and is not empty"
    mkdir -p "$m/scripts"
    img="$docker run --rm --network none --cap-drop ALL --security-opt no-new-privileges --read-only $t"
    { echo "image $t id $(image_id "$t")"; $img cat /usr/share/rover-cross/compiler.txt; } > "$m/image.txt"
    $img cat /usr/share/rover-cross/installed.txt > "$m/installed.txt"
    $img sh -c "$all_manifest" > "$m/maintscripts-all.sha256"
    $img cat /usr/share/rover-cross/maintscripts.sha256 > "$m/maintscripts-plan.sha256"
    # The files themselves, byte for byte, as a tar stream (names have no spaces: the manifest is the list).
    # shellcheck disable=SC2046
    $img sh -c 'cd /var/lib/dpkg/info && tar -cf - "$@"' sh $(awk '{ print $2 }' "$m/maintscripts-all.sha256") > "$m/scripts.tar"
    tar -tvf "$m/scripts.tar" | awk '$1 !~ /^-/ { bad = 1 } END { exit bad }' || die "the scripts tar holds something that is not a regular file"
    tar -xf "$m/scripts.tar" -C "$m/scripts" --no-same-owner --no-same-permissions
    ( cd "$m/scripts" && sha256sum -c --quiet ../maintscripts-all.sha256 ) || die "the extracted scripts do not match the manifest"
    [ "$(find "$m/scripts" -type f | wc -l)" = "$(wc -l < "$m/maintscripts-all.sha256")" ] || die "the extraction holds other files than the manifest lists"
    awk 'NR == FNR { plan[$2] = $1; next } { print ($2 in plan && plan[$2] == $1 ? "plan " : "base ") $2 }' "$m/maintscripts-plan.sha256" "$m/maintscripts-all.sha256" > "$m/which-set.txt"
    say "$(wc -l < "$m/maintscripts-all.sha256") files in $m/scripts: $(grep -c '^plan ' "$m/which-set.txt") plan, $(grep -c '^base ' "$m/which-set.txt") base; maintscripts-all.sha256 sha256 $(sha256sum "$m/maintscripts-all.sha256" | cut -d' ' -f1)"
    ;;

  checks)    # the build's own checks, again, in the existing image with no network (as the Dockerfile ran them)
    [ $# -eq 0 ] || usage
    t=$(tag)
    run "$docker" run --rm --network none --cap-drop ALL --security-opt no-new-privileges --read-only --tmpfs /tmp "$t" sh -c '
      set -eu
      d=/usr/share/rover-cross
      dpkg-query -W -f "\${Package}:\${Architecture}=\${Version}\n" | sort > /tmp/installed.txt
      cmp /tmp/installed.txt $d/installed.txt && echo "installed package list equals the one recorded at build"
      sh $d/check-plan.sh installed $d/install-plan.txt < /tmp/installed.txt
      cp -r $d/base /tmp/base
      sh $d/check-install.sh compare /tmp/base
      echo "maintscripts.sha256 (plan packages): $(sha256sum $d/maintscripts.sha256 | cut -d" " -f1), $(wc -l < $d/maintscripts.sha256) files"
      echo "all maintainer scripts: $('"$all_manifest"' | sha256sum | cut -d" " -f1), $('"$all_manifest"' | wc -l) files"'
    ;;

  unlisted)  # the maintainer-script, triggers and config files in the image that maintscripts.sha256 does not list
    [ $# -eq 0 ] || usage
    t=$(tag)
    run "$docker" run --rm --network none --cap-drop ALL --security-opt no-new-privileges --read-only "$t" sh -c '
      cd /var/lib/dpkg/info || exit 1
      for f in *.preinst *.postinst *.prerm *.postrm *.triggers *.config; do
        [ -e "$f" ] || continue
        grep -q " $f\$" /usr/share/rover-cross/maintscripts.sha256 || echo "$f $(sha256sum < "$f" | cut -c1-12) $(wc -c < "$f")"
      done'
    ;;

  verify)    # the image is the pinned one and its maintainer scripts are the ones that were read
    [ $# -eq 0 ] || usage
    verify_image
    ;;

  *) usage ;;
esac
