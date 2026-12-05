#!/bin/sh
# rovercam against a stand-in rpicam-vid: the stream's framing, /snap.jpg, rover snap through it, and
# each frame's capture time (X-Timestamp-Ns) from the stand-in's per-frame metadata; then rovercam
# with an rpicam-vid that has no --metadata, one whose metadata never comes, stream_capture_times = 0,
# and a wall clock that is not synchronised (the frames go out without X-Timestamp-Ns).
#
# Runs side by side with itself (several gates in one checkout on a busy machine): its files, port and
# processes are its own. Every wait is for a condition, with a generous deadline, never a fixed time.
set -eu
DEADLINE_S=30
mkdir -p build/test
t=$(cd "$(mktemp -d build/test/rovercam.XXXXXX)" && pwd)
mkdir "$t/bin"
pid=
cleanup() {
  [ -z "$pid" ] || kill "$pid" 2>/dev/null || true
  pkill -f "$t/bin/rpicam-vid" 2>/dev/null || true
  rm -rf "$t"
}
trap cleanup EXIT
trap 'exit 1' HUP INT TERM
fail() {
  echo "FAIL: rovercam: $1"
  [ ! -s "$t/log" ] || sed 's/^/  rovercam log: /' "$t/log"
  exit 1
}
past() { [ "$(date +%s)" -ge "$1" ]; }

# The stand-in writes its arguments down, then five-byte "JPEGs" (FF D8 x FF D9) for ever, every 50 ms.
# With --metadata FILE it writes each frame's record there just after the frame, as rpicam-vid's txt
# format does, with a SensorTimestamp 30 ms before the frame was written, on the clock rovercam maps
# from (CLOCK_BOOTTIME, CLOCK_MONOTONIC where there is none). Files beside bin/ change it: no-metadata
# (its --help lists no --metadata-format), no-records (it writes no records).
cat > "$t/bin/rpicam-vid" <<'EOS'
#!/usr/bin/env python3
import os, sys, time
here = os.path.dirname(os.path.abspath(__file__))
flag = lambda name: os.path.exists(os.path.join(here, "..", name))
args = sys.argv[1:]
if "--help" in args:
    print("  --framerate arg\n  --metadata arg        Save captured image metadata to a file or \"-\" for stdout")
    if not flag("no-metadata"):
        print("  --metadata-format arg (=json) Format to save the metadata in, either txt or json")
    sys.exit(0)
with open(os.path.join(here, "..", "args"), "w") as f:
    f.write(" ".join(args) + "\n")
clock = getattr(time, "CLOCK_BOOTTIME", time.CLOCK_MONOTONIC)
meta = open(args[args.index("--metadata") + 1], "w") if "--metadata" in args else None
out, i = sys.stdout.buffer, 0
while True:
    i = (i + 1) % 10
    sensor = time.clock_gettime_ns(clock) - 30_000_000
    out.write(b"\xff\xd8" + str(i).encode() + b"\xff\xd9junk")
    out.flush()
    if meta and not flag("no-records"):
        meta.write(f"ExposureTime=9965\nSensorTimestamp={sensor}\nLux=412.5\n\n")
        meta.flush()
    time.sleep(0.05)
EOS
chmod +x "$t/bin/rpicam-vid"

# start_rovercam [conf lines...] [environment...]: rovercam on a port of its own, its log in $t/log. It
# says "rovercam: port N" once it listens, "rovercam: listen: ..." if the port is taken: then it tries
# another. The environment is for rovercam; ROVERCAM_CLOCK_SYNCED overrides its synchronised check, so
# these cases do not depend on the machine's clock state.
start_rovercam() {
  [ -z "$pid" ] || { kill "$pid" 2>/dev/null || true; wait "$pid" 2>/dev/null || true; pid=; }
  pkill -f "$t/bin/rpicam-vid" 2>/dev/null || true
  rm -f "$t/args"
  port=
  for try in 1 2 3 4 5 6 7 8; do
    p=$((12000 + ($$ * 31 + try * 997 + $1 * 13) % 8000))
    printf 'camera_rotation = 180\nstream_port = %s\n%s\n' "$p" "$2" > "$t/rover.conf"
    PATH="$t/bin:$PATH" ROVER_CONF="$t/rover.conf" env ${3:-} ./pi/rovercam 2>"$t/log" &
    pid=$!
    end=$(($(date +%s) + DEADLINE_S))
    until grep -Eq '^rovercam: (port|listen)' "$t/log"; do
      past "$end" && fail "neither listening nor refused within ${DEADLINE_S} s"
      sleep 0.1
    done
    if grep -q '^rovercam: port' "$t/log"; then port=$p; return 0; fi
    wait "$pid" || true
    pid=
  done
  fail "no free port in 8 tries"
}

# read_parts N FILE: the stream up to the start of its (N+1)-th part (N whole parts), or the deadline.
read_parts() {
  curl -s -N -m "$DEADLINE_S" -D "$2.head" "http://127.0.0.1:$port/mast.mjpg" 2>/dev/null |
    tee "$2" | awk -v n="$1" '/^--frame/ { if (++k == n + 1) exit }'
}

# Each part's "<X-Timestamp> <X-Timestamp-Ns or -> <X-Sensor-Boot-Ns or ->", one line per part.
part_times() {
  tr -d '\r' < "$1" | awk '
    /^--frame/ { if (n++) print rx, (cap == "" ? "-" : cap), (boot == "" ? "-" : boot); rx = ""; cap = ""; boot = "" }
    /^X-Timestamp:/ { rx = $2 }
    /^X-Timestamp-Ns:/ { cap = $2 }
    /^X-Sensor-Boot-Ns:/ { boot = $2 }
    END { if (n) print rx, (cap == "" ? "-" : cap), (boot == "" ? "-" : boot) }'
}

# --- with capture times ---------------------------------------------------------------------------
# The clock state is forced: the machine's own clock may or may not be synchronised, and this case
# needs the frames' capture times.
start_rovercam 1 "" "ROVERCAM_CLOCK_SYNCED=1"
grep -q '^rovercam: port .*capture times from the camera' "$t/log" || fail "capture times not on"

# The first snap once the camera has a frame: 503 until then.
end=$(($(date +%s) + DEADLINE_S))
until curl -sf -m 10 -D "$t/snap.head" -o "$t/snap.jpg" "http://127.0.0.1:$port/snap.jpg"; do
  past "$end" && fail "no /snap.jpg within ${DEADLINE_S} s"
  sleep 0.2
done
[ "$(wc -c < "$t/snap.jpg" | tr -d ' ')" = 5 ] || fail "a snap is one whole frame"
[ "$(od -An -tx1 "$t/snap.jpg" | tr -d ' \n' | cut -c1-4)" = ffd8 ] || fail "a snap starts at the JPEG marker"
grep -qi '^X-Timestamp: [0-9]*\.[0-9]' "$t/snap.head" || fail "no X-Timestamp"
grep -qi '^X-Sensor-Boot-Ns: [0-9]*' "$t/snap.head" || fail "no X-Sensor-Boot-Ns"

read_parts 5 "$t/stream"
grep -qi 'multipart/x-mixed-replace; boundary=frame' "$t/stream.head" || fail "stream content type"
[ "$(grep -a -c '^--frame' "$t/stream")" -ge 5 ] || fail "fewer than 5 frames within ${DEADLINE_S} s"
grep -a -q '^Content-Length: 5' "$t/stream" || fail "part length"
part_times "$t/stream" > "$t/times"
# A viewer gets each new frame once: the parts' arrival times only go forward.
awk '{ if (NR > 1 && $1 + 0 <= p) bad = 1; p = $1 + 0 } END { exit bad || NR < 5 }' "$t/times" ||
  fail "the parts are not successive frames"
# Capture times: on a busy machine a frame may miss its record, so not every part needs one, but some
# must; each is at least the stand-in's 30 ms before the frame's arrival here (its sensor time mapped,
# not the arrival), under 2 s, and they only go forward.
awk '$2 != "-" { n++; age = $1 - $2 / 1e9
                 if (age < 0.0299 || age > 2) { print "capture " $2 " vs arrival " $1; bad = 1 }
                 if (p != "" && $2 + 0 <= p + 0) { print "capture times not increasing"; bad = 1 }
                 p = $2 }
     END { if (!n) print "no part has X-Timestamp-Ns"; exit bad || !n }' "$t/times" > "$t/why" ||
  fail "capture times: $(cat "$t/why")"
# A part with a capture time has the sensor time it was mapped from, and the sensor times only go
# forward (they are on the boot clock, so no wall clock is needed to compare them).
awk '$2 != "-" && $3 == "-" { print "capture time without a sensor time"; bad = 1 }
     $3 != "-" { if (p != "" && $3 + 0 <= p + 0) { print "sensor times not increasing"; bad = 1 } p = $3 }
     END { exit bad }' "$t/times" > "$t/why" || fail "sensor times: $(cat "$t/why")"
grep -q -- '--rotation 180' "$t/args" && grep -q -- '--width 648 --height 486 --framerate 15' "$t/args" ||
  fail "settings not passed to the camera"
grep -q -- '--metadata /dev/fd/[0-9]* --metadata-format txt' "$t/args" || fail "metadata not asked for"

# rover snap takes its frame from the running stream.
end=$(($(date +%s) + DEADLINE_S))
until ROVER_CONF="$t/rover.conf" ./pi/rover snap > "$t/rover-snap.jpg" 2>"$t/rover.err"; do
  past "$end" && fail "rover snap through the stream: $(cat "$t/rover.err")"
  sleep 0.2
done
[ "$(wc -c < "$t/rover-snap.jpg" | tr -d ' ')" = 5 ] || fail "rover snap is one frame from the stream"

# --- without: frames still flow, with no X-Timestamp-Ns ---------------------------------------------
# no_stamps WHY: five parts, none with a capture time or a sensor time.
no_stamps() {
  read_parts 5 "$t/stream"
  [ "$(grep -a -c '^--frame' "$t/stream")" -ge 5 ] || fail "$1: fewer than 5 frames within ${DEADLINE_S} s"
  ! grep -a -qi '^X-Timestamp-Ns' "$t/stream" || fail "$1: a part has X-Timestamp-Ns"
  ! grep -a -qi '^X-Sensor-Boot-Ns' "$t/stream" || fail "$1: a part has X-Sensor-Boot-Ns"
  grep -a -qi '^X-Timestamp: ' "$t/stream" || fail "$1: no X-Timestamp"
}

# boot_only WHY: five parts, with X-Sensor-Boot-Ns and none with X-Timestamp-Ns: the sensor stamps are
# on the boot clock alone, so the wall clock being unsynchronised does not take them away. On a busy
# machine a frame may miss its record, so not every part needs one, but some must, and they only go
# forward.
boot_only() {
  read_parts 5 "$t/stream"
  [ "$(grep -a -c '^--frame' "$t/stream")" -ge 5 ] || fail "$1: fewer than 5 frames within ${DEADLINE_S} s"
  ! grep -a -qi '^X-Timestamp-Ns' "$t/stream" || fail "$1: a part has X-Timestamp-Ns"
  grep -a -qi '^X-Timestamp: ' "$t/stream" || fail "$1: no X-Timestamp"
  part_times "$t/stream" > "$t/times"
  awk '$3 != "-" { n++; if (p != "" && $3 + 0 <= p + 0) { print "sensor times not increasing"; bad = 1 } p = $3 }
       END { if (!n) print "no part has X-Sensor-Boot-Ns"; exit bad || !n }' "$t/times" > "$t/why" ||
    fail "$1: $(cat "$t/why")"
}

# The wall clock not synchronised: the frames still flow, with X-Timestamp and X-Sensor-Boot-Ns but
# no X-Timestamp-Ns.
start_rovercam 5 "" "ROVERCAM_CLOCK_SYNCED=0"
boot_only "the clock not synchronised"
# The single-frame response too: X-Sensor-Boot-Ns, and no X-Timestamp-Ns.
end=$(($(date +%s) + DEADLINE_S))
until curl -sf -m 10 -D "$t/snap.head" -o /dev/null "http://127.0.0.1:$port/snap.jpg"; do
  past "$end" && fail "the clock not synchronised: no /snap.jpg within ${DEADLINE_S} s"
  sleep 0.2
done
grep -qi '^X-Sensor-Boot-Ns: [0-9]*' "$t/snap.head" || fail "the clock not synchronised: no X-Sensor-Boot-Ns in a snap"
! grep -qi '^X-Timestamp-Ns' "$t/snap.head" || fail "the clock not synchronised: a snap has X-Timestamp-Ns"

touch "$t/no-metadata"
start_rovercam 2 ""
grep -q 'capture times off (this rpicam-vid has no --metadata-format)' "$t/log" || fail "no --metadata: not said"
no_stamps "an rpicam-vid without --metadata"
! grep -q -- '--metadata' "$t/args" || fail "metadata asked of an rpicam-vid without it"
rm "$t/no-metadata"

# A camera whose records never come must not hold its frames back for long: within the deadline the
# stream has its five parts, none stamped.
touch "$t/no-records"
start_rovercam 3 ""
no_stamps "no metadata records"
rm "$t/no-records"

start_rovercam 4 "stream_capture_times = 0"
grep -q 'capture times off (stream_capture_times = 0)' "$t/log" || fail "stream_capture_times = 0: not said"
no_stamps "stream_capture_times = 0"
! grep -q -- '--metadata' "$t/args" || fail "metadata asked for with stream_capture_times = 0"

echo "pi/rovercam: ok"
