#!/bin/sh
# rovercam against a stand-in rpicam-vid: the stream's framing, /snap.jpg, rover snap through it, and
# each frame's capture time (X-Timestamp-Ns) from the stand-in's per-frame metadata; then rovercam
# with an rpicam-vid that has no --metadata, one whose metadata never comes, stream_capture_times = 0,
# and a wall clock that is not synchronised (the frames go out without X-Timestamp-Ns). The frames'
# numbers (X-Frame-Seq, X-Stream-Id) and the ring's readers (?from=): from a frame in the ring on into live
# frames, from another stream, from the future, from a frame older than the ring, and malformed queries.
# The ring itself (wrap, cap, hand-over under a publishing camera, slow readers) is test_frame_ring.cpp's.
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
# (its --help lists no --metadata-format), no-records (it writes no records), hold (it runs on but gives
# no frame while the file is there: a camera that hangs).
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
    while flag("hold"):
        time.sleep(0.02)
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

# read_parts N FILE [QUERY]: the stream (with ?QUERY) up to the start of its (N+1)-th part (N whole parts),
# or the deadline.
read_parts() {
  curl -s -N -m "$DEADLINE_S" -D "$2.head" "http://127.0.0.1:$port/mast.mjpg${3:+?$3}" 2>/dev/null |
    tee "$2" | awk -v n="$1" '/^--frame/ { if (++k == n + 1) exit }'
}

# Each whole part's "<X-Frame-Seq or -> <X-Stream-Id or ->", one line per part (a part cut short at the
# end of the file is left out).
part_seqs() {
  tr -d '\r' < "$1" | awk '
    /^--frame/ { if (n++) print seq, sid; seq = "-"; sid = "-" }
    /^X-Frame-Seq:/ { seq = $2 }
    /^X-Stream-Id:/ { sid = $2 }'
}

# head_value NAME FILE: the value of the response header NAME in FILE.head (read_parts's), or nothing.
head_value() {
  tr -d '\r' < "$2.head" | awk -v name="$1:" 'tolower($1) == tolower(name) { print $2 }'
}

# in_order WHY FILE FIRST: every part numbered, all in one stream, the first FIRST and each one more than
# the one before: no gap, no repeat.
in_order() {
  part_seqs "$2" > "$2.seqs"
  awk -v first="$3" '
    $1 == "-" || $2 == "-" { print "a part without X-Frame-Seq or X-Stream-Id"; bad = 1 }
    NR == 1 && $1 != first { print "starts at " $1 ", not " first; bad = 1 }
    NR > 1 && $1 != p + 1 { print $1 " after " p; bad = 1 }
    NR > 1 && $2 != sid { print "stream " $2 " after " sid; bad = 1 }
    { p = $1; sid = $2 }
    END { if (NR < 5) { print NR " parts"; bad = 1 } exit bad }' "$2.seqs" > "$t/why" || fail "$1: $(head -3 "$t/why")"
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

# --- frame numbers and the ring (?from=) -----------------------------------------------------------
# The plain reader: every part numbered, in this rovercam's stream (its log names it), the numbers only
# going forward; and no ring headers in its head, which is as it always was.
sid=$(sed -n 's/^rovercam: port .*; stream \([0-9]*\), ring .*/\1/p' "$t/log")
[ -n "$sid" ] || fail "the log does not name the stream"
grep -q "ring 2700 frames (180 s), at most 96 MiB" "$t/log" || fail "the ring's size is not 180 s at 15 fps, 96 MiB"
part_seqs "$t/stream" > "$t/seqs"
awk -v sid="$sid" '$1 == "-" || $2 != sid { bad = 1 } NR > 1 && $1 + 0 <= p { bad = 1 } { p = $1 + 0 }
                   END { exit bad || NR < 5 }' "$t/seqs" || fail "plain reader: parts not numbered in order in stream $sid"
for h in X-Ring-Oldest X-First-Seq X-From-Status X-Stream-Id; do
  [ -z "$(head_value "$h" "$t/stream")" ] || fail "plain reader: its response has $h"
done
first=$(head -1 "$t/seqs" | cut -d' ' -f1)

# From a frame in the ring: every frame from it, in order, out of the ring and on into live frames.
read_parts 40 "$t/from" "from=$first&stream=$sid"
[ "$(head_value X-From-Status "$t/from")" = asked ] || fail "from in the ring: status $(head_value X-From-Status "$t/from")"
[ "$(head_value X-First-Seq "$t/from")" = "$first" ] || fail "from in the ring: X-First-Seq is not $first"
[ "$(head_value X-Stream-Id "$t/from")" = "$sid" ] || fail "from in the ring: X-Stream-Id"
in_order "from in the ring" "$t/from" "$first"
last=$(tail -1 "$t/from.seqs" | cut -d' ' -f1)
# The stream named left out: this one.
read_parts 5 "$t/from" "from=$last"
[ "$(head_value X-From-Status "$t/from")" = asked ] || fail "no stream named: status $(head_value X-From-Status "$t/from")"
in_order "no stream named" "$t/from" "$last"

# Another stream (rovercam restarted since the reader's last frame): from the oldest frame of this one.
read_parts 5 "$t/other" "from=$last&stream=1"
[ "$(head_value X-From-Status "$t/other")" = other-stream ] || fail "another stream: status $(head_value X-From-Status "$t/other")"
oldest=$(head_value X-Ring-Oldest "$t/other")
[ -n "$oldest" ] && [ "$(head_value X-First-Seq "$t/other")" = "$oldest" ] || fail "another stream: X-First-Seq is not X-Ring-Oldest"
in_order "another stream" "$t/other" "$oldest"

# A seq in the future: from the next frame, which X-First-Seq names, below the seq asked for.
ahead=$((last + 100000))
read_parts 5 "$t/future" "from=$ahead&stream=$sid"
[ "$(head_value X-From-Status "$t/future")" = future ] || fail "future: status $(head_value X-From-Status "$t/future")"
next=$(head_value X-First-Seq "$t/future")
[ -n "$next" ] && [ "$next" -gt "$last" ] && [ "$next" -lt "$ahead" ] || fail "future: X-First-Seq $next"
in_order "future" "$t/future" "$next"

# A from or stream that is not a number.
for q in "from=abc" "from=12&stream=x" "from=" "from=-3"; do
  code=$(curl -s -m 10 -o /dev/null -w '%{http_code}' "http://127.0.0.1:$port/mast.mjpg?$q" 2>/dev/null || true)
  [ "$code" = 400 ] || fail "?$q: HTTP $code, not 400"
done

# A camera that hangs: a reader that connects then is not given the frame rovercam already has, it gets no
# frame at all until the camera gives a new one (roverslam's stream; rover-bot#240). A snap says 503 the same way:
# the first 503 also says the frames under way when the camera stopped are in.
touch "$t/hold"
end=$(($(date +%s) + DEADLINE_S))
until [ "$(curl -s -m 10 -o /dev/null -w '%{http_code}' "http://127.0.0.1:$port/snap.jpg" 2>/dev/null || true)" = 503 ]; do
  past "$end" && fail "a hung camera: /snap.jpg still answers with a frame after ${DEADLINE_S} s"
  sleep 0.2
done
curl -s -N -m "$DEADLINE_S" -D "$t/hung.head" -o "$t/hung" "http://127.0.0.1:$port/mast.mjpg" || true
grep -q ' 200 ' "$t/hung.head" || fail "a hung camera: the stream was refused"
[ ! -s "$t/hung" ] || fail "a hung camera: a new reader is sent a frame rovercam already had"
curl -s -N -m 1 -D "$t/hung.head" -o /dev/null "http://127.0.0.1:$port/mast.mjpg?from=$ahead&stream=$sid" || true
next=$(head_value X-First-Seq "$t/hung")
[ -n "$next" ] || fail "a hung camera: no X-First-Seq"
rm "$t/hold"
read_parts 5 "$t/again"
# (each frame newer than the one before; on a busy machine this stream leaves some out, as it should)
part_seqs "$t/again" | awk -v n="$next" '$1 < n { exit 1 } { n = $1 + 1 }' ||
  fail "a camera that goes on: a frame from before the hang (before $next), or one again: $(part_seqs "$t/again" | cut -d' ' -f1 | tr '\n' ' ')"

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

# --- a seq older than the ring ------------------------------------------------------------------------
# A ring of 2 s (30 frames at stream_fps 15; the stand-in sends 20 a second). A restarted rovercam is a
# new stream. Once the camera is past frame 70, frame 1 has left the ring: a reader asking for it starts
# at the oldest frame held, which X-First-Seq and X-Ring-Oldest name, and goes on in order.
start_rovercam 6 "stream_ring_s = 2"
grep -q "ring 30 frames (2 s), at most 96 MiB" "$t/log" || fail "stream_ring_s = 2: the ring is not 30 frames"
sid2=$(sed -n 's/^rovercam: port .*; stream \([0-9]*\), ring .*/\1/p' "$t/log")
[ -n "$sid2" ] && [ "$sid2" != "$sid" ] || fail "a restarted rovercam keeps its stream id ($sid, $sid2)"
end=$(($(date +%s) + DEADLINE_S))
until read_parts 1 "$t/stream" && [ "$(part_seqs "$t/stream" | head -1 | cut -d' ' -f1)" -gt 70 ] 2>/dev/null; do
  past "$end" && fail "older than the ring: the camera not past frame 70 within ${DEADLINE_S} s"
  sleep 0.2
done
read_parts 5 "$t/old" "from=1&stream=$sid2"
[ "$(head_value X-From-Status "$t/old")" = older-than-ring ] || fail "older than the ring: status $(head_value X-From-Status "$t/old")"
oldest=$(head_value X-Ring-Oldest "$t/old")
[ -n "$oldest" ] && [ "$oldest" -gt 40 ] && [ "$(head_value X-First-Seq "$t/old")" = "$oldest" ] ||
  fail "older than the ring: X-First-Seq is not X-Ring-Oldest ($oldest)"
in_order "older than the ring" "$t/old" "$oldest"

echo "pi/rovercam: ok"
