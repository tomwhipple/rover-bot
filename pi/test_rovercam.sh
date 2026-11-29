#!/bin/sh
# rovercam against a stand-in rpicam-vid: the stream's framing, /snap.jpg, and rover snap through it.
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

# The stand-in writes its arguments down, then five-byte "JPEGs" (FF D8 x FF D9) for ever.
cat > "$t/bin/rpicam-vid" <<'EOS'
#!/bin/sh
echo "$@" > "$(dirname "$0")/../args"
i=0
while :; do i=$(( (i + 1) % 10 )); printf '\377\330%s\377\331junk' "$i"; sleep 0.05; done
EOS
chmod +x "$t/bin/rpicam-vid"

# rovercam says "rovercam: port N" once it listens, "rovercam: listen: ..." if the port is taken:
# then it tries another.
port=
for try in 1 2 3 4 5 6 7 8; do
  p=$((12000 + ($$ * 31 + try * 997) % 8000))
  printf 'camera_rotation = 180\nstream_port = %s\n' "$p" > "$t/rover.conf"
  PATH="$t/bin:$PATH" ROVER_CONF="$t/rover.conf" ./pi/rovercam 2>"$t/log" &
  pid=$!
  end=$(($(date +%s) + DEADLINE_S))
  until grep -Eq '^rovercam: (port|listen)' "$t/log"; do
    past "$end" && fail "neither listening nor refused within ${DEADLINE_S} s"
    sleep 0.1
  done
  if grep -q '^rovercam: port' "$t/log"; then port=$p; break; fi
  wait "$pid" || true
  pid=
done
[ -n "$port" ] || fail "no free port in 8 tries"

# The first snap once the camera has a frame: 503 until then.
end=$(($(date +%s) + DEADLINE_S))
until curl -sf -m 10 -D "$t/snap.head" -o "$t/snap.jpg" "http://127.0.0.1:$port/snap.jpg"; do
  past "$end" && fail "no /snap.jpg within ${DEADLINE_S} s"
  sleep 0.2
done
[ "$(wc -c < "$t/snap.jpg" | tr -d ' ')" = 5 ] || fail "a snap is one whole frame"
[ "$(od -An -tx1 "$t/snap.jpg" | tr -d ' \n' | cut -c1-4)" = ffd8 ] || fail "a snap starts at the JPEG marker"
grep -qi '^X-Timestamp: [0-9]*\.[0-9]' "$t/snap.head" || fail "no X-Timestamp"

# The stream up to the start of its sixth part (five whole parts), or the deadline.
curl -s -N -m "$DEADLINE_S" -D "$t/stream.head" "http://127.0.0.1:$port/mast.mjpg" 2>/dev/null |
  tee "$t/stream" | awk '/^--frame/ { if (++n == 6) exit }'
grep -qi 'multipart/x-mixed-replace; boundary=frame' "$t/stream.head" || fail "stream content type"
[ "$(grep -a -c '^--frame' "$t/stream")" -ge 5 ] || fail "fewer than 5 frames within ${DEADLINE_S} s"
grep -a -q '^Content-Length: 5' "$t/stream" || fail "part length"
# A viewer gets each new frame once: the parts' frame times only go forward.
grep -a '^X-Timestamp:' "$t/stream" | tr -d '\r' |
  awk '{ if (NR > 1 && $2 + 0 <= p) bad = 1; p = $2 + 0 } END { exit bad || NR < 5 }' ||
  fail "the parts are not successive frames"
grep -q -- '--rotation 180' "$t/args" && grep -q -- '--width 648 --height 486 --framerate 15' "$t/args" ||
  fail "settings not passed to the camera"

# rover snap takes its frame from the running stream.
end=$(($(date +%s) + DEADLINE_S))
until ROVER_CONF="$t/rover.conf" ./pi/rover snap > "$t/rover-snap.jpg" 2>"$t/rover.err"; do
  past "$end" && fail "rover snap through the stream: $(cat "$t/rover.err")"
  sleep 0.2
done
[ "$(wc -c < "$t/rover-snap.jpg" | tr -d ' ')" = 5 ] || fail "rover snap is one frame from the stream"
echo "pi/rovercam: ok"
