import http.client
import io
import json
import math
import os
import pathlib
import re
import subprocess
import sys
import threading
import time

import pytest

HERE = pathlib.Path(__file__).resolve().parent
SIM = HERE.parent
REPO = SIM.parent
TWIN = SIM / "rover_twin.py"
# The most wall-clock time any wait on the twin may take beyond what its simulated seconds need: a ceiling for a
# twin that has stopped, never a measurement (rover-bot#77: the twin runs in real time, and a busy host slows it).
WALL_CEILING_S = 120.0


def core_lib(tmp_factory):
    env = os.environ.get("ROVER_CORE_LIB")
    if env:
        return env
    for name in ("librover_core.dylib", "librover_core.so"):
        p = REPO / "build" / name
        if p.exists():
            return str(p)
    out = tmp_factory.mktemp("stub") / "librover_core.so"
    subprocess.run(["c++", "-std=c++17", "-shared", "-fPIC", "-o", str(out),
                    str(HERE / "stub" / "rover_core_stub.cpp")], check=True)
    return str(out)


@pytest.fixture(scope="session")
def lib(tmp_path_factory):
    return core_lib(tmp_path_factory)


def checksum(payload):
    x = 0
    for b in payload.encode():
        x ^= b
    return "%02X" % x


def frame(payload):
    return ("$%s*%s\n" % (payload, checksum(payload))).encode()


class Twin:
    def __init__(self, lib, tmp_path, *extra, render=False, env=None):
        self.pose_file = tmp_path / "pose.json"
        self.pose_log = tmp_path / "poses.jsonl"  # every dump, whatever the host does (PoseLog)
        cmd = [sys.executable, str(TWIN), "--lib", lib, "--dump-pose-file", str(self.pose_file), "--pose-log", str(self.pose_log), *extra]
        if not render:
            # No camera, so no frames to stamp: let the twin make up all the simulated time a busy machine made it
            # miss, so that the test's limits, in simulated seconds (sim_s), are the rover's and not the host's.
            cmd += ["--no-render", "--max-catchup", "30"]
        self.proc = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True,
                                     env={**os.environ, **(env or {})})
        assert self.proc.stdout is not None and self.proc.stderr is not None
        line = self.proc.stdout.readline()
        m = re.match(r"READY pty=(\S+) http=(\d+)", line)
        if not m:
            self.proc.kill()
            raise RuntimeError("twin did not start: %r %s" % (line, self.proc.stderr.read()))
        if not self.pose_log.exists():
            self.proc.kill()
            raise RuntimeError("the twin printed READY before it made its pose log %s" % self.pose_log)
        self.pty, self.http_port = m.group(1), int(m.group(2))
        self.fd = os.open(self.pty, os.O_RDWR | os.O_NOCTTY)
        self.lines = []  # (monotonic, payload, checksum_ok)
        self.sim_ms = 0  # the firmware's clock, from its latest state line: simulated milliseconds
        self.lock = threading.Lock()
        self.alive = True
        self.t = threading.Thread(target=self._read, daemon=True)
        self.t.start()
        self.seq = 0

    def _read(self):
        buf = b""
        while self.alive:
            try:
                d = os.read(self.fd, 4096)
            except OSError:
                return
            now = time.monotonic()
            buf += d
            while b"\n" in buf:
                ln, buf = buf.split(b"\n", 1)
                m = re.fullmatch(rb"\$(.*)\*([0-9A-F]{2})", ln.strip())
                if m:
                    ok = checksum(m.group(1).decode()) == m.group(2).decode()
                    with self.lock:
                        self.lines.append((now, m.group(1).decode(), ok))
                        if ok and m.group(1).startswith(b"T "):
                            self.sim_ms = int(m.group(1).split()[1])

    def send(self, payload):
        os.write(self.fd, frame(payload))

    def drive(self, left, right):
        self.seq += 1
        self.send("V %d %d %d" % (left, right, self.seq))

    def pose(self):
        return json.loads(self.pose_file.read_text())

    def wait_pose(self):
        for _ in range(100):
            try:
                return self.pose()
            except (FileNotFoundError, ValueError):
                time.sleep(0.05)
        raise TimeoutError

    @property
    def sim_s(self):
        """The twin's time, in simulated seconds (the firmware's own clock)."""
        return self.sim_ms / 1000.0

    def sim_sleep(self, seconds):
        """Waits `seconds` of the twin's simulated time, not of the wall clock's: a busy machine makes the twin slower,
        not the rover's timeouts and coasting longer. The wall clock only bounds it (a twin that has stopped)."""
        end = self.sim_s + seconds
        ceiling = time.monotonic() + WALL_CEILING_S + 20 * seconds
        while self.sim_s < end:
            assert time.monotonic() < ceiling, "the twin's clock stopped at %.1f s (waiting for %.1f); the twin process is %s" % (
                self.sim_s, end, "running" if self.proc.poll() is None else "gone, status %s: %s" % (self.proc.returncode, (self.proc.stderr.read() if self.proc.stderr else "")[-2000:]))
            time.sleep(0.005)

    def wait_until(self, cond, what, wall_s=WALL_CEILING_S):
        """Polls `cond` until it holds; the wall clock bounds it generously, it is not what the test measures."""
        end = time.monotonic() + wall_s
        while not cond():
            assert time.monotonic() < end, "gave up waiting for " + what
            time.sleep(0.01)

    def drive_for(self, left, right, seconds, until=None):
        """Drives for `seconds` of simulated time, or until `until()` holds (returns True); False if the time ran out."""
        end = self.sim_s + seconds
        ceiling = time.monotonic() + WALL_CEILING_S + 20 * seconds
        while self.sim_s < end and time.monotonic() < ceiling:
            self.drive(left, right)
            time.sleep(0.05)
            if until and until():
                return True
        return False

    def t_lines(self, start=0):
        """The firmware's state lines with a good checksum, from line `start` of the log, parsed."""
        with self.lock:
            lines = self.lines[start:]
        return [parse_t(p) for _, p, ok in lines if p.startswith("T ") and ok]

    def last_t(self):
        ts = self.t_lines()
        return ts[-1] if ts else None

    def hello(self):
        """The firmware's hello line as a dict of its numbers: pwm_max, slow_cm, creep_cm, ..."""
        with self.lock:
            n = len(self.lines)
        self.send("?")

        def answered():
            with self.lock:
                return any(p.startswith("H ") and ok for _, p, ok in self.lines[n:])

        self.wait_until(answered, "the hello line")
        with self.lock:
            hs = [p for _, p, ok in self.lines if p.startswith("H ") and ok]
        return {k: int(v) for k, v in re.findall(r"(\w+)=(\d+)", hs[-1])}

    def close(self):
        self.alive = False
        self.proc.terminate()
        try:
            self.proc.wait(5)
        except subprocess.TimeoutExpired:
            self.proc.kill()
        os.close(self.fd)


def parse_t(payload):
    f = payload.split()
    return dict(ms=int(f[1]), mv=int(f[2]), cm=int(f[3]), left=int(f[4]), right=int(f[5]),
                pan=int(f[6]), flags=int(f[7]), loop_us=int(f[8]), seq=int(f[9]),
                rail=int(f[10]) if len(f) > 10 else None)


class PoseLog(threading.Thread):
    """Every pose of a twin from now on, one per --pose-period of its simulated time, from the log it writes as it steps (--pose-log). Not the
    pose file's: a twin that makes up missed time on a busy host rewrote that once for the whole burst, and a reader that is late misses
    dumps, so an edge read off them moved with the host's load (the bin's window, 0.3 degrees past its bound)."""

    def __init__(self, twin):
        super().__init__(daemon=True)
        self.poses = []
        self.alive = True
        self.log = open(twin.pose_log)
        self.log.seek(0, os.SEEK_END)
        self.rest = ""
        self.start()

    def read(self):
        lines = (self.rest + self.log.read()).split("\n")
        self.rest = lines.pop()  # (a line still being written)
        self.poses.extend(json.loads(ln) for ln in lines)

    def run(self):
        while self.alive:
            self.read()
            time.sleep(0.005)

    def stop(self):
        self.alive = False
        self.join()
        self.read()
        self.log.close()
        return self.poses


def x_at(poses, t):
    """x at sim time t, linear between the dumps either side."""
    for a, b in zip(poses, poses[1:]):
        if a["t"] <= t <= b["t"]:
            return a["x"] + (b["x"] - a["x"]) * (t - a["t"]) / (b["t"] - a["t"])
    raise AssertionError("no dumps around t=%r" % t)


def t_at_x(poses, x):
    """Sim time at which the log passes x (x increasing), linear between the dumps either side."""
    for a, b in zip(poses, poses[1:]):
        if a["x"] < x <= b["x"]:
            return a["t"] + (b["t"] - a["t"]) * (x - a["x"]) / (b["x"] - a["x"])
    raise AssertionError("x never passed %r" % x)


def path_length(poses):
    return sum(math.hypot(b["x"] - a["x"], b["y"] - a["y"]) for a, b in zip(poses, poses[1:]))


def pose_at_path(poses, m):
    """The first dump at which the path, as the crow flies between dumps, is at least m long."""
    for i in range(1, len(poses)):
        if path_length(poses[:i + 1]) >= m:
            return poses[i]
    raise AssertionError("the path never reached %r m" % m)


@pytest.fixture
def twin(lib, tmp_path):
    t = Twin(lib, tmp_path)
    t.wait_pose()
    yield t
    t.close()


@pytest.fixture
def make_twin(lib, tmp_path):
    """A twin with extra command-line arguments, closed with the test."""
    made: "list[Twin]" = []

    def make(*extra):
        # (a directory for each: two twins in one wrote the same pose.json.tmp, and the one whose file the other had just renamed died with
        # FileNotFoundError: test_rail_field_and_flag failed about 1 run in 10 with "the twin's clock stopped")
        d = tmp_path / ("twin%d" % len(made))
        d.mkdir()
        t = Twin(lib, d, *extra)
        t.wait_pose()
        made.append(t)
        return t

    yield make
    for t in made:
        t.close()


def test_hello(twin):
    twin.hello()
    with twin.lock:
        hs = [p for _, p, ok in twin.lines if p.startswith("H rover") and ok]
    assert hs
    assert "pwm_max=150" in hs[-1] and "slow_cm=80" in hs[-1] and "creep_cm=10" in hs[-1]
    # The twin's rail is exact, so its board is a calibrated one.
    assert "rail_min=4750" in hs[-1] and "rail_max=5250" in hs[-1] and hs[-1].endswith("rail_cal=1")


def test_rail_field_and_flag(make_twin):
    """The T line's eleventh field is the rail; RAIL (64) is raised on a sagging rail and only on one."""
    healthy = make_twin()
    sag = make_twin("--rail-mv", "4500")
    healthy.sim_sleep(1.0)
    sag.sim_sleep(1.0)
    th, ts = healthy.last_t(), sag.last_t()
    assert th is not None and ts is not None
    assert th["rail"] == 5000 and not th["flags"] & 64
    assert ts["rail"] == 4500 and ts["flags"] & 64


def test_state_lines(twin):
    twin.sim_sleep(1.5)
    with twin.lock:
        ts = [(t, p) for t, p, ok in twin.lines if p.startswith("T ") and ok]
    assert len(ts) >= 15
    # the period of the firmware's state lines is its own clock's (the twin steps the missed time in bursts on a busy host)
    gaps = [(int(b[1].split()[1]) - int(a[1].split()[1])) / 1000.0 for a, b in zip(ts[-12:], ts[-11:])]
    assert 0.03 < sum(gaps) / len(gaps) < 0.07
    st = twin.last_t()
    assert st["mv"] == 11800 and st["flags"] == 0 and st["pan"] == 0
    assert st["cm"] == 999 or st["cm"] > 80


def test_forward_and_timeout(twin):
    p0 = twin.wait_pose()
    twin.drive_for(100, 100, 1.5)
    p1 = twin.wait_pose()
    assert p1["x"] - p0["x"] > 0.3
    assert abs(p1["y"] - p0["y"]) < 0.1 and abs(p1["yaw_deg"]) < 5
    st = twin.last_t()
    assert st["left"] == 100 and st["right"] == 100 and st["flags"] & 1
    # stream stops: firmware timeout stops the motors, the rover comes to rest
    twin.sim_sleep(1.0)
    pa = twin.wait_pose()
    twin.sim_sleep(0.5)
    pb = twin.wait_pose()
    assert abs(pb["x"] - pa["x"]) < 0.01
    st = twin.last_t()
    assert st["left"] == 0 and st["right"] == 0 and st["flags"] & 8


# Approach speed is read over this span of x. At every level the range there is above SLOW_CM (80 cm):
# the wall's inner face is at 2.5 m and the sensor 0.135 m ahead of the centre, so at x = 1.1 the range
# is 1.265 m, and the cap does not bind.
SPEED_SPAN_M = (0.6, 1.1)
# Loose bounds only: the twin's motor and geometry constants are nominal, not measured (README).
SPEED_BOUNDS_M_S = (0.05, 1.0)
STOP_BOUNDS_M = (0.0, 0.5)


@pytest.mark.parametrize("level", [0.4, 0.6, 0.8, 1.0])
def test_slows_and_creeps_into_the_wall_allows_reverse(make_twin, level):
    """Forward at `level` of PWM_MAX into the wall: the applied PWM follows the firmware's cap on
    the way in and is CREEP_PWM inside CREEP_CM, the rover reaches the wall and reverse still works.
    The twin's speed at this level, and its travel after the command stream ends, are printed for
    comparison with the real rover (one floor run: about 0.21 m/s at level 0.6, about 0.07 m)."""
    twin = make_twin("--pose-period", "0.02")
    h = twin.hello()
    pwm_max, slow_cm, creep_cm, creep_pwm = h["pwm_max"], h["slow_cm"], h["creep_cm"], h["creep_pwm"]
    cmd = int(level * pwm_max)

    def cap(cm):  # the firmware's cap on the larger wheel (firmware/rover/rover_core.h)
        if cm >= slow_cm:
            return pwm_max
        if cm < creep_cm:
            return creep_pwm
        return creep_pwm + (pwm_max - creep_pwm) * (cm - creep_cm) // (slow_cm - creep_cm)

    # in the open: the speed over the span, then the command stream ends and the rover coasts to rest
    log = PoseLog(twin)
    assert twin.drive_for(cmd, cmd, 30, until=lambda: twin.pose()["x"] >= SPEED_SPAN_M[1])
    twin.sim_sleep(1.5)
    poses = log.stop()
    t_pass = t_at_x(poses, SPEED_SPAN_M[1])
    speed = (SPEED_SPAN_M[1] - SPEED_SPAN_M[0]) / (t_pass - t_at_x(poses, SPEED_SPAN_M[0]))
    assert abs(poses[-1]["x"] - poses[-6]["x"]) < 0.002, "still moving 1.5 s after the command ended"
    # The stream ended one timeout before the wheels were first dumped undriven. That dump is up to
    # one pose period late, so the travel is short by at most 20 ms of the level's speed (1 cm).
    t_zero = next(p["t"] for p in poses if p["t"] > t_pass and p["left_pwm"] == 0)
    travel = poses[-1]["x"] - x_at(poses, t_zero - h["timeout_ms"] / 1000.0)
    print("approach level %.1f (PWM %d): %.3f m/s over x %.1f..%.1f m; %.3f m of travel after the "
          "command ended" % (level, cmd, speed, SPEED_SPAN_M[0], SPEED_SPAN_M[1], travel))
    assert SPEED_BOUNDS_M_S[0] < speed < SPEED_BOUNDS_M_S[1]
    assert STOP_BOUNDS_M[0] < travel < STOP_BOUNDS_M[1]

    # the way in: every state line carries the cap for the range it reports
    n0 = len(twin.lines)

    def at_the_wall():
        t = twin.last_t()
        return t is not None and t["cm"] <= 3

    assert twin.drive_for(cmd, cmd, 40, until=at_the_wall)
    twin.drive_for(cmd, cmd, 1.0)
    twin.send("S")
    twin.sim_sleep(0.4)
    p = twin.wait_pose()
    # wall inner face at 2.5 m, sensor on the head 0.135 m ahead of centre
    assert p["x"] > 2.5 - 0.135 - 0.10
    driven = [t for t in twin.t_lines(n0) if t["left"] or t["right"]]
    assert driven
    for t in driven:
        c = cap(t["cm"])
        assert t["left"] == t["right"] == min(cmd, c), t
        assert bool(t["flags"] & 32) == (cmd > c), t
        assert not t["flags"] & 2
    inside = [t for t in driven if t["cm"] < creep_cm]
    assert inside and all(t["left"] == creep_pwm and t["right"] == creep_pwm for t in inside)
    assert any(t["flags"] & 32 for t in driven) == (cmd > creep_pwm)

    # reverse is not capped
    twin.drive_for(-100, -100, 1.0)
    p2 = twin.wait_pose()
    # About 0.2 m in a second of simulated time.
    assert p2["x"] < p["x"] - 0.1

    # the cap scales both wheels by one factor: the larger wheel gets the cap, the other follows
    n1, seq1 = len(twin.lines), twin.seq
    twin.drive_for(pwm_max, int(0.8 * pwm_max), 0.5)
    # (the state lines that answer these commands, by the sequence number the firmware echoes: on a busy host a line of the reverse drive
    # before them can arrive after n1 was read)
    capped = [t for t in twin.t_lines(n1) if t["seq"] > seq1 and (t["left"] or t["right"]) and cap(t["cm"]) < pwm_max]
    assert capped
    for t in capped:
        c = cap(t["cm"])
        assert t["left"] == c and t["right"] == int(0.8 * pwm_max) * c // pwm_max, t
        assert t["flags"] & 32


# A straight command with the right wheel this much weaker (rover-bot#29: the real rover curves right).
MISMATCH = 0.08
MISMATCH_PATH_M = 2.0
# The heading drift over that path: at least this far to the right with the mismatch (the twin drifts
# about 31 deg), less than this far either way with matched wheels (it holds its heading). Loose
# bounds: the motor and geometry numbers are nominal.
MISMATCH_DRIFT_DEG = 15.0
MATCHED_DRIFT_DEG = 5.0


@pytest.mark.parametrize("mismatch", [0.0, MISMATCH], ids=["matched", "right-wheel-weaker"])
def test_wheel_mismatch_curves_right(make_twin, mismatch):
    """A straight command with the right wheel weaker curves right: the heading drift over 2 m of
    path is printed. roverd's drive_trim cancelling the drift is robo-control#94, not this test."""
    # clear of the crates, on a curve of any radius from half a metre to two
    twin = make_twin("--start", "-1.0", "0.6", "0", "--wheel-mismatch", str(mismatch))
    log = PoseLog(twin)
    assert twin.drive_for(100, 100, 20, until=lambda: path_length(log.poses) >= MISMATCH_PATH_M)
    poses = log.stop()
    p = pose_at_path(poses, MISMATCH_PATH_M)
    drift = (p["yaw_deg"] - poses[0]["yaw_deg"] + 180) % 360 - 180
    print("wheel mismatch %.2f: heading drift %.1f deg over %.1f m of path, at (%.2f, %.2f)"
          % (mismatch, drift, MISMATCH_PATH_M, p["x"], p["y"]))
    if mismatch:
        assert drift < -MISMATCH_DRIFT_DEG
    else:
        assert abs(drift) < MATCHED_DRIFT_DEG


# The kerb of models/kerb.xml: 3 cm high, its near face at x = 0.57 m, below the range site.
KERB_MODEL = HERE / "models" / "kerb.xml"
KERB_FACE_M = 0.57


def test_low_kerb_stops_the_body_unseen(make_twin):
    """The rover is driven into a kerb the range sensor cannot see: the body stops at it, the range
    reading is the free distance to the wall behind, and the wheels are still driven. The test asserts
    what the stack does today, so a later stuck check has something to turn green; none is written
    here. On the floor the rover ran onto the edge of a board and its wheels turned against it for
    3 s with the range reading unchanged."""
    twin = make_twin("--model", str(KERB_MODEL), "--pose-period", "0.05")
    log = PoseLog(twin)

    def stalled():
        poses = log.poses
        return len(poses) > 20 and poses[-1]["x"] > 0.3 and abs(poses[-1]["x"] - poses[-11]["x"]) < 0.001

    assert twin.drive_for(100, 100, 20, until=stalled), "the rover did not stop at the kerb"
    twin.drive_for(100, 100, 1.0)
    poses = log.stop()
    p = poses[-1]
    assert 0.45 < p["x"] < KERB_FACE_M - 0.03 + 0.01, "the body is at the kerb"
    assert abs(poses[-1]["x"] - poses[-21]["x"]) < 0.002, "still moving with the wheels driven"
    assert abs(p["y"]) < 0.02 and abs(p["yaw_deg"]) < 2
    # the range is what the empty room gives, the wall 2.5 m ahead less the sensor's 0.135 m offset,
    # and it does not move while the rover is stuck
    free_cm = (2.5 - p["x"] - 0.135) * 100
    assert abs(p["range_cm"] - free_cm) < 2 and p["range_cm"] > 150
    assert max(q["range_cm"] for q in poses[-21:]) - min(q["range_cm"] for q in poses[-21:]) <= 1
    # wheels driven: the firmware applies the command, nothing flags a stall
    st = twin.last_t()
    assert st is not None and st["left"] == 100 and st["right"] == 100
    assert st["flags"] & 1 and not st["flags"] & (4 | 8 | 16 | 32)
    print("kerb: body at x %.3f m, range %d cm (free %d), wheels driven at %d/%d, turning at %.1f/%.1f rad/s"
          % (p["x"], p["range_cm"], free_cm, st["left"], st["right"], p["wheel_l"], p["wheel_r"]))


# Two posts at x = 1 m with a gap of 0.30 m between their inner faces (models/posts.xml), more than the
# body's 0.20 m: approached straight, the rover fits through. With the default beam the gap reads as the
# posts from afar and opens only inside this distance of them (about 0.19 m, a little more for the
# post's thickness: where the fan's outermost ray, 38 degrees on the left (the measured 30 degree
# half-angle plus the sensor's 8 degrees left of the pan), no longer reaches a post's inner face; the
# right side's 22 degrees stops reaching it at 0.37 m); with one ray along the pan it reads as the
# wall behind all the way in.
POSTS_MODEL = HERE / "models" / "posts.xml"
POSTS_X_M = 1.0
POSTS_OPENS_WITHIN_M = (0.1, 0.3)


@pytest.mark.parametrize("half_angle", [None, "0"], ids=["measured-beam", "one-ray"])
def test_wide_beam_reads_a_gap_as_blocked_until_close(make_twin, half_angle):
    """The range sensor's wide beam: a gap the rover fits through reads as blocked from far and opens
    only close in with the fan of rays; with a single ray it reads open all the way. What the wander
    does with that reading is robo-control#89's, not this test."""
    beam = [] if half_angle is None else ["--beam-half-angle", half_angle, "--beam-axis-offset", "0"]
    twin = make_twin("--model", str(POSTS_MODEL), "--start", "-1.0", "0", "0", "--pose-period", "0.05", *beam)
    log = PoseLog(twin)

    def near():
        return twin.pose()["x"] + 0.135 >= POSTS_X_M - 0.12

    assert twin.drive_for(80, 80, 30, until=near)
    poses = log.stop()
    # (distance from the sensor to the posts, the reading), in metres; the wall behind is 1.5 m beyond
    reads = [(POSTS_X_M - p["x"] - 0.135, p["range_cm"] / 100.0) for p in poses]
    assert reads[-1][0] <= 0.15 and reads[0][0] > 1.8
    if half_angle is not None:
        assert all(abs(r - d - 1.5) < 0.05 for d, r in reads), "one ray reads the wall behind all the way"
        print("one ray: the gap reads as the wall behind from %.2f m in to %.2f m" % (reads[0][0], reads[-1][0]))
        return
    blocked = [(d, r) for d, r in reads if r < d + 0.2]
    open_ = [(d, r) for d, r in reads if r > d + 0.5]
    # (a hit on a post's inner face, a slant ray close in, reads up to 0.06 m past the posts' plane)
    assert blocked and all(abs(r - d) < 0.08 for d, r in blocked), "from afar the gap reads as the posts"
    assert open_ and all(abs(r - d - 1.5) < 0.05 for d, r in open_), "close in, as the wall behind"
    assert len(blocked) + len(open_) == len(reads), "no reading in between"
    d_blocked, d_open = min(d for d, _ in blocked), max(d for d, _ in open_)
    print("beam: the gap reads as the posts from %.2f m out, as the wall behind from %.2f m in"
          % (d_blocked, d_open))
    assert POSTS_OPENS_WITHIN_M[0] <= d_blocked <= POSTS_OPENS_WITHIN_M[1]
    assert POSTS_OPENS_WITHIN_M[0] <= d_open <= POSTS_OPENS_WITHIN_M[1]


# The bin of models/bin.xml is the target of the real head sweep of 2026-12-04: 30 cm wide, 0.871 m from
# the camera, 3 degrees left of its axis. The real sensor read it, 87 to 91 cm, for pan -46 to +36 degrees
# (docs/2026-12-04-slam-measurements.md). The twin's window is the bin's 20 degrees plus the beam's
# 30 degrees each side, about the sensor's axis 8 degrees left of the pan: -45 to +35 ideally, and
# -41.5 to +33 in the twin's sweep (74 degrees wide, the real one 82: the sensor sits 5.5 cm ahead of the
# pan axis, so it shifts sideways as the head turns, and the range is 60 ms old at 62.5 deg/s).
BIN_MODEL = HERE / "models" / "bin.xml"
BIN_WINDOW_DEG = (-46.0, 36.0)
BIN_WINDOW_TOLERANCE_DEG = 6.0
# The range is read every 60 ms (rover_twin.RANGE_PERIOD_S) while the pan turns at 62.5 deg/s
# (rover_core.h PAN_MS_PER_DEG): an edge falls anywhere within the 3.75 degrees between two readings,
# by the phase of the reading cycle when the sweep starts (the low edge comes out at -41.5 or -38).
SWEEP_STEP_DEG = 62.5 * 0.060


def test_bin_window_matches_the_head_sweep(make_twin):
    """A head sweep at the bin: the reading is the bin over the window the real sweep measured, within a
    few degrees (6, and one range reading's sweep), and the wall behind outside it; the window is centred left of the pan's zero, as the
    real one was (centre -5 degrees)."""
    twin = make_twin("--model", str(BIN_MODEL), "--pose-period", "0.02")
    twin.send("P -60")
    twin.sim_sleep(2.5)
    log = PoseLog(twin)
    twin.send("P 60")
    twin.sim_sleep(2.5)
    poses = log.stop()
    sweep = [(p["pan_deg"], p["range_cm"]) for p in poses if -62 < p["pan_deg"] < 62]
    assert len(sweep) > 40
    on_bin = [pan for pan, cm in sweep if 84 <= cm <= 92]
    off_bin = [pan for pan, cm in sweep if cm > 120]
    assert len(on_bin) + len(off_bin) >= len(sweep) - 4, "readings are the bin or something much farther"
    lo, hi = min(on_bin), max(on_bin)
    print("bin window: pan %.1f to %.1f deg (centre %.1f); measured %.0f to %.0f"
          % (lo, hi, (lo + hi) / 2, *BIN_WINDOW_DEG))
    assert abs(lo - BIN_WINDOW_DEG[0]) <= BIN_WINDOW_TOLERANCE_DEG + SWEEP_STEP_DEG
    assert abs(hi - BIN_WINDOW_DEG[1]) <= BIN_WINDOW_TOLERANCE_DEG + SWEEP_STEP_DEG
    assert all(lo <= pan <= hi for pan in on_bin) and not any(lo < pan < hi for pan in off_bin)


def test_pivot_directions(twin):
    p0 = twin.wait_pose()
    # right wheel faster = positive angular = turn left = yaw increases
    twin.drive_for(-60, 60, 1.5)
    p1 = twin.wait_pose()
    assert (p1["yaw_deg"] - p0["yaw_deg"] + 180) % 360 - 180 > 20
    twin.drive_for(60, -60, 3.0)
    p2 = twin.wait_pose()
    assert (p2["yaw_deg"] - p1["yaw_deg"] + 180) % 360 - 180 < -20
    assert abs(p2["x"]) < 0.15 and abs(p2["y"]) < 0.15


def test_pan(twin):
    twin.send("P 60")
    twin.sim_sleep(1.5)
    assert twin.last_t()["pan"] == 60
    assert abs(twin.wait_pose()["pan_deg"] - 60) < 3
    twin.send("P -60")
    twin.sim_sleep(0.5)
    assert 20 < twin.last_t()["pan"] < 40, "the pan moves at a limited rate"
    twin.sim_sleep(2.5)
    assert abs(twin.wait_pose()["pan_deg"] + 60) < 3


def test_bad_checksum_flag(twin):
    os.write(twin.fd, b"$V 100 100 1*00\n")

    def flagged():
        with twin.lock:
            return any(int(p.split()[7]) & 16 for _, p, ok in twin.lines if p.startswith("T "))

    twin.wait_until(flagged, "the bad-checksum flag in a state line")
    assert twin.wait_pose()["left_pwm"] == 0


def test_reopen_slave(twin):
    twin.alive = False
    os.close(twin.fd)
    twin.t.join(2)
    time.sleep(0.2)
    twin.fd = os.open(twin.pty, os.O_RDWR | os.O_NOCTTY)
    twin.alive = True
    twin.t = threading.Thread(target=twin._read, daemon=True)
    twin.t.start()
    n = len(twin.lines)
    twin.send("?")
    twin.wait_until(lambda: any(p.startswith("H ") for _, p, _ in twin.lines[n:]), "the hello line after the pty was reopened")


def read_part(resp):
    buf = b""
    # (the CRLF after a previous part's body is skipped; at end of stream this fails instead of spinning)
    while b"\r\n\r\n" not in buf or not buf.lstrip().startswith(b"--frame"):
        c = resp.read(1)
        assert c, "stream ended"
        buf += c
    head, _, _ = buf.lstrip().partition(b"\r\n\r\n")
    hd = dict(l.split(": ", 1) for l in head.decode().split("\r\n")[1:])
    body = resp.read(int(hd["Content-Length"]))
    return hd, body


def test_render_streams(lib, tmp_path):
    from PIL import Image
    import numpy as np
    try:
        t = Twin(lib, tmp_path, "--start", "-1", "0", "0", render=True)
    except RuntimeError as e:
        pytest.skip("rendering unavailable: %s" % e)
    try:
        for name in ("mast", "overview"):
            c = http.client.HTTPConnection("127.0.0.1", t.http_port, timeout=20)
            c.request("GET", "/%s.mjpg" % name)
            r = c.getresponse()
            assert "multipart/x-mixed-replace" in (r.getheader("Content-Type") or "")
            hd, body = read_part(r)
            ts = int(hd["X-Timestamp-Ns"])
            assert abs(time.time_ns() - ts) < 5e9
            # the capture time on the boot clock, as rovercam sends it (roverslam's fusion uses it)
            boot = int(hd["X-Sensor-Boot-Ns"])
            assert abs(time.clock_gettime_ns(time.CLOCK_BOOTTIME) - boot) < 5e9
            im = Image.open(io.BytesIO(body))
            assert im.size == (640, 480)
            assert np.asarray(im).std() > 8
            c.close()
    finally:
        t.close()


def test_truth_log_matches_the_streams_frames(lib, tmp_path):
    """--truth-log: one row per mast frame, keyed by the frame's X-Sensor-Boot-Ns, with the true pose and the PWM;
    --jpeg-quality and --jpeg-gray shrink the JPEGs (sim/slam_drive.py records them with roverslam)."""
    from PIL import Image
    log = tmp_path / "truth.csv"
    try:
        t = Twin(lib, tmp_path, "--start", "-1", "0.5", "30", "--truth-log", str(log), "--jpeg-quality", "10",
                 "--jpeg-gray", render=True)
    except RuntimeError as e:
        pytest.skip("rendering unavailable: %s" % e)
    try:
        c = http.client.HTTPConnection("127.0.0.1", t.http_port, timeout=20)
        c.request("GET", "/mast.mjpg")
        r = c.getresponse()
        boots = []
        for _ in range(4):
            hd, body = read_part(r)
            boots.append(int(hd["X-Sensor-Boot-Ns"]))
            assert Image.open(io.BytesIO(body)).mode == "L"
        c.close()
    finally:
        t.close()
    rows = [l.split(",") for l in log.read_text().splitlines()]
    assert rows[0] == ["boot_ns", "sim_t", "x", "y", "yaw", "pan_deg", "left_pwm", "right_pwm"]
    by_boot = {int(r[0]): r for r in rows[1:]}
    for b in boots:
        row = by_boot[b]  # every delivered frame has its row
        assert abs(float(row[2]) + 1.0) < 0.05 and abs(float(row[3]) - 0.5) < 0.05
        assert abs(float(row[4]) - math.radians(30)) < 0.05
