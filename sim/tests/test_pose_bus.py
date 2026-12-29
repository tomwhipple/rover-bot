"""roverslam's pose on the bus, against the simulated twin's truth.

The chain is the rover's own, each part the real program (sim/slam_drive.py): the twin (firmware core, MuJoCo
rover, its mast camera as an MJPEG stream) behind a pty, `roverd --simulated` on that pty publishing State on a
loopback Zenoh session, a controller sending Intents, and `roverslam` taking the stream and the bus and
publishing `robot/rover/pose`. Here a robo-control Python bus client subscribes to that topic, and what arrives
is held to

  * the twin's true pose, in the frame of the first pose (the filter starts at the origin), within the bounds
    docs/2026-12-06-slam-odometry-twin.md states for the odometry: its full runs were 18 mm and 2.2 deg
    (a line on the bare floor) and 24 mm and 0.2 deg (into the kerb), and its gate's bounds for the cuts are
    40 and 55 mm; the bounds below are 3 to 4 times the full runs (the live kerb run's error ranged 24 to 44 mm
    over five runs: the twin runs in real time and varies);
  * (the recording run) the filter's own record, `odom.csv` beside the recording: the message must be the
    filter's pose to float32 and the csv's rounding, so the encoder and the publisher lose nothing;
  * the message's times: `stamp_ns` is the frame's time on UTC (the truth log keys frames by the boot clock,
    so the two clocks are related here the way a consumer would), and the Header's time is later;
  * the rate: a pose for every frame the filter ran on, 15 a second.

and the kerb run, which is run the way the service runs (no recording, the bus required), must raise STUCK on
the bus, with the state at POSE_STUCK, once, after the body has stopped against the kerb.

Real time and rendered (CPU EGL): about 15 s each. The two share a pytest-xdist group so they run one at a time.
Skipped, saying why, when roverslam was built without OpenCV (make opencv).
"""
import csv
import math
import os
import pathlib
import subprocess
import sys
import threading
import time

import pytest

import robo_v1_pb2 as pb

HERE = pathlib.Path(__file__).resolve().parent
SIM = HERE.parent
REPO = SIM.parent
sys.path.insert(0, str(SIM))
from keep_failed import kept_run  # noqa: E402,F401
import slam_drive  # noqa: E402
import starved  # noqa: E402

if sys.platform != "linux":
    pytest.skip("roverslam is a Linux program (boot clock, flock): its tests run on Linux", allow_module_level=True)

pytestmark = pytest.mark.xdist_group("slam_live")

ROVERD = pathlib.Path(os.environ.get("ROVERD_BIN", REPO / "build/roverd/roverd"))
ROVERSLAM = pathlib.Path(os.environ.get("ROVERSLAM_BIN", REPO / "build/roverslam/roverslam"))
CORE_LIB = pathlib.Path(os.environ.get("ROVER_CORE_LIB", REPO / "build/librover_core.so"))
ROBOT = "rover"


@pytest.fixture(scope="module")
def tools():
    for p in (ROVERD, ROVERSLAM, CORE_LIB):
        if not p.exists():
            pytest.fail("%s is not built (make sim-test builds roverd, roverslam and the firmware library)" % p)
    version = subprocess.run([str(ROVERSLAM), "--version"], check=True, capture_output=True, text=True).stdout
    if "opencv yes" not in version:
        pytest.skip("roverslam is built without OpenCV, so it has no camera front end: make opencv, then make roverslam")
    if "bus yes" not in version:
        pytest.fail("roverslam is built without the bus: %s" % version)
    pytest.importorskip("robo.bus", reason="robo-control's Python on PYTHONPATH (make sim-test sets it)")


class PoseTap:
    """A robo-control bus client on the run's session, keeping every pose with the time it arrived."""

    def __init__(self):
        self.rx = []
        self.lock = threading.Lock()
        self.bus = None

    def start(self, ns, endpoints):
        os.environ["ROBO_NS"] = ns  # robo.bus names its keys from the environment at each call
        from robo import bus as robo_bus
        self.bus = robo_bus.Bus(connect=list(endpoints), scouting=False, listen=[])
        self.bus.subscribe(robo_bus.pose_key(ROBOT), self._on_pose)

    def _on_pose(self, key, msg):
        with self.lock:
            self.rx.append((time.time_ns(), msg))

    def close(self):
        if self.bus is not None:
            self.bus.close()

    def poses(self):
        with self.lock:
            return list(self.rx)


def load_truth(path):
    rows = {}
    with open(path) as f:
        for r in csv.DictReader(f):
            rows[int(r["boot_ns"])] = (float(r["x"]), float(r["y"]), float(r["yaw"]))
    return rows


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def boot_offset_ns():
    """UTC minus the boot clock, read together: what carries a pose's UTC stamp to the truth log's boot clock."""
    return time.time_ns() - time.clock_gettime_ns(time.CLOCK_BOOTTIME)


class Run:
    """One drive and everything the bus said, scored."""

    def __init__(self, scenario, tmp_path, service):
        self.tap = PoseTap()
        self.service = service
        try:
            self.drive = slam_drive.run_scenario(scenario, str(tmp_path), roverd=str(ROVERD), roverslam=str(ROVERSLAM),
                                                 lib=str(CORE_LIB), jpeg_gray=True, jpeg_quality=10, service=service,
                                                 on_bus_ready=self.tap.start, quiet=True,
                                                 slam_conf=slam_drive.TWIN_CAMERA)
        finally:
            self.tap.close()
        self.offset_ns = boot_offset_ns()
        self.out = self.drive["out"]
        self.rx = self.tap.poses()
        self.truth = load_truth(self.out / "truth.csv")
        assert len(self.rx) > 50, "only %d poses reached the bus (see %s)" % (len(self.rx), self.out / "roverslam.log")
        self.score()

    def boot_of(self, msg):
        return msg.stamp_ns - self.offset_ns

    def score(self):
        keys = sorted(self.truth)
        self.stamp_err_ns = []
        pairs = []
        for _, m in self.rx:
            b = self.boot_of(m)
            k = min(keys, key=lambda t: abs(t - b))
            self.stamp_err_ns.append(b - k)
            pairs.append((m, self.truth[k], k))
        self.pairs = pairs
        m0, t0, _ = pairs[0]
        c, s = math.cos(-t0[2]), math.sin(-t0[2])
        self.first_pose = (m0.map_pose.x_m, m0.map_pose.y_m, m0.map_pose.yaw_rad)
        self.max_err_mm = 0.0
        self.path_m = 0.0
        prev = None
        for m, t, _ in pairs:
            tx, ty = t[0] - t0[0], t[1] - t0[1]
            bx, by = c * tx - s * ty, s * tx + c * ty  # the truth in the first frame's axes
            if prev is not None:
                self.path_m += math.hypot(bx - prev[0], by - prev[1])
            prev = (bx, by)
            err = 1000 * math.hypot(m.map_pose.x_m - bx, m.map_pose.y_m - by)
            self.max_err_mm = max(self.max_err_mm, err)
            self.end_heading_err_deg = math.degrees(wrap(m.map_pose.yaw_rad - wrap(t[2] - t0[2])))
        last_stamp = pairs[-1][0].stamp_ns
        first_stamp = pairs[0][0].stamp_ns
        self.span_s = (last_stamp - first_stamp) / 1e9
        self.rate_hz = (len(pairs) - 1) / self.span_s
        # truth frames the twin rendered between the first and last pose: each is one the filter ran on
        k0, k1 = pairs[0][2], pairs[-1][2]
        self.frames = sum(1 for k in keys if k0 <= k <= k1)

    def report(self):
        return ("poses %d over %.1f s (%.2f Hz, %d frames rendered); path %.2f m; max position error %.1f mm; end heading error "
                "%+.2f deg; stamp error max %.2f ms" % (len(self.pairs), self.span_s, self.rate_hz, self.frames, self.path_m,
                                                       self.max_err_mm, self.end_heading_err_deg,
                                                       max(abs(e) for e in self.stamp_err_ns) / 1e6))


def check_message_basics(run):
    msgs = [m for _, m in run.rx]
    seqs = [m.header.seq for m in msgs]
    assert all(b > a for a, b in zip(seqs, seqs[1:])), "Header.seq does not increase"
    gaps = sum(b - a - 1 for a, b in zip(seqs, seqs[1:]))
    assert gaps <= max(2, len(seqs) // 100), "%d of %d messages missing from the sequence" % (gaps, len(seqs))
    stamps = [m.stamp_ns for m in msgs]
    assert all(b > a for a, b in zip(stamps, stamps[1:])), "stamp_ns does not increase"
    for rx_ns, m in run.rx:
        assert m.stamp_clock == pb.TIME_BASE_UTC
        # (the first pose can take over 100 ms: the front end's first frame, and in the gate's sandbox the twin's
        # rendering shares the cores with the other checks; the mean is about 27 ms)
        assert 0 < m.header.source_time_ns - m.stamp_ns < 400e6, "the Header is not a little after the frame's time"
        assert 0 < rx_ns - m.stamp_ns < 450e6, "a pose arrived more than 450 ms after its frame"
        assert len(m.covariance) == 9 and m.covariance[0] > 0 and m.covariance[4] > 0 and m.covariance[8] > 0
        assert m.map_pose == m.odom_pose
        assert set(m.surface_gains) == {"gain_left", "gain_right", "deadband_v"}
        assert all(f in ("STUCK", "SLIP", "VISION_LOST", "LOST", "UNCERTAIN") for f in m.flags if f != "TILTED")
        assert set(m.sources) <= {"wheels", "camera", "imu", "sonar"}
    # a frame's time is the truth's frame time on the other clock: the two clocks agree to within a millisecond
    assert max(abs(e) for e in run.stamp_err_ns) < 2e6, "stamp_ns does not land on the truth's frame time"
    assert abs(run.first_pose[0]) < 0.005 and abs(run.first_pose[1]) < 0.005, "the first pose is not at the origin"
    # a pose for every frame: 15 a second as the twin renders them
    assert len(run.pairs) >= 0.95 * run.frames, "poses %d of %d frames" % (len(run.pairs), run.frames)
    assert 12.0 <= run.rate_hz <= 16.5, "pose rate %.2f Hz" % run.rate_hz


def odom_rows(run):
    with open(run.out / "rec" / "odom.csv") as f:
        return {int(r["t_ns"]): r for r in csv.DictReader(f)}


def test_line_pose_on_the_bus(tools, tmp_path, kept_run):
    kept_run.add(tmp_path)
    run = starved.measured(lambda n: Run("line_bare", starved.directory(tmp_path, n), service=False), "pose on the bus, line_bare")
    print("\nline_bare: " + run.report())
    check_message_basics(run)
    assert run.path_m > 1.4, "the drive was %.2f m" % run.path_m
    assert run.max_err_mm <= 60.0, run.report()
    assert abs(run.end_heading_err_deg) <= 4.0, run.report()
    assert all(not m.flags and m.state == pb.POSE_TRACKING for _, m in run.rx), "a flag was raised on a free drive"

    # the bus carries the filter's own pose: float32 and the csv's rounding are all that may differ
    rows = odom_rows(run)
    worst_xy_mm = worst_deg = 0.0
    for m, _, k in run.pairs:
        r = rows[k]
        worst_xy_mm = max(worst_xy_mm, abs(m.map_pose.x_m * 1000 - float(r["x_mm"])), abs(m.map_pose.y_m * 1000 - float(r["y_mm"])))
        worst_deg = max(worst_deg, abs(wrap(m.map_pose.yaw_rad - math.radians(float(r["heading_deg"])))) * 180 / math.pi)
        assert abs(math.degrees(m.turn_radps) - float(r["w_dps"])) < 0.01
        assert abs(m.forward_mps - float(r["v_mps"])) < 1e-4
        assert abs(m.surface_gains["gain_left"] - float(r["gain_l"])) < 1e-4
        assert int(r["flags"]) == 0
    print("bus pose against odom.csv: worst %.4f mm, %.5f deg" % (worst_xy_mm, worst_deg))
    assert worst_xy_mm < 0.01 and worst_deg < 0.001
    log = (run.out / "roverslam.log").read_text()
    assert "pose_published_on_bus = yes" in log and "pose_encode_failures = 0" in log and "pose_put_failures = 0" in log, log[-3000:]
    for line in log.splitlines():
        if line.strip().startswith(("pose_", "bus_status")):
            print(line.strip())
    assert run.drive["slam_exit"] == 0


def test_stuck_reaches_the_bus_in_service_mode(tools, tmp_path, kept_run):
    kept_run.add(tmp_path)
    run = starved.measured(lambda n: Run("kerb", starved.directory(tmp_path, n), service=True), "pose on the bus, kerb")
    print("\nkerb (as the service runs): " + run.report())
    check_message_basics(run)
    assert not (run.out / "rec").exists(), "the service run recorded"
    assert run.max_err_mm <= 100.0, run.report()
    assert abs(run.end_heading_err_deg) <= 2.0, run.report()

    episodes: "list[tuple[tuple[str, ...], int]]" = []  # (flags, first pose) for each run of poses with the same flags
    counts: "list[int]" = []
    for i, (_, m) in enumerate(run.rx):
        key = tuple(m.flags)
        if episodes and episodes[-1][0] == key:
            counts[-1] += 1
        else:
            episodes.append((key, i))
            counts.append(1)
    t0_ns = run.rx[0][1].stamp_ns
    print("flags on the bus: " + "; ".join("%s from %.2f s (%d poses)" % ("+".join(k) or "none", (run.rx[i][1].stamp_ns - t0_ns) / 1e9, n)
                                          for (k, i), n in zip(episodes, counts)))
    stuck = [(i, m) for i, (_, m) in enumerate(run.rx) if "STUCK" in m.flags]
    assert stuck, "STUCK never reached the bus"
    first = stuck[0][0]
    assert stuck[-1][0] - stuck[0][0] + 1 == len(stuck), "STUCK came and went more than once"
    assert all(m.state == pb.POSE_STUCK for _, m in stuck), "a STUCK pose whose state is not POSE_STUCK"
    # the state is the worst flag, on every message (a SLIP at the kerb's first touch is the filter's to raise: the twin varies run to run)
    for _, m in run.rx:
        want = (pb.POSE_LOST if "LOST" in m.flags else pb.POSE_STUCK if "STUCK" in m.flags
                else pb.POSE_SLIPPING if "SLIP" in m.flags else pb.POSE_TRACKING)
        assert m.state == want, (list(m.flags), m.state)
    assert not any("LOST" in m.flags for _, m in run.rx), "LOST was raised"
    # raised after the body stopped against the kerb (the record: 0.5 s after), not while it drove
    t_stuck = (run.rx[first][1].stamp_ns - run.rx[0][1].stamp_ns) / 1e9
    print("STUCK first on the bus at %.2f s of %.1f s, %d poses carry it; %s" % (t_stuck, run.span_s, len(stuck), run.rx[first][1].sources))
    assert t_stuck > 2.0
    assert "wheels" in run.rx[first][1].sources
    assert run.drive["slam_exit"] == 0

    # what the console's Map tab does with these messages (its model, with no Qt): the pose is taken as one map's,
    # the flags come out as the tab prints them and the covariance as the ellipse it draws
    from robo.console.mapmodel import MapModel
    model = MapModel()
    for i, (_, m) in enumerate(run.rx):
        # roverslam names its map (map_id) from the start: the first pose takes the model to it, no later one moves it
        assert model.apply_pose(m) is (i == 0 and bool(m.map_id)), "a pose switched the map"
        ellipse = model.uncertainty()
        assert ellipse is not None and 0 < ellipse[1] <= ellipse[0] < 1.0, ellipse
        if "STUCK" in m.flags:
            assert model.flags()[0] == "STUCK"
    assert model.pose is run.rx[-1][1]
    last_ellipse = model.uncertainty()
    assert last_ellipse is not None
    print("console model: the last pose's ellipse %.1f x %.1f mm, bounds %s" % (
        1000 * last_ellipse[0], 1000 * last_ellipse[1], model.bounds_m()))
