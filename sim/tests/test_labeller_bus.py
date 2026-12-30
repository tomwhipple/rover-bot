"""roverslam's keyframes and robo-control's labeller, together, on the simulated twin (robo-control#99, step 1).

Each side was tested against a stand-in for the other: roverslam's keyframe messages and its HTTP endpoint (test_stations_bus.py)
against the console's model, the labeller (robo.labeller, robo-control docs/labeller.md) against a fake map publisher. This is the
two of them on one bus. The chain is the rover's own (sim/slam_drive.py: the twin, `roverd --simulated`, a controller, `roverslam`
with its keyframes served over HTTP on a port of its own) driven through the head-sweep tour `tour_b`; the labeller runs in this
process on the run's bus session, with a stub of Ollama behind it that answers with the benchmark's recorded replies (the real
frames' boxes and labels, so what they say does not match the twin's pictures: this test is about the plumbing and the
geometry, not about what the model sees). The console's `MapModel` follows the same session, as the console does.

Held to:

  * every keyframe roverslam announced was fetched by the labeller exactly once, over HTTP from the URL in the message (the
    stub's request for each is the JPEG that roverslam saved for that keyframe, once; roverslam's `http_served` agrees), and
    nothing was dropped on either side;
  * the console's model ends with objects, all under the one `map_id` of the tiles, the stations and the keyframes, with
    revisions that the map had, never going back, and each object's keyframe ids keyframes that exist;
  * the geometry: an object seen in one keyframe lies on the bearing that the keyframe's own pose, pan and camera give its box
    (derived here from the message and the formulae of docs/labeller.md, not by calling the labeller's code); that bearing,
    taken in the twin's world, is the bearing of the box seen from where the camera truly was, to within what the filter's
    pose error and the pan's lag allow; the floor distance is the formula's with the camera height the message gave, which
    the twin's true camera height differs from by the ratio printed (the twin's calibrated odometry height, TWIN_CAMERA);
  * what the two sides must agree on, checked against the twin's truth (the model file, the truth log): the camera's
    focal length, pitch and distance ahead of the body, the pan's sense, the map frame being the frame of the start pose.

The twin has its simulated gyro (`sensors=True`), as the real rover has its BNO085: without one, on this twin's blank walls, the filter's
heading in the last pivot is 4 to 23 degrees too far in half the runs (docs/2026-12-07-labeller-test-drift.md), which this test is not about.

Real time and rendered (CPU EGL): a minute. Shares the xdist group of the other live twin tests. Skipped, saying why, where the
benchmark's recordings (~/rover-data/vision-bench/2026-12-06) or roverslam's OpenCV are absent."""
import base64
import hashlib
import json
import math
import os
import pathlib
import re
import subprocess
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from typing import Any

import pytest

import robo_v1_pb2 as pb

HERE = pathlib.Path(__file__).resolve().parent
SIM = HERE.parent
REPO = SIM.parent
sys.path.insert(0, str(SIM))
sys.path.insert(0, str(HERE))
from keep_failed import kept_run  # noqa: E402,F401
import ports  # noqa: E402
import slam_drive  # noqa: E402
import starved  # noqa: E402
from test_stations_bus import read_keyframe_object  # noqa: E402

if sys.platform != "linux":
    pytest.skip("roverslam is a Linux program (boot clock, flock): its tests run on Linux", allow_module_level=True)

pytestmark = pytest.mark.xdist_group("slam_live")

ROVERD = pathlib.Path(os.environ.get("ROVERD_BIN", REPO / "build/roverd/roverd"))
ROVERSLAM = pathlib.Path(os.environ.get("ROVERSLAM_BIN", REPO / "build/roverslam/roverslam"))
CORE_LIB = pathlib.Path(os.environ.get("ROVER_CORE_LIB", REPO / "build/librover_core.so"))
ROBOT = "rover"
SCENARIO = "tour_b"
# What the bearing check allows beyond the keyframe's own measured errors (its heading's, its pan's, and its position's seen from the
# object, as an exact angle). With those three the bearing is explained to within 0.39 degrees over 15 runs and about 1200 objects
# (the largest excess of each run: -0.17 to 0.39; docs/2026-12-07-labeller-test-drift.md): the remainder is the pan measured at the
# frame's time against the message's. 1 degree is two and a half times that; it was 3.0 when it was a guess.
BEARING_MARGIN_DEG = 1.0


@pytest.fixture(scope="module")
def tools():
    for p in (ROVERD, ROVERSLAM, CORE_LIB):
        if not p.exists():
            pytest.fail("%s is not built (make sim-test builds roverd, roverslam and the firmware library)" % p)
    version = subprocess.run([str(ROVERSLAM), "--version"], check=True, capture_output=True, text=True).stdout
    if "opencv yes" not in version:
        pytest.skip("roverslam is built without OpenCV (no front end, no keyframes): make opencv, then make roverslam")
    if "bus yes" not in version:
        pytest.fail("roverslam is built without the bus: %s" % version)
    pytest.importorskip("robo.bus", reason="robo-control's Python on PYTHONPATH (make sim-test sets it)")
    pytest.importorskip("robo.labeller.service", reason="robo-control's labeller on PYTHONPATH (robo-control#99)")
    bench = pytest.importorskip("robo.testing.labeller_bench", reason="robo-control's labeller test helpers")
    if not bench.frames():
        pytest.skip("the benchmark's recordings are not at %s (robo-control's labeller tests skip the same way)" % bench.BENCH)


def free_port():
    return ports.reserve_port()


class OllamaStub:
    """What the labeller needs of Ollama (/api/chat, /api/generate for the unload, /api/ps): the benchmark's recorded reply for the
    n-th request, n = 0, 1, ..., round the 15 frames. Records the sha-256 of each request's image, in order."""

    def __init__(self, bench):
        self.frames = bench.frames()
        self.replies = [bench.raw(bench.GOOD_MODEL, f) for f in self.frames]
        self.images: list[str] = []
        self.unloads: list[dict] = []
        stub = self

        class H(BaseHTTPRequestHandler):
            def log_message(self, *a):
                pass

            def _send(self, body):
                data = json.dumps(body).encode()
                self.send_response(200)
                self.send_header("Content-Type", "application/json")
                self.send_header("Content-Length", str(len(data)))
                self.end_headers()
                self.wfile.write(data)

            def do_GET(self):
                self._send({"models": []})

            def do_POST(self):
                body = json.loads(self.rfile.read(int(self.headers["Content-Length"])))
                if self.path == "/api/generate":
                    stub.unloads.append(body)
                    return self._send({"done": True})
                if self.path == "/api/show":    # robo-control's picture guard asks whether the model is served here (privacy.md)
                    return self._send({"details": {}, "model_info": {}})
                jpeg = base64.b64decode(body["messages"][0]["images"][0])
                r = stub.replies[len(stub.images) % len(stub.replies)]
                stub.images.append(hashlib.sha256(jpeg).hexdigest())
                self._send({"model": body["model"], "done_reason": r["done_reason"],
                            "message": {"role": "assistant", "content": r["content"]},
                            "total_duration": int(r["total_s"] * 1e9), "load_duration": 0,
                            "prompt_eval_count": r["prompt_tokens"], "eval_count": r["out_tokens"]})

        self.server = ThreadingHTTPServer(("127.0.0.1", 0), H)
        self.url = "http://127.0.0.1:%d" % self.server.server_address[1]
        threading.Thread(target=self.server.serve_forever, daemon=True).start()

    def close(self):
        self.server.shutdown()
        self.server.server_close()


class Rig:
    """The run's bus session (listening: roverslam connects to it as it starts, so nothing it announces is missed), with the
    labeller on it and the console's model following it."""

    def __init__(self, stub, truth_path=None):
        from robo.console.mapmodel import MapModel
        self.stub = stub
        self.truth_path = truth_path      # the twin's truth log: its last frame is what roverslam has to have reached before it is stopped
        self.last_pose_stamp_ns = 0
        self.lock = threading.Lock()
        self.model = MapModel()
        self.keyframes, self.tiles, self.stations, self.object_msgs = [], [], [], []
        self.bus: Any = None
        self.labeller: Any = None

    def start(self, ns, endpoints, listen):
        os.environ["ROBO_NS"] = ns
        from robo import bus as robo_bus
        from robo.labeller.service import Labeller, Settings
        self.bus = robo_bus.Bus(connect=[], scouting=False, listen=[listen])
        self.bus.subscribe(robo_bus.map_tiles_key(ROBOT), self._on_tiles, pb.MapTiles)
        self.bus.subscribe(robo_bus.map_stations_key(ROBOT), self._on_stations, pb.MapStations)
        self.bus.subscribe(robo_bus.map_keyframe_key(ROBOT), self._on_keyframe, pb.Keyframe)
        self.bus.subscribe(robo_bus.map_objects_key(ROBOT), self._on_objects, pb.MapObjects)
        self.bus.subscribe(robo_bus.pose_key(ROBOT), self._on_pose)
        self.labeller = Labeller(self.bus, Settings(host=self.stub.url, snapshot_period_s=3600)).start()

    def _on_pose(self, key, msg):
        self.last_pose_stamp_ns = msg.stamp_ns

    def roverslam_caught_up(self):
        """True when roverslam's newest pose is (within a few frames) the twin's newest frame: it has processed what the twin rendered, so
        it has announced the keyframes of the whole drive. Under load roverslam runs seconds behind the twin: the script ends, the keyframes
        of its last seconds are still to come, and at SIGTERM it publishes what it has and closes its picture server at once."""
        if self.truth_path is None:
            return True
        try:
            rows = pathlib.Path(self.truth_path).read_text().splitlines()
            last_boot_ns = int(rows[-1].split(",")[0])
        except (OSError, ValueError, IndexError):
            return False
        offset_ns = time.time_ns() - time.clock_gettime_ns(time.CLOCK_BOOTTIME)
        return self.last_pose_stamp_ns - offset_ns >= last_boot_ns - 300_000_000

    def _on_tiles(self, key, msg):
        with self.lock:
            self.tiles.append(msg)
            self.model.apply_tiles(msg)

    def _on_stations(self, key, msg):
        with self.lock:
            self.stations.append(msg)
            self.model.apply_stations(msg)

    def _on_keyframe(self, key, msg):
        with self.lock:
            self.keyframes.append(msg)
            self.model.apply_keyframe(msg)

    def _on_objects(self, key, msg):
        with self.lock:
            self.object_msgs.append(msg)
            self.model.apply_objects(msg)

    def wait_for_every_keyframe(self, stall_s=60, deadline_s=900):
        """Holds roverslam up (it serves the keyframe pictures over HTTP) until the labeller has taken every keyframe announced so
        far, fetched its picture and finished with it. The last keyframe is announced just before the drive ends: on a loaded
        machine the labeller had not fetched it when roverslam stopped (rover-bot#183). The labeller works through a backlog at
        the machine's pace (a push gate beside another one: 25 keyframes took longer than the 90 s of the first version), so it
        is not a fixed time that ends the wait but no progress for `stall_s` (or `deadline_s` in all); the test's own counts
        then say what was missing."""
        def done():
            with self.lock:
                n = len(self.keyframes)
            c = self.labeller.status()["counts"]
            return (n > 0 and self.roverslam_caught_up() and c.get("received", 0) >= n and c.get("labelled", 0) + c.get("dropped_image", 0) >= n
                    and self.labeller.idle())
        def progress():
            with self.lock:
                n = len(self.keyframes)
            c = self.labeller.status()["counts"]
            return (n, c.get("received", 0), c.get("labelled", 0), c.get("dropped_image", 0), self.last_pose_stamp_ns)
        t0 = time.monotonic()
        end = t0 + deadline_s
        last, last_change = progress(), t0
        while time.monotonic() < end and time.monotonic() - last_change < stall_s:
            if done():
                time.sleep(0.5)       # a keyframe still on its way over the bus would show now
                if done():
                    print("\nroverslam held %.1f s for the labeller (keyframes, received, labelled, dropped: %s)" % (time.monotonic() - t0, progress()))
                    return
            now = progress()
            if now != last:
                last, last_change = now, time.monotonic()
            time.sleep(0.05)
        print("\nroverslam held %.1f s and the labeller did not finish: no progress for %.0f s at (keyframes, received, labelled, dropped) %s; status %s" % (
            time.monotonic() - t0, time.monotonic() - last_change, progress(), self.labeller.status()))

    def close(self):
        if self.labeller is not None:
            self.labeller.stop()
        if self.bus is not None:
            self.bus.close()


def wait_until(cond, timeout_s, what):
    end = time.monotonic() + timeout_s
    while not cond():
        assert time.monotonic() < end, "timed out waiting for " + what
        time.sleep(0.05)


def log_value(text, key):
    m = re.search(r"^\s*%s = (.*)$" % re.escape(key), text, re.M)
    return m.group(1) if m else None


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def twin_camera(world):
    """The twin's true mast camera, from its model: (focal length px at 486 rows, height above the floor, distance ahead of the
    body's origin, pitch below the horizontal, the pan axis's distance ahead of the body)."""
    import mujoco
    m = mujoco.MjModel.from_xml_path(str(SIM / "worlds" / (world + ".xml")))
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    cam = m.camera("mast")
    body = d.xpos[m.body("rover").id]
    fwd = -d.cam_xmat[cam.id].reshape(3, 3)[:, 2]
    f_px = 0.5 * 486 / math.tan(math.radians(m.cam_fovy[cam.id]) / 2)
    return dict(f_px=f_px, height=float(d.cam_xpos[cam.id][2]), ahead=float(d.cam_xpos[cam.id][0] - body[0]),
                pitch=-math.asin(float(fwd[2])), pan_axis_ahead=float(d.xpos[m.body("pan").id][0] - body[0]))


# Two views of the twin are one within this: half a pixel's bearing (0.09 degrees a pixel), and what moves no floor point nearer than 0.6 m by a pixel.
SAME_VIEW_DEG = 0.045
SAME_VIEW_M = 0.0005


VIEW_STATION = 0xFFFFFFFF  # the station id of a view keyframe (pi/slam/view_keyframe.hpp kViewStation)


def frames_kept_twice(metas):
    """[(boot_ns, keyframe ids)] of the frames that two view keyframes, or two station keyframes, have. A view and a station may
    share one: a station begun right after a view takes its sharpest frame at pan 0, which the view may have kept already
    (rover-bot#327; pi/slam/test_view_keyframe.cpp)."""
    by_frame: dict = {}
    for k, m in sorted(metas.items()):
        by_frame.setdefault((m["boot_ns"], m["station"] == VIEW_STATION), []).append(k)
    return [(boot_ns, ids) for (boot_ns, _), ids in by_frame.items() if len(ids) > 1]


def test_only_a_view_and_a_station_may_share_a_frame():
    def kf(boot_ns, station):
        return dict(boot_ns=boot_ns, station=station)

    assert frames_kept_twice({0: kf(1, VIEW_STATION), 1: kf(1, 0), 2: kf(2, 0), 3: kf(3, VIEW_STATION)}) == []
    assert frames_kept_twice({0: kf(1, VIEW_STATION), 1: kf(1, VIEW_STATION)}) == [(1, [0, 1])]
    assert frames_kept_twice({0: kf(1, 0), 1: kf(1, VIEW_STATION), 2: kf(1, 1)}) == [(1, [0, 2])]


def read_truth(path):
    rows = {}
    for line in pathlib.Path(path).read_text().splitlines()[1:]:
        f = line.split(",")
        rows[int(f[0])] = dict(x=float(f[2]), y=float(f[3]), yaw=float(f[4]), pan_deg=float(f[5]))
    return rows


def _labelled_drive(tmp_path):
    """The drive with the labeller beside it: (stub, rig, the drive, the maps' directory, the number of keyframes, the labeller's last status)."""
    from robo.testing import labeller_bench as bench

    stub = OllamaStub(bench)
    rig = Rig(stub, truth_path=tmp_path / SCENARIO / "truth.csv")
    port = free_port()
    maps = tmp_path / "maps"
    drive: Any = None
    try:
        drive = slam_drive.run_scenario(SCENARIO, str(tmp_path), roverd=str(ROVERD), roverslam=str(ROVERSLAM), lib=str(CORE_LIB),
                                        jpeg_gray=True, jpeg_quality=10, service=True, on_bus_ready=rig.start, bus_listen=True,
                                        quiet=True, slam_conf=slam_drive.TWIN_CAMERA,
                                        # the twin's simulated gyro, as the real rover has its BNO085: the filter without one, on this
                                        # twin's blank walls, turned 4 to 23 degrees too far in the last pivot (rover-bot#77)
                                        sensors=True, before_stop=rig.wait_for_every_keyframe,
                                        # the head's servo gain 5, a lag of about 40 ms as the real head's 44: the twin's default
                                        # follows the command with 0.2 s, and the message's pan is the command, not what the image shows
                                        twin_extra=("--pan-kp", "5"),
                                        slam_args=("--maps-dir", str(maps), "--http-port", str(port), "--keyframe-host", "127.0.0.1"))
        # roverslam was kept serving until the labeller had every picture (before_stop); it is gone now
        n_kf = len(rig.keyframes)
        assert n_kf >= 12, "only %d keyframes were announced" % n_kf
        wait_until(lambda: rig.labeller.status()["counts"].get("labelled", 0) + rig.labeller.status()["counts"].get("dropped_image", 0) >= n_kf
                   and rig.labeller.idle(), 60, "every keyframe to be labelled")
        wait_until(lambda: rig.model.objects, 10, "objects in the console's model")
        time.sleep(0.5)
        status = rig.labeller.status()
    finally:
        rig.close()
        stub.close()
    return stub, rig, drive, maps, n_kf, status


def test_the_labeller_follows_roverslams_keyframes_on_the_twin(tools, tmp_path, kept_run):
    kept_run.add(tmp_path)
    from robo.labeller import reply

    stub, rig, drive, maps, n_kf, status = starved.measured(lambda n: _labelled_drive(starved.directory(tmp_path, n)), "the labeller on the twin")
    out = drive["out"]
    log = (out / "roverslam.log").read_text()
    assert drive["slam_exit"] == 0, log[-3000:]
    model = rig.model
    kfs = {m.id: m for m in rig.keyframes}
    assert len(kfs) == len(rig.keyframes) and sorted(kfs) == list(range(len(kfs))), "keyframe ids are not 0, 1, 2 ..."

    # --- every keyframe fetched once; nothing dropped
    counts = status["counts"]
    assert counts["received"] == n_kf and counts["labelled"] == n_kf, counts
    for bad in ("dropped_queue", "dropped_image", "dropped_stale", "bad_keyframes", "model_failures", "errors", "malformed_replies"):
        assert counts.get(bad, 0) == 0, (bad, counts)
    assert status["state"] == "idle" and not status["last_error"], status
    map_dir = maps / next(iter({m.map_id for m in rig.keyframes}))
    truth = read_truth(out / "truth.csv")
    saved = {k: hashlib.sha256((map_dir / "objects" / ("kf-%06d.jpg" % k)).read_bytes()).hexdigest() for k in sorted(kfs)}
    metas = {k: read_keyframe_object(map_dir / "objects" / ("kf-%06d.rvkf" % k)) for k in saved}
    taken = {k: m["boot_ns"] for k, m in metas.items()}
    twice = frames_kept_twice(metas)
    assert not twice, "one frame kept twice by views, or twice by stations (boot_ns, keyframes): %s" % twice
    # Two keyframes have the same picture only when the twin rendered the same view twice: the simulated camera has no noise, so a rover that
    # stands still with its head where it was gives the same JPEG, byte for byte (rover-bot#183: 23 pictures of 24, on a quiet machine too).
    for k in saved:
        for j in saved:
            if j < k and saved[j] == saved[k]:
                a, b = truth[taken[j]], truth[taken[k]]
                assert math.hypot(a["x"] - b["x"], a["y"] - b["y"]) < SAME_VIEW_M and abs(math.degrees(a["yaw"] - b["yaw"])) < SAME_VIEW_DEG \
                    and abs(a["pan_deg"] - b["pan_deg"]) < SAME_VIEW_DEG, "keyframes %d and %d have the same picture from two places: %s, %s" % (j, k, a, b)
    assert sorted(stub.images) == sorted(saved.values()), "the stub was not sent each keyframe's saved JPEG exactly once"
    assert stub.images == list(saved.values()), "the keyframes were not asked in order"
    assert log_value(log, "http_served") == str(n_kf) and log_value(log, "http_not_found") == "0", "roverslam served %s requests for %d keyframes" % (log_value(log, "http_served"), n_kf)
    assert stub.unloads == [{"model": "qwen3.5:ctx96k", "keep_alive": 0}], "the labeller frees its own model on exit"

    # --- one map, consistent revisions
    ids = {m.map_id for m in rig.keyframes} | {m.map_id for m in rig.tiles} | {m.map_id for m in rig.stations} | {m.map_id for m in rig.object_msgs}
    assert len(ids) == 1 and model.map_id in ids, ids
    tile_revs = {m.revision for m in rig.tiles}
    obj_revs = [m.revision for m in rig.object_msgs]
    assert obj_revs and obj_revs == sorted(obj_revs), "an objects revision went back: %s" % obj_revs
    assert set(obj_revs) <= tile_revs, "objects were placed against revisions the map never had: %s" % sorted(set(obj_revs) - tile_revs)
    # (a keyframe's map_revision is the mapper's revision when it was taken, which the tile stream, at most a revision a second,
    # need not have carried yet: not "a revision the tiles had", but one that the tiles reach by the end, and never going back)
    kf_revs = [kfs[k].map_revision for k in sorted(kfs)]
    assert kf_revs == sorted(kf_revs) and 0 < kf_revs[0] and kf_revs[-1] <= max(tile_revs), kf_revs
    assert model.objects_revision == obj_revs[-1]
    assert all(set(o.keyframe_ids) <= set(kfs) and o.keyframe_ids for o in model.objects.values())
    assert counts["placed_floor"] + counts["placed_floor+map"] + counts.get("placed_map-ray", 0) > 0

    # --- the geometry
    sc = slam_drive.SCENARIOS[SCENARIO]
    x0, y0, yaw0 = sc["start"][0], sc["start"][1], math.radians(sc["start"][2])
    twin = twin_camera(sc["world"])
    replies = {k: reply.parse_reply(stub.replies[i % len(stub.replies)]["content"]) for i, k in enumerate(sorted(kfs))}
    report = []

    def to_world(mx, my):
        return x0 + math.cos(yaw0) * mx - math.sin(yaw0) * my, y0 + math.sin(yaw0) * mx + math.cos(yaw0) * my

    # what the message says about the camera, against the model's
    cam = next(iter(kfs.values())).camera
    assert (cam.width, cam.height) == (648, 486) and abs(cam.fx - twin["f_px"]) < 1.0 and abs(cam.fy - twin["f_px"]) < 1.0
    assert (cam.cx, cam.cy) == (324, 243)
    assert abs(cam.mount_x_m - twin["ahead"]) < 1e-3, "the camera is %.3f m ahead of the body in the twin, the message says %.3f" % (twin["ahead"], cam.mount_x_m)
    assert abs(cam.mount_pitch_rad - twin["pitch"]) < 1e-3
    height_ratio = cam.mount_height_m / twin["height"]
    assert 0.9 < height_ratio < 1.1, "the message's camera height %.3f against the twin's %.3f" % (cam.mount_height_m, twin["height"])

    pose_err, pan_err = [], []
    for k, kf in sorted(kfs.items()):
        meta = read_keyframe_object(map_dir / "objects" / ("kf-%06d.rvkf" % k))
        t = truth[meta["boot_ns"]]
        # the map frame is the start pose's: the keyframe's pose is the true pose in that frame, as far as the filter knows it
        c, s = math.cos(-yaw0), math.sin(-yaw0)
        tx, ty = c * (t["x"] - x0) - s * (t["y"] - y0), s * (t["x"] - x0) + c * (t["y"] - y0)
        pose_err.append((math.hypot(kf.pose.x_m - tx, kf.pose.y_m - ty), abs(wrap(kf.pose.yaw_rad - (t["yaw"] - yaw0)))))
        # the pan: counter-clockwise (left) positive on both sides
        pan_err.append(abs(math.degrees(kf.pan_rad) - t["pan_deg"]))
    assert max(p for p, _ in pose_err) < 0.5 and max(h for _, h in pose_err) < math.radians(20), \
        "the keyframes' poses are not the truth in the start frame: %s" % pose_err
    assert max(pan_err) < 6.0, "the keyframes' pan is not the twin's (the sense of the pan? the lag?): errors %s degrees" % [round(e, 1) for e in pan_err]

    checked = 0
    ratios = []
    bearing_err = []
    unexplained: list[float] = []
    for o in sorted(model.objects.values(), key=lambda o: o.id):
        if len(o.keyframe_ids) != 1:
            continue                  # a merged object is an average of sightings; one sighting is exactly one placement
        k = o.keyframe_ids[0]
        kf = kfs[k]
        cam = kf.camera
        cam_x = kf.pose.x_m + cam.mount_x_m * math.cos(kf.pose.yaw_rad)
        cam_y = kf.pose.y_m + cam.mount_x_m * math.sin(kf.pose.yaw_rad)
        seen = math.atan2(o.y_m - cam_y, o.x_m - cam_x)
        best = None
        for det in replies[k].detections:
            x1, y1, x2, y2 = det.box
            uc = 0.5 * (x1 + x2) / 1000.0 * cam.width
            xn = (uc - cam.cx) / cam.fx
            phi = kf.pose.yaw_rad + kf.pan_rad - math.atan2(xn, math.cos(cam.mount_pitch_rad))   # (pitch 0 in the twin)
            if best is None or abs(wrap(seen - phi)) < abs(wrap(seen - best[0])):
                best = (phi, det, xn, y2)
        assert best is not None, "object %d (%s) from keyframe %d: the reply has no detection" % (o.id, o.label, k)
        phi, det, xn, y2 = best
        assert abs(wrap(seen - phi)) < math.radians(0.5), \
            "object %d (%s) lies at %.1f degrees from keyframe %d's camera, its box's bearing from the message is %.1f" % (
                o.id, o.label, math.degrees(seen), k, math.degrees(phi))
        # against the truth: the same box seen from the true camera, in the twin's world
        meta = read_keyframe_object(map_dir / "objects" / ("kf-%06d.rvkf" % k))
        t = truth[meta["boot_ns"]]
        true_phi = t["yaw"] + math.radians(t["pan_deg"]) - math.atan2(xn, 1.0)
        wx, wy = to_world(o.x_m, o.y_m)
        true_seen = math.atan2(wy - (t["y"] + twin["ahead"] * math.sin(t["yaw"])), wx - (t["x"] + twin["ahead"] * math.cos(t["yaw"])))
        err = abs(math.degrees(wrap(true_seen - true_phi)))
        # what the keyframe's own errors explain: its heading's, its pan's, and its position's seen from the object, and a margin
        dist = math.hypot(o.x_m - cam_x, o.y_m - cam_y)
        explained = (math.degrees(pose_err[k][1]) + pan_err[k] + math.degrees(math.asin(min(1.0, pose_err[k][0] / max(dist, 1e-3)))))
        bearing_err.append(err)
        unexplained.append(err - explained)
        assert err <= explained + BEARING_MARGIN_DEG, \
            "object %d (%s) is %.1f degrees off the true bearing of its box, its keyframe %d's errors explain %.1f (+ %.1f margin)" % (
                o.id, o.label, err, k, explained, BEARING_MARGIN_DEG)
        # the floor distance, if it came from the floor: the formula with the message's camera height against the true one
        down = (y2 / 1000.0 * cam.height - cam.cy) / cam.fy
        if down > 0.05 * cam.height / cam.fy:
            r_msg = cam.mount_height_m / down * math.hypot(1.0, xn)
            r_true = twin["height"] / down * math.hypot(1.0, xn)
            ratios.append(r_msg / r_true)
        report.append((o.id, o.label, k, round(o.x_m, 2), round(o.y_m, 2), tuple(round(v, 2) for v in to_world(o.x_m, o.y_m))))
        checked += 1
    assert checked >= 3, "only %d single-sighting objects to check the geometry on (%d objects)" % (checked, len(model.objects))
    # the filter's heading error and the pan's lag move a bearing by about what they are: tens of degrees would be a frame or sign
    assert all(abs(r - height_ratio) < 0.02 for r in ratios), "the floor distance is not the formula's: %s against ratio %.3f" % (ratios, height_ratio)

    # In the room? Room A of the doorway world is x -3..0, y -2..2 (the partition is at x = 0). The boxes were recorded in another
    # room: a box low in the frame is near, one near the horizon far, and a far one lands beyond the twin's wall wherever the
    # map has not yet found that wall. So most, not all, of the objects are in the room.
    inside = [o for o in model.objects.values() if -3.3 <= to_world(o.x_m, o.y_m)[0] <= 0.3 and -2.3 <= to_world(o.x_m, o.y_m)[1] <= 2.3]
    assert len(inside) >= 0.3 * len(model.objects) and len(inside) >= 10, "%d of %d objects are in the room" % (len(inside), len(model.objects))
    print("\n%d of %d objects are in the room (the others are beyond its walls)" % (len(inside), len(model.objects)))
    print("\n%s: %d keyframes, %d objects (%d of one sighting checked); keyframe pose error up to %.2f m and %.1f deg, pan error up to %.1f deg; "
          "bearing from the truth up to %.1f deg (median %.1f), beyond what the keyframe's errors explain by up to %.2f deg; camera height %.3f in the message, %.3f true (distances %.3f of true); "
          "pan axis %.3f m ahead of the body, the camera %.3f; labeller %s s a keyframe; objects (world): %s" % (
              SCENARIO, n_kf, len(model.objects), checked, max(p for p, _ in pose_err), math.degrees(max(h for _, h in pose_err)), max(pan_err),
              max(bearing_err), sorted(bearing_err)[len(bearing_err) // 2], max(unexplained), cam.mount_height_m, twin["height"], height_ratio,
              twin["pan_axis_ahead"], twin["ahead"], status["seconds_median"], report))
