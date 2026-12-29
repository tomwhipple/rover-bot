"""Stations, keyframes and the saved map of roverslam on the simulated twin (rover-bot#45, the first slice).

The chain is the rover's own, each part the real program (sim/slam_drive.py): the twin, `roverd --simulated`, a
controller and `roverslam`, driven through the head-sweep tours `tour_a` and `tour_b` (stop, sweep the head +-70 degrees,
drive a leg, again). A robo-control Python client subscribes to the pose, the tiles, the stations and the keyframes and feeds
the console's `MapModel` (no Qt); each announced keyframe's URL is fetched at once over HTTP.

  test_stations_and_keyframes      a tour yields the stations its sweeps make (tour_a: 4 or 5 of its 5, 5 the usual; the
                                   filter is far off at the fifth stop, which makes a station or not; tour_b: 4 of 4); the console's model
                                   shows them, with their keyframes and the chain of edges; every keyframe's JPEG fetched over
                                   HTTP is byte for byte the camera's frame in the run's recording (and the file on disk is
                                   the same); the messages hold what robo-control's labeller needs (docs/labeller.md); the map
                                   on disk after a clean shutdown is the last revision, flagged clean
  test_kill_restart_new_map        roverslam is killed with SIGKILL at random moments during a tour and started again with
                                   --continue-map: each time the map it loads is the newest complete revision on disk, holds
                                   every station that had been announced before the kill (the work lost is the station in
                                   progress at most), is published at once with the same id, and the pose says MAP_UNVERIFIED;
                                   a last start with --new-map leaves the saved map exactly as it was and makes another

Real time and rendered (CPU EGL); they share the pytest-xdist group of the other live twin tests.
"""
import hashlib
import os
import pathlib
import random
import re
import struct
import subprocess
import sys
import threading
import time
import urllib.request
import zlib
from typing import Any

import pytest

import robo_v1_pb2 as pb

HERE = pathlib.Path(__file__).resolve().parent
SIM = HERE.parent
REPO = SIM.parent
sys.path.insert(0, str(SIM))
from keep_failed import kept_run  # noqa: E402,F401
import ports  # noqa: E402
import slam_drive  # noqa: E402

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
        pytest.skip("roverslam is built without OpenCV (no front end, no ORB): make opencv, then make roverslam")
    if "bus yes" not in version:
        pytest.fail("roverslam is built without the bus: %s" % version)
    pytest.importorskip("robo.bus", reason="robo-control's Python on PYTHONPATH (make sim-test sets it)")
    pytest.importorskip("robo.console.mapmodel", reason="robo-control's console model on PYTHONPATH")


def free_port():
    return ports.reserve_port()


class Tap:
    """A robo-control bus client: every message of the run, the console's model fed as they come, and each keyframe's JPEG
    fetched from its URL the moment it is announced."""

    def __init__(self):
        from robo.console.mapmodel import MapModel
        self.lock = threading.Lock()
        self.model = MapModel()
        self.poses, self.tiles, self.stations, self.keyframes = [], [], [], []
        self.fetched = {}      # keyframe id -> bytes (or an exception text)
        self.fetchers = []
        self.bus = None
        self.marks = []        # (name, len(tiles), len(stations), len(keyframes), len(poses)) at moments the test notes

    def start(self, ns, endpoints, listen=None):
        """With `listen` (slam_drive's bus_listen) this client waits for roverslam to connect to it, so it has joined
        before roverslam's first message; otherwise it connects to the endpoints."""
        os.environ["ROBO_NS"] = ns
        from robo import bus as robo_bus
        self.bus = robo_bus.Bus(connect=[] if listen else list(endpoints), scouting=False, listen=[listen] if listen else [])
        self.bus.subscribe(robo_bus.pose_key(ROBOT), self._on_pose)
        self.bus.subscribe(robo_bus.map_tiles_key(ROBOT), self._on_tiles)
        self.bus.subscribe(robo_bus.map_stations_key(ROBOT), self._on_stations)
        self.bus.subscribe(robo_bus.map_keyframe_key(ROBOT), self._on_keyframe)

    def mark(self, name):
        with self.lock:
            self.marks.append((name, len(self.tiles), len(self.stations), len(self.keyframes), len(self.poses)))

    def _on_pose(self, key, msg):
        with self.lock:
            self.poses.append((time.time_ns(), msg))
            self.model.apply_pose(msg)

    def _on_tiles(self, key, msg):
        with self.lock:
            self.tiles.append((time.time_ns(), msg))
            self.model.apply_tiles(msg)

    def _on_stations(self, key, msg):
        with self.lock:
            self.stations.append((time.time_ns(), msg))
            self.model.apply_stations(msg)

    def _on_keyframe(self, key, msg):
        with self.lock:
            self.keyframes.append((time.time_ns(), msg))
            self.model.apply_keyframe(msg)
        t = threading.Thread(target=self._fetch, args=(msg.id, msg.image_url), daemon=True)
        t.start()
        self.fetchers.append(t)

    def _fetch(self, kid, url):
        try:
            with urllib.request.urlopen(url, timeout=10) as r:
                data = r.read()
                ctype = r.headers.get("Content-Type")
            with self.lock:
                self.fetched[kid] = (data, ctype)
        except Exception as exc:  # noqa: BLE001 - the test says what went wrong
            with self.lock:
                self.fetched[kid] = ("%s: %s" % (type(exc).__name__, exc), None)

    def close(self):
        for t in self.fetchers:
            t.join(timeout=15)
        if self.bus is not None:
            self.bus.close()


def read_recording_frames(rec):
    """{sensor_boot_ns: jpeg bytes} of a recording (pi/vision/recording.hpp: frames.idx 32-byte records, frames.bin)."""
    idx = pathlib.Path(rec, "frames.idx").read_bytes()
    blob = pathlib.Path(rec, "frames.bin").read_bytes()
    out = {}
    for i in range(0, len(idx) - 31, 32):
        boot, arrival, off, size, _flags = struct.unpack("<qqQII", idx[i:i + 32])
        out[boot] = blob[off:off + size]
    return out


def read_keyframe_object(path):
    """The .rvkf object (pi/slam/map_dir.hpp): CRC-checked; the fields a test needs."""
    raw = pathlib.Path(path).read_bytes()
    assert raw[:8] == b"RVKFR\0\0\1", path
    assert struct.unpack("<I", raw[-4:])[0] == zlib.crc32(raw[:-4]), "bad CRC in %s" % path
    kid, sid, pan, x, y, heading, wall, boot, jsize, jcrc, w, h, nfeat = struct.unpack("<IIddddqqIIiiI", raw[8:8 + 4 + 4 + 8 * 4 + 8 + 8 + 4 + 4 + 4 + 4 + 4])
    return dict(id=kid, station=sid, pan_deg=pan, x=x, y=y, heading=heading, capture_wall_ns=wall, boot_ns=boot, jpeg_size=jsize, jpeg_crc=jcrc,
                width=w, height=h, features=nfeat)


def read_manifest(path):
    text = pathlib.Path(path).read_bytes()
    body, last = text[:text.rindex(b"crc32 ")], text[text.rindex(b"crc32 "):]
    assert int(last.split()[1], 16) == zlib.crc32(body), "bad manifest CRC in %s" % path
    info: dict[str, Any] = {"stations": [], "keyframes": []}
    for line in body.decode().splitlines():
        k, _, rest = line.partition(" ")
        if k in ("station", "keyframe"):
            info[k + "s"].append(rest.split())
        else:
            info[k] = rest
    return info


def revisions(map_dir):
    return sorted(int(p.name[4:]) for p in pathlib.Path(map_dir).glob("rev-*") if re.fullmatch(r"rev-\d{9}", p.name))


def tree_digest(root):
    h = hashlib.sha256()
    for p in sorted(pathlib.Path(root).rglob("*")):
        h.update(str(p.relative_to(root)).encode())
        if p.is_file():
            h.update(p.read_bytes())
    return h.hexdigest()


def run_tour(scenario, tmp_path, port, extra=(), during=None, record=True):
    tap = Tap()
    maps = tmp_path / "maps"
    drive: Any = None
    try:
        drive = slam_drive.run_scenario(scenario, str(tmp_path), roverd=str(ROVERD), roverslam=str(ROVERSLAM), lib=str(CORE_LIB), jpeg_gray=True,
                                        jpeg_quality=10, service=not record, on_bus_ready=tap.start, bus_listen=True, quiet=True, slam_conf=dict(slam_drive.TWIN_CAMERA, slam_view_keyframes="0"),
                                        slam_args=("--maps-dir", str(maps), "--http-port", str(port), "--keyframe-host", "127.0.0.1", *extra), during=during)
        time.sleep(0.8)
    finally:
        tap.close()
    return tap, drive, maps


def stat(log, name):
    m = re.search(r"%s = (\S+)" % name, log)
    return m.group(1) if m else "?"


# tour_a scripts five sweeps and tour_b four. The count is not the host's load (rover-bot#77): the same recording gives the
# same stations on replay, but two runs of the same tour give different recordings (frame times differ by a few
# milliseconds). Since the filter holds its heading while the head sweeps (rover-bot#88), measured on 2026-12-09
# (docs/2026-12-09-quiet-night.md): tour_a made 5 stations in 20 of 20 runs under 24 busy processes (on 2026-12-08, 8 runs
# alone gave 5, 5, 5, 4, 5, 4, 5, 5), tour_b made 4 in 20 of 20. tour_a stays a range, 4 or 5: its last stop has a
# filter that is far off, so it makes a station or not. 3 (a first three sweeps that failed, or a candidate that ended with
# no sweep) is a broken rule, or a filter whose heading wanders again. tour_b's four sweeps must all make one.
@pytest.mark.parametrize("scenario,allowed", [("tour_a", (4, 5)), ("tour_b", (4,))])
def test_stations_and_keyframes(tools, tmp_path, scenario, allowed, kept_run):
    kept_run.add(tmp_path)
    port = free_port()
    tap, drive, maps = run_tour(scenario, tmp_path, port)
    out = drive["out"]
    log = (out / "roverslam.log").read_text()
    assert drive["slam_exit"] == 0, log[-3000:]

    # --- the stations on the bus, and in the console's model
    graph = tap.stations[-1][1] if tap.stations else None
    assert graph is not None, "no MapStations arrived\n" + log[-2000:]
    model = tap.model
    expected = len(model.stations)
    assert expected in allowed, "%s found %d stations, expected one of %s" % (scenario, expected, allowed)
    ids = sorted(model.stations)
    assert ids == list(range(expected)), "ids are not 0, 1, 2 ...: %s" % ids
    mid = {m.map_id for _, m in tap.tiles}
    assert len(mid) == 1 and {m.map_id for _, m in tap.stations} == mid and {m.map_id for _, m in tap.keyframes} == mid
    (map_id,) = mid
    stamps = [model.stations[i].stamp_ns for i in ids]
    assert stamps == sorted(stamps) and all(s > 0 for s in stamps)
    assert [(e.from_id, e.to_id, e.kind) for e in model.edges] == [(i, i + 1, "odometry") for i in ids[:-1]], "the graph is not the chain of odometry edges"
    assert all(e.sigma_m > 0 for e in model.edges)
    # stations' poses: the filter's own, in the order it drove (the tours' legs are 0.8 m or longer)
    import math
    for a, b in zip(ids, ids[1:]):
        sa, sb = model.stations[a].pose, model.stations[b].pose
        assert math.hypot(sb.x_m - sa.x_m, sb.y_m - sa.y_m) > 0.2 or abs(sb.yaw_rad - sa.yaw_rad) > 0.5, "stations %d and %d are one place" % (a, b)

    # --- keyframes: what the labeller needs from each (robo-control docs/labeller.md)
    kfs = {m.id: m for _, m in tap.keyframes}
    assert len(tap.keyframes) == len(kfs), "a keyframe was announced twice"
    assert sorted(kfs) == list(range(len(kfs))) and len(kfs) == sum(len(s.keyframe_ids) for s in model.stations.values())
    assert 3 <= len(kfs) / expected <= 5, "%d keyframes at %d stations" % (len(kfs), expected)
    for st in model.stations.values():
        assert 3 <= len(st.keyframe_ids) <= 5, "station %d has %d keyframes" % (st.id, len(st.keyframe_ids))
        assert all(kfs[k].station_id == st.id for k in st.keyframe_ids)
    rev_seen = {m.revision for _, m in tap.tiles}
    for k in kfs.values():
        assert k.map_id == map_id and k.capture_clock == pb.TIME_BASE_UTC and k.capture_ns > 0
        assert k.image_url == "http://127.0.0.1:%d/keyframes/%d.jpg" % (port, k.id), k.image_url
        assert abs(k.pan_rad) < math.radians(75)
        cam = k.camera
        assert cam.width > 0 and cam.height > 0 and cam.fx > 0 and cam.fy > 0 and cam.cx > 0 and cam.cy > 0
        assert abs(cam.mount_height_m - 0.267) < 1e-4 and cam.mount_pitch_rad == 0 and 0.05 < cam.mount_x_m < 0.4, cam
        st_pose = model.stations[k.station_id].pose
        assert (k.pose.x_m, k.pose.y_m, k.pose.yaw_rad) == (st_pose.x_m, st_pose.y_m, st_pose.yaw_rad), "a keyframe's pose is its station's (the body is still)"
        assert 0 < k.map_revision <= max(rev_seen)
    assert [kfs[i].id for i in sorted(kfs)] == sorted(kfs)

    # --- the JPEGs: fetched over HTTP at the announcement, and the same as the camera's frames in the recording
    frames = read_recording_frames(out / "rec")
    map_dir = maps / map_id
    assert len(tap.fetched) == len(kfs), "only %d of %d keyframes were fetched" % (len(tap.fetched), len(kfs))
    for kid, (data, ctype) in sorted(tap.fetched.items()):
        assert isinstance(data, bytes), "keyframe %d: %s" % (kid, data)
        assert ctype == "image/jpeg" and data[:2] == b"\xff\xd8"
        meta = read_keyframe_object(map_dir / "objects" / ("kf-%06d.rvkf" % kid))
        assert meta["id"] == kid and meta["station"] == kfs[kid].station_id and meta["features"] > 0
        assert frames[meta["boot_ns"]] == data, "keyframe %d is not the camera's frame (sensor time %d)" % (kid, meta["boot_ns"])
        assert (map_dir / "objects" / ("kf-%06d.jpg" % kid)).read_bytes() == data
        assert zlib.crc32(data) == meta["jpeg_crc"] and len(data) == meta["jpeg_size"]
        assert abs(math.radians(meta["pan_deg"]) - kfs[kid].pan_rad) < 1e-4
    # nothing outside the keyframes is served
    base = "http://127.0.0.1:%d" % port
    for bad in ("/", "/keyframes/", "/keyframes/9999.jpg", "/keyframes/0.rvkf", "/objects/kf-000000.jpg", "/keyframes/../maps"):
        try:
            urllib.request.urlopen(base + bad, timeout=3)
            raise AssertionError("%s was served" % bad)
        except Exception as exc:  # noqa: BLE001
            assert getattr(exc, "code", None) in (404, 400) or isinstance(exc, (ConnectionError, OSError)), (bad, exc)

    # --- the map on disk: the last revision is the clean shutdown's, and says what the bus said
    revs = revisions(map_dir)
    assert revs and len(revs) <= 5
    man = read_manifest(map_dir / ("rev-%09d" % revs[-1]) / "manifest")
    assert man["clean"] == "1" and man["map_id"] == map_id and len(man["stations"]) == expected and len(man["keyframes"]) == len(kfs)
    # the bus's revision is the occupancy grid's plus the surface and stuck layers' own (rover-bot#44); the manifest keeps the occupancy's, so with
    # layers written it is below the bus's last, without them it is equal
    if "layers" in man:
        assert 0 < int(man["map_revision"]) <= max(rev_seen), "the saved map revision %s, the bus's last %d" % (man["map_revision"], max(rev_seen))
    else:
        assert int(man["map_revision"]) == max(rev_seen), "the saved map revision %s, the bus's last %d" % (man["map_revision"], max(rev_seen))
    for old in revs[:-1]:
        assert read_manifest(map_dir / ("rev-%09d" % old) / "manifest")["clean"] == "0"
    assert "map_save_failures = 0" in log and ("stations = %d" % expected) in log
    print("\n%s: %d stations, %d keyframes (JPEG mean %s B, ORB mean %s ms, features mean %s), saves %s (max %s ms, last %s B), http served %s"
          % (scenario, expected, len(kfs), stat(log, "keyframe_jpeg_bytes_mean"), stat(log, "keyframe_orb_ms_mean"), stat(log, "keyframe_features_mean"),
             stat(log, "map_saves"), stat(log, "map_save_ms_max"), stat(log, "map_save_bytes_last"), stat(log, "http_served")))


def test_kill_restart_new_map(tools, tmp_path, kept_run):
    kept_run.add(tmp_path)
    port = free_port()
    rng = random.Random(20261206)
    kills = sorted(rng.uniform(6.0, 50.0) for _ in range(3))
    slam_args = ("--maps-dir", str(tmp_path / "maps"), "--http-port", str(port), "--keyframe-host", "127.0.0.1")
    seen: list[dict[str, Any]] = []
    errors: list[str] = []
    tap_box: dict[str, Any] = {}

    def during(rig):
        t0 = time.monotonic()
        maps = tmp_path / "maps"
        try:
            for when in kills:
                while time.monotonic() - t0 < when:
                    time.sleep(0.05)
                tap = tap_box["tap"]
                with tap.lock:
                    announced = set()
                    for _, m in tap.stations:
                        announced |= {s.id for s in m.stations}
                    last_tiles_n = len(tap.tiles)
                    map_ids = {m.map_id for _, m in tap.tiles}
                rig.kill()
                map_dirs = [p for p in maps.iterdir() if p.is_dir()]
                assert len(map_dirs) == 1, [p.name for p in map_dirs]
                revs = revisions(map_dirs[0])
                newest = read_manifest(map_dirs[0] / ("rev-%09d" % revs[-1]) / "manifest") if revs else None
                seen.append(dict(at=when, announced=announced, revs=revs, newest=newest, tiles_before=last_tiles_n, map_ids=map_ids))
                tap.mark("restart-%d" % len(seen))
                rig.launch([*slam_args, "--continue-map"])
                # the console's way to see the old map at once: ask for it (a first publication may go out before this client's
                # subscription has reached the new process, which is how the bus is; the query is answered whenever it comes)
                p_i = tap.marks[-1][4]
                t_end = time.monotonic() + 30
                while time.monotonic() < t_end:
                    with tap.lock:
                        up = any("MAP_UNVERIFIED" in p.flags for _, p in tap.poses[p_i:])
                    if up:
                        break
                    time.sleep(0.2)
                from robo import bus as robo_bus
                got = tap.bus.request_all(robo_bus.map_tiles_key(ROBOT), pb.MapRequest(), pb.MapTiles, 5.0)
                seen[-1]["answer"] = [(m.map_id, m.revision, bool(m.full), len(m.tiles)) for m in got]
                # the loaded map's keyframes: never announced again, all of them for the asking (rover-bot#164), and only of the map it is on
                key = robo_bus.map_keyframe_key(ROBOT)
                kfs = tap.bus.request_all(key, pb.MapRequest(map_id=map_dirs[0].name), pb.Keyframe, 5.0)
                pictures = {}
                for k in kfs[:3] + kfs[-3:]:
                    with urllib.request.urlopen(k.image_url, timeout=10) as r:
                        pictures[k.id] = r.read() == (map_dirs[0] / "objects" / ("kf-%06d.jpg" % k.id)).read_bytes()
                seen[-1].update(keyframes=kfs, pictures=pictures,
                                other_map=tap.bus.request_all(key, pb.MapRequest(map_id="map-other"), pb.Keyframe, 5.0))
            while time.monotonic() - t0 < 54:
                time.sleep(0.05)
            # a start with --new-map beside the saved map: the old one must stay as it is
            time.sleep(0.2)
        except Exception as exc:  # noqa: BLE001
            errors.append(repr(exc))

    def start_with_tap(ns, endpoints):
        tap_box["tap"].start(ns, endpoints)

    tap = Tap()
    tap_box["tap"] = tap
    maps = tmp_path / "maps"
    drive: Any = None
    try:
        drive = slam_drive.run_scenario("tour_a", str(tmp_path), roverd=str(ROVERD), roverslam=str(ROVERSLAM), lib=str(CORE_LIB), jpeg_gray=True, jpeg_quality=10,
                                        service=True, on_bus_ready=start_with_tap, quiet=True, slam_conf=dict(slam_drive.TWIN_CAMERA, slam_view_keyframes="0"),
                                        slam_args=slam_args, during=during)
        time.sleep(0.8)
    finally:
        tap.close()
    assert not errors, errors
    out = drive["out"]
    rig = drive["rig"]
    assert len(seen) == 3 and rig.starts == 4

    (map_dir,) = [p for p in maps.iterdir() if p.is_dir()]
    map_id = map_dir.name
    # the logs of the restarts: what each loaded
    for n, snap in enumerate(seen, start=2):
        log = (out / ("roverslam.%d.log" % n)).read_text()
        if snap["newest"] is None:
            assert "continuing map" not in log and "no saved map could be loaded" in log, log[:600]
            continue
        m = re.search(r"continuing map (\S+): saved revision (\d+) \(map revision (\d+), (\d+) tiles, (\d+) stations, (\d+) keyframes, ([^)]+)\)", log)
        assert m, "restart %d did not continue the map:\n%s" % (n, log[:1500])
        assert m.group(1) == map_id
        assert int(m.group(2)) == snap["revs"][-1], "restart %d loaded revision %s, the newest on disk is %d" % (n, m.group(2), snap["revs"][-1])
        assert "were damaged" not in log, "a newer revision was refused: " + log[:800]
        assert int(m.group(3)) == int(snap["newest"]["map_revision"]) and int(m.group(5)) == len(snap["newest"]["stations"])
        assert "MAP_UNVERIFIED" in log
        # nothing announced before the kill is lost: the loaded stations hold every one of them (the lost work is the station in progress)
        assert snap["announced"] <= set(range(int(m.group(5)))), "stations announced %s, loaded %s" % (sorted(snap["announced"]), m.group(5))
    # the console's model: one map throughout, the old map shown at once after each restart (a full message, same id), and the pose flagged
    ids = {m.map_id for _, m in tap.tiles}
    assert ids == {map_id}, ids
    marks = {name: (t, s, k, p) for name, t, s, k, p in tap.marks}
    for n in (1, 2, 3):
        t_i, s_i, k_i, p_i = marks["restart-%d" % n]
        # messages still in flight from the killed process may arrive after the mark: the new one's are those whose revision is at
        # least the saved map's (revisions continue)
        saved_rev = int(seen[n - 1]["newest"]["map_revision"]) if seen[n - 1]["newest"] else 0
        # the new process answers a MapRequest with the saved map, whole, same id, revision at least the saved one
        ans = seen[n - 1]["answer"]
        assert ans and all(a[0] == map_id and a[2] for a in ans), "restart %d: the answer to a map query was %s" % (n, ans)
        assert max(a[1] for a in ans) >= saved_rev and sum(a[3] for a in ans) >= 1, "restart %d: the answer %s, saved revision %d" % (n, ans, saved_rev)
        # and a query on map/keyframe with every keyframe of the saved map, each at its station's pose, with the picture its URL says
        if seen[n - 1]["newest"]:
            rows = {int(r[0]): int(r[1]) for r in seen[n - 1]["newest"]["keyframes"]}
            where = {int(r[0]): (float(r[1]), float(r[2]), float(r[3])) for r in seen[n - 1]["newest"]["stations"]}
            asked = {k.id: k for k in seen[n - 1]["keyframes"]}
            assert len(asked) == len(seen[n - 1]["keyframes"]) and set(rows) <= set(asked), "restart %d: asked for the keyframes, got %s of %s" % (n, sorted(asked), sorted(rows))
            for kid, sid in rows.items():
                k = asked[kid]
                assert k.map_id == map_id and k.station_id == sid and k.capture_ns > 0 and k.image_url.endswith("/keyframes/%d.jpg" % kid), k
                assert all(abs(a - b) < 1e-4 for a, b in zip((k.pose.x_m, k.pose.y_m, k.pose.yaw_rad), where[sid])), (k, where[sid])
                assert abs(k.camera.mount_height_m - 0.267) < 1e-4 and k.camera.fx > 0, k.camera
            assert seen[n - 1]["pictures"] and all(seen[n - 1]["pictures"].values()) or not rows, seen[n - 1]["pictures"]
        assert seen[n - 1]["other_map"] == [], "restart %d: a query for another map was answered" % n
        # its own first messages, when this client's subscription was in time, say the same (not asserted: the bus may drop them)
        st_later = [m for _, m in tap.stations[s_i:] if m.map_id == map_id]
        if st_later:
            assert len(st_later[0].stations) >= len(seen[n - 1]["announced"]), "the graph after restart %d lost stations" % n
        flagged = [p for _, p in tap.poses[p_i:] if "MAP_UNVERIFIED" in p.flags]
        assert flagged, "no pose after restart %d carries MAP_UNVERIFIED" % n
        assert all(p.map_id == map_id for _, p in tap.poses[p_i:])
    # no keyframe was announced twice: what a restart loads, and what it answers, is not published
    told = [m.id for _, m in tap.keyframes]
    assert len(told) == len(set(told)), "announced twice: %s" % sorted(k for k in set(told) if told.count(k) > 1)
    assert any(len(s["keyframes"]) > 0 for s in seen), "no restart had a saved keyframe to answer with"
    # the saved map at the end: stations kept growing across the restarts (ids never reused), every revision whole
    revs = revisions(map_dir)
    final = read_manifest(map_dir / ("rev-%09d" % revs[-1]) / "manifest")
    ids_final = [int(s[0]) for s in final["stations"]]
    assert ids_final == sorted(set(ids_final)) and len(ids_final) >= 3, ids_final
    kf_final = [int(k[0]) for k in final["keyframes"]]
    assert kf_final == sorted(set(kf_final)), "a keyframe id was reused"
    for r in revs:
        read_manifest(map_dir / ("rev-%09d" % r) / "manifest")

    # --- --new-map: a fresh start beside the saved map leaves it untouched and makes another
    before = tree_digest(map_dir)
    proc = subprocess.Popen([str(ROVERSLAM), "--no-record", "--new-map", "--no-imu", "--no-bus", "--maps-dir", str(maps), "--status", "0"],
                            env=dict(os.environ, ROVER_CONF="/dev/null"), stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    try:
        time.sleep(2.0)
    finally:
        proc.terminate()
        newlog = proc.communicate(timeout=20)[0]
    assert tree_digest(map_dir) == before, "--new-map changed the saved map"
    # (--no-bus: no mapper, so no new map directory; the next start has the bus, below)
    again = tmp_path / "again"
    again.mkdir()
    tap2, drive2, _ = None, None, None
    port2 = free_port()
    tap2 = Tap()
    try:
        drive2 = slam_drive.run_scenario("tour_b", str(again), roverd=str(ROVERD), roverslam=str(ROVERSLAM), lib=str(CORE_LIB), jpeg_gray=True, jpeg_quality=10,
                                         service=True, on_bus_ready=tap2.start, quiet=True, slam_conf=dict(slam_drive.TWIN_CAMERA, slam_view_keyframes="0"),
                                         slam_args=("--maps-dir", str(maps), "--http-port", str(port2), "--keyframe-host", "127.0.0.1", "--new-map"))
        time.sleep(0.8)
    finally:
        tap2.close()
    log2 = (drive2["out"] / "roverslam.log").read_text()
    assert drive2["slam_exit"] == 0, log2[-2000:]
    assert "starting a NEW map" in log2
    dirs = sorted(p.name for p in maps.iterdir() if p.is_dir())
    assert len(dirs) == 2 and map_id in dirs, dirs
    assert tree_digest(map_dir) == before, "--new-map changed the saved map"
    new_id = [d for d in dirs if d != map_id][0]
    assert {m.map_id for _, m in tap2.tiles} == {new_id}
    assert not any("MAP_UNVERIFIED" in p.flags for _, p in tap2.poses), "a new map's pose is not unverified"
    assert len(revisions(maps / new_id)) >= 1
    print("\nkill/restart: killed at %s s; loaded revisions %s; stations at the end %d, keyframes %d; --new-map left %s as it was (%d files)" % (
        ["%.1f" % k for k in kills], [s["revs"][-1] if s["revs"] else None for s in seen], len(ids_final), len(kf_final), map_id,
        sum(1 for _ in map_dir.rglob("*"))))
