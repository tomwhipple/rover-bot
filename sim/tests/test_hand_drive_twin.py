"""Mapping while a person drives, on the simulated twin (rover-bot#46, docs/2026-12-10-mapping-while-driven.md).

The chain is the rover's own (sim/slam_drive.py): the twin, `roverd --simulated`, `roverslam` as the unit runs it (a maps directory, the keyframes' HTTP
endpoint, a directory for the recordings of runs) and a scripted PERSON: a controller with ROLE_HUMAN that takes control through roverd's normal control
path and sends Intents, as the console does. No exploring run is started. The scenario `hand_drive`: a slow drive, a stop with the head panned 40
degrees, a turn, another leg, a stop with a wide sweep of the head.

  test_hand_drive_maps   with no run: the map grows along the path (tiles and cells), view keyframes are announced with the sentinel station id and their
                         JPEGs are served and are the camera's frames; the stop with the wide sweep makes a station as ever; the status says
                         "mapping (driven by hand)" with counts; the hand drive is recorded like a run (run.txt: started_by hand drive); the saved
                         map lists the views and every keyframe has its files.

Real time and rendered (CPU EGL); in the pytest-xdist group of the other live twin tests.
"""
import math
import pathlib
import sys
import time

import pytest

import robo_v1_pb2 as pb

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE.parent))
from keep_failed import kept_run  # noqa: E402,F401
import slam_drive  # noqa: E402
from test_stations_bus import (CORE_LIB, ROBOT, ROVERD, ROVERSLAM, Tap, free_port, read_keyframe_object, read_manifest, read_recording_frames,  # noqa: E402,F401
                               revisions, tools)  # noqa: F401  (tools is the module's fixture)

pytestmark = pytest.mark.xdist_group("slam_live")

VIEW_STATION = 0xFFFFFFFF


class HandTap(Tap):
    def start(self, ns, endpoints, listen=None):
        super().start(ns, endpoints, listen)
        from robo import bus as robo_bus
        self.statuses = []
        assert self.bus is not None
        self.bus.subscribe(robo_bus.map_status_key(ROBOT), self._on_status)

    def _on_status(self, key, msg):
        with self.lock:
            self.statuses.append((time.time_ns(), msg))

    def settle(self, deadline_s=60):
        """Keeps roverslam up after the script's last step (the stop with the wide sweep) until the stop's station has been announced and every
        keyframe announced so far has been fetched from roverslam's HTTP endpoint (rover-bot#183: on a loaded machine roverslam was stopped 1.3 s
        after the script's last step, whatever it had then made: "the swept stop made 0 stations"). At the deadline it returns and the test's
        own assertions say what is missing."""
        def done():
            with self.lock:
                return bool(self.stations) and all(m.id in self.fetched for _, m in self.keyframes)
        end = time.monotonic() + deadline_s
        while time.monotonic() < end:
            if done():
                time.sleep(0.5)       # a keyframe or station still on its way would show now
                if done():
                    return
            time.sleep(0.05)


def test_hand_drive_maps(tools, tmp_path, kept_run):  # noqa: F811
    kept_run.add(tmp_path)
    port = free_port()
    runs = tmp_path / "runs"
    maps = tmp_path / "maps"
    tap = HandTap()
    drive = None
    try:
        conf = dict(slam_drive.TWIN_CAMERA, slam_record_dir=str(runs), slam_view_gap_ms="1000")
        drive = slam_drive.run_scenario("hand_drive", str(tmp_path), roverd=str(ROVERD), roverslam=str(ROVERSLAM), lib=str(CORE_LIB), jpeg_gray=True,
                                        jpeg_quality=10, service=True, run_recordings=True, on_bus_ready=tap.start, bus_listen=True, quiet=True, slam_conf=conf,
                                        before_stop=tap.settle,
                                        slam_args=("--maps-dir", str(maps), "--http-port", str(port), "--keyframe-host", "127.0.0.1"))
        time.sleep(0.8)
    finally:
        tap.close()
    out = drive["out"]
    log = (out / "roverslam.log").read_text()
    assert drive["slam_exit"] == 0, log[-3000:]

    # no run was ever on
    assert all(s.explore_state != pb.EXPLORE_EXPLORING for _, s in tap.statuses), "a run was on"

    # --- the map grew along the path while the person drove
    assert tap.tiles, "no tiles"
    first, last = tap.tiles[0][1], tap.tiles[-1][1]
    assert last.revision > first.revision + 10, "the map did not change while the person drove (%d to %d)" % (first.revision, last.revision)
    xs = [m.map_pose.x_m for _, m in tap.poses]
    ys = [m.map_pose.y_m for _, m in tap.poses]
    path = sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(zip(xs, ys), zip(xs[1:], ys[1:])))
    assert path > 0.4, "the rover hardly moved (%.2f m): the test did not drive" % path
    model = tap.model
    assert model.has_data and len(model.tile_keys()) >= 1
    assert any(float((cells != cells.flat[0]).sum()) > 20 for _, cells in model.tiles.values()), "no cell of any tile was drawn"

    # --- view keyframes: announced exactly as a station's are, with the sentinel station id
    kfs = {m.id: m for _, m in tap.keyframes}
    views = [k for k in kfs.values() if k.station_id == VIEW_STATION]
    station_kfs = [k for k in kfs.values() if k.station_id != VIEW_STATION]
    assert len(tap.keyframes) == len(kfs), "a keyframe was announced twice"
    assert len(views) >= 2, "only %d view keyframes (log tail: %s)" % (len(views), log[-1500:])
    for k in views:
        assert k.image_url == "http://127.0.0.1:%d/keyframes/%d.jpg" % (port, k.id)
        assert k.camera.fx > 0 and k.camera.width > 0 and k.capture_ns > 0 and k.map_revision > 0
        assert abs(k.pan_rad) < math.radians(75)
    assert any(abs(math.degrees(k.pan_rad)) > 20 for k in views), "no view at the panned head's angle"
    # the stop with the wide sweep made a station and its keyframes, as always, with no run on
    assert len(model.stations) >= 1 and len(station_kfs) >= 3, "the swept stop made %d stations, %d keyframes" % (len(model.stations), len(station_kfs))
    assert all(s.keyframe_ids for s in model.stations.values())
    # ids rise, are never reused, and the stations' keyframes are not the views'
    assert sorted(kfs) == list(range(len(kfs)))
    assert not any(k in kfs and kfs[k].station_id == VIEW_STATION for s in model.stations.values() for k in s.keyframe_ids)

    # --- the JPEGs are the camera's frames
    frames = read_recording_frames_of(out, runs)
    map_id = tap.keyframes[0][1].map_id
    map_dir = maps / map_id
    assert len(tap.fetched) == len(kfs), "fetched %d of %d" % (len(tap.fetched), len(kfs))
    for kid, (data, ctype) in sorted(tap.fetched.items()):
        assert isinstance(data, bytes), "keyframe %d: %s" % (kid, data)
        assert ctype == "image/jpeg" and data[:2] == b"\xff\xd8"
        meta = read_keyframe_object(map_dir / "objects" / ("kf-%06d.rvkf" % kid))
        assert meta["id"] == kid and meta["station"] == kfs[kid].station_id
        if frames is not None:
            assert frames.get(meta["boot_ns"]) == data, "keyframe %d is not the camera's frame" % kid
        assert (map_dir / "objects" / ("kf-%06d.jpg" % kid)).read_bytes() == data

    # --- the status says so
    texts = [s.end_text for _, s in tap.statuses if "driven by hand" in s.end_text]
    assert texts, "no MapStatus said it was mapping by hand; texts: %s" % sorted({s.end_text for _, s in tap.statuses})
    assert any("keyframes" in t and "tiles" in t for t in texts), texts
    assert "mapping (driven by hand)" in log

    # --- the saved map lists the views, and the last revision is the clean shutdown's
    revs = revisions(map_dir)
    assert revs
    man = read_manifest(map_dir / ("rev-%09d" % revs[-1]) / "manifest")
    assert len(man["keyframes"]) == len(kfs), "the manifest lists %d keyframes of %d announced" % (len(man["keyframes"]), len(kfs))
    assert sum(1 for k in man["keyframes"] if int(k[1]) == VIEW_STATION) == len(views)

    # --- the hand drive was recorded like a run
    dirs = sorted(p for p in runs.glob("*") if p.is_dir())
    assert dirs, "no recording of the hand drive in %s" % runs
    meta = dict(line.split("=", 1) for line in (dirs[-1] / "run.txt").read_text().splitlines() if "=" in line)
    assert meta["started_by"] == "hand drive (no run)" and meta["state"] == "ended", meta
    assert (dirs[-1] / "frames.bin").stat().st_size > 0 and (dirs[-1] / "events.bin").stat().st_size > 0
    assert (dirs[-1] / "odom.csv").exists()
    print("\nhand_drive: path %.2f m, %d view keyframes, %d stations, %d station keyframes, map revision %d -> %d, %d recordings"
          % (path, len(views), len(model.stations), len(station_kfs), first.revision, last.revision, len(dirs)))


def read_recording_frames_of(out, runs):
    """The frames of the hand drive's recording (the newest run directory), by sensor time; None when it is not readable."""
    dirs = sorted(p for p in runs.glob("*") if p.is_dir())
    if not dirs or not (dirs[-1] / "frames.idx").exists():
        return None
    return read_recording_frames(dirs[-1])
