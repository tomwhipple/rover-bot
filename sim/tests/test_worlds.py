"""The twin's worlds for SLAM (sim/worlds/, rover-bot#41): each loads and each has a test that shows its point.

The sensors the worlds fake are tied to the measurements of 2026-12-04 (docs/2026-12-04-slam-measurements.md)
where there is one, and say so where it is a guess. Rendering tests look at the mast camera's frames."""
import http.client
import io
import json
import math
import os
import pathlib
import re
import statistics
import subprocess
import sys
import time
import uuid
import xml.etree.ElementTree as ET

import numpy as np
import pytest

from test_twin import PoseLog, Twin, lib, read_part  # noqa: F401  (lib is a fixture)

HERE = pathlib.Path(__file__).resolve().parent
SIM = HERE.parent
WORLDS = sorted(p.stem for p in (SIM / "worlds").glob("*.xml"))
MODELS = HERE / "models"


@pytest.fixture
def make_twin(lib, tmp_path):
    """Twins with extra command-line arguments, each with a directory (and so a pose file) of its own, so
    that several may run in one test; closed with the test."""
    made: list[Twin] = []

    def make(*extra):
        d = tmp_path / ("twin%d" % len(made))
        d.mkdir()
        t = Twin(lib, d, *extra)
        t.wait_pose()
        made.append(t)
        return t

    yield make
    for t in made:
        t.close()


def test_the_worlds_are_there():
    assert WORLDS == ["doorway", "doorway_home", "doorway_lived", "floor_clutter", "home", "kerb", "lab_2026_12_07", "lab_2026_12_07_home", "lab_2026_12_07_home_mid", "lab_2026_12_07_home_wall", "lab_2026_12_07_panel", "lab_hall_home", "patches", "patches_lived", "seam_carpets", "seam_mat", "seam_step", "softpanel", "surfaces_lived"]


def _canon(el, drop=()):
    """An element as nested (tag, sorted attributes, children), the attributes in `drop` left out."""
    return (el.tag, sorted((k, v) for k, v in el.attrib.items() if k not in drop), [_canon(c, drop) for c in el])


def test_worlds_rover_is_the_rovers():
    """sim/worlds/parts/rover.xml is rover.xml's rover and actuators, but for the mast camera's field of
    view and the caster's priority (the patches'): rover.xml itself stays as the robo-control room model reads it, so the rover is written twice and
    this keeps the copies the same."""
    a, b = ET.parse(SIM / "rover.xml").getroot(), ET.parse(SIM / "worlds" / "parts" / "rover.xml").getroot()
    body_a = a.find("worldbody/body[@name='rover']")
    body_b = b.find("worldbody/body[@name='rover']")
    assert body_a is not None and body_b is not None
    assert _canon(body_a, drop=("fovy", "priority")) == _canon(body_b, drop=("fovy", "priority"))
    cam_a, cam_b = body_a.find(".//camera[@name='mast']"), body_b.find(".//camera[@name='mast']")
    assert cam_a is not None and cam_b is not None
    assert cam_a.get("fovy") == "60" and cam_b.get("fovy") != "60"
    assert _canon(a.find("actuator")) == _canon(b.find("actuator"))
    # the materials the rover's geoms use are in the worlds' base
    base = ET.parse(SIM / "worlds" / "parts" / "base.xml").getroot()
    names = {m.get("name") for m in base.findall("asset/material")}
    used = {g.get("material") for g in body_b.iter("geom") if g.get("material")}
    assert used <= names


@pytest.mark.parametrize("world", WORLDS)
def test_world_loads(make_twin, world):
    """Each world starts, with the pose the model names, and the range answers from there."""
    twin = make_twin("--world", world)
    p = twin.wait_pose()
    start = (-2.2, 0.0, 0.0) if world.startswith("lab_") else (-2.5, 0.0, 0.0)  # the lab world's own start (its twin_start)
    assert (p["x"], p["y"], p["yaw_deg"]) == pytest.approx(start, abs=0.01)
    twin.sim_sleep(0.3)
    p = twin.pose()
    assert 20 < p["range_cm"] < 400, "the range sees the doorway's partition wall or what is in front"


def test_world_name_is_checked(lib, tmp_path):
    r = subprocess.run([sys.executable, str(SIM / "rover_twin.py"), "--lib", lib, "--world", "nowhere"],
                       capture_output=True, text=True, timeout=30)
    assert r.returncode == 2 and "doorway" in r.stderr and "home" in r.stderr


def test_mast_camera_is_the_real_ones():
    """The mast camera of every world is 648 x 486 with a focal length of 632 px (measured 2026-12-04, from
    the board's corners: 625 to 646 px depending on what is fitted, 53.3 to 54.8 degrees across)."""
    import mujoco
    for world in WORLDS:
        m = mujoco.MjModel.from_xml_path(str(SIM / "worlds" / (world + ".xml")))
        assert (m.vis.global_.offwidth, m.vis.global_.offheight) == (648, 486)
        cam = m.camera("mast")
        f_px = 0.5 * 486 / math.tan(math.radians(m.cam_fovy[cam.id]) / 2)
        hfov = 2 * math.degrees(math.atan(324 / f_px))
        assert 625 <= f_px <= 646 and 53.3 <= hfov <= 54.8, (world, f_px, hfov)


def _home_marker_params():
    """(side_m, tape_w_m) as the detector has them by default (pi/slam/home_marker.hpp, HomeMarkerParams): the outer side and the tape's width."""
    text = (SIM.parent / "pi" / "slam" / "home_marker.hpp").read_text()
    body = text[text.index("struct HomeMarkerParams {"):text.index("struct HomeMarkerResult {")]
    got = {k: re.findall(r"^\s*double %s = ([0-9.]+);" % k, body, re.M) for k in ("side_m", "tape_w_m")}
    assert all(len(v) == 1 for v in got.values()), got
    return float(got["side_m"][0]), float(got["tape_w_m"][0])


HOME_WORLDS = {"doorway_home": -2.5, "lab_2026_12_07_home": -2.2, "lab_2026_12_07_home_mid": -1.1, "lab_2026_12_07_home_wall": -2.7, "lab_hall_home": -2.2}  # the centroid's x


def test_every_home_worlds_triangle_is_the_detectors_size():
    """The tape in each world is the size the detector takes the marker for (docs/2026-12-27-find-scale.md: the worlds drew it 13 % bigger, and the finds of the
    twin's final legs closed a quarter short for it). The strips lie along the tape's centre lines; the detector's side_m is the outer edges', carried on to where
    they cross: sqrt(3) tape widths longer. Read from the XML alone: no simulator, no picture."""
    side, tape = _home_marker_params()
    line = side - math.sqrt(3) * tape
    # (without their comments: some hold "--", which MuJoCo's reader allows and ElementTree's does not)
    worlds = {p.stem: ET.fromstring(re.sub(r"<!--.*?-->", "", p.read_text(), flags=re.S)) for p in (SIM / "worlds").glob("*.xml")}
    assert {w for w, r in worlds.items() if any(g.get("material") == "home_tape" for g in r.iter("geom"))} == set(HOME_WORLDS), "a home world this test does not know"
    for world, cx in HOME_WORLDS.items():
        g = {e.get("name"): e for e in worlds[world].iter("geom") if e.get("material") == "home_tape"}
        assert sorted(map(str, g)) == ["home_tape_base", "home_tape_centre", "home_tape_side_l", "home_tape_side_r"], world
        ends: list = []
        outer: list[float] = []
        for name, e in g.items():
            (x, y, _), (half, half_w, _) = ([float(v) for v in e.get(k, "").split()] for k in ("pos", "size"))
            a = math.radians(float((e.get("euler") or "0 0 0").split()[2]))
            assert 2 * half_w == pytest.approx(tape), (world, name)
            assert half == pytest.approx((line if name != "home_tape_centre" else line * math.sqrt(3) / 2) / 2, abs=2e-4), (world, name)
            two = [np.array([x + s * half * math.cos(a), y + s * half * math.sin(a)]) for s in (1, -1)]
            if name == "home_tape_centre":
                continue
            ends += two
            outer.append(abs((x - cx) * math.sin(a) - y * math.cos(a)) + half_w)  # the strip's outer edge from the centroid
        for end in ends:  # each strip's ends meet another's, 1 / sqrt(3) of a side from the centroid
            assert sum(np.linalg.norm(end - o) < 5e-4 for o in ends) == 2, (world, end)
            assert np.linalg.norm(end - np.array([cx, 0.0])) == pytest.approx(line / math.sqrt(3), abs=5e-4), (world, end)
        for d in outer:  # the outer edges bound a triangle of the detector's side: its inscribed circle's radius is side / (2 sqrt(3))
            assert 2 * math.sqrt(3) * d == pytest.approx(side, abs=5e-4), (world, d)


@pytest.mark.parametrize("world, centroid_x", [("lab_2026_12_07_home", -2.2), ("lab_2026_12_07_home_mid", -1.1), ("lab_2026_12_07_home_wall", -2.7),
                                               ("lab_hall_home", -2.2)])
def test_the_home_triangle_is_on_the_lab_floor_at_the_start(world, centroid_x):
    """rover-bot#149: the lab world with the home marker: an equilateral triangle of 2 cm tape, 0.30 m a side at the outer edges (0.2654 m along
    the tape's centre lines, which the strips follow), its centroid at the twin's start (the first
    world; the second has room behind it and is started there with --start), its point along the start's heading, a centre line from the middle of its base
    to the point, and nothing the wheels feel."""
    import mujoco
    import numpy as np
    m = mujoco.MjModel.from_xml_path(str(SIM / "worlds" / (world + ".xml")))
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    start = np.array([centroid_x, 0.0])
    if world in ("lab_2026_12_07_home", "lab_hall_home"):
        assert np.array(m.numeric("twin_start").data[:2]) == pytest.approx(start)
    ends = []
    for name in ("home_tape_side_l", "home_tape_side_r", "home_tape_base"):
        g = m.geom(name)
        assert g.contype == 0 and g.conaffinity == 0, name  # the wheels do not feel it
        assert g.size[1] == pytest.approx(0.01) and g.size[0] == pytest.approx(0.1327) and g.size[2] < 0.001, name  # 2 cm tape, 0.2654 m long
        c, rot = d.geom_xpos[g.id], d.geom_xmat[g.id].reshape(3, 3)
        ends.append((c - rot[:, 0] * g.size[0])[:2])
        ends.append((c + rot[:, 0] * g.size[0])[:2])
    verts: list = []
    for e in ends:  # the corners: the ends that meet
        if not any(np.linalg.norm(e - v) < 0.002 for v in verts):
            verts.append(e)
    assert len(verts) == 3, verts
    assert np.linalg.norm(np.mean(verts, axis=0) - start) < 0.002  # the centroid is at the start
    for i in range(3):
        assert np.linalg.norm(verts[i] - verts[(i + 1) % 3]) == pytest.approx(0.2654, abs=0.002)
    apex = max(verts, key=lambda v: v[0])
    assert apex == pytest.approx(start + [0.1532, 0.0], abs=0.002)  # the point along +x, the heading the twin starts at
    cl = m.geom("home_tape_centre")
    c = d.geom_xpos[cl.id]
    assert cl.contype == 0 and c[0] - cl.size[0] == pytest.approx(start[0] - 0.0766, abs=0.002) and c[0] + cl.size[0] == pytest.approx(apex[0], abs=0.002)
    assert c[1] == pytest.approx(start[1], abs=0.002)
    assert 0.0 < c[2] < 0.001  # on the floor, not in it
    mat = m.material("home_tape")
    assert m.mat_rgba[mat.id][0] > 0.8 and m.mat_rgba[mat.id][1] > 0.7 and m.mat_rgba[mat.id][2] < 0.35  # pale yellow: the chroma window of the detector (docs/2026-12-10-go-home.md)


def test_the_console_lab_has_a_doorway_to_a_hallway_with_a_carpet_of_its_own():
    """lab_hall_home (the console's simulated rover, robo/robot.json): the lab with a doorway in its south wall and a hallway beyond it. A ray
    10 cm above the floor through the doorway's middle crosses the room's wall line and first meets what stands in the hallway; beside the
    doorway it meets the wall. The hallway's carpet is drawn only (the wheels feel the one floor) and is not the room's."""
    import mujoco
    m = mujoco.MjModel.from_xml_path(str(SIM / "worlds" / "lab_hall_home.xml"))
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    geomid = np.zeros(1, dtype=np.int32)
    down = np.array([0.0, -1.0, 0.0])
    dist = mujoco.mj_ray(m, d, np.array([-2.4, -1.0, 0.1]), down, None, 1, m.body("rover").id, geomid)
    assert dist > 1.0 and m.geom(int(geomid[0])).name in ("shoe_rack", "hall_wall_s"), (dist, m.geom(int(geomid[0])).name)
    dist = mujoco.mj_ray(m, d, np.array([-1.6, -1.0, 0.1]), down, None, 1, m.body("rover").id, geomid)
    assert dist == pytest.approx(0.7, abs=0.01) and m.geom(int(geomid[0])).name == "wall_s_e"
    hall = m.geom("hall_floor")
    assert hall.contype == 0 and hall.conaffinity == 0
    assert m.geom("hall_floor").matid != m.geom("floor").matid
    assert m.mat_texid[m.geom("hall_floor").matid[0]][1] != m.mat_texid[m.geom("floor").matid[0]][1]
    assert np.array(m.numeric("twin_room").data) == pytest.approx([-3.0, -1.7, 0.8, 1.5])


def fetch_frames(twin, name, n):
    """The first n parts of a camera's stream: (headers, JPEG bytes)."""
    c = http.client.HTTPConnection("127.0.0.1", twin.http_port, timeout=30)
    c.request("GET", "/%s.mjpg" % name)
    r = c.getresponse()
    out = []
    for _ in range(n):
        out.append(read_part(r))
        r.read(2)  # the CRLF after a part's body, before the next boundary
    c.close()
    return out


def corner_cells(rgb):
    """How many 16 x 16 px cells of a frame hold a corner: the smaller eigenvalue of the gradients'
    structure tensor (summed over 5 x 5 px) above a threshold (500), the Shi-Tomasi measure of what a tracker
    needs, in numpy."""
    g = rgb.astype(float).mean(axis=2)
    gy, gx = np.gradient(g)

    def box(a):
        c = np.cumsum(np.cumsum(np.pad(a, ((3, 2), (3, 2))), 0), 1)
        return c[5:, 5:] - c[:-5, 5:] - c[5:, :-5] + c[:-5, :-5]
    sxx, syy, sxy = box(gx * gx), box(gy * gy), box(gx * gy)
    lam = 0.5 * (sxx + syy) - np.sqrt(0.25 * (sxx - syy) ** 2 + sxy ** 2)
    h, w = lam.shape
    cells = lam[:h // 16 * 16, :w // 16 * 16].reshape(h // 16, 16, w // 16, 16).max(axis=(1, 3))
    return int((cells > 500).sum())


def mast_frame(lib, tmp_path, *args):
    from PIL import Image
    try:
        t = Twin(lib, tmp_path, *args, render=True)
    except RuntimeError as e:
        pytest.skip("rendering unavailable: %s" % e)
    try:
        hd, body = fetch_frames(t, "mast", 2)[-1]
        return Image.open(io.BytesIO(body)).convert("RGB"), hd
    finally:
        t.close()


def test_textures_give_a_tracker_corners(lib, tmp_path):
    """The home world's mast frame (textured floor and walls, objects with looks of their own) holds many
    more corners than the plain room's (a checker floor, flat walls) at its start pose, facing the doorway. To
    look at a frame: run `rover_twin.py --world home` and open http://127.0.0.1:<port>/mast.mjpg."""
    home, hd = mast_frame(lib, tmp_path, "--world", "home")
    plain, _ = mast_frame(lib, tmp_path, "--start", "-1", "0", "20")
    assert home.size == (648, 486) and plain.size == (640, 480)
    n_home, n_plain = corner_cells(np.asarray(home)), corner_cells(np.asarray(plain))
    print("corner cells (of %d): home world %d, plain room %d" % (30 * 40, n_home, n_plain))
    assert n_home >= 2 * n_plain and n_home >= 300


# ---- the patches

PATCH_LANES = {"carpet": -1.0, "hard": 1.0}
PATCH_RUN_S = 6.0


def lane_speed(make, lane, pwm):
    """The speed on a patch's lane at the PWM, m/s: from the pose dump, over the last 4 s of a 6 s run that
    starts at x = -2.7 and stays well clear of the partition (the range's slowing starts 0.8 m out)."""
    twin = make("--world", "patches", "--start", "-2.7", str(PATCH_LANES[lane]), "0", "--range-model", "nearest",
                "--pose-period", "0.05")
    log = PoseLog(twin)
    twin.drive_for(pwm, pwm, PATCH_RUN_S)
    poses = [p for p in log.stop() if p["left_pwm"] > 0]
    steady = [p for p in poses if p["t"] >= poses[0]["t"] + PATCH_RUN_S - 4]
    assert steady[-1]["x"] < -1.0, "clear of the partition's slowing"
    return (steady[-1]["x"] - steady[0]["x"]) / (steady[-1]["t"] - steady[0]["t"])


def test_patches_change_the_speed_for_the_same_pwm(make_twin):
    """The same PWM drives the rover faster on the hard patch than on the carpet, and the carpet's
    deadband is wider: its speed falls off faster toward a low PWM. The patches' numbers are guesses
    (sim/README.md); the unpatched floor's speed, which the hard patch matches, is the one the floor run
    gave (0.21 m/s at level 0.6)."""
    v = {(lane, pwm): lane_speed(make_twin, lane, pwm) for pwm in (100, 40) for lane in PATCH_LANES}
    print("m/s at PWM 100 / 40: carpet %.3f / %.3f, hard %.3f / %.3f" % (
        v["carpet", 100], v["carpet", 40], v["hard", 100], v["hard", 40]))
    assert v["carpet", 100] > 0.05, "the carpet does not stop it at a working PWM"
    assert v["hard", 100] > 1.4 * v["carpet", 100]
    assert 0.2 < v["hard", 100] < 0.3
    assert v["carpet", 40] > 0.005 and v["hard", 40] > 0.02
    # the deadband: the carpet's speed against the hard patch's falls with the PWM
    assert v["carpet", 40] / v["hard", 40] < 0.7 * v["carpet", 100] / v["hard", 100]


# ---- the surfaces world (rover-bot#44, #46): floors that need more than the explorer's first level, a board the sonar cannot see

def test_surfaces_stiff_deep_and_board(make_twin):
    """The stiff lane (y = -1.0) creeps at PWM 52 (level 0.35) and drives at PWM 100; the deep patch (y = +1.0, x -2.0 to -1.2) barely moves the rover
    even at PWM 110 (the straight cap, level 0.73); the low board across the middle stops the body and the sonar's range does not change."""
    def covered(y, x0, pwm, seconds):
        twin = make_twin("--world", "surfaces_lived", "--start", str(x0), str(y), "0", "--range-model", "nearest", "--pose-period", "0.05")
        log = PoseLog(twin)
        twin.drive_for(pwm, pwm, seconds)
        poses = [p for p in log.stop() if p["left_pwm"] > 0]
        return poses[-1]["x"] - poses[0]["x"]

    low, high = covered(-1.0, -2.6, 52, 3.0), covered(-1.0, -2.6, 100, 3.0)
    deep = covered(1.0, -1.9, 110, 3.0)
    print("stiff lane at PWM 52 / 100 over 3 s: %.3f / %.3f m; deep patch at PWM 110: %.3f m" % (low, high, deep))
    assert low < 0.07 and high > 0.15 and high > 3 * low
    assert deep < 0.07
    twin = make_twin("--world", "surfaces_lived", "--start", "-2.5", "0", "0", "--range-model", "nearest", "--pose-period", "0.05")
    log = PoseLog(twin)

    def stalled():
        ps = log.poses
        return len(ps) > 25 and ps[-1]["x"] > -2.0 and abs(ps[-1]["x"] - ps[-11]["x"]) < 0.001

    assert twin.drive_for(100, 100, 40, until=stalled), "the rover did not stop at the board"
    poses = log.stop()
    assert -1.70 < poses[-1]["x"] < -1.60, "the wheels stop at the board's near face (x = -1.60) less their radius"
    assert min(p["range_cm"] for p in poses[-20:]) > 100, "the sonar reads the far wall, not the board at the wheels"


# ---- the doorway

DOOR_X_M = -0.05  # the partition's near face


def test_doorway_is_passable_but_reads_closed_to_the_cone(make_twin):
    """Driven straight at the doorway (0.32 m wide, the body 0.20 m), the rover goes through into room B;
    the range reads the partition until the rover is within about 0.2 m of it, as the posts of
    test_wide_beam_reads_a_gap_as_blocked_until_close do, and then the room behind: the sensor's cone,
    38 degrees to its widest side, does not fit the doorway from any farther."""
    twin = make_twin("--world", "doorway", "--range-model", "nearest", "--pose-period", "0.05")
    log = PoseLog(twin)
    assert twin.drive_for(80, 80, 40, until=lambda: twin.pose()["x"] > 0.6), "the rover did not get through"
    poses = log.stop()
    p = poses[-1]
    assert abs(p["y"]) < 0.1 and abs(p["yaw_deg"]) < 10, "through the doorway, not along its frame"
    reads = [(DOOR_X_M - (q["x"] + 0.135), q["range_cm"] / 100.0) for q in poses if q["x"] + 0.135 < DOOR_X_M]
    far = [(d, r) for d, r in reads if d > 0.3]
    assert far and all(abs(r - d) < 0.1 for d, r in far), "from 0.3 m out and more the doorway reads as the partition"
    # The cone clears the doorway at about 0.1 m; under load the reading there can trail the pose by a sample
    # (0.009 m at this speed), so the open side is checked from 0.08 m.
    close = [(d, r) for d, r in reads if d < 0.08]
    assert close and all(r > d + 0.5 for d, r in close), "within 0.08 m it reads as the room behind"
    print("doorway: through to x=%.2f, y=%.2f; reads closed from %.2f m out, open inside %.2f m" % (
        p["x"], p["y"], max(d for d, r in reads if abs(r - d) < 0.1), max(d for d, r in reads if r > d + 0.5)))


# ---- below the sonar

def test_cable_is_crossed_and_the_range_never_sees_it(make_twin):
    """The rover drives over a cable lying across its lane (floor_clutter): it crosses, and the range
    reading is the empty room's while it does."""
    twin = make_twin("--world", "floor_clutter", "--start", "0.8", "-1.2", "0", "--range-model", "nearest",
                     "--pose-period", "0.05")
    log = PoseLog(twin)
    # (until the pose LOG has passed it, not the pose file: the log's thread reads the file a few ms behind the test's
    # thread, and stopping the drive at the file's x left the log's last dump short of 1.9 on a busy host: rover-bot#77)
    assert twin.drive_for(100, 100, 30, until=lambda: bool(log.poses) and log.poses[-1]["x"] > 1.9), "the cable did not stop it"
    poses = log.stop()
    assert poses[-1]["x"] > 1.9
    # what the empty room gives the cone from the lane (y = -1.2, the south wall 0.8 m to the right): the
    # south wall along the cone's right-hand ray (22 degrees right of the heading: 2.14 m) or the east wall
    # ahead (x = 3.5), whichever is nearer; the cable is not in it
    during = [p for p in poses if 1.2 <= p["x"] <= 1.8]
    assert len(during) > 5
    for p in during:
        expect = min(0.8 / math.sin(math.radians(22 - p["yaw_deg"])), 3.5 - (p["x"] + 0.135)) * 100
        assert abs(p["range_cm"] - expect) <= 4, (p["x"], p["range_cm"], expect)
    near = [p["range_cm"] for p in during]
    print("cable: crossed x = 1.5, the range followed the empty room's, %d to %d cm across 1.2 to 1.8 m" % (min(near), max(near)))


def test_board_edge_stops_the_body_unseen(make_twin):
    """The board's edge of floor_clutter, 3 cm high across the lane at y = 0.6: the body stops at it and
    the range reading does not change (the kerb of test_low_kerb_stops_the_body_unseen, in the world)."""
    twin = make_twin("--world", "floor_clutter", "--start", "1.0", "0.6", "0", "--range-model", "nearest",
                     "--pose-period", "0.05")
    log = PoseLog(twin)

    def stalled():
        ps = log.poses
        return len(ps) > 25 and ps[-1]["x"] > 1.5 and abs(ps[-1]["x"] - ps[-11]["x"]) < 0.001

    assert twin.drive_for(100, 100, 30, until=stalled), "the rover did not stop at the board"
    twin.drive_for(100, 100, 1.0)
    poses = log.stop()
    assert 2.05 < poses[-1]["x"] < 2.24, "the wheels stop at the board's face (x = 2.26) less their radius"
    assert max(p["range_cm"] for p in poses[-20:]) - min(p["range_cm"] for p in poses[-20:]) <= 1


def test_furniture_legs_are_seen_by_the_sonar(make_twin):
    """A table leg (4 cm square) stands where the cone sees it: the reading is the leg's face."""
    twin = make_twin("--world", "doorway", "--start", "-2.6", "1.62", "0", "--range-model", "nearest")
    twin.sim_sleep(0.5)
    r = twin.pose()["range_cm"]
    # the sensor at x = -2.465, the leg's near face at x = -2.02
    assert abs(r - 44.5) <= 2, r


# ---- the echo model

def test_two_objects_flip_the_reading(make_twin):
    """Two objects in the cone: the nearest-hit model reads the near one all the time; the echo model
    answers with one object per reading and flips between the two with nothing moving, as the real
    sensor did (181-183 and 245-247 cm in the 2026-12-04 session; the distances here, 179 and 243 cm, are
    chosen near those, and how often each answers is a guess)."""
    model = str(MODELS / "two_objects.xml")
    counts = {}
    for rm in ("nearest", "echo"):
        twin = make_twin("--model", model, "--range-model", rm, "--pose-period", "0.06")
        log = PoseLog(twin)
        twin.sim_sleep(7)
        reads = [p["range_cm"] for p in log.stop()]
        counts[rm] = {v: reads.count(v) for v in sorted(set(reads))}
        assert len(reads) > 80
    print("nearest %s, echo %s" % (counts["nearest"], counts["echo"]))
    assert list(counts["nearest"]) == [179]
    assert sorted(counts["echo"]) == [179, 243], "only the two objects answer"
    share = counts["echo"][243] / sum(counts["echo"].values())
    assert 0.15 < share < 0.85, "each answers a good part of the time"


def test_worlds_default_to_the_echo_model_and_plain_runs_to_nearest(make_twin):
    """A world says it is measured so: the doorway world's twin_range_echo. rover.xml's room keeps the
    nearest hit: its tests, and robo-control's, read the range as before."""
    import mujoco
    for world in WORLDS:
        m = mujoco.MjModel.from_xml_path(str(SIM / "worlds" / (world + ".xml")))
        i = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_NUMERIC, "twin_range_echo")
        assert i >= 0 and m.numeric_data[m.numeric_adr[i]] == 1, world
    m = mujoco.MjModel.from_xml_path(str(SIM / "rover.xml"))
    assert mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_NUMERIC, "twin_range_echo") < 0


# ---- the twin's pose on the bus

def free_port():
    sys.path.insert(0, str(SIM))
    import ports
    return ports.reserve_port()


def test_true_pose_on_the_bus(lib, tmp_path):
    """--bus-pose publishes the twin's true pose as a LabPose on <ROBO_NS>/lab/pose/<robot>, the shape the
    lab cameras' tag service uses; each message's pose is the pose dump's at the same sim time."""
    import zenoh
    import robo_v1_pb2 as pb
    ns = "t" + uuid.uuid4().hex[:12]
    port = free_port()
    env = {"ROBO_NS": ns, "ROBO_ZENOH_MODE": "peer", "ROBO_ZENOH_SCOUTING": "0",
           "ROBO_ZENOH_LISTEN": "tcp/127.0.0.1:%d" % port}
    twin = Twin(lib, tmp_path, "--world", "doorway", "--bus-pose", "rover", "--pose-period", "0.05", env=env)
    cfg = zenoh.Config()
    cfg.insert_json5("mode", '"peer"')
    cfg.insert_json5("connect/endpoints", json.dumps(["tcp/127.0.0.1:%d" % port]))
    cfg.insert_json5("scouting/multicast/enabled", "false")
    cfg.insert_json5("scouting/gossip/enabled", "false")
    session = zenoh.open(cfg)
    got = []
    keys = []

    def on_sample(sample):
        m = pb.LabPose()
        m.ParseFromString(sample.payload.to_bytes())
        keys.append(str(sample.key_expr))
        got.append(m)

    sub = session.declare_subscriber("%s/lab/pose/**" % ns, on_sample)
    try:
        log = PoseLog(twin)
        twin.drive_for(80, 80, 3.0)
        poses = log.stop()
    finally:
        sub.undeclare()
        session.close()
        twin.close()
    assert len(got) > 20 and set(keys) == {"%s/lab/pose/rover" % ns}
    by_t = {round(p["t"] * 1e9): p for p in poses}
    matched = 0
    for m in got:
        p = by_t.get(m.header.sim_time_ns)
        if p is None:
            continue
        matched += 1
        assert (m.x_m, m.y_m, m.yaw_deg) == pytest.approx((p["x"], p["y"], p["yaw_deg"]), abs=1e-6)
        assert m.robot_id == "rover" and m.camera == "twin" and m.calibrated and not m.ambiguous
        assert abs(m.qw ** 2 + m.qx ** 2 + m.qy ** 2 + m.qz ** 2 - 1) < 1e-6
        assert abs(m.qz - math.sin(math.radians(m.yaw_deg) / 2)) < 0.02
        assert abs(m.header.source_time_ns - time.time_ns()) < 60e9
    assert matched > 20
    seqs = [m.header.seq for m in got]
    assert seqs == sorted(seqs) and seqs[0] >= 1
    assert got[-1].x_m > got[0].x_m + 0.1, "the pose follows the rover"


def test_bus_pose_refuses_the_labs_namespace(lib, tmp_path):
    """Never the default namespace: simulations do not reach the lab's bus."""
    env = {k: v for k, v in os.environ.items() if k != "ROBO_NS"}
    r = subprocess.run([sys.executable, str(SIM / "rover_twin.py"), "--lib", lib, "--bus-pose", "rover"],
                       capture_output=True, text=True, timeout=30, env=env)
    assert r.returncode == 2 and "ROBO_NS" in r.stderr


# ---- noise

def test_pan_noise_is_off_by_default_and_wanders_when_asked(make_twin):
    """The pan holds its commanded angle by default; with --pan-noise 1 it wanders about it (about 1 degree
    rms: the real head followed the reported pan within 0.7 degrees, 2026-12-04) while the firmware keeps
    reporting the command."""
    rms = {}
    for noise in ("0", "1"):
        twin = make_twin("--pan-noise", noise, "--pose-period", "0.05", "--seed", "3")
        log = PoseLog(twin)
        twin.sim_sleep(8)
        poses = log.stop()
        assert all(p["pan_cmd"] == 0 for p in poses)
        rms[noise] = statistics.pstdev(p["pan_deg"] for p in poses)
    print("pan wander rms: off %.3f deg, --pan-noise 1: %.3f deg" % (rms["0"], rms["1"]))
    assert rms["0"] < 0.05 and 0.3 < rms["1"] < 3.0


def test_frame_jitter_is_off_by_default_and_spreads_the_capture_times(lib, tmp_path):
    """Frame capture times are spaced evenly by default and with --frame-jitter-ms 25 they spread by about 25 ms.

    The times are simulated: the truth log's sim_t, one row per mast frame the twin renders, not the frames' wall-clock
    stamps as they arrive (rover-bot#77). On a busy machine the stream skips frames a slow reader has not taken, which
    gave the wall-clock gaps of two periods with the jitter off. The spread is the median absolute deviation of the gaps
    (times 1.4826, the sigma of a normal), so that a frame the encoder could not take (its queue full: a gap of two
    periods, the host's doing and not the jitter's) does not count as spread."""
    spread = {}
    for jitter in ("0", "25"):
        d = tmp_path / ("jitter-" + jitter)
        d.mkdir()
        log = d / "truth.csv"
        try:
            t = Twin(lib, d, "--world", "doorway", "--frame-jitter-ms", jitter, "--truth-log", str(log), render=True)
        except RuntimeError as e:
            pytest.skip("rendering unavailable: %s" % e)
        try:
            fetch_frames(t, "mast", 90)  # the twin renders while a client reads the stream
        finally:
            t.close()
        rows = [ln.split(",") for ln in log.read_text().splitlines()[1:]]
        sim_t = [float(r[1]) for r in rows if len(r) == 8][5:]
        assert len(sim_t) >= 80, "only %d frames rendered" % len(sim_t)
        gaps = np.diff(sim_t) * 1000.0
        median = float(np.median(gaps))
        spread[jitter] = 1.4826 * float(np.median(np.abs(gaps - median)))
        if jitter == "0":
            assert abs(median - 1000.0 / 15) < 5, "the frames are not 15 per simulated second: %s" % gaps
    print("frame spacing sigma (simulated time): off %.1f ms, 25 ms jitter %.1f ms" % (spread["0"], spread["25"]))
    assert spread["0"] < 3 and 12 < spread["25"] < 45
