#!/usr/bin/env python3
"""The rover explores a room by itself on the simulated twin, and how well it did (rover-bot#46).

The chain is the rover's own, each part the real program (sim/slam_drive.py): the twin (rover_twin.py), `roverd
--simulated`, and `roverslam --explore`, which takes control of roverd as an agent and drives (pi/slam/explorer.hpp).
Nothing here sends a motion command. This script only watches: it subscribes to State, ControlState, Events and the
map, may play a second controller (a person taking control, an agent asking for it, a Stop) at a stated moment, and
scores the run against the twin's truth log and the world's shapes (sim/world_walls.py).

    explore_run.py NAME OUTDIR --world W --start X Y YAW [options]      one run, in real time
    explore_run.py --list                                               the named runs

What is scored (the room is room A of the doorway worlds: x -3 to -0.05, y -2 to 2 in the world's frame):
  floor        the 5 cm cells of the room whose centre is not inside a shape the sonar can hit
  reach        those that the body's centre can be in (0.10 m from every shape) and that connect to the start
  coverage     the share of `reach` cells that the map has as free (log-odds at or below -8), at the end and over time;
               "floor_cov" is the same over `floor`
  false free   free map cells whose true place is inside a shape or outside the room, as a share of the free cells
  contact      a true pose closer than 5 mm to a shape's surface for the body's radius (0.10 m), with the true speed there
               (the truth log has the pose at every camera frame, 15 a second)
The map is in the frame the rover started in: the world is turned into it with the true start pose.
Times are the twin's simulated seconds (truth.csv's sim_t), so a loaded machine changes the run, not what it is
held to.

Needs the repo's Python (mujoco, zenoh, PIL, protobuf's robo_v1_pb2 and robo-control on PYTHONPATH) and roverd,
roverslam (built with OpenCV) and the firmware library built.
"""
import argparse
import csv
import json
import math
import os
import pathlib
import re
import signal
import socket
import subprocess
import sys
import threading
import time
import uuid
from typing import Tuple

import numpy as np

HERE = pathlib.Path(__file__).resolve().parent
REPO = HERE.parent
sys.path.insert(0, str(HERE))
import ports  # noqa: E402
import slam_drive  # noqa: E402

BODY_R = 0.10
CELL = 0.05
ROOM_A = (-3.0, -2.0, -0.05, 2.0)        # the doorway worlds' room A, world frame: x0, y0, x1, y1
FREE_AT = -8                              # the map's own "free" (MapConfig::free_at)
OCC_AT = 24
CONTACT_M = 0.005
ROBOT = "rover"

# Starts in room A: x, y, yaw (a multiple of 90 degrees, so that the room is a box in the start frame).
STARTS = {
    "east": (-2.5, 0.0, 0.0),        # the doorway worlds' own start: facing the partition
    "south_east": (-1.0, -1.2, 90.0),  # facing north, on the carpet patch of the patches world
    "north_west": (-0.9, 0.9, 180.0),  # facing west, on the hard patch of the patches world
}


LAB_START = (-2.2, 0.0, 0.0)  # the lab world's own start: 3.0 m from the east wall, facing it
# The twin's settings of the lab rehearsal (each is a rover_twin.py option; the table is in docs/2026-12-07-lab-rehearsal.md)
REHEARSAL_TWIN = ("--wheels", "carpet-2026-12-07-pivot","--sonar-faults", "floor-2026-12-07", "--floor-preset", "plain-carpet-2026-12-07",
                  "--gyro-gaps", "new-bus", "--gyro-vibration")


def with_camera_shake(twin_extra, asked, mount=None):
    """The twin's arguments with the camera's shake as asked: True on, False off, None the mount's default (slam_drive.REHEARSAL_SHAKE_MOUNTS). The camera
    shakes with the vibration its gyro reports, so there is none to ask for without --gyro-vibration (ValueError)."""
    twin_extra = tuple(twin_extra)
    vibrates = "--gyro-vibration" in twin_extra
    if asked is None:
        if mount not in slam_drive.REHEARSAL_SHAKE_MOUNTS or not vibrates:
            return twin_extra
    elif asked and not vibrates:
        raise ValueError("--camera-shake needs the twin's --gyro-vibration (a rehearsal's run has it): the camera shakes as its gyro says")
    still = tuple(a for a in twin_extra if a != "--camera-shake")
    return still if asked is False else still + ("--camera-shake",)


def twin_record(twin_cmd, twin_extra):
    """What result.json says of the twin: its extra arguments, and whether the camera really shook (the switch does nothing without a vibrating gyro)."""
    return dict(camera_shake=all(a in twin_cmd for a in ("--camera-shake", "--gyro-vibration", "--sim-sensors")), twin_extra=list(twin_extra))


def to_start_frame(start, x, y):
    """World (x, y) in the frame whose origin is the start pose and whose x axis is its heading."""
    sx, sy, yaw = start[0], start[1], math.radians(start[2])
    c, s = math.cos(-yaw), math.sin(-yaw)
    dx, dy = x - sx, y - sy
    return c * dx - s * dy, s * dx + c * dy


def from_start_frame(start, x, y):
    sx, sy, yaw = start[0], start[1], math.radians(start[2])
    c, s = math.cos(yaw), math.sin(yaw)
    return sx + c * x - s * y, sy + s * x + c * y


ROOM: Tuple[float, ...] = ROOM_A  # the room being scored: room A, or the world's own (a numeric twin_room in its model: x0 y0 x1 y1), set by use_world_room()


def use_world_room(world):
    """Scores against the room the world names (its numeric `twin_room`), room A of the doorway worlds when it names none."""
    global ROOM
    import mujoco
    model = mujoco.MjModel.from_xml_path(str(HERE / "worlds" / (world + ".xml")))
    i = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_NUMERIC, "twin_room")
    ROOM = tuple(float(v) for v in model.numeric_data[model.numeric_adr[i]:model.numeric_adr[i] + 4]) if i >= 0 else ROOM_A
    return ROOM


def box_in_start_frame(start, room=None, pad=0.1):
    """The room, padded, as the --explore-box of a start whose yaw is a multiple of 90 degrees."""
    x0, y0, x1, y1 = room or ROOM
    pts = [to_start_frame(start, x, y) for x, y in ((x0 - pad, y0 - pad), (x1 + pad, y0 - pad), (x1 + pad, y1 + pad), (x0 - pad, y1 + pad))]
    return (min(p[0] for p in pts), min(p[1] for p in pts), max(p[0] for p in pts), max(p[1] for p in pts))


# ---------------------------------------------------------------- the world's shapes and the scoring

def world_shapes(world):
    import mujoco
    import world_walls
    model = mujoco.MjModel.from_xml_path(str(HERE / "worlds" / (world + ".xml")))
    shapes = []
    for line in world_walls.shapes(model):
        t = line.split()
        shapes.append((t[0],) + tuple(float(v) for v in t[1:]))
    return shapes


def world_shape_names(world):
    """The geoms' names, in the order of world_shapes (for saying what a contact was with)."""
    import mujoco
    import world_walls
    model = mujoco.MjModel.from_xml_path(str(HERE / "worlds" / (world + ".xml")))
    return [name for name, _line in world_walls.shapes_named(model)]


def kerb_box(world):
    """The kerb of the kerb world (3 cm high, below the sonar, so not one of the shapes): cx, cy, hx, hy."""
    if world.startswith("surfaces"):
        return (-1.57, 0.0, 0.03, 0.45)
    return (-1.57, 0.0, 0.03, 0.8) if world == "kerb" else None


def sdf_shapes(shapes, x, y):
    """Signed distance from (x, y) to the nearest shape's surface (arrays of points allowed)."""
    best = np.full(np.shape(x), 1e9)
    for s in shapes:
        if s[0] == "box":
            _, cx, cy, hx, hy = s
            dx, dy = np.abs(x - cx) - hx, np.abs(y - cy) - hy
            d = np.hypot(np.maximum(dx, 0), np.maximum(dy, 0)) + np.minimum(np.maximum(dx, dy), 0)
        else:
            _, cx, cy, r = s
            d = np.hypot(x - cx, y - cy) - r
        best = np.minimum(best, d)
    return best


def floor_masks(shapes, start, room=None):
    """(xs, ys, floor, reach): cell centres of the room in the world frame and the two masks (see the module doc)."""
    x0, y0, x1, y1 = room or ROOM
    nx, ny = int(round((x1 - x0) / CELL)), int(round((y1 - y0) / CELL))
    xs = x0 + (np.arange(nx) + 0.5) * CELL
    ys = y0 + (np.arange(ny) + 0.5) * CELL
    gx, gy = np.meshgrid(xs, ys, indexing="ij")
    d = sdf_shapes(shapes, gx, gy)
    floor = d > 0.0
    can = d >= BODY_R
    # connected to the start (8 neighbours)
    reach = np.zeros_like(can)
    si, sj = int((start[0] - x0) / CELL), int((start[1] - y0) / CELL)
    stack = [(si, sj)] if can[si, sj] else []
    while stack:
        i, j = stack.pop()
        if reach[i, j]:
            continue
        reach[i, j] = True
        for di in (-1, 0, 1):
            for dj in (-1, 0, 1):
                a, b = i + di, j + dj
                if 0 <= a < nx and 0 <= b < ny and can[a, b] and not reach[a, b]:
                    stack.append((a, b))
    return gx, gy, floor, reach


def map_lookup(cells_by_tile, mx, my):
    """The map's log-odds at points (arrays) in the map frame; 0 where no tile exists."""
    cx = np.floor(mx / CELL).astype(int)
    cy = np.floor(my / CELL).astype(int)
    out = np.zeros(cx.shape, dtype=np.int16)
    tx, ty = cx // 64, cy // 64
    for key in set(zip(tx.ravel().tolist(), ty.ravel().tolist())):
        tile = cells_by_tile.get(key)
        if tile is None:
            continue
        m = (tx == key[0]) & (ty == key[1])
        out[m] = tile[(cy[m] % 64), (cx[m] % 64)]
    return out


def score_map(cells_by_tile, shapes, start, masks):
    gx, gy, floor, reach = masks
    mx, my = to_start_frame(start, gx, gy)
    v = map_lookup(cells_by_tile, mx, my)
    free = v <= FREE_AT
    cov = float(free[reach].mean()) if reach.any() else float("nan")
    fcov = float(free[floor].mean()) if floor.any() else float("nan")
    known = float((np.abs(v[reach]) >= 5).mean()) if reach.any() else float("nan")
    return dict(coverage=cov, floor_cov=fcov, known=known)


def false_free(cells_by_tile, shapes, start, room=None):
    """Free map cells whose true place is inside a shape or outside the room."""
    room = room or ROOM
    n_free = n_bad = 0
    for (tx, ty), tile in cells_by_tile.items():
        iy, ix = np.nonzero(tile <= FREE_AT)
        if len(ix) == 0:
            continue
        mx = (tx * 64 + ix + 0.5) * CELL
        my = (ty * 64 + iy + 0.5) * CELL
        wx, wy = from_start_frame(start, mx, my)
        inside = (wx >= room[0]) & (wx <= room[2]) & (wy >= room[1]) & (wy <= room[3])
        bad = ~inside | (sdf_shapes(shapes, wx, wy) <= 0.0)
        n_free += len(ix)
        n_bad += int(bad.sum())
    return n_bad, n_free


def read_truth(path):
    rows = list(csv.DictReader(open(path)))
    t = np.array([int(r["boot_ns"]) for r in rows], dtype=np.int64)
    sim = np.array([float(r["sim_t"]) for r in rows])
    x = np.array([float(r["x"]) for r in rows])
    y = np.array([float(r["y"]) for r in rows])
    yaw = np.array([float(r["yaw"]) for r in rows])
    lp = np.array([int(r["left_pwm"]) for r in rows])
    rp = np.array([int(r["right_pwm"]) for r in rows])
    return dict(boot=t, sim=sim, x=x, y=y, yaw=yaw, lpwm=lp, rpwm=rp)


LEG_ROWS = 4          # truth rows (the twin writes one per rendered frame, 15 per simulated second) that must all be driving
LEG_MIN_SPEED = 0.08  # m/s over those rows


def driving_in_leg(truth, n=LEG_ROWS, min_speed=LEG_MIN_SPEED):
    """True when the last `n` rows of a truth log (read_truth's dict, in time order) show the body driving a leg: both wheels
    driven the same way in every row (a pivot drives them opposite ways) and the body really moving, `min_speed` m/s over
    the rows (not the breakaway ramp's first frames, with the wheels driven and the body standing, nor a sweep or a pause)."""
    if len(truth["sim"]) < n:
        return False
    lp, rp = truth["lpwm"][-n:], truth["rpwm"][-n:]
    if not np.all(lp * rp > 0):
        return False
    dt = float(truth["sim"][-1] - truth["sim"][-n])
    return dt > 0 and float(np.hypot(truth["x"][-1] - truth["x"][-n], truth["y"][-1] - truth["y"][-n])) / dt >= min_speed


def read_truth_tail(path, n=LEG_ROWS, window=4096):
    """read_truth for the last `n` complete rows of a log the twin is still writing ({} keys empty when there are none yet)."""
    try:
        with open(path, "rb") as f:
            f.seek(0, os.SEEK_END)
            size = f.tell()
            f.seek(max(0, size - window))
            raw = f.read().decode(errors="replace")
    except FileNotFoundError:
        raw, size = "", 0
    lines = raw.split("\n")[:-1]    # the last piece has no newline yet: a row being written
    if size > window:
        lines = lines[1:]           # the first is cut off
    rows = [r.split(",") for r in lines if r and not r.startswith("boot_ns")][-n:]
    rows = [r for r in rows if len(r) == 8]
    return dict(boot=np.array([int(r[0]) for r in rows], dtype=np.int64), sim=np.array([float(r[1]) for r in rows]),
                x=np.array([float(r[2]) for r in rows]), y=np.array([float(r[3]) for r in rows]),
                yaw=np.array([float(r[4]) for r in rows]), lpwm=np.array([int(r[6]) for r in rows]), rpwm=np.array([int(r[7]) for r in rows]))


HELD_SPEED = 0.02   # m/s over the second around a truth row: a body slower than this with its wheels driven is held


def held_travel(truth, poses):
    """(seconds the body was held, metres the pose ran on in them) from a truth log (read_truth's dict) and the published poses [(boot_ns, x, y, ...)].
    Held: both wheels driven the same way (a pivot drives them opposite ways) and the truth under HELD_SPEED over the second around the row: the rover pushes
    against something. The twin's floor has no texture for a forward fit, so nothing tells the filter that it stands and the pose runs on (rover-bot#324)."""
    if len(poses) < 2 or len(truth["boot"]) < 2:
        return 0.0, 0.0
    # (seconds from the log's start: boot nanoseconds are too long for a float's nanosecond)
    t = (truth["boot"] - truth["boot"][0]) / 1e9
    path = np.concatenate([[0.0], np.cumsum(np.hypot(np.diff(truth["x"]), np.diff(truth["y"])))])
    slow = np.interp(t + 0.5, t, path) - np.interp(t - 0.5, t, path) < HELD_SPEED
    held = slow & (truth["lpwm"] * truth["rpwm"] > 0) & (t > 0.5) & (t < t[-1] - 0.5)
    pt = np.array([p[0] - int(truth["boot"][0]) for p in poses]) / 1e9
    step = np.hypot(np.diff([p[1] for p in poses]), np.diff([p[2] for p in poses]))
    during = held[np.clip(np.searchsorted(t, pt[1:]), 0, len(t) - 1)]
    return float(np.diff(pt)[during].sum()), float(step[during].sum())


def moving_before(truth, boot_ns):
    """Whether the body was driving a leg (driving_in_leg) in the last rows the twin logged before boot_ns: the precondition
    of a stop test, true because the request waited for it (run_explore's intervene), not by luck of the time."""
    k = int(np.searchsorted(truth["boot"], boot_ns))
    return driving_in_leg({key: v[:k] for key, v in truth.items()})


def contacts(truth, shapes):
    """Episodes where the body touched a shape: [(sim_t, x, y, speed)] one per episode (the worst row of it)."""
    d = sdf_shapes(shapes, truth["x"], truth["y"]) - BODY_R
    dt = np.gradient(truth["sim"])
    sp = np.hypot(np.gradient(truth["x"]), np.gradient(truth["y"])) / np.where(dt > 0, dt, 1e9)
    touch = d < CONTACT_M
    eps = []
    i = 0
    n = len(touch)
    while i < n:
        if not touch[i]:
            i += 1
            continue
        j = i
        while j + 1 < n and (touch[j + 1] or truth["sim"][j + 1] - truth["sim"][j] < 1.0 and touch[min(j + 2, n - 1)]):
            j += 1
        k = i + int(np.argmax(sp[i:j + 1]))
        eps.append(dict(sim_t=float(truth["sim"][i]), x=float(truth["x"][i]), y=float(truth["y"][i]),
                        speed=float(sp[k]), clearance=float(d[i:j + 1].min()), rows=j - i + 1))
        i = j + 1
    return eps, float(d.min())


# ---------------------------------------------------------------- the run

class Monitor:
    """A bus client on the run's session: State, ControlState, Events, the pose and the map, with arrival times (the
    boot clock, as the truth log's); and the second controller the scenarios use."""

    def __init__(self, ns, endpoints):
        os.environ["ROBO_NS"] = ns
        from robo import bus as robo_bus
        import robo_v1_pb2 as pb
        self.pb = pb
        self.robo_bus = robo_bus
        self.bus = robo_bus.Bus(connect=list(endpoints), scouting=False, listen=[])
        self.lock = threading.Lock()
        self.control = []   # (boot_ns, holder_id, role, stopped)
        self.events = []    # (boot_ns, code, text)
        self.tiles = []     # (boot_ns, MapTiles serialised)
        self.intents = []   # (boot_ns, controller_id, linear, angular, pan)
        self.requests = []  # (boot_ns, controller_id, action, role)
        for topic, cb in (("control/state", self._on_control), ("event", self._on_event), ("map/tiles", self._on_tiles),
                          ("cmd/intent", self._on_intent), ("control/request", self._on_request)):
            self.bus.subscribe(robo_bus.robot_key(ROBOT, topic), cb)

    @staticmethod
    def now():
        return time.clock_gettime_ns(time.CLOCK_BOOTTIME)

    def _on_control(self, key, m):
        with self.lock:
            self.control.append((self.now(), m.holder_id, m.holder_role, m.stopped))

    def _on_event(self, key, m):
        with self.lock:
            self.events.append((self.now(), m.code, m.text))

    def _on_tiles(self, key, m):
        with self.lock:
            self.tiles.append((self.now(), m.SerializeToString()))

    def _on_intent(self, key, m):
        with self.lock:
            self.intents.append((self.now(), m.controller_id, m.channels.get("linear", 0.0), m.channels.get("angular", 0.0),
                                 m.channels.get("pan", 0.0)))

    def _on_request(self, key, m):
        with self.lock:
            self.requests.append((self.now(), m.controller_id, m.action, m.role))

    def holder(self):
        with self.lock:
            return self.control[-1] if self.control else None

    def take(self, cid, human):
        pb = self.pb
        t = self.now()
        self.bus.publish(self.robo_bus.robot_key(ROBOT, "control/request"), pb.ControlRequest(
            controller_id=cid, role=pb.ROLE_HUMAN if human else pb.ROLE_AGENT, action=pb.ControlRequest.ACTION_TAKE, label=cid))
        return t

    def stop(self, cid="monitor"):
        t = self.now()
        self.bus.publish(self.robo_bus.robot_key(ROBOT, "cmd/stop"), self.pb.Stop(sender_id=cid, reason="explore_run test"))
        return t

    def close(self):
        self.bus.close()


class DirectorTap:
    """The explore director of a run (rover-bot#148): robo-control's `python -m robo.director` on the run's private namespace and
    session, so that it hears this run's offers and no other robot's. A `tap` (start(ns, endpoints) once roverd is up and before
    roverslam starts; close() at the end, which stops the process by its PID). Its log goes to OUTDIR/director.log; `args` are the
    director's own (--host, --model, --allow-end, ...)."""

    def __init__(self, log_path, args=()):
        self.log_path, self.args = log_path, list(args)
        self.proc = None
        self.fh = None

    def start(self, ns, endpoints):
        env = dict(os.environ, ROBO_NS=ns, ROBO_ZENOH_MODE="peer", ROBO_ZENOH_SCOUTING="0", ROBO_ZENOH_CONNECT=",".join(endpoints))
        env.pop("ROBO_ZENOH_LISTEN", None)
        self.fh = open(self.log_path, "wb")
        self.proc = subprocess.Popen([sys.executable, "-m", "robo.director", *self.args], env=env, stdout=self.fh, stderr=self.fh)
        self.pid = self.proc.pid

    def close(self):
        if self.proc is not None and self.proc.poll() is None:
            self.proc.terminate()  # SIGTERM to this PID: the director stops itself
            try:
                self.proc.wait(timeout=15)
            except subprocess.TimeoutExpired:
                self.proc.kill()
                self.proc.wait(timeout=15)
        if self.fh is not None:
            self.fh.close()


def read_pose(path):
    try:
        with open(path) as f:
            return json.load(f)
    except (FileNotFoundError, ValueError):
        return None


def replay_map(tiles_msgs, upto_boot_ns=None):
    """The console's model after the map messages that arrived by upto_boot_ns: {(tx, ty): int8 64x64}."""
    import robo_v1_pb2 as pb
    from robo.console.mapmodel import MapModel
    model = MapModel()
    for t, raw in tiles_msgs:
        if upto_boot_ns is not None and t > upto_boot_ns:
            break
        m = pb.MapTiles()
        m.ParseFromString(raw)
        model.apply_tiles(m)
    return {(tx, ty): cells for (layer, tx, ty), (_, cells) in model.tiles.items() if layer == "occupancy"}


def run_explore(name, outdir, *, world, start, roverd, roverslam, lib, sim_limit_s=420.0, wall_limit_s=2400.0,
                mismatch=0.0, intervene=None, speed=None, leg=None, box=None, slam_extra=(), quiet=False, sensors="none",
                twin_extra=(), maps_dir=None, tap=None, rehearse=False, seed=0, record=False, jpeg=(10, True), conf_set=(), tof=False):
    """One exploring run. `sensors`: "none" (the filter without a gyro, as before), "gyro" (the twin's simulated gyro through
    roverslam's --sim-sensors), "truth" (the gyro and the twin's true pose in place of the filter's: a bound on the explorer
    itself). `twin_extra`: more arguments for rover_twin.py (a textured world, the gyro's dropouts). `intervene` = dict(kind="human"|"agent"|"stop", at="sim seconds" or ("legs", n)) plays a second
    controller. `maps_dir`: the run SAVES its map there (roverslam --maps-dir; without it the run saves nothing, --no-save), and
    `slam_extra` may then carry --continue-map (docs/2026-12-07-layers-on-the-bus.md). `tap`: an object with start(ns, endpoints)
    (called once roverd is up and before roverslam starts, so that it has joined before the first map message) and close();
    a console-side client for the run. `rehearse`: the REAL odometry profile on the twin's simulated sensors (roverslam --rehearse-real-profile;
    docs/2026-12-07-lab-rehearsal.md): roverslam gets the real rover's constants except the camera's geometry, which stays the twin's; with `record`
    the run is also recorded whole (OUTDIR/NAME/rec, replayable) and `seed` seeds the twin's noise; `jpeg` = (quality, grey) of the stream.
    Returns a dict of what happened (also written to OUTDIR/NAME/result.json)."""
    out = pathlib.Path(outdir) / name
    out.mkdir(parents=True, exist_ok=False)
    ns = "explore" + uuid.uuid4().hex[:8]
    zport = ports.reserve_port()
    env = dict(os.environ, ROBO_NS=ns, ROBO_ZENOH_MODE="peer", ROBO_ZENOH_SCOUTING="0",
               ROBO_ZENOH_LISTEN="tcp/127.0.0.1:%d" % zport, ROVER_CONF="/dev/null")
    env.pop("ROBO_ZENOH_CONNECT", None)
    env.setdefault("MUJOCO_GL", "egl")
    env.setdefault("PYOPENGL_PLATFORM", "egl")
    pose_file = str(out / "pose.json")
    twin_cmd = [sys.executable, str(HERE / "rover_twin.py"), "--lib", lib, "--world", world,
                "--start", *[str(v) for v in start], "--dump-pose-file", pose_file, "--pose-period", "0.05",
                "--truth-log", str(out / "truth.csv"), "--jpeg-quality", str(jpeg[0]),
                "--wheel-mismatch", str(mismatch), "--pan-kp", "5.0", "--seed", str(seed)]
    if jpeg[1]:
        twin_cmd.append("--jpeg-gray")
    use_world_room(world)
    if sensors != "none":
        twin_cmd += ["--sim-sensors", str(out / "sim_sensors.bin")]
    if tof:  # the time-of-flight sensor (rover-bot#143): the twin writes its frames, roverslam reads them; the sonar is gone as in lab_norange
        twin_cmd += ["--range-model", "tof", "--sim-tof", str(out / "sim_tof.bin")]
    twin_cmd += list(twin_extra)
    procs = []
    mon = None
    result = dict(name=name, world=world, start=list(start), mismatch=mismatch, intervene=intervene, rehearse=rehearse, seed=seed, **twin_record(twin_cmd, twin_extra))
    try:
        twin, _ = slam_drive.start(twin_cmd, env, out / "twin.log", stdout=subprocess.PIPE)
        procs.append(twin)
        line = twin.stdout.readline().decode()
        m = re.match(r"READY pty=(\S+) http=(\d+)", line)
        if not m:
            raise RuntimeError("twin did not start: %r (see %s)" % (line, out / "twin.log"))
        pty, http = m.group(1), int(m.group(2))
        rd, _ = slam_drive.start([roverd, "--serial", pty, "--camera", "mast=http://127.0.0.1:%d/mast.mjpg" % http,
                                  "--simulated", "--description-commit", "explore_run"], env, out / "roverd.log")
        procs.append(rd)
        deadline = time.monotonic() + 10
        while time.monotonic() < deadline:
            try:
                socket.create_connection(("127.0.0.1", zport), timeout=0.2).close()
                break
            except OSError:
                time.sleep(0.1)
        if rd.poll() is not None:
            raise RuntimeError("roverd exited (%s) before its bus port %d was open; roverd.log tail:\n%s" % (
                rd.returncode, zport, (out / "roverd.log").read_text(errors="replace")[-2500:]))
        sport = ports.reserve_port()
        mon = Monitor(ns, ["tcp/127.0.0.1:%d" % zport])
        if tap is not None:
            if isinstance(tap, DirectorTap):
                tap.log_path = str(out / "director.log")
            tap.start(ns, ["tcp/127.0.0.1:%d" % zport])
        slam_env = dict(env, ROBO_ZENOH_LISTEN="tcp/127.0.0.1:%d" % sport)
        conf_path = out / "slam.conf"
        conf = dict(slam_drive.TWIN_CAMERA, **slam_drive.FAST_HEAD)
        if rehearse:
            # the REAL profile: everything the rover's settings say except the camera's own geometry, which is the twin's (its height, its
            # calibration, its head with no lag); no slam_odom_profile line, so the profile is "rover" and the floor scale, the gain prior and
            # band and the IMU witness are the real rover's defaults
            del conf["slam_odom_profile"]
        rehearse_scale = None
        for kv in conf_set:  # --conf-set KEY=VALUE: one more setting for this run
            k, _, v = kv.partition("=")
            if rehearse and k == "slam_floor_scale_permille":
                rehearse_scale = v  # a rehearsal's floor scale is the switch's own (--rehearse-floor-scale-permille), not the carpet's setting
                continue
            conf[k] = v
        if rehearse:  # (not in slam.conf: the switch's; roverslam's own default is 1000)
            result["rehearse_floor_scale_permille"] = int(rehearse_scale or 1000)
        conf_path.write_text("".join("%s = %s\n" % kv for kv in conf.items()))
        slam_env["ROVER_CONF"] = str(conf_path)
        bx = box if box is not None else box_in_start_frame(start)
        args = [roverslam, *(["--record", str(out / "rec")] if record else ["--no-record"]), *(["--maps-dir", str(maps_dir)] if maps_dir else ["--no-save"]), "--require-bus", "--no-imu", "--url", "http://127.0.0.1:%d/mast.mjpg" % http,
                "--bus-connect", "tcp/127.0.0.1:%d" % zport, "--status", "0", "--map-full", "8",
                "--explore", "--explore-exit", "--explore-box", ",".join("%.3f" % v for v in bx),
                "--explore-time", "100000", "--explore-trace", str(out / "trace.csv"), "--map-dump", str(out / "map")]
        if sensors != "none":
            args += ["--sim-sensors", str(out / "sim_sensors.bin")]
        if sensors == "truth":
            args += ["--sim-true-pose"]
        if tof:
            args += ["--sim-tof", str(out / "sim_tof.bin"), "--range-sensor", "tof"]
        if rehearse:
            if sensors == "none":
                raise ValueError("a rehearsal needs the simulated sensors (sensors='gyro')")
            args += ["--rehearse-real-profile"]
            if rehearse_scale is not None:
                args += ["--rehearse-floor-scale-permille", rehearse_scale]
        if speed is not None:
            args += ["--explore-speed", str(speed)]
        if leg is not None:
            args += ["--explore-leg", str(leg)]
        args += list(slam_extra)
        slam, _ = slam_drive.start(args, slam_env, out / "roverslam.log")
        procs.append(slam)
        wall0 = time.monotonic()
        request = None
        armed_sim = None
        sim_end = None
        ended = "wall limit"
        while time.monotonic() - wall0 < wall_limit_s:
            time.sleep(0.2)
            p = read_pose(pose_file)
            sim_t = p["t"] if p else 0.0
            if slam.poll() is not None:
                ended = "roverslam exited (%s)" % slam.returncode
                break
            if intervene and request is None:
                at = intervene["at"]
                hit = False
                if isinstance(at, (int, float)):
                    hit = sim_t >= at
                else:  # ("moving", seconds): that long after the explorer first moved
                    with mon.lock:
                        moving = [t for t, cid, lin, ang, pan in mon.intents if abs(lin) > 0.05]
                    hit = bool(moving) and mon.now() - moving[0] >= at[1] * 1e9 if moving else False
                    if hit:
                        # armed. The request goes at the first moment the twin's own truth shows the body driving a leg
                        # (not the Intents: they say drive at a breakaway ramp and in a sweep, with the wheels still), so the
                        # body is moving at the request by construction, however slowly a loaded machine runs the twin
                        if armed_sim is None:
                            armed_sim = sim_t
                        hit = driving_in_leg(read_truth_tail(out / "truth.csv"))
                        if not hit and sim_t - armed_sim > intervene.get("wait_s", 60.0):
                            ended = "the body never drove a leg in the %.0f simulated seconds after the request was due" % intervene.get("wait_s", 60.0)
                            break
                if hit:
                    kind = intervene["kind"]
                    if kind == "stop":
                        request = dict(kind=kind, boot=mon.stop(), sim=sim_t)
                    else:
                        request = dict(kind=kind, boot=mon.take("explore_run_" + kind, kind == "human"), sim=sim_t)
            if sim_t >= sim_limit_s:
                ended = "sim limit"
                break
            if intervene and request is not None and sim_t >= request["sim"] + intervene.get("end_s", 20.0):
                ended = "intervention + %.0f s" % intervene.get("end_s", 20.0)
                break
        sim_end = (read_pose(pose_file) or {}).get("t")
        if slam.poll() is None:
            slam.send_signal(signal.SIGTERM)
        try:
            slam.wait(40)
        except subprocess.TimeoutExpired:
            slam.kill()
        time.sleep(0.6)
        result.update(ended=ended, sim_end=sim_end, wall_s=time.monotonic() - wall0, slam_exit=slam.returncode, request=request)
        # what the monitor heard
        with mon.lock:
            tiles = list(mon.tiles)
            result["control"] = [dict(boot=t, holder=h, role=r, stopped=s) for t, h, r, s in mon.control]
            result["events"] = [dict(boot=t, code=c, text=x) for t, c, x in mon.events]
            result["requests"] = [dict(boot=t, controller=c, action=a, role=r) for t, c, a, r in mon.requests]
            intents = list(mon.intents)
        result["intents"] = dict(n=len(intents), controllers=sorted({c for _, c, *_ in intents}))
        mon_intents = intents
    finally:
        if tap is not None:
            tap.close()
        if mon is not None:
            mon.close()
        for p in reversed(procs):
            if p.poll() is None:
                p.send_signal(signal.SIGTERM)
        for p in procs:
            try:
                p.wait(10)
            except subprocess.TimeoutExpired:
                p.kill()
    score_run(out, result, world, start, tiles, mon_intents, quiet=quiet)
    (out / "result.json").write_text(json.dumps(result, indent=1, default=float))
    return result


def score_run(out, result, world, start, tiles, intents, quiet=False):
    truth = read_truth(out / "truth.csv")
    shapes = world_shapes(world)
    masks = floor_masks(shapes, start)
    gx, gy, floor, reach = masks
    sim_of = lambda boot: float(np.interp(boot, truth["boot"], truth["sim"]))  # noqa: E731
    boot_of = lambda sim: float(np.interp(sim, truth["sim"], truth["boot"]))  # noqa: E731
    sim0 = float(truth["sim"][0])
    # coverage over time: the map as the console held it every 10 simulated seconds
    series = []
    for s in np.arange(10.0, float(truth["sim"][-1]) + 10.0, 10.0):
        cells = replay_map(tiles, boot_of(min(s, float(truth["sim"][-1]))))
        sc = score_map(cells, shapes, start, masks)
        series.append(dict(sim_t=float(s), **sc))
    cells = replay_map(tiles)
    final = score_map(cells, shapes, start, masks)
    bad, nfree = false_free(cells, shapes, start)
    eps, min_clear = contacts(truth, shapes)
    # first reach of each coverage level
    reach_times = {}
    for level in (0.5, 0.7, 0.8, 0.9, 0.95):
        hit = [r["sim_t"] for r in series if r["coverage"] >= level]
        reach_times[str(level)] = hit[0] if hit else None
    # path (true) and the explorer's own trace
    d = np.hypot(np.diff(truth["x"]), np.diff(truth["y"]))
    path = float(d[d < 0.5].sum())
    trace = []
    tp = out / "trace.csv"
    if tp.exists():
        trace = list(csv.DictReader(open(tp)))
    stuck = [r for r in trace if int(r["flags"]) & 1]
    result.update(
        final=final, false_free=dict(bad=bad, free=nfree, share=(bad / nfree if nfree else 0.0)), series=series, reach_times=reach_times,
        contacts=eps, min_clearance_m=min_clear, true_path_m=path, sim_total=float(truth["sim"][-1] - sim0),
        reach_cells=int(reach.sum()), floor_cells=int(floor.sum()),
        legs=int(trace[-1]["legs"]) if trace else 0, stations=int(trace[-1]["stations"]) if trace else 0,
        stuck_rows=len(stuck), last_phase=trace[-1]["phase"] if trace else None)
    log = (out / "roverslam.log").read_text()
    m = re.search(r"explore: (ended|did not end) \((.*?)\); path ([\d.]+) m, (\d+) plans \(max ([\d.]+) ms\), (\d+) legs \((\d+) done\), (\d+) stations, "
                  r"(\d+) stucks, (\d+) range stops, (\d+) map abandons, (\d+) lost stops, (\d+) pivot stalls, (\d+) no progress, (\d+) creep ticks, "
                  r"(\d+) intents", log)
    if m:
        result["explorer"] = dict(state=m.group(1), reason=m.group(2), path_m=float(m.group(3)), plans=int(m.group(4)), plan_ms_max=float(m.group(5)),
                                  legs=int(m.group(6)), legs_done=int(m.group(7)), stations=int(m.group(8)), stucks=int(m.group(9)),
                                  range_stops=int(m.group(10)), map_abandons=int(m.group(11)), lost_stops=int(m.group(12)),
                                  pivot_stalls=int(m.group(13)), no_progress=int(m.group(14)), creep_ticks=int(m.group(15)), intents=int(m.group(16)))
    write_pictures(out, result, cells, truth, shapes, start, trace, world)
    if result.get("rehearse"):
        import rehearsal_score
        result["rehearsal"] = rehearsal_score.score(out, truth, shapes, world_shape_names(world), start, trace, log,
                                                       sdf=sdf_shapes, to_start=to_start_frame)
    # the second controller: how fast the body stopped
    req = result.get("request")
    if req:
        after = truth["boot"] >= req["boot"]
        result["moving_at_request"] = moving_before(truth, req["boot"])
        still = after & (truth["lpwm"] == 0) & (truth["rpwm"] == 0)
        t_stop = float(truth["sim"][np.argmax(still)] - sim_of(req["boot"])) if still.any() else None
        # the last Intent of the explorer after the request, and the holder afterwards
        ex = [t for t, c, *_ in intents if c == "roverslam-explore" and t >= req["boot"]]
        result["stop_after_request"] = dict(sim_s_to_zero_pwm=t_stop,
                                            last_explorer_intent_s=(max(ex) - req["boot"]) / 1e9 if ex else None,
                                            explorer_intents_after=len(ex))
    if not quiet:
        print("%s: %s; sim %.0f s, coverage %.1f %% (floor %.1f %%), contacts %d, legs %d, stations %d, %s" % (
            result["name"], result["ended"], result["sim_total"], 100 * final["coverage"], 100 * final["floor_cov"], len(eps),
            result["legs"], result["stations"], result.get("explorer", {}).get("reason")))


def write_pictures(out, result, cells, truth, shapes, start, trace, world):
    from PIL import Image, ImageDraw
    scale = 6  # pixels per cell
    x0, y0, x1, y1 = ROOM
    # the picture is the room, in the start frame's axes: map-frame cells
    corners = [to_start_frame(start, x, y) for x, y in ((x0, y0), (x1, y0), (x1, y1), (x0, y1))]
    mx0, my0 = min(c[0] for c in corners) - 0.3, min(c[1] for c in corners) - 0.3
    mx1, my1 = max(c[0] for c in corners) + 0.3, max(c[1] for c in corners) + 0.3
    w, h = int((mx1 - mx0) / CELL) * scale, int((my1 - my0) / CELL) * scale
    img = np.full((h, w, 3), 128, dtype=np.uint8)
    ys, xs = np.mgrid[0:h, 0:w]
    px = mx0 + (xs + 0.5) / scale * CELL
    py = my1 - (ys + 0.5) / scale * CELL
    v = map_lookup(cells, px, py)
    img[v <= FREE_AT] = (225, 225, 225)
    img[(v > FREE_AT) & (v < OCC_AT) & (np.abs(v) >= 5)] = (170, 170, 170)
    img[v >= OCC_AT] = (40, 40, 40)
    im = Image.fromarray(img)
    dr = ImageDraw.Draw(im)

    def pix(x, y):
        return ((x - mx0) / CELL * scale, (my1 - y) / CELL * scale)

    # the world's shapes, outlined
    for s in shapes:
        if s[0] == "box":
            _, cx, cy, hx, hy = s
            pts = [pix(*to_start_frame(start, cx + a * hx, cy + b * hy)) for a, b in ((-1, -1), (1, -1), (1, 1), (-1, 1), (-1, -1))]
        else:
            _, cx, cy, r = s
            pts = [pix(*to_start_frame(start, cx + r * math.cos(t), cy + r * math.sin(t))) for t in np.linspace(0, 2 * math.pi, 20)]
        dr.line(pts, fill=(200, 80, 200), width=1)
    kb = kerb_box(world)
    if kb:
        cx, cy, hx, hy = kb
        pts = [pix(*to_start_frame(start, cx + a * hx, cy + b * hy)) for a, b in ((-1, -1), (1, -1), (1, 1), (-1, 1), (-1, -1))]
        dr.line(pts, fill=(230, 140, 0), width=2)
    # the true path (red) and the filter's (blue, from the explorer's trace)
    tp = [pix(*to_start_frame(start, x, y)) for x, y in zip(truth["x"], truth["y"])]
    if len(tp) > 1:
        dr.line(tp, fill=(220, 30, 30), width=2)
    if trace:
        fp = [pix(float(r["x"]), float(r["y"])) for r in trace]
        dr.line(fp, fill=(30, 80, 230), width=1)
    sx, sy = pix(0, 0)
    dr.ellipse((sx - 5, sy - 5, sx + 5, sy + 5), outline=(0, 160, 0), width=3)
    ex, ey = tp[-1]
    dr.ellipse((ex - 5, ey - 5, ex + 5, ey + 5), outline=(0, 0, 255), width=3)
    for c in result.get("contacts", []):
        cx, cy = pix(*to_start_frame(start, c["x"], c["y"]))
        dr.rectangle((cx - 4, cy - 4, cx + 4, cy + 4), outline=(255, 0, 0), width=2)
    im.save(out / "path.png")


# ---------------------------------------------------------------- named runs

def named_runs():
    runs: dict[str, dict] = {}
    for world in ("doorway", "patches"):
        for sname, st in STARTS.items():
            runs["%s_%s" % (world, sname)] = dict(world=world, start=st)
    # The real sonar's faults (sim/sonar_faults.py, docs/2026-12-07-sonar-no-echo.md): a panel it does not hear across room A, and the plain
    # doorway with the grazing misses and the jumps to the object behind.
    faults = ("--sonar-faults", "floor-2026-12-07")
    runs["softpanel_east"] = dict(world="softpanel", start=STARTS["east"], twin_extra=faults)
    runs["doorway_faulty"] = dict(world="doorway", start=STARTS["east"], twin_extra=faults)
    # The lab rehearsal (docs/2026-12-07-lab-rehearsal.md): the real odometry profile in closed loop in a room like the lab. The twin: the carpet's
    # unequal wheels, the sonar's faults, a plain carpet the front end tracks as badly as the real one, the new IMU bus's rare resets, the gyro's
    # vibration; roverslam: --rehearse-real-profile with the twin's camera geometry; recorded whole, colour JPEGs at 80.
    runs["lab_rehearsal"] = dict(world="lab_2026_12_07", start=LAB_START, rehearse=True, sensors="gyro", record=True, jpeg=(80, False),
                                 twin_extra=REHEARSAL_TWIN)
    # the real rover's range sensor burned (#123): the same with no range sensor at all (the firmware's 999 for ever), on the camera alone
    runs["lab_norange"] = dict(runs["lab_rehearsal"], twin_extra=tuple(a for a in REHEARSAL_TWIN if a not in ("--sonar-faults", "floor-2026-12-07"))
                               + ("--range-model", "none"))
    # the VL53L8CX time-of-flight sensor beside the camera (#143, docs/2026-12-09-tof-slam-side.md): the same run, the sonar gone, the sensor's
    # frames from the twin (sim/tof_model.py) and roverslam on --range-sensor tof
    runs["lab_tof"] = dict(runs["lab_norange"], tof=True)
    # The IMU unplugged (rover-bot#240, docs/2026-12-15-sensor-presence.md): the same two runs with a gyro that never reports (rover_twin.py --gyro-off):
    # roverslam is in its declared no-gyro mode (no gyro hold, no gyro limit, no tilt stop, the camera's far-field turn for the heading)
    runs["lab_norange_nogyro"] = dict(runs["lab_norange"], twin_extra=tuple(runs["lab_norange"]["twin_extra"]) + ("--gyro-off",))
    runs["lab_tof_nogyro"] = dict(runs["lab_tof"], twin_extra=tuple(runs["lab_tof"]["twin_extra"]) + ("--gyro-off",))
    # the modes the shared IMU bus will probably give (the Pi-side report): 8 x 8 at 5 Hz, and 4 x 4 at 10 Hz as the fallback
    runs["lab_tof_8x8_5hz"] = dict(runs["lab_tof"], twin_extra=tuple(runs["lab_tof"]["twin_extra"]) + ("--tof-mode", "8x8@5"))
    runs["lab_tof_4x4_10hz"] = dict(runs["lab_tof"], twin_extra=tuple(runs["lab_tof"]["twin_extra"]) + ("--tof-mode", "4x4@10"))
    # The mount benchmarks (rover-bot#226, docs/2026-12-14-new-head-benchmarks.md) are lab_norange (the camera alone) and lab_tof (the sensor) with
    # `--mount old|new` (below), which puts the real rover's old mast or the new pan head on the twin and in roverslam's settings.
    # the targeted push: the same with a soft panel across the room 1.2 m from the start (the sonar never answers it)
    runs["lab_panel"] = dict(runs["lab_rehearsal"], world="lab_2026_12_07_panel", sim_limit_s=150.0)
    runs["mismatch"] = dict(world="doorway", start=STARTS["east"], mismatch=0.08)
    runs["kerb"] = dict(world="kerb", start=STARTS["east"])
    runs["human_takes"] = dict(world="doorway", start=STARTS["east"], intervene=dict(kind="human", at=("moving", 25.0)))
    runs["agent_asks"] = dict(world="doorway", start=STARTS["east"], intervene=dict(kind="agent", at=("moving", 25.0), end_s=30.0))
    runs["stop"] = dict(world="doorway", start=STARTS["east"], intervene=dict(kind="stop", at=("moving", 25.0)))
    return runs


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("name", nargs="?")
    ap.add_argument("outdir", nargs="?")
    ap.add_argument("--list", action="store_true")
    ap.add_argument("--world")
    ap.add_argument("--start", nargs=3, type=float)
    ap.add_argument("--sim-limit", type=float, default=None, help="simulated seconds (default 420)")
    ap.add_argument("--speed", type=float, default=None)
    ap.add_argument("--leg", type=float, default=None)
    ap.add_argument("--mismatch", type=float, default=None)
    ap.add_argument("--seed", type=int, default=None, help="the twin's seed (noise, sonar faults, gyro): a run is repeatable only in what is seeded")
    ap.add_argument("--sensors", choices=("none", "gyro", "truth"), default=None,
                    help="none: the filter without a gyro; gyro: the twin's simulated gyro; truth: the twin's true pose")
    ap.add_argument("--lived", action="store_true",
                    help="the world's *_lived variant: walls with skirting and posters (worlds/parts/walldetail.xml)")
    ap.add_argument("--blind", type=int, default=None, metavar="N",
                    help="roverslam --explore-blind N: legs on the wheels alone after VISION_LOST (default: none)")
    ap.add_argument("--twin-arg", action="append", default=[], metavar="ARG",
                    help="an argument for rover_twin.py (repeat; e.g. --twin-arg=--world --twin-arg=...); they REPLACE the named run's own")
    ap.add_argument("--camera-shake", action=argparse.BooleanOptionalAction, default=None,
                    help="a rehearsal's camera turns with the vibration its gyro reports (rover_twin.py --camera-shake), or stays still. Default: as the mount's "
                         "floor scale was fitted (slam_drive.REHEARSAL_SHAKE_MOUNTS). result.json says which (camera_shake)")
    ap.add_argument("--mount", choices=sorted(slam_drive.MOUNT_PROFILES), default=None,
                    help="the real rover's mount on the twin: old (the mast to 2026-12-12) or new (the pan head), rover-bot#226")
    ap.add_argument("--roverd", default=str(REPO / "build/roverd/roverd"))
    ap.add_argument("--roverslam", default=str(REPO / "build/roverslam/roverslam"))
    ap.add_argument("--lib", default=str(REPO / "build/librover_core.so"))
    ap.add_argument("--conf-set", action="append", default=[], metavar="KEY=VALUE",
                    help="a setting of the run's slam.conf (repeatable); for a rehearsal slam_floor_scale_permille=N becomes "
                         "--rehearse-floor-scale-permille N (default 1000, the twin floor's: docs/2026-12-08-pose-corrections.md)")
    ap.add_argument("--maps-dir", default=None, help="the run saves its map here (roverslam --maps-dir): stations get keyframes, which --corrections needs")
    ap.add_argument("--director-arg", action="append", default=None, metavar="ARG",
                    help="start robo-control's explore director for this run (python -m robo.director) on the run's own namespace, with this "
                         "argument (repeatable: --director-arg=--host --director-arg=http://... ); give an empty-argument list with --director-arg=--margin "
                         "--director-arg=0.6. It is stopped by its PID when the run ends. The run asks for it with --conf-set slam_explore_director=external")
    ap.add_argument("slam_extra", nargs="*")
    args = ap.parse_args()
    runs = named_runs()
    if args.list:
        for k, v in runs.items():
            print("%-24s %s" % (k, v))
        return 0
    if not args.name or not args.outdir:
        ap.error("NAME and OUTDIR")
    spec = dict(runs.get(args.name, {}))
    if args.world:
        spec["world"] = args.world
    if args.start:
        spec["start"] = tuple(args.start)
    if "world" not in spec or "start" not in spec:
        ap.error("%s is not a named run: --world and --start" % args.name)
    spec.setdefault("sim_limit_s", 420.0)
    if args.sim_limit:
        spec["sim_limit_s"] = args.sim_limit
    if args.mismatch is not None:
        spec["mismatch"] = args.mismatch
    if args.seed is not None:
        spec["seed"] = args.seed
    if args.lived and spec["world"] in ("doorway", "patches"):
        spec["world"] += "_lived"
    if args.sensors:
        spec["sensors"] = args.sensors
    if args.twin_arg:
        spec["twin_extra"] = tuple(args.twin_arg)
    if args.conf_set:
        spec["conf_set"] = tuple(args.conf_set)
    if args.mount:  # the real rover's mount on the twin (slam_drive.mount_profile): its twin arguments and roverslam settings, under what is named above
        mount_twin, mount_slam = slam_drive.mount_profile(args.mount)
        # the floor look and its scale go together per mount (slam_drive.mount_floor): the new head's plain carpet has no fixed pattern
        spec["twin_extra"], mount_slam = slam_drive.mount_floor(args.mount, tuple(spec.get("twin_extra", ())) + tuple(mount_twin), mount_slam)
        spec["conf_set"] = tuple("%s=%s" % kv for kv in mount_slam.items() if not (kv[0] == "slam_range_sensor" and spec.get("tof"))) + tuple(spec.get("conf_set", ()))
    try:
        spec["twin_extra"] = with_camera_shake(spec.get("twin_extra", ()), args.camera_shake, args.mount)
    except ValueError as e:
        ap.error(str(e))
    if args.maps_dir:
        spec["maps_dir"] = pathlib.Path(args.maps_dir)
    if args.director_arg is not None:
        spec["tap"] = DirectorTap(os.devnull, args.director_arg)
    run_explore(args.name, args.outdir, roverd=args.roverd, roverslam=args.roverslam, lib=args.lib, speed=args.speed, leg=args.leg,
                slam_extra=tuple(args.slam_extra) + (("--explore-blind", str(args.blind)) if args.blind is not None else ()),
                **spec)
    return 0


if __name__ == "__main__":
    sys.exit(main())
