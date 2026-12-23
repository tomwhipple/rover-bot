#!/usr/bin/env python3
"""How thick the camera's layer draws walls and a doorway's frame, on which side, and why (rover-bot#44, docs/2026-12-23-frame-thickness.md).

    wall_thickness.py --replay build/roverslam/slam-replay --out DIR RUN [RUN ...]

RUN is a run directory of the twin (rec/, truth.csv, slam.conf, result.json: sim/map_accuracy.py makes them). No simulator runs here: each
recording is replayed with `slam-replay --camera-only` at the true pose and at the filter's, and the occupied cells (8 or more, the planner's)
are held against the footprints of what stands on the world's floor. The causes are taken out one at a time in a numpy copy of the layer's
apply() (pi/slam/floor_layer.hpp); the copy must agree with the replay's own grid (MAX_DIFFER of the cells) or the run is refused.

What is printed, for the walls and for the frame (the partition's ends beside the opening), summed over the runs:
  drawn    metres of true face with an occupied cell on it (5 cm behind to 0.30 m in front, along the normal); only faces of the rooms, not the
           outer walls' outsides
  excess   area of occupied cells in the rooms' true free space within 0.30 m of a solid, over the drawn metres (cm): the side the rover drives
  > 5 cm   the part of it more than 5 cm from the face
  behind   area of occupied cells inside the solids or outside the rooms, over the drawn metres (cm)
  missed   share of the face seen from within 1 m that has no occupied cell's centre within 5 cm
  freed    cells on a solid that today's layer holds occupied and this one calls free (-8 or less)
  clearance  the doorway's, as the planner measures it: the best distance to an occupied cell's centre, at its narrowest column
"""
import argparse
import json
import math
import os
import pathlib
import struct
import subprocess
import sys

import numpy as np

HERE = pathlib.Path(__file__).resolve().parent
CELL = 0.05
OCCUPIED, FREE = 8, -8
HALF = 12 * 64          # the numpy grid's half side in cells
HEAD_AHEAD = 0.08       # the pan axis ahead of the axle
MAX_DIFFER = 0.01
SUB = (np.arange(5) + 0.5) / 5


# ---- the world ----
def footprints(world):
    """[(name, 'box' | 'cyl', cx, cy, hx, hy)] of the world's geoms that stand on the floor."""
    import mujoco
    m = mujoco.MjModel.from_xml_path(str(HERE / "worlds" / (world + ".xml")))
    box, cyl = int(mujoco.mjtGeom.mjGEOM_BOX), int(mujoco.mjtGeom.mjGEOM_CYLINDER)
    out = []
    for g in range(m.ngeom):
        kind = int(m.geom_type[g])
        if m.geom_bodyid[g] != 0 or kind not in (box, cyl):
            continue
        p, s = m.geom_pos[g], m.geom_size[g]
        half_z = s[2] if kind == box else s[1]
        if p[2] - half_z > 0.02 or p[2] + half_z < 0.03:  # above the floor, or tape on it
            continue
        name = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_GEOM, g) or "geom%d" % g
        out.append((name, "box" if kind == box else "cyl", float(p[0]), float(p[1]), float(s[0]), float(s[1] if kind == box else s[0])))
    return out


def inside(shapes, x, y):
    r = np.zeros(np.shape(x), bool)
    for _n, kind, cx, cy, hx, hy in shapes:
        r |= ((np.abs(x - cx) <= hx) & (np.abs(y - cy) <= hy)) if kind == "box" else (np.hypot(x - cx, y - cy) <= hx)
    return r


def cast(shapes, ox, oy, ux, uy):
    """The distance to the first surface along each ray (1e9: none)."""
    best = np.full(np.shape(ux), 1e9)
    for _n, kind, cx, cy, hx, hy in shapes:
        if kind == "box":
            with np.errstate(divide="ignore", invalid="ignore"):
                a, b, c, d = (cx - hx - ox) / ux, (cx + hx - ox) / ux, (cy - hy - oy) / uy, (cy + hy - oy) / uy
            lo, hi = np.maximum(np.fmin(a, b), np.fmin(c, d)), np.minimum(np.fmax(a, b), np.fmax(c, d))
            best = np.where((hi >= lo) & (lo > 0) & (lo < best), lo, best)
        else:
            dx, dy = ox - cx, oy - cy
            b = dx * ux + dy * uy
            q = b * b - (dx * dx + dy * dy - hx * hx)
            t = -b - np.sqrt(np.maximum(q, 0))
            best = np.where((q >= 0) & (t > 0) & (t < best), t, best)
    return best


class Rooms:
    """The free space that joins the start, on a 1 cm grid: what lies beyond the outer walls is not in it."""
    STEP = 0.01

    def __init__(self, shapes, x, y):
        lo = [min(s[k] - s[k + 2] for s in shapes) - 0.05 for k in (2, 3)]
        n = [int((max(s[k] + s[k + 2] for s in shapes) + 0.05 - lo[k - 2]) / self.STEP) + 1 for k in (2, 3)]
        self.x0, self.y0, self.nx, self.ny = lo[0], lo[1], n[0], n[1]
        gx, gy = np.meshgrid(lo[0] + (np.arange(n[0]) + 0.5) * self.STEP, lo[1] + (np.arange(n[1]) + 0.5) * self.STEP)
        free = ~inside(shapes, gx, gy)
        self.free = np.zeros_like(free)
        stack = [(int((y - lo[1]) / self.STEP), int((x - lo[0]) / self.STEP))]
        while stack:
            j, i = stack.pop()
            if 0 <= j < n[1] and 0 <= i < n[0] and free[j, i] and not self.free[j, i]:
                self.free[j, i] = True
                stack += [(j + 1, i), (j - 1, i), (j, i + 1), (j, i - 1)]

    def holds(self, x, y):
        i, j = np.floor((x - self.x0) / self.STEP).astype(int), np.floor((y - self.y0) / self.STEP).astype(int)
        ok = (i >= 0) & (i < self.nx) & (j >= 0) & (j < self.ny)
        return ok & self.free[np.clip(j, 0, self.ny - 1), np.clip(i, 0, self.nx - 1)]


def faces(shapes, rooms, step=0.01):
    """The faces that border the rooms, a sample every step: rows (x, y, normal x, normal y, shape index)."""
    rows = []
    for i, (_n, kind, cx, cy, hx, hy) in enumerate(shapes):
        if kind == "box":
            for sx, sy, half, off in ((1, 0, hy, hx), (-1, 0, hy, hx), (0, 1, hx, hy), (0, -1, hx, hy)):
                t = np.arange(-half + step / 2, half, step)
                o = np.ones_like(t)
                rows.append(np.stack([cx + sx * off + (t if sx == 0 else 0 * t), cy + sy * off + (t if sy == 0 else 0 * t), sx * o, sy * o, i * o], 1))
        else:
            a = np.arange(0, 2 * math.pi, step / max(hx, step))
            rows.append(np.stack([cx + hx * np.cos(a), cy + hx * np.sin(a), np.cos(a), np.sin(a), i * np.ones_like(a)], 1))
    p = np.concatenate(rows)
    return p[rooms.holds(p[:, 0] + 0.012 * p[:, 2], p[:, 1] + 0.012 * p[:, 3])]


# ---- a run and its replay ----
class Frame:
    """The map's frame in the world: the first truth row's pose."""

    def __init__(self, x, y, h):
        self.x, self.y, self.c, self.s = x, y, math.cos(h), math.sin(h)

    def to_world(self, x, y):
        return self.x + self.c * x - self.s * y, self.y + self.s * x + self.c * y

    def to_map(self, x, y):
        dx, dy = x - self.x, y - self.y
        return self.c * dx + self.s * dy, -self.s * dx + self.c * dy


def load_truth(path):
    """({frame time in ms: (x, y, yaw)}, the first row's pose)"""
    rows = [line.split(",") for line in open(path).read().split("\n")[1:] if line]
    return {int(r[0]) // 1000000: (float(r[2]), float(r[3]), float(r[4])) for r in rows}, tuple(float(v) for v in rows[0][2:5])


def load_range(path):
    """slam-replay --range-csv: frames (t ms, used, pan, x, y, heading) and bands (frame, band, state, foot row, reach, x, y)."""
    frames, bands = [], []
    for line in open(path):
        v = line.split()
        if v[0] == "F":  # (the status may have spaces: the numbers are counted from the end)
            frames.append((float(v[1]), 1.0 if v[2] == "used" else 0.0) + tuple(float(z) for z in v[-7:-3]))
        else:
            bands.append((float(len(frames) - 1),) + tuple(float(z) for z in (v[2], v[3], v[4], v[5], v[8], v[9])))
    return np.array(frames), np.array(bands)


def load_grid(map_dir):
    g = np.zeros((2 * HALF, 2 * HALF), np.int16)
    for f in sorted(pathlib.Path(map_dir, "tiles").glob("*.bin")):
        b = f.read_bytes()
        tx, ty = struct.unpack_from("<ii", b)
        j, i = ty * 64 + HALF, tx * 64 + HALF
        g[j:j + 64, i:i + 64] = np.frombuffer(b, np.int8, 4096, 16).reshape(64, 64)
    return g


def load_conf(path):
    out = {}
    for line in open(path):
        k, eq, v = line.partition("=")
        if eq and not line.lstrip().startswith("#"):
            out[k.strip()] = v.strip()
    return out


def mount_of(conf):
    """(lens height m, tilt down deg, lens ahead of the pan axis m, the --set arguments that make the replay use them). A run made with the level
    camera model had its lens 50 mm ahead of the axis all the same (sim/worlds/parts/rover.xml): it is replayed with the pan mount that says so."""
    if conf.get("slam_cam_mount") == "pan":
        h, tilt = float(conf["slam_mount_height_mm"]) / 1000, float(conf.get("slam_mount_pitch_decideg", "0")) / 10
        ahead = float(conf.get("slam_mount_lens_ahead_mm", "27")) / 1000
        return h, tilt, ahead, ["--set", "slam_cam_ahead_mm=%d" % round(1000 * (HEAD_AHEAD + ahead))]
    h = float(conf["slam_cam_height_mm"]) / 1000
    keys = {"slam_cam_mount": "pan", "slam_mount_height_mm": round(1000 * h), "slam_mount_lens_ahead_mm": 50, "slam_cam_ahead_mm": 130,
            "slam_mount_gain_permille": 1000, "slam_mount_axis_pitch_decideg": 0, "slam_mount_axis_roll_decideg": 0,
            "slam_mount_pitch_decideg": 0, "slam_mount_roll_decideg": 0}
    return h, 0.0, 0.05, [a for k, v in keys.items() for a in ("--set", "%s=%s" % (k, v))]


def replay(tool, run, sets, out, true_pose):
    out.mkdir(parents=True, exist_ok=True)
    cmd = [str(tool), str(run / "rec"), "--conf", str(run / "slam.conf"), *sets, "--map", str(out), "--camera-only", "--truth", str(run / "truth.csv"),
           "--range-csv", str(out / "range.csv"), "--summary", str(out / "summary.txt")] + (["--true-pose"] if true_pose else [])
    p = subprocess.run(cmd, env={**os.environ, "ROVER_MOUNT": "conf", "ROVER_FLOOR_SCALE": "recording"}, stderr=subprocess.PIPE, text=True, check=False)
    if p.returncode != 0:
        raise SystemExit("%s: slam-replay failed:\n%s" % (run, p.stderr[-800:]))


# ---- the layer again, in numpy ----
class Geometry:
    """FloorGeometry of the half-size picture for a camera pitched by tilt degrees (down positive), no roll."""

    def __init__(self, height, tilt_deg):
        self.h, self.f, self.w, self.hh = height, 316.0, 324, 243
        self.st, self.ct = math.sin(math.radians(tilt_deg)), math.cos(math.radians(tilt_deg))
        near, far = [], []
        for r in range(64):
            a, b = self.row_x(243 - 2 * r), self.row_x(243 - 2 * (r + 1))
            if a is None or b is None or b > 2.4:
                break
            near.append(a)
            far.append(b)
        self.near, self.far, self.rows = np.array(near), np.array(far), len(near)
        self.eps = math.hypot(math.radians(1.0), 1.0 / self.f)
        self.x0 = (self.w - (self.w // 8) * 8) // 2

    def row_x(self, v):
        y = (v - 0.5 * self.hh) / self.f
        down = y * self.ct + self.st
        return None if down <= 1e-6 else (self.ct - y * self.st) * self.h / down

    def band_row(self, x, y):
        x = np.where(x > 0.01, x, 1.0)
        z = self.h * self.st + x * self.ct
        u, v = 0.5 * self.w - self.f * y / z, 0.5 * self.hh + self.f * (self.h * self.ct - x * self.st) / z
        return np.floor((u - self.x0) / 8).astype(int), np.floor((self.hh - v) / 2).astype(int)

    def sigma(self, x):
        return x * x * self.eps / self.h

    def weight(self, x):
        return np.minimum(1.0, CELL / np.maximum(self.sigma(x), 1e-9))


def lround(x):
    return (np.floor(np.abs(x) + 0.5) * np.sign(x)).astype(int)


def draw(frames, bands, geo, lens=0.0, poses=None, feet=None, max_mark=1.0, bottom=True):
    """FloorLayer::apply over the frames. lens: the lens ahead of the pan axis in the drawing (0: today's). poses: other poses for the frames.
    feet(k, b): (distance, row, state, reach) in place of the follower's. bottom False: a foot in the picture's bottom row marks nothing."""
    g = np.zeros((2 * HALF, 2 * HALF), np.int16)
    first = np.searchsorted(bands[:, 0], np.arange(len(frames) + 1))
    start = None
    for k, (_t, used, pan, x, y, h) in enumerate(frames):
        b = bands[first[k]:first[k + 1]]
        if not used or len(b) == 0:
            continue
        if poses is not None:
            x, y, h = poses[k]
        start = start or (x, y)
        state, foot, reach = b[:, 2], b[:, 3], b[:, 4]
        dist = np.where(state == 2, geo.near[np.maximum(foot, 0).astype(int)], 0.0)
        if feet is not None:
            dist, foot, state, reach = feet(k, b)
        a = h + pan
        c, s = math.cos(a), math.sin(a)
        ox, oy = x + HEAD_AHEAD * math.cos(h) + lens * c, y + HEAD_AHEAD * math.sin(h) + lens * s
        r = 1.25 * (max_mark + 0.1)
        ix, iy = np.meshgrid(np.arange(int((ox - r) // CELL), int((ox + r) // CELL) + 1), np.arange(int((oy - r) // CELL), int((oy + r) // CELL) + 1))
        dx, dy = (ix + 0.5) * CELL - ox, (iy + 0.5) * CELL - oy
        xa, yl = dx * c + dy * s, -dx * s + dy * c
        band, row = geo.band_row(xa, yl)
        ok = (xa >= geo.near[0]) & (xa < geo.far[-1]) & (xa <= max_mark) & (band >= 0) & (band < len(b)) & (row >= 0) & (row < geo.rows)
        band = np.clip(band, 0, len(b) - 1)
        d = dist[band]
        delta = np.zeros(ix.shape, int)
        mark = ok & (state[band] == 2) & (xa >= d) & (xa < d + CELL)
        delta[mark] = lround(3 * geo.weight(d[mark]))
        if not bottom:
            delta[mark & (foot[band] == 0)] = 0
        free = ok & ~mark & (((state[band] == 2) & (row < foot[band]) & (xa <= d - geo.sigma(d))) | ((state[band] == 1) & (row < reach[band])))
        delta[free] = -lround(4 * geo.weight(xa[free]))
        if math.hypot(x - start[0], y - start[1]) < 0.15:  # the blind strip at the start (declare_strip)
            edge, _ = geo.band_row(np.full(xa.shape, geo.near[0] + 1e-3), yl)
            q = (xa > 0) & (xa < geo.near[0]) & (edge >= 0) & (edge < len(b))
            edge = np.clip(edge, 0, len(b) - 1)
            delta[q & ((state[edge] == 1) | ((state[edge] == 2) & (foot[edge] > 0)))] = -4
        j, i = iy + HALF, ix + HALF
        c0 = g[j, i]
        c1 = np.clip(c0 + delta, -24, 12)
        c1 = np.where((delta < 0) & (xa > 0.75), np.maximum(c1, np.minimum(c0, -6)), c1)  # far_confirm_m
        g[j, i] = np.where(delta == 0, c0, c1)
    return g


# ---- the measures ----
def seen_faces(shapes, fc, frames, truth, lens, strip):
    """The face samples a used frame had in view: strip to 1 m ahead of the lens, in the field, facing it, nothing between."""
    seen = np.zeros(len(fc), bool)
    last = None
    for t, used, pan, *_ in frames:
        pose = truth.get(int(t))
        if not used or pose is None:
            continue
        x, y, h = pose
        a = h + pan
        key = (round(x / 0.03), round(y / 0.03), round(a / 0.06))
        if key == last:
            continue
        last = key
        ox, oy = x + HEAD_AHEAD * math.cos(h) + lens * math.cos(a), y + HEAD_AHEAD * math.sin(h) + lens * math.sin(a)
        dx, dy = fc[:, 0] - ox, fc[:, 1] - oy
        ax, ay = dx * math.cos(a) + dy * math.sin(a), -dx * math.sin(a) + dy * math.cos(a)
        i = np.nonzero(~seen & (ax > strip) & (ax < 1.0) & (np.abs(ay) < 0.5 * ax) & (dx * fc[:, 2] + dy * fc[:, 3] < 0))[0]
        if len(i):
            r = np.hypot(dx[i], dy[i])
            seen[i[cast(shapes, ox, oy, dx[i] / r, dy[i] / r) > r - 0.005]] = True
    return seen


def at(g, x, y):
    return g[np.floor(y / CELL).astype(int) + HALF, np.floor(x / CELL).astype(int) + HALF]


def solid_cells(shapes, frame, g):
    """(j, i) of the occupied cells that a solid touches."""
    j, i = np.nonzero(g >= OCCUPIED)
    t = np.zeros(len(i), bool)
    for a in SUB:
        for b in SUB:
            t |= inside(shapes, *frame.to_world((i - HALF + a) * CELL, (j - HALF + b) * CELL))
    return j[t], i[t]


def measure(shapes, rooms, fc, seen, frame, g, base=None):
    """{'walls' | 'frame': areas and lengths to be summed over runs, 'freed', 'true_cells', 'clearance'} of one grid."""
    j, i = np.nonzero(g >= OCCUPIED)
    sx, sy = np.meshgrid(SUB, SUB)
    px, py = frame.to_world((((i - HALF)[:, None] + sx.ravel()) * CELL).ravel(), (((j - HALF)[:, None] + sy.ravel()) * CELL).ravel())
    solid = ~rooms.holds(px, py)
    near, dist = np.empty(len(px), int), np.empty(len(px))
    for a in range(0, len(px), 2000):
        q = (px[a:a + 2000, None] - fc[None, :, 0]) ** 2 + (py[a:a + 2000, None] - fc[None, :, 1]) ** 2
        near[a:a + 2000], dist[a:a + 2000] = q.argmin(1), np.sqrt(q.min(1))
    mx, my = frame.to_map(fc[:, 0], fc[:, 1])
    nx, ny = frame.c * fc[:, 2] + frame.s * fc[:, 3], -frame.s * fc[:, 2] + frame.c * fc[:, 3]
    drawn, close = np.zeros(len(fc), bool), np.zeros(len(fc), bool)
    for z in np.arange(-0.0495, 0.301, 0.0125):
        drawn |= at(g, mx + nx * z, my + ny * z) >= OCCUPIED
    for ax in np.arange(-2, 3) * 0.025:
        for ay in np.arange(-2, 3) * 0.025:
            if math.hypot(ax, ay) <= 0.0501:
                close |= at(g, mx + ax, my + ay) >= OCCUPIED
    part = np.array([s[0].startswith("part_") for s in shapes])
    on_frame = part[fc[:, 4].astype(int)] & (np.abs(fc[:, 1]) < 0.40)
    out: dict = {}
    for name, m in (("walls", ~on_frame), ("frame", on_frame)):
        q = m[near] & (dist < 0.30)
        area = (CELL / 5) ** 2
        out[name] = {"drawn": 0.01 * float(drawn[m].sum()), "excess": area * float((q & ~solid).sum()), "far": area * float((q & ~solid & (dist > 0.05)).sum()),
                     "behind": area * float((q & solid).sum()), "seen": int((seen & m).sum()), "missed": int((seen & m & ~close).sum())}
    if part.any():
        cx, cy = frame.to_world((i - HALF + 0.5) * CELL, (j - HALF + 0.5) * CELL)
        q = np.abs(cy) < 1.0
        y = np.arange(-0.25, 0.2501, 0.01)
        out["clearance"] = min(float(np.max(np.min(np.hypot(x - cx[q][:, None], y[None] - cy[q][:, None]), 0))) if q.any() else 1.0
                               for x in np.arange(-0.30, 0.3001, 0.025))
    if base is not None:
        bj, bi = base
        out["true_cells"], out["freed"] = len(bi), int((g[bj, bi] <= FREE).sum())
    return out


def causes(shapes, frames, bands, truth, geo, lens, filter_poses):
    """{name: arguments of draw()}: the layer as it is, and with one cause taken out at a time."""
    def true_x(k, b):
        x, y, h = truth[int(frames[k, 0])]
        a = h + frames[k, 2]
        be = np.arctan2(b[:, 6], b[:, 5])
        return cast(shapes, x + HEAD_AHEAD * math.cos(h) + lens * math.cos(a), y + HEAD_AHEAD * math.sin(h) + lens * math.sin(a),
                    np.cos(a + be), np.sin(a + be)) * np.cos(be)

    def exact(k, b):   # the foot where the surface is
        x = true_x(k, b)
        f, clear = np.searchsorted(geo.far, x, side="right"), x >= geo.far[-1]
        return np.where(clear, 0, x), np.where(clear, -1, f + 1), np.where(clear, 1, 2), np.where(clear, geo.rows, f)

    def rows(k, b):    # a perfect follower on the picture's cell rows
        x = true_x(k, b)
        f, clear = np.searchsorted(geo.far, x, side="right"), x >= geo.far[-1]
        f = np.minimum(f, geo.rows - 1)
        return np.where(clear, 0, geo.near[f]), np.where(clear, -1, f), np.where(clear, 1, 2), np.where(clear, geo.rows, f)

    return {"as drawn today": {}, "lens at its place": {"lens": lens}, "exact range, lens as today": {"feet": exact},
            "lens, perfect cell rows": {"lens": lens, "feet": rows}, "lens, exact range": {"lens": lens, "feet": exact},
            "no bottom-row feet": {"bottom": False}, "marks to 0.75 m only": {"max_mark": 0.75}, "the filter's pose": {"poses": filter_poses}}


def study(run, tool, out):
    """{cause: measure()} of one run."""
    world = json.loads((run / "result.json").read_text())["world"]
    height, tilt, lens, sets = mount_of(load_conf(run / "slam.conf"))
    shapes = footprints(world)
    truth, origin = load_truth(run / "truth.csv")
    rooms = Rooms(shapes, origin[0], origin[1])
    fc = faces(shapes, rooms)
    frame, geo = Frame(*origin), Geometry(height, tilt)
    replay(tool, run, sets, out / "true", True)
    replay(tool, run, sets, out / "filter", False)
    frames, bands = load_range(out / "true" / "range.csv")
    by_time = {int(f[0]): f[3:6] for f in load_range(out / "filter" / "range.csv")[0]}
    poses = [by_time.get(int(f[0]), f[3:6]) for f in frames]
    known = np.array([int(t) in truth for t in frames[:, 0]])
    frames[~known, 1] = 0
    seen = seen_faces(shapes, fc, frames, truth, lens, geo.near[0])
    got: dict = {}
    base = None
    for name, args in causes(shapes, frames, bands, truth, geo, lens, poses).items():
        g = draw(frames, bands, geo, **args)
        if base is None:
            ref = load_grid(out / "true")
            differ, cells = int((g != ref).sum()), int(((g != 0) | (ref != 0)).sum())
            if differ > MAX_DIFFER * cells:
                raise SystemExit("%s: the numpy copy and the replay's grid differ in %d of %d cells: apply() has changed?" % (run, differ, cells))
            base = solid_cells(shapes, frame, g)
        got[name] = measure(shapes, rooms, fc, seen, frame, g, base)
    return got


def table(results):
    lines = []
    for part in ("walls", "frame"):
        lines.append("%-28s %8s %8s %8s %8s %8s   %s" % (part, "drawn m", "excess", "> 5 cm", "behind", "missed", "freed" if part == "walls" else "clearance m"))
        for name in results[0]:
            rows = [r[name] for r in results]
            s = {k: sum(r[part][k] for r in rows) for k in rows[0][part]}
            if s["drawn"] <= 0:
                continue
            tail = ("%d of %d" % (sum(r["freed"] for r in rows), sum(r["true_cells"] for r in rows)) if part == "walls"
                    else " ".join("%.3f" % r["clearance"] for r in rows if "clearance" in r))
            lines.append("  %-26s %8.1f %8.2f %8.2f %8.2f %7.1f%%   %s" % (name, s["drawn"], *(100 * s[k] / s["drawn"] for k in ("excess", "far", "behind")),
                                                                          100 * s["missed"] / max(s["seen"], 1), tail))
    return "\n".join(lines)


def main():
    ap = argparse.ArgumentParser(description=(__doc__ or "").split("\n")[0])
    ap.add_argument("--replay", type=pathlib.Path, default=HERE.parent / "build/roverslam/slam-replay")
    ap.add_argument("--out", type=pathlib.Path, required=True, help="where the replays' maps go")
    ap.add_argument("runs", nargs="+", type=pathlib.Path)
    a = ap.parse_args()
    results = []
    for n, run in enumerate(a.runs):
        results.append(study(run, a.replay, a.out / ("%02d" % n)))
        print("%s: done" % run, file=sys.stderr)
    print(table(results))
    return 0


if __name__ == "__main__":
    sys.exit(main())
