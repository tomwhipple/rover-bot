#!/usr/bin/env python3
"""The map-accuracy benchmark (rover-bot#46, #45; docs/2026-12-12-map-accuracy.md): an exploring run of the real roverslam in the twin, scored
against the twin's truth.

    map_accuracy.py run  --world W [--seeds 1 2 3 4 5] [--sim-limit S] --out DIR [--profile twin|rehearse] [--set KEY=VALUE ...] [--twin-arg A ...]
    map_accuracy.py score RUNDIR --world W            (scores a finished run again, from its files)
    map_accuracy.py summary DIR [DIR ...]             (the runs of those directories, one table and the summary over the seeds)

A run is sim/explore_run.py's (the explorer's own onboard rule, no director; the twin's gyro, a recording, the saved map, the home marker fix on),
and what is scored comes from its files: truth.csv (the twin's true pose at every camera frame), rec/odom.csv (the filter's pose and sd at every
frame), the saved map's manifest (the stations), the map dump (the grid at the end), rec/home-fixes.csv.

What it reports (the frame is the one the run started in; the truth is turned into it):
  pose        position error (mm) and heading error (deg) at every odometry row: end, maximum, per metre of true path, per pivot; and at the
              stations of the saved map (the pose the map holds: what a correction would have moved)
  by phase    what each kind of motion (drive, pivot, rest by the commanded wheel PWM of the truth log) added to the end error: the sum of the
              error's increments over the rows of that phase (position along the true step = scale, across it = heading; heading in degrees)
  sd          the filter's stated sd against the real error: rms error over rms sd, per axis and in heading, over the run and over its last
              third, and the share of errors within 1 and 2 sd
  map         the occupied cells of the saved grid (log-odds at or above 24) against the world's true surfaces (explore_run's shapes): the distance
              of each to the nearest true surface, median and 95 %; the share of the true surface within reach (1.5 m of the path, in view of
              it) that has an occupied cell within 0.10 m; the free cells (log-odds at or below -8) that lie inside a true solid. The same after the
              best rigid alignment of the occupied cells to the surfaces (trimmed ICP): what remains is blur, what was removed is drift
  loop        the same true surface point, seen from two stations with 60 s or more between them, put on the map by each station's pose: the
              distance between the two places (the "1.2 m apart" of the real rover), median and maximum over station pairs
  home        each home marker fix: size (m), the pose error just before and just after it
Standard library and numpy only (and mujoco, through explore_run, for the world's shapes).
"""
import argparse
import csv
import glob
import json
import math
import pathlib
import struct
import sys

from typing import Any, Dict

import numpy as np

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

CELL = 0.05
OCC_AT = 24
FREE_AT = -8
WORLDS = {
    # name: (world, start x y yaw, sim limit s)
    "lab_home": ("lab_2026_12_07_home", (-2.2, 0.0, 0.0), 420.0),
    "lab_home_mid": ("lab_2026_12_07_home_mid", (-1.1, 0.0, 0.0), 420.0),
    "doorway_home": ("doorway_home", (-2.5, 0.0, 0.0), 700.0),
}
# The explorer's box (explore_run's default is the world's twin_room, room A of the doorway worlds): both rooms and the doorway between them
BOXES = {"doorway_home": (-3.0, -2.0, 3.55, 2.0)}
# The floor scale (thousandths) a rehearsal's front end reads this world's floor with. The lab's is the rehearsal's default (1000); the doorway worlds'
# procedural carpet and tiles are read 1.27 times too long at 1000 (drive scale 1.27 over 8.8 m, 2026-12-12), and 730 gives the lab's 0.93.
# The twin's own floor scale: the plain carpet's fit reads 0.73 of the truth in the doorway world; the resolvable carpet's fit reads 1.3 times the truth with the
# floor scale at 1000 (drive scale 1.32 in both worlds, docs/2026-12-12-drive-scale.md section 4), so 760 makes the drives right on average (--set overrides).
# (760 is the OLD mast's: the resolvable carpet's scale depends on the mount, so it is kept by mount: RESOLVABLE_FLOOR_SCALE. The new head's is measured
# in docs/2026-12-14-new-head-geometry.md.)
RESOLVABLE_FLOOR_SCALE = {"old": "760", "new": "910"}  # new: 1000 / 1.10 (make twin-leg on the resolvable carpet reads 1.10 at 1000: 2 runs, docs/2026-12-14-new-head-geometry.md)
WORLD_CONF: dict[Any, dict[str, str]] = {"doorway_home": {"slam_floor_scale_permille": "730"}}
TILE_BYTES = 4116


def wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


# ---------------------------------------------------------------------------------------------------------------- loading

def load_truth(path, start):
    """The truth log as arrays in the start frame: boot ns, x, y, heading (rad, unwrapped), the wheel PWMs."""
    rows = list(csv.DictReader(open(path)))
    t = np.array([int(r["boot_ns"]) for r in rows], dtype=np.int64)
    x = np.array([float(r["x"]) for r in rows])
    y = np.array([float(r["y"]) for r in rows])
    yaw = np.unwrap(np.array([float(r["yaw"]) for r in rows]))
    sx, sy, syaw = start[0], start[1], math.radians(start[2])
    c, s = math.cos(-syaw), math.sin(-syaw)
    dx, dy = x - sx, y - sy
    return dict(t=t, x=c * dx - s * dy, y=s * dx + c * dy, h=yaw - syaw,
                lp=np.array([int(r["left_pwm"]) for r in rows]), rp=np.array([int(r["right_pwm"]) for r in rows]))


def truth_at(truth, t_ns):
    t = truth["t"].astype(np.float64)
    q = np.asarray(t_ns, dtype=np.float64)
    return np.interp(q, t, truth["x"]), np.interp(q, t, truth["y"]), np.interp(q, t, truth["h"])


def load_odom(path):
    rows = list(csv.DictReader(open(path)))
    f = lambda k: np.array([float(r[k]) for r in rows])  # noqa: E731
    return dict(t=np.array([int(r["t_ns"]) for r in rows], dtype=np.int64), x=f("x_mm") / 1000, y=f("y_mm") / 1000,
                h=np.unwrap(np.radians(f("heading_deg"))), sx=f("sd_x_mm") / 1000, sy=f("sd_y_mm") / 1000, sh=np.radians(f("sd_heading_deg")),
                driven=f("driven"))


def load_stations(mapdir):
    """[(id, x, y, h, boot_ns)] of the newest saved revision's stations (the pose the map holds) and {id: (x, y, h)} of the odometry's own."""
    revs = sorted(p for p in pathlib.Path(mapdir).glob("*/rev-*") if not p.name.endswith(".tmp"))
    if not revs:
        return [], {}
    st, od = [], {}
    for ln in (revs[-1] / "manifest").read_text().splitlines():
        f = ln.split()
        if not f:
            continue
        if f[0] == "station":
            st.append((int(f[1]), float(f[2]), float(f[3]), float(f[4]), int(f[14])))
        elif f[0] == "odom":
            od[int(f[1])] = (float(f[2]), float(f[3]), float(f[4]))
    return st, od


def load_tiles(dump_dir):
    """{(tx, ty): int8 64x64} of a --map-dump directory (one map-store record per tile file)."""
    out = {}
    for p in glob.glob(str(pathlib.Path(dump_dir) / "tiles" / "t_*.bin")):
        b = pathlib.Path(p).read_bytes()
        if len(b) != TILE_BYTES:
            continue
        tx, ty = struct.unpack_from("<ii", b, 0)
        out[(tx, ty)] = np.frombuffer(b, dtype=np.int8, count=4096, offset=16).reshape(64, 64)
    return out


def load_home_fixes(log_path):
    """[(dx, dy, turn_deg)] of the home fixes applied, from roverslam's log ("home fix: the map frame moved by (dx, dy) m, the pose D m, turn T deg"):
    an exploring run writes no home-fixes.csv (the service's run directory does)."""
    import re
    p = pathlib.Path(log_path)
    if not p.exists():
        return []
    return [(float(m.group(1)), float(m.group(2)), float(m.group(3))) for m in
            re.finditer(r"home fix: the map frame moved by \((-?[\d.]+), (-?[\d.]+)\) m, the pose [\d.]+ m, turn (-?[\d.]+) deg", p.read_text())]


# ---------------------------------------------------------------------------------------------------------------- the world

def world_in_start_frame(world, start):
    """The world's shapes (explore_run.world_shapes) and a function that gives the signed distance of start-frame points to the nearest."""
    import explore_run as er
    shapes = er.world_shapes(world)

    def sdf(x, y):
        wx, wy = er.from_start_frame(start, x, y)
        return er.sdf_shapes(shapes, wx, wy)
    return shapes, sdf


def surface_points(shapes, step=0.025):
    """Points along every shape's boundary in the world frame (not those inside another shape), as an (n, 2) array."""
    import explore_run as er
    pts = []
    for s in shapes:
        if s[0] == "box":
            _, cx, cy, hx, hy = s
            for (x0, y0, x1, y1) in ((cx - hx, cy - hy, cx + hx, cy - hy), (cx - hx, cy + hy, cx + hx, cy + hy),
                                     (cx - hx, cy - hy, cx - hx, cy + hy), (cx + hx, cy - hy, cx + hx, cy + hy)):
                n = max(2, int(math.hypot(x1 - x0, y1 - y0) / step) + 1)
                pts += list(zip(np.linspace(x0, x1, n), np.linspace(y0, y1, n)))
        else:
            _, cx, cy, r = s
            n = max(8, int(2 * math.pi * r / step))
            a = np.linspace(0, 2 * math.pi, n, endpoint=False)
            pts += list(zip(cx + r * np.cos(a), cy + r * np.sin(a)))
    p = np.array(pts)
    keep = er.sdf_shapes(shapes, p[:, 0], p[:, 1]) > -0.004
    return p[keep]


def visible(sdf, frm, pts, reach=1.5, steps=100):
    """Which of pts (start frame) can be seen from the point frm: within `reach`, on a straight line that stays out of every shape (sphere trace)."""
    d = pts - frm
    dist = np.hypot(d[:, 0], d[:, 1])
    ux, uy = d[:, 0] / np.maximum(dist, 1e-9), d[:, 1] / np.maximum(dist, 1e-9)
    tt = np.zeros(len(pts))
    state = np.where(dist > reach, 2, 0)          # 0 running, 1 seen, 2 blocked or too far
    for _ in range(steps):
        run = state == 0
        if not run.any():
            break
        s = sdf(frm[0] + tt * ux, frm[1] + tt * uy)
        reached = run & (tt >= dist - 0.03)
        state[reached] = 1
        state[run & ~reached & (s <= 0.004)] = 2
        tt = np.where(state == 0, tt + np.maximum(s, 0.01), tt)
    return state == 1


# ---------------------------------------------------------------------------------------------------------------- scoring

def pose_scores(truth, odom, home_fixes_ns=()):
    """The pose error of the filter at every odometry row against the truth, by phase of the truth's wheel commands."""
    n = len(odom["t"])
    tx, ty, th = truth_at(truth, odom["t"])
    ex, ey = odom["x"] - tx, odom["y"] - ty
    eh = wrap(odom["h"] - th)
    e = np.hypot(ex, ey)
    # truth path and phases (the PWM at the row's time, by the nearest truth row)
    idx = np.clip(np.searchsorted(truth["t"], odom["t"]), 0, len(truth["t"]) - 1)
    lp, rp = truth["lp"][idx], truth["rp"][idx]
    phase = np.where(lp * rp < 0, 2, np.where((lp != 0) | (rp != 0), 1, 0))   # 0 rest, 1 drive, 2 pivot
    step = np.hypot(np.diff(tx), np.diff(ty))
    path = np.concatenate([[0.0], np.cumsum(step)])
    # pivots: episodes of phase 2 (gaps under 0.3 s merged)
    piv = phase == 2
    n_piv = 0
    last_t = -1e18
    for i in range(n):
        if piv[i]:
            if odom["t"][i] - last_t > 0.3e9:
                n_piv += 1
            last_t = odom["t"][i]
    turn = float(np.degrees(np.sum(np.abs(np.diff(th)))))
    out: Dict[str, Any] = dict(rows=n, path_m=float(path[-1]), pivots=n_piv, turn_deg=turn,
               end_mm=float(e[-1] * 1000), end_deg=float(np.degrees(eh[-1])), max_mm=float(e.max() * 1000),
               max_deg=float(np.degrees(np.abs(eh).max())), mean_mm=float(e.mean() * 1000))
    out["end_mm_per_m"] = out["end_mm"] / max(path[-1], 0.05)
    out["max_mm_per_m"] = out["max_mm"] / max(path[-1], 0.05)
    out["end_mm_per_pivot"] = out["end_mm"] / max(n_piv, 1)
    out["end_deg_per_pivot"] = abs(out["end_deg"]) / max(n_piv, 1)
    # growth: error = k * path (least squares through the origin)
    out["growth_mm_per_m"] = float(1000 * (e * path).sum() / max((path * path).sum(), 1e-9))
    # by phase: the increments of the error over the rows of each phase
    iv = np.arange(n - 1)
    ph = phase[iv]
    dex, dey, deh = np.diff(ex), np.diff(ey), np.diff(eh)
    stx, sty = np.diff(tx), np.diff(ty)
    sl = np.hypot(stx, sty)
    ux, uy = np.where(sl > 1e-6, stx / np.maximum(sl, 1e-9), 1.0), np.where(sl > 1e-6, sty / np.maximum(sl, 1e-9), 0.0)
    along = dex * ux + dey * uy
    across = -dex * uy + dey * ux
    by: Dict[str, Any] = {}
    for k, name in ((1, "drive"), (2, "pivot"), (0, "rest")):
        m = ph == k
        by[name] = dict(rows=int(m.sum()), path_m=float(sl[m].sum()), dx_mm=float(dex[m].sum() * 1000), dy_mm=float(dey[m].sum() * 1000),
                        vec_mm=float(math.hypot(dex[m].sum(), dey[m].sum()) * 1000), along_mm=float(along[m].sum() * 1000),
                        across_mm=float(across[m].sum() * 1000), dh_deg=float(np.degrees(deh[m].sum())),
                        abs_dh_deg=float(np.degrees(np.abs(deh[m]).sum())))
    out["by_phase"] = by
    out["drive_scale"] = 1.0 + by["drive"]["along_mm"] / 1000.0 / by["drive"]["path_m"] if by["drive"]["path_m"] > 0.2 else float("nan")  # est along-track path over the true, drives only
    # the stated sd
    zx, zy, zh = ex / np.maximum(odom["sx"], 1e-6), ey / np.maximum(odom["sy"], 1e-6), eh / np.maximum(odom["sh"], 1e-6)
    late = np.arange(n) >= (2 * n) // 3
    sdd: Dict[str, Any] = {}
    for name, m in (("all", np.ones(n, bool)), ("late", late)):
        z = np.concatenate([zx[m], zy[m]])
        zhh = zh[m]
        sdd[name] = dict(ratio_pos=float(np.sqrt(np.mean(np.concatenate([ex[m], ey[m]]) ** 2) / np.mean(np.concatenate([odom["sx"][m], odom["sy"][m]]) ** 2))),
                         ratio_head=float(np.sqrt(np.mean(eh[m] ** 2) / np.mean(odom["sh"][m] ** 2))),
                         within1_pos=float(np.mean(np.abs(z) <= 1)), within2_pos=float(np.mean(np.abs(z) <= 2)),
                         within1_head=float(np.mean(np.abs(zhh) <= 1)), within2_head=float(np.mean(np.abs(zhh) <= 2)),
                         sd_pos_mm=float(1000 * np.sqrt(np.mean(np.concatenate([odom["sx"][m], odom["sy"][m]]) ** 2))))
    out["sd"] = sdd
    # error by distance driven: at 25, 50, 75, 100 % of the path
    out["err_at_path_mm"] = {("%d%%" % q): float(e[np.searchsorted(path, path[-1] * q / 100.0).clip(0, n - 1)] * 1000) for q in (25, 50, 75, 100)}
    out["_arrays"] = dict(ex=ex, ey=ey, eh=eh, path=path, tx=tx, ty=ty, th=th)
    return out


def station_scores(truth, stations, odom_st):
    rows = []
    for (i, x, y, h, t) in stations:
        tx, ty, th = truth_at(truth, [t])
        d_pos = math.hypot(x - tx[0], y - ty[0])
        d_head = math.degrees(abs(wrap(h - th[0])))
        eo = None
        if i in odom_st:
            ox, oy, oh = odom_st[i]
            eo = math.hypot(ox - tx[0], oy - ty[0])
        rows.append((i, d_pos, d_head, eo))
    if not rows:
        return dict(n=0)
    e = np.array([r[1] for r in rows])
    eh = np.array([r[2] for r in rows])
    return dict(n=len(rows), mean_mm=float(e.mean() * 1000), max_mm=float(e.max() * 1000), last_mm=float(e[-1] * 1000),
                mean_deg=float(eh.mean()), max_deg=float(eh.max()), last_deg=float(eh[-1]),
                odom_mean_mm=float(np.mean([r[3] for r in rows if r[3] is not None]) * 1000) if any(r[3] is not None for r in rows) else None)


def occupied_points(tiles, thresh=OCC_AT, below=False):
    pts = []
    for (tx, ty), c in tiles.items():
        iy, ix = np.nonzero(c <= thresh if below else c >= thresh)
        if len(ix):
            pts.append(np.stack([(tx * 64 + ix + 0.5) * CELL, (ty * 64 + iy + 0.5) * CELL], axis=1))
    return np.concatenate(pts) if pts else np.zeros((0, 2))


def nearest_surface(sdf, p, eps=1e-3):
    """The nearest point on a true surface to each p (start frame): p minus the signed distance along its gradient."""
    d = sdf(p[:, 0], p[:, 1])
    gx = (sdf(p[:, 0] + eps, p[:, 1]) - sdf(p[:, 0] - eps, p[:, 1])) / (2 * eps)
    gy = (sdf(p[:, 0], p[:, 1] + eps) - sdf(p[:, 0], p[:, 1] - eps)) / (2 * eps)
    return np.stack([p[:, 0] - d * gx, p[:, 1] - d * gy], axis=1), d


def align_rigid(sdf, p, iters=60, trim=0.5):
    """Trimmed ICP of the points to the true surfaces: (R, t) with p' = R p + t, and the aligned points."""
    r, t = np.eye(2), np.zeros(2)
    q = p.copy()
    for _ in range(iters):
        tgt, d = nearest_surface(sdf, q)
        m = np.abs(d) < trim
        if m.sum() < 10:
            break
        a, b = q[m], tgt[m]
        ca, cb = a.mean(0), b.mean(0)
        u, _, vt = np.linalg.svd((a - ca).T @ (b - cb))
        rr = vt.T @ u.T
        if np.linalg.det(rr) < 0:
            vt[-1] *= -1
            rr = vt.T @ u.T
        tt = cb - rr @ ca
        q = (rr @ q.T).T + tt
        r, t = rr @ r, rr @ t + tt
    return r, t, q


def pct(a, q):
    return float(np.percentile(a, q)) if len(a) else float("nan")


def map_scores(tiles, shapes, sdf, truth, start):
    import explore_run as er
    occ = occupied_points(tiles)
    out: Dict[str, Any] = dict(occupied=int(len(occ)))
    if len(occ) < 10:
        return out
    d = np.abs(sdf(occ[:, 0], occ[:, 1]))
    out.update(raw_median_mm=float(np.median(d) * 1000), raw_p95_mm=pct(d, 95) * 1000, raw_mean_mm=float(d.mean() * 1000))
    r, t, q = align_rigid(sdf, occ)
    da = np.abs(sdf(q[:, 0], q[:, 1]))
    out.update(aligned_median_mm=float(np.median(da) * 1000), aligned_p95_mm=pct(da, 95) * 1000,
               align_shift_mm=float(np.hypot(*t) * 1000), align_turn_deg=float(math.degrees(math.atan2(r[1, 0], r[0, 0]))))
    # coverage of the true surface within reach
    sp_w = surface_points(shapes)
    sp = np.stack(er.to_start_frame(start, sp_w[:, 0], sp_w[:, 1]), axis=1)
    path = np.stack([truth["x"], truth["y"]], axis=1)
    keep = [0]
    for i in range(1, len(path)):
        if np.hypot(*(path[i] - path[keep[-1]])) >= 0.2:
            keep.append(i)
    seen = np.zeros(len(sp), bool)
    for i in keep:
        seen |= visible(sdf, path[i], sp)
    n_seen = int(seen.sum())
    # mapped: an occupied cell within 0.10 m of the surface point
    mapped = np.zeros(len(sp), bool)
    idx = np.nonzero(seen)[0]
    for a in range(0, len(idx), 512):
        ch = idx[a:a + 512]
        dd = np.hypot(sp[ch, None, 0] - occ[None, :, 0], sp[ch, None, 1] - occ[None, :, 1])
        mapped[ch] = (dd.min(axis=1) <= 0.10)
    out["reach_points"] = n_seen
    out["mapped_share"] = float(mapped.sum() / max(n_seen, 1))
    mapped_al = np.zeros(len(sp), bool)
    for a in range(0, len(idx), 512):
        ch = idx[a:a + 512]
        dd = np.hypot(sp[ch, None, 0] - q[None, :, 0], sp[ch, None, 1] - q[None, :, 1])
        mapped_al[ch] = (dd.min(axis=1) <= 0.10)
    out["mapped_share_aligned"] = float(mapped_al.sum() / max(n_seen, 1))
    fr = occupied_points(tiles, FREE_AT, below=True)
    if len(fr):
        out["free_cells"] = int(len(fr))
        out["free_in_solid"] = float((sdf(fr[:, 0], fr[:, 1]) <= 0.0).mean())
    return out


def loop_scores(truth, stations, sdf, shapes, start, min_gap_s=60.0):
    """The same true surface point put on the map from two stations: the distance between the two places."""
    import explore_run as er
    if len(stations) < 2:
        return dict(pairs=0)
    sp_w = surface_points(shapes, step=0.1)
    sp = np.stack(er.to_start_frame(start, sp_w[:, 0], sp_w[:, 1]), axis=1)
    info = []
    for (i, x, y, h, t) in stations:
        tx, ty, th = truth_at(truth, [t])
        tp = np.array([tx[0], ty[0]])
        vis = visible(sdf, tp, sp, reach=2.5)
        info.append((t, tp, th[0], np.array([x, y]), h, vis))
    allp, latep = [], []
    for a in range(len(info)):
        for b in range(a + 1, len(info)):
            ta, pa, tha, ea, ha, va = info[a]
            tb, pb, thb, eb, hb, vb = info[b]
            m = va & vb
            if m.sum() < 5:
                continue
            L = sp[m]

            def put(tp, tth, ep, eh):
                d = L - tp
                c, s = math.cos(-tth), math.sin(-tth)
                local = np.stack([c * d[:, 0] - s * d[:, 1], s * d[:, 0] + c * d[:, 1]], axis=1)
                c2, s2 = math.cos(eh), math.sin(eh)
                return ep + np.stack([c2 * local[:, 0] - s2 * local[:, 1], s2 * local[:, 0] + c2 * local[:, 1]], axis=1)
            dist = np.hypot(*(put(pa, tha, ea, ha) - put(pb, thb, eb, hb)).T)
            v = float(np.median(dist))
            allp.append(v)
            if (tb - ta) / 1e9 >= min_gap_s:
                latep.append(v)
    out: Dict[str, Any] = dict(pairs=len(allp), late_pairs=len(latep))
    if allp:
        out.update(all_median_mm=float(np.median(allp) * 1000), all_max_mm=float(np.max(allp) * 1000))
    if latep:
        out.update(late_median_mm=float(np.median(latep) * 1000), late_max_mm=float(np.max(latep) * 1000))
    return out


def home_scores(truth, odom, fixes):
    """Each fix's size and the pose error against truth just before and just after it. The fix is found in odom.csv as the first step (after the
    previous fix) that is at least half the fix's size and 3 cm: the filter's pose jumps when the map frame moves."""
    out = []
    step = np.hypot(np.diff(odom["x"]), np.diff(odom["y"]))
    n = len(odom["t"])
    ex, ey = odom["x"] - truth_at(truth, odom["t"])[0], odom["y"] - truth_at(truth, odom["t"])[1]
    err = np.hypot(ex, ey)
    from_row = 0
    for (dx, dy, turn) in fixes:
        size = math.hypot(dx, dy)
        # The fix moves the MAP frame, not the filter's own pose (odom.csv does not jump), and the log has no time: the fix is put where it
        # would have been best, the row after the previous fix where the filter's error vector plus the fix is smallest (rows where the pose is
        # at least half the fix's size off). before = the error there, after = what is left.
        res = np.hypot(ex + dx, ey + dy)
        res[:from_row] = np.inf
        res[err < 0.5 * size] = np.inf
        if not np.isfinite(res).any():
            out.append(dict(size_m=size, turn_deg=turn, before_mm=float("nan"), after_mm=float("nan"), found=False))
            continue
        i = int(np.argmin(res))
        from_row = i + 1
        out.append(dict(size_m=size, turn_deg=turn, before_mm=float(err[i] * 1000), after_mm=float(res[i] * 1000), found=True))
    return out


def score_run(rundir, world_key, start=None):
    rundir = pathlib.Path(rundir)
    world = WORLDS[world_key][0] if world_key in WORLDS else world_key
    start = start or (WORLDS[world_key][1] if world_key in WORLDS else (-2.5, 0.0, 0.0))
    shapes, sdf = world_in_start_frame(world, start)
    truth = load_truth(rundir / "truth.csv", start)
    odom = load_odom(rundir / "rec" / "odom.csv")
    maps = rundir.parent / "maps" if (rundir.parent / "maps").exists() else rundir / "maps"
    stations, odom_st = load_stations(maps)
    tiles = load_tiles(rundir / "map")
    res = dict(run=rundir.name, world=world)
    res["pose"] = pose_scores(truth, odom)
    arrays = res["pose"].pop("_arrays")
    res["stations"] = station_scores(truth, stations, odom_st)
    res["map"] = map_scores(tiles, shapes, sdf, truth, start)
    res["loop"] = loop_scores(truth, stations, sdf, shapes, start)
    res["home"] = home_scores(truth, odom, load_home_fixes(rundir / "roverslam.log"))
    np.savez_compressed(rundir / "pose_error.npz", **arrays)
    (rundir / "map_accuracy.json").write_text(json.dumps(res, indent=1))
    return res


# ---------------------------------------------------------------------------------------------------------------- tables

def table(res):
    p, s, m, lp = res["pose"], res["sd"] if "sd" in res else res["pose"]["sd"], res["map"], res["loop"]
    L = ["run %s (%s): path %.1f m, %d pivots, %.0f deg turned, %d odometry rows" % (res["run"], res["world"], p["path_m"], p["pivots"], p["turn_deg"], p["rows"])]
    L.append("  pose     end %.0f mm %.1f deg | max %.0f mm %.1f deg | %.0f mm/m (end) %.0f mm/m (max, growth fit %.0f) | %.0f mm and %.2f deg per pivot (end)" % (
        p["end_mm"], p["end_deg"], p["max_mm"], p["max_deg"], p["end_mm_per_m"], p["max_mm_per_m"], p["growth_mm_per_m"], p["end_mm_per_pivot"], p["end_deg_per_pivot"]))
    L.append("  drive scale (estimate along the true step / true path, drives only) %.3f" % p["drive_scale"])
    L.append("  at path  " + "  ".join("%s %.0f mm" % kv for kv in p["err_at_path_mm"].items()))
    st = res["stations"]
    if st.get("n"):
        L.append("  stations %d: map pose error mean %.0f max %.0f last %.0f mm, heading mean %.1f max %.1f deg (odometry's own mean %s mm)" % (
            st["n"], st["mean_mm"], st["max_mm"], st["last_mm"], st["mean_deg"], st["max_deg"], "%.0f" % st["odom_mean_mm"] if st["odom_mean_mm"] is not None else "-"))
    for k in ("all", "late"):
        d = p["sd"][k]
        L.append("  sd %-4s  error/sd rms: position %.2f heading %.2f | within 1 sd %.0f%% (heading %.0f%%), 2 sd %.0f%% (heading %.0f%%) | stated sd %.0f mm" % (
            k, d["ratio_pos"], d["ratio_head"], 100 * d["within1_pos"], 100 * d["within1_head"], 100 * d["within2_pos"], 100 * d["within2_head"], d["sd_pos_mm"]))
    for k, v in p["by_phase"].items():
        L.append("  phase %-5s %4d rows, true path %.2f m: error added %.0f mm (along %+.0f, across %+.0f), heading %+.1f deg (abs sum %.1f)" % (
            k, v["rows"], v["path_m"], v["vec_mm"], v["along_mm"], v["across_mm"], v["dh_deg"], v["abs_dh_deg"]))
    if "raw_median_mm" in m:
        L.append("  map      %d occupied: median %.0f p95 %.0f mm | aligned median %.0f p95 %.0f mm (shift %.0f mm, turn %.1f deg) | true surface in reach mapped %.0f%% (aligned %.0f%%) of %d | free in solid %s" % (
            m["occupied"], m["raw_median_mm"], m["raw_p95_mm"], m["aligned_median_mm"], m["aligned_p95_mm"], m["align_shift_mm"], m["align_turn_deg"],
            100 * m["mapped_share"], 100 * m["mapped_share_aligned"], m["reach_points"], "%.1f%%" % (100 * m["free_in_solid"]) if "free_in_solid" in m else "-"))
    else:
        L.append("  map      %d occupied cells: too few to score" % m.get("occupied", 0))
    if lp.get("pairs"):
        L.append("  loop     %d station pairs, %d with 60 s or more between: median disagreement %.0f mm (max %.0f); late pairs median %s max %s mm" % (
            lp["pairs"], lp["late_pairs"], lp["all_median_mm"], lp["all_max_mm"], "%.0f" % lp["late_median_mm"] if "late_median_mm" in lp else "-",
            "%.0f" % lp["late_max_mm"] if "late_max_mm" in lp else "-"))
    h = res["home"]
    L.append("  home     %d fixes applied%s" % (len(h), ": " + ", ".join("%.0f mm (err %.0f -> %.0f)" % (f["size_m"] * 1000, f["before_mm"], f["after_mm"]) for f in h[:8]) if h else ""))
    return "\n".join(L)


def summary(results):
    def col(f):
        v = []
        for r in results:
            try:
                x = f(r)
            except (KeyError, TypeError):
                continue
            if x is not None and not (isinstance(x, float) and math.isnan(x)):
                v.append(x)
        return v

    rows = [
        ("path m", lambda r: r["pose"]["path_m"], "%.1f"),
        ("pivots", lambda r: r["pose"]["pivots"], "%.0f"),
        ("end pos mm", lambda r: r["pose"]["end_mm"], "%.0f"),
        ("end heading deg (abs)", lambda r: abs(r["pose"]["end_deg"]), "%.1f"),
        ("max pos mm", lambda r: r["pose"]["max_mm"], "%.0f"),
        ("max pos mm per m driven", lambda r: r["pose"]["max_mm_per_m"], "%.0f"),
        ("growth fit mm per m", lambda r: r["pose"]["growth_mm_per_m"], "%.0f"),
        ("drive scale (estimate / truth)", lambda r: r["pose"]["drive_scale"], "%.3f"),
        ("phase drive: along-track error mm per m driven", lambda r: r["pose"]["by_phase"]["drive"]["along_mm"] / r["pose"]["by_phase"]["drive"]["path_m"], "%.0f"),
        ("phase drive: cross-track error mm per m driven", lambda r: r["pose"]["by_phase"]["drive"]["across_mm"] / r["pose"]["by_phase"]["drive"]["path_m"], "%.0f"),
        ("phase pivot: error vector added mm per pivot", lambda r: r["pose"]["by_phase"]["pivot"]["vec_mm"] / max(r["pose"]["pivots"], 1), "%.1f"),
        ("phase rest: error vector added mm (whole run)", lambda r: r["pose"]["by_phase"]["rest"]["vec_mm"], "%.0f"),
        ("heading added by drives deg", lambda r: r["pose"]["by_phase"]["drive"]["dh_deg"], "%.1f"),
        ("heading added by pivots deg", lambda r: r["pose"]["by_phase"]["pivot"]["dh_deg"], "%.1f"),
        ("heading added by rests deg", lambda r: r["pose"]["by_phase"]["rest"]["dh_deg"], "%.1f"),
        ("heading |change| in drives deg (sum)", lambda r: r["pose"]["by_phase"]["drive"]["abs_dh_deg"], "%.0f"),
        ("heading |change| in pivots deg (sum)", lambda r: r["pose"]["by_phase"]["pivot"]["abs_dh_deg"], "%.0f"),
        ("end pos mm per pivot", lambda r: r["pose"]["end_mm_per_pivot"], "%.1f"),
        ("station pose error mean mm", lambda r: r["stations"]["mean_mm"], "%.0f"),
        ("sd: error/sd position, whole run", lambda r: r["pose"]["sd"]["all"]["ratio_pos"], "%.2f"),
        ("sd: error/sd position, last third", lambda r: r["pose"]["sd"]["late"]["ratio_pos"], "%.2f"),
        ("sd: error/sd heading, last third", lambda r: r["pose"]["sd"]["late"]["ratio_head"], "%.2f"),
        ("sd: within 1 sd, position, last third %", lambda r: 100 * r["pose"]["sd"]["late"]["within1_pos"], "%.0f"),
        ("sd: within 2 sd, position, last third %", lambda r: 100 * r["pose"]["sd"]["late"]["within2_pos"], "%.0f"),
        ("map raw median mm", lambda r: r["map"]["raw_median_mm"], "%.0f"),
        ("map raw p95 mm", lambda r: r["map"]["raw_p95_mm"], "%.0f"),
        ("map aligned median mm", lambda r: r["map"]["aligned_median_mm"], "%.0f"),
        ("map aligned p95 mm", lambda r: r["map"]["aligned_p95_mm"], "%.0f"),
        ("true surface in reach mapped %", lambda r: 100 * r["map"]["mapped_share"], "%.0f"),
        ("free cells in solids %", lambda r: 100 * r["map"]["free_in_solid"], "%.1f"),
        ("loop: late pairs median mm", lambda r: r["loop"]["late_median_mm"], "%.0f"),
        ("loop: late pairs max mm", lambda r: r["loop"]["late_max_mm"], "%.0f"),
        ("home fixes applied", lambda r: len(r["home"]), "%.0f"),
        ("home fix size mm (mean)", lambda r: float(np.mean([f["size_m"] for f in r["home"]]) * 1000), "%.0f"),
        ("home fix error after mm (mean)", lambda r: float(np.mean([f["after_mm"] for f in r["home"]])), "%.0f"),
    ]
    L = ["%d runs" % len(results), "| metric | mean | median | min | max | n |", "|---|---|---|---|---|---|"]
    for name, f, fmt in rows:
        v = col(f)
        if v:
            L.append("| %s | %s | %s | %s | %s | %d |" % (name, fmt % np.mean(v), fmt % np.median(v), fmt % min(v), fmt % max(v), len(v)))
    return "\n".join(L)


# ---------------------------------------------------------------------------------------------------------------- running

# The resolvable carpet (docs/2026-12-12-drive-scale.md section 3): the floor of every world made of blobs the camera can track, seen from the REAL rover's
# camera mount (0.165 m up, 4.7 degrees up: the level model at a tilt of -4.7 is exactly that camera in the twin), so the floor fit's numbers
# are the real rover's kind. The plain look it replaces has texture finer than a pixel.
RESOLVABLE_FLOOR = ("--floor-preset", "resolvable-carpet-2026-12-12", "--camera-shake")
RESOLVABLE_TWIN = RESOLVABLE_FLOOR + ("--cam-height-m", "0.165", "--cam-tilt-up-deg", "4.7")   # the old mast (kept by name; see resolvable())
# The front end's mounted model (the real rover's: its lower corner threshold for the floor, the gyro's pitch and roll in the camera's frame) with the twin's
# own mount in it: a vertical pan axis (no tilt), the camera 4.7 degrees up, no roll, the head's gain 1, the lens 50 mm ahead of the axis, the axis 165 mm up.
RESOLVABLE_CONF = {"slam_cam_mount": "pan", "slam_mount_axis_pitch_decideg": "0", "slam_mount_axis_roll_decideg": "0", "slam_mount_pitch_decideg": "-47",
                   "slam_mount_roll_decideg": "0", "slam_mount_gain_permille": "1000", "slam_mount_lens_ahead_mm": "50", "slam_mount_height_mm": "165",
                   "slam_cam_height_mm": "165", "slam_cam_tilt_decideg": "-47", "slam_cam_ahead_mm": "130"}
# The same for the new pan head (rover-bot#226): 119 mm up, level, the lens 27 mm ahead of the axis (the camera 107 mm ahead of the axle).
RESOLVABLE_CONF_NEW = {"slam_cam_mount": "pan", "slam_mount_axis_pitch_decideg": "0", "slam_mount_axis_roll_decideg": "0", "slam_mount_pitch_decideg": "0",
                       "slam_mount_roll_decideg": "0", "slam_mount_gain_permille": "1000", "slam_mount_lens_ahead_mm": "27", "slam_mount_height_mm": "119",
                       "slam_cam_height_mm": "119", "slam_cam_tilt_decideg": "0", "slam_cam_ahead_mm": "107"}


def resolvable(mount):
    """(twin arguments, roverslam settings) of the resolvable carpet seen from the named mount ("old" or "new")."""
    import slam_drive
    if mount == "old":
        return RESOLVABLE_FLOOR + slam_drive.OLD_MOUNT_TWIN, dict(RESOLVABLE_CONF, slam_floor_scale_permille=RESOLVABLE_FLOOR_SCALE["old"])
    return RESOLVABLE_FLOOR + slam_drive.NEW_MOUNT_TWIN, dict(RESOLVABLE_CONF_NEW, slam_floor_scale_permille=RESOLVABLE_FLOOR_SCALE["new"])


def run_args(world_key, seed, out, sim_limit, profile, sets, twin_args, range_sensor="sonar", sensors="gyro", drop_args=(), carpet="plain", mount="new"):
    """The arguments of explore_run.run_explore for one benchmark run."""
    import explore_run as er
    import slam_drive
    world, start, limit = WORLDS[world_key]
    drop = ("--sonar-faults", "floor-2026-12-07") + (() if (world_key.startswith("lab") and carpet == "plain") else ("--floor-preset", "plain-carpet-2026-12-07"))
    # The twin's explorer, on the camera alone, stops after a few metres in these worlds (the floor model does not find the twin's carpet: "no
    # floor in the picture"), so by default the twin's sonar leads the explorer (the real rover's is burned: a benchmark's path must be long
    # enough to drift). The pose estimate does not use the sonar's readings on the way; the map's drawing does (the sonar's faults are the lab's).
    sonar = range_sensor == "sonar"
    rehearsal = [a for a in er.REHEARSAL_TWIN if a not in drop] + ([] if sonar else ["--range-model", "none"])
    if sonar and world_key.startswith("lab"):
        rehearsal += ["--sonar-faults", "floor-2026-12-07"]
    if profile == "rehearse":  # the real odometry constants on the twin's own camera (docs/2026-12-07-lab-rehearsal.md)
        conf = dict(slam_home_marker="fix") if sonar else dict(slam_range_sensor="none", slam_home_marker="fix")
        twin_extra = rehearsal
    else:                      # the twin's odometry profile at the real rover's camera mount (docs/2026-12-11-twin-drive-scale.md)
        mount_twin, mount_slam = slam_drive.mount_profile(mount)
        conf = dict(mount_slam, slam_home_marker="fix")
        if sonar:
            conf["slam_range_sensor"] = "sonar"
        twin_extra = list(mount_twin) + rehearsal
        twin_tuple, conf = slam_drive.mount_floor(mount, twin_extra, conf)  # the floor look and its scale together per mount
        twin_extra = list(twin_tuple)
    if carpet == "resolvable":
        res_twin, res_conf = resolvable(mount)
        twin_extra = list(twin_extra) + list(res_twin)
        conf.update(res_conf)
    twin_extra = [a for a in twin_extra if a not in drop_args] + list(twin_args)
    conf.update(WORLD_CONF.get((world_key, carpet), WORLD_CONF.get(world_key, {}) if carpet == "plain" else {}))
    conf.update(dict(s.split("=", 1) for s in sets))
    kw = dict(world=world, start=start, sim_limit_s=sim_limit or limit, box=er.box_in_start_frame(start, room=BOXES[world_key]) if world_key in BOXES else None,
 sensors=sensors, record=True, jpeg=(80, False), seed=seed,
              twin_extra=tuple(twin_extra), conf_set=tuple("%s=%s" % kv for kv in conf.items()), maps_dir=pathlib.Path(out) / ("seed%d" % seed) / "maps",
              rehearse=(profile == "rehearse"))
    return kw, start


def cmd_run(a):
    import explore_run as er
    outdir = pathlib.Path(a.out)
    results = []
    for seed in a.seeds:
        name = "seed%d" % seed
        kw, start = run_args(a.world, seed, outdir, a.sim_limit, a.profile, a.set, a.twin_arg, a.range, a.sensors, a.drop_twin_arg, a.carpet, a.mount)
        (outdir / name).mkdir(parents=True, exist_ok=True)
        kw["maps_dir"].mkdir(parents=True, exist_ok=True)
        # explore_run makes OUTDIR/NAME itself (and refuses an existing one): run in a sub directory
        sub = "run"
        r = er.run_explore(sub, outdir / name, roverd=str(er.REPO / "build/roverd/roverd"), roverslam=str(er.REPO / "build/roverslam/roverslam"),
                           lib=str(er.REPO / "build/librover_core.so"), quiet=True, **kw)
        res = score_run(outdir / name / sub, a.world, start)
        res["run"] = "%s/%s" % (a.world, name)
        res["ended"] = r.get("ended")
        print(table(res), flush=True)
        results.append(res)
    print(summary(results))
    return 0


def cmd_summary(a):
    res = []
    for d in a.dirs:
        for p in sorted(glob.glob(str(pathlib.Path(d) / "*" / "run" / "map_accuracy.json")) + glob.glob(str(pathlib.Path(d) / "map_accuracy.json"))):
            res.append(json.load(open(p)))
    print(summary(res))
    return 0


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)
    r = sub.add_parser("run")
    r.add_argument("--world", choices=sorted(WORLDS), required=True)
    r.add_argument("--seeds", type=int, nargs="+", default=[1, 2, 3, 4, 5])
    r.add_argument("--sim-limit", type=float, default=None)
    r.add_argument("--out", required=True)
    r.add_argument("--profile", choices=("twin", "rehearse"), default="rehearse", help="twin: the twin's odometry profile (OdomConfig::twin); rehearse: the real rover's constants")
    r.add_argument("--range", choices=("sonar", "none"), default="sonar", help="the range sensor that leads the explorer (default sonar: the camera alone stops short in the twin)")
    r.add_argument("--sensors", choices=("gyro", "truth"), default="gyro", help="truth: the twin's true pose in place of the filter's (what the map's own drawing costs, with no pose error)")
    r.add_argument("--carpet", choices=("plain", "resolvable"), default="plain", help="plain: the rehearsal's floor looks (default, the baseline of 2026-12-12); resolvable: a floor of blobs "
                   "the camera can track, seen from the real rover's mount (rover_twin.py --floor-preset resolvable-carpet-2026-12-12)")
    r.add_argument("--mount", choices=("new", "old", "old-plain"), default="new", help="the real rover's mount the twin wears (profile twin, and the resolvable carpet): new (the pan head, "
                   "rover-bot#226: 0.119 m up, level) or old (the mast to 2026-12-12: 0.165 m up, 4.7 degrees up)")
    r.add_argument("--drop-twin-arg", action="append", default=[], metavar="ARG", help="one of the profile's own twin arguments to leave out (e.g. --gyro-vibration)")
    r.add_argument("--set", action="append", default=[], metavar="KEY=VALUE", help="a rover.conf setting for the run")
    r.add_argument("--twin-arg", action="append", default=[], metavar="ARG", help="one more argument for rover_twin.py")
    s = sub.add_parser("score")
    s.add_argument("rundir")
    s.add_argument("--world", choices=sorted(WORLDS), required=True)
    m = sub.add_parser("summary")
    m.add_argument("dirs", nargs="+")
    a = ap.parse_args()
    if a.cmd == "run":
        return cmd_run(a)
    if a.cmd == "score":
        res = score_run(a.rundir, a.world)
        print(table(res))
        return 0
    return cmd_summary(a)


if __name__ == "__main__":
    sys.exit(main())
