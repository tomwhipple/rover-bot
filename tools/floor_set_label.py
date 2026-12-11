#!/usr/bin/env python3
"""Stage 1 of the labelled floor set (rover-bot#123, docs/2026-12-11-floor-model.md): from one recording's frame dump (tools/floor_dump_run.sh) to the
raw patch table, labelled by what the rover DID, with no hand labelling.

usage: floor_set_label.py REC_DIR DUMP.fdmp OUT.npz

FLOOR     a patch (4 bands x 3 cell rows of an earlier frame, 12 cells) whose every cell centre the body's footprint (inside the wheels' track, 0.22 m wide,
          0.18 m long about the axle) later covered, from the pose trace, within DRIVE_S seconds, with no camera stop and no stuck frame between the
          frame and the cover. The ground is projected with the frame's own pan and the measured mount (the dump's ground points).
FOOT      the cells just beyond the follower's foot (3 rows from the foot, the band's 4 neighbours) in the frame of a camera stop that the foot rule made
          (stop_by camera, range not the no-floor mark of 30 cm), where the rover never covered that ground for the rest of the recording and at least
          3 later frames, from another place, ended the floor there too.
NOFLOOR   as FOOT, for the no-floor stops (30 cm mark) of the hand-checked list in HAND_CHECKED (the frames were looked at one by one:
          docs/2026-12-10-afternoon-faults.md section 1): the cells of the rows the pile, the tray or the door fills.
HORIZON   cells of the picture above the horizon (the wall, a window, the ceiling): not floor by geometry. Cut from the frame in tools/floor_set_build.py.
"""
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from floor_set_lib import load_trace, read_dump, status_str, stop_events  # noqa: E402

DRIVE_S = 20.0         # a patch is certified by a cover within this many seconds
MIN_AHEAD_S = 0.3
HALF_W, F_FRONT, F_BACK = 0.11, 0.10, 0.08   # the footprint used for "covered" (inside the wheels)
ROWS_LAB = 36          # cell rows used for patches (to 2.4 m; the cell grid's end)
GX_MIN, GX_MAX = 0.45, 2.0
PB, PR = 4, 3          # patch: bands x cell rows
BLUR_DPS = 12.0
# the stops of 20261210-214519 (boot seconds of the stop frame) that the afternoon-faults doc looked at by eye and found RIGHT (pile, tray, door)
# the runs after it, in the hallway's pocket (the laundry pile, the tray, the door, the wall): their no-floor stops stand in a pocket where "no leg could be
# driven" was close to true (the same section); the rover never drove over what they stopped for
POCKET_RUNS = ("20261210-215348", "20261210-215658", "20261210-215936", "20261210-220123")
HAND_CHECKED = {"20261210-214519": [3076.232, 3094.761, 3109.158, 3118.090, 3122.356, 3160.748, 3330.179, 3333.779, 3348.576, 3373.770, 3376.436]}


def fine_path(arr, ok):
    """Interpolated poses (t, x, y, h) every 0.04 s between consecutive valid dumped frames at most 1 s apart, and the times of stuck frames."""
    t = arr["t_ns"] / 1e9
    X, Y, H = arr["pose"][:, 0].astype(float), arr["pose"][:, 1].astype(float), arr["pose"][:, 2].astype(float)
    ts, xs, ys, hs = [], [], [], []
    idx = np.nonzero(ok)[0]
    for a, b in zip(idx[:-1], idx[1:]):
        dt = t[b] - t[a]
        if dt > 1.0 or dt <= 0:
            continue
        n = max(1, int(math.ceil(dt / 0.04)))
        s = np.arange(n) / n
        dh = (H[b] - H[a] + math.pi) % (2 * math.pi) - math.pi
        ts.append(t[a] + s * dt)
        xs.append(X[a] + s * (X[b] - X[a]))
        ys.append(Y[a] + s * (Y[b] - Y[a]))
        hs.append(H[a] + s * dh)
    if not ts:
        return np.zeros(0), np.zeros(0), np.zeros(0), np.zeros(0)
    return np.concatenate(ts), np.concatenate(xs), np.concatenate(ys), np.concatenate(hs)


def cell_map_points(rec, rows):
    """The cells' floor points in the map's frame, (rows, NB) x and y (NaN where none)."""
    x, y, hd, pan, hdir, turn, ahead = [float(v) for v in rec["pose"]]
    lx, ly = x + ahead * math.cos(hd), y + ahead * math.sin(hd)
    gx, gy = rec["gx"][:rows].astype(float), rec["gy"][:rows].astype(float)
    c, s = math.cos(hdir), math.sin(hdir)
    return lx + gx * c - gy * s, ly + gx * s + gy * c


def main() -> None:
    rec_dir, dump_path, out_path = sys.argv[1:4]
    name = os.path.basename(rec_dir.rstrip("/"))
    geom, arr = read_dump(dump_path)
    nb = geom["bands"]
    t = arr["t_ns"] / 1e9
    flags = arr["flags"]
    have_pose = (flags & 1) != 0
    lost = (flags & 2) != 0
    stuck = (flags & 4) != 0
    ok_pose = have_pose & ~lost
    pT, pX, pY, pH = fine_path(arr, ok_pose)
    stops = stop_events(rec_dir)
    stop_t = np.array(sorted(s[0] for s in stops)) if stops else np.zeros(0)
    stuck_t = t[stuck]
    n_head = 12  # the first dumped frames: the declaration of the model
    out = []   # rows: kind, frame, r0, b0, dist_s, gx

    # ---- FLOOR: driven over later ----
    cand = [i for i in range(n_head, len(arr)) if ok_pose[i] and (flags[i] & 8) and not stuck[i] and abs(arr["pose"][i][5]) < BLUR_DPS and (i % 2 == 0)]
    for i in cand:
        ti = t[i]
        lo, hi = np.searchsorted(pT, [ti + MIN_AHEAD_S, ti + DRIVE_S])
        if hi - lo < 5:
            continue
        mx, my = cell_map_points(arr[i], ROWS_LAB)
        gxm = arr[i]["gx"][:ROWS_LAB]
        fin = np.isfinite(mx) & (gxm >= GX_MIN) & (gxm <= GX_MAX)
        fin[:, nb:] = False
        if not fin.any():
            continue
        px, py = mx[fin], my[fin]
        X, Y, H = pX[lo:hi], pY[lo:hi], pH[lo:hi]
        dx = px[:, None] - X[None, :]
        dy = py[:, None] - Y[None, :]
        c, s = np.cos(H)[None, :], np.sin(H)[None, :]
        f = dx * c + dy * s
        l = -dx * s + dy * c
        inside = (f >= -F_BACK) & (f <= F_FRONT) & (np.abs(l) <= HALF_W)
        cov = inside.any(axis=1)
        first = np.where(cov, inside.argmax(axis=1), 0)
        tcov = pT[lo:hi][first]
        # no stop and no stuck frame between the frame and the cover
        okc = cov.copy()
        if len(stop_t):
            j0, j1 = np.searchsorted(stop_t, ti - 0.3), np.searchsorted(stop_t, tcov)
            okc &= (j1 - j0) == 0
        if len(stuck_t):
            j0, j1 = np.searchsorted(stuck_t, ti), np.searchsorted(stuck_t, tcov)
            okc &= (j1 - j0) == 0
        grid = np.zeros((ROWS_LAB, NB_MAX), dtype=bool)
        tg = np.zeros((ROWS_LAB, NB_MAX), dtype=np.float32)
        grid[fin] = okc
        tg[fin] = tcov - ti
        for r0 in range(0, ROWS_LAB - PR + 1, PR):
            for b0 in range(0, nb - PB + 1, PB):
                if grid[r0:r0 + PR, b0:b0 + PB].all():
                    out.append((0, i, r0, b0, float(tg[r0:r0 + PR, b0:b0 + PB].mean()), float(gxm[r0 + 1, b0])))

    # ---- FOOT / NOFLOOR: beyond the foot at a camera stop ----
    checked = HAND_CHECKED.get(name, [])
    for ts, by, rng, brg in stops:
        if by != "camera":
            continue
        nofloor = abs(rng - 30.0) < 0.5
        if nofloor and name not in POCKET_RUNS and not any(abs(ts - c) < 0.05 for c in checked):
            continue
        j = int(np.argmin(np.abs(t - ts)))
        if abs(t[j] - ts) > 0.5 or not (flags[j] & 8) or not ok_pose[j]:
            continue
        rec = arr[j]
        st, foot = rec["state"][:nb], rec["foot"][:nb].astype(int)
        mx, my = cell_map_points(rec, ROWS_LAB)
        for b0 in range(0, nb - PB + 1, PB):
            fb = foot[b0:b0 + PB]
            if not (st[b0:b0 + PB] == 2).all():
                continue
            r0 = int(fb.max())  # the object begins at the latest of the four bands' feet
            if r0 + PR > geom["R"] or r0 < 0:
                continue
            gxb = float(rec["gx"][r0, b0 + PB // 2])
            gyb = float(rec["gy"][r0, b0 + PB // 2])
            if not (math.isfinite(gxb) and gxb < 1.6 and abs(gyb) < 0.35):
                continue
            px, py = float(cell_map_points(rec, r0 + PR)[0][r0, b0 + PB // 2]), float(cell_map_points(rec, r0 + PR)[1][r0, b0 + PB // 2])
            # never covered by the body for the rest of the recording
            later = pT > ts
            if later.any():
                dx, dy = px - pX[later], py - pY[later]
                f = dx * np.cos(pH[later]) + dy * np.sin(pH[later])
                l = -dx * np.sin(pH[later]) + dy * np.cos(pH[later])
                if ((f >= -0.10) & (f <= 0.14) & (np.abs(l) <= 0.14)).any():
                    continue
            # seen again from elsewhere with the floor ending there
            seen = 0
            for k in range(j + 1, min(len(arr), j + 60)):
                if t[k] - ts > 8.0:
                    break
                if not ok_pose[k] or not (arr[k]["flags"] & 8):
                    continue
                kx, ky = cell_map_points(arr[k], ROWS_LAB)
                dd = np.hypot(kx - px, ky - py)
                dd[~np.isfinite(dd)] = 9.0
                rr, bb = np.unravel_index(np.argmin(dd), dd.shape)
                if dd[rr, bb] > 0.04 or rr < 1:
                    continue
                fk = int(arr[k]["foot"][bb])
                moved = math.hypot(arr[k]["pose"][0] - rec["pose"][0], arr[k]["pose"][1] - rec["pose"][1]) > 0.05 or abs(arr[k]["pose"][2] - rec["pose"][2]) > 0.09
                if arr[k]["state"][bb] == 2 and 0 <= fk <= rr and moved:
                    seen += 1
            if seen >= 3:
                out.append((2 if nofloor else 1, j, r0, b0, 0.0, gxb))

    res = np.array(out, dtype=np.float64).reshape(-1, 6)
    np.savez_compressed(out_path, patches=res, name=name)
    kinds = {k: int((res[:, 0] == k).sum()) for k in (0, 1, 2)}
    print(name, "frames", len(arr), "floor", kinds[0], "foot", kinds[1], "nofloor", kinds[2], "stops", len(stops))


NB_MAX = 48

if __name__ == "__main__":
    main()
