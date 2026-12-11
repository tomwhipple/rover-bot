#!/usr/bin/env python3
"""The labelled floor set, end to end (rover-bot#123, docs/2026-12-11-floor-model.md). Everything is rebuilt from ~/rover-data/recordings (read only).

    floor_set_build.py dump  OUTDIR [REC...]   replay each recording through the camera layer (tools/floor_dump_run.sh) into OUTDIR/<rec>.fdmp
    floor_set_build.py label OUTDIR [REC...]   stage 1 (tools/floor_set_label.py) for each: OUTDIR/<rec>.npz, the raw patches labelled by what the rover did
    floor_set_build.py table OUTDIR OUT.npz    stage 2: all patches with their cells, the model then held, lighting and surface; the horizon patches
    floor_set_build.py pack  TABLE.npz OUT.npz the small committed file (sim/data/floor_set.npz): per patch its 12 cells, the model protos, the labels

Recordings used: every 20261209-* and 20261210-* under ~/rover-data/recordings (46; 2 are hand drives, "hand drive (no run)").
Needs robo-control's venv python (OpenCV, numpy) and build/roverslam/slam-replay (make slam-replay).
"""
from __future__ import annotations

import glob
import os
import subprocess
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from floor_set_images import Frames  # noqa: E402
from floor_set_lib import follow, in_model, meta_of, protos_of, read_dump, status_str, with_gain  # noqa: E402

REPO = os.path.dirname(HERE)
RECS = os.path.expanduser("~/rover-data/recordings")
HALLWAY_RUNS = ("20261210-214519", "20261210-215348", "20261210-215658", "20261210-215936", "20261210-220123")
HORIZON_V = 128          # half-size pixel rows above this are above the horizon for the measured mount (horizon about 148, roll +-6)
KIND_NAMES = {0: "floor", 1: "foot", 2: "nofloor", 3: "horizon"}


def rec_list(args):
    if args:
        return [a.rstrip("/") for a in args]
    return sorted(glob.glob(RECS + "/20261209-*") + glob.glob(RECS + "/20261210-*"))


def odom_xy(rec_dir):
    lines = open(os.path.join(rec_dir, "odom.csv")).read().splitlines()[1:]
    a = np.array([[float(x) for x in ln.split(",")[:5]] for ln in lines])
    return a[:, 0], a[:, 3] / 1000.0, a[:, 4] / 1000.0


def surface_of(name, x, y, map_id):
    """The carpet the rover was on, by run and by position in the run's map frame (odom.csv). Hallway: the runs that started in the hallway
    (map 205944, x 8.3 to 10 m: the doorway's far side; the lab is x 0 to 3.8 there). Everything else is the lab carpet. Nobody drove
    into the bedroom, so the bedroom has no driven-over floor."""
    if map_id.endswith("205944") and x >= 5.0:
        return "hallway"
    return "lab"


def cell_features_py(rgb, x0, y_top, nb=4, nr=3, band_w=8, cell_h=2):
    """The follower's cell features (floor_follower.hpp) for nr x nb cells whose top-left is (x0, y_top) in the half-size image `rgb` (RGB uint8)."""
    out = np.zeros((4, nr, nb), np.int32)
    for r in range(nr):
        for b in range(nb):
            blk = rgb[y_top + r * cell_h:y_top + (r + 1) * cell_h, x0 + b * band_w:x0 + (b + 1) * band_w].astype(np.int32)
            sr, sg, sb = blk[..., 0].sum(), blk[..., 1].sum(), blk[..., 2].sum()
            st = np.abs(np.diff(blk[..., 1], axis=1)).sum()
            y4 = ((77 * sr + 150 * sg + 29 * sb) * 4 // 16 + 128) >> 8
            u4 = sb * 4 // 16 - y4
            v4 = sr * 4 // 16 - y4
            out[0, r, b] = y4
            out[1, r, b] = int(u4 * 256 / (y4 + 96))
            out[2, r, b] = int(v4 * 256 / (y4 + 96))
            out[3, r, b] = min(1023, (st * 4 + 7) // 14)
    return out


def cmd_dump(args):
    out = args[0]
    recs = rec_list(args[1:])
    os.makedirs(out, exist_ok=True)
    for r in recs:
        subprocess.run([os.path.join(HERE, "floor_dump_run.sh"), out, "3", "", r], cwd=REPO, check=True)


def cmd_label(args):
    out = args[0]
    for r in rec_list(args[1:]):
        n = os.path.basename(r)
        subprocess.run([sys.executable, os.path.join(HERE, "floor_set_label.py"), r, os.path.join(out, n + ".fdmp"), os.path.join(out, n + ".npz")], check=True)


def cmd_table(args):
    out_dir, out_path = args[0], args[1]
    rng = np.random.RandomState(7)
    rows = []   # dicts
    for rd in rec_list(args[2:]):
        n = os.path.basename(rd)
        meta = meta_of(rd)
        geom, arr = read_dump(os.path.join(out_dir, n + ".fdmp"))
        z = np.load(os.path.join(out_dir, n + ".npz"))["patches"]
        ot, ox, oy = odom_xy(rd)
        map_id = meta.get("run_map_id", "")
        hand = "hand drive" in meta.get("run_started_by", "")
        # the model as declared: the last dumped frame before the first drive-over learning
        learned = arr["learned"]
        decl = int(np.nonzero(learned == 0)[0].max()) if (learned == 0).any() else 0
        P_decl = protos_of(arr[decl], True)
        grey_decl = grey_of(arr[decl], geom)
        frames = Frames(rd)
        pic_cache = {}

        def frame_stats(i):
            if i in pic_cache:
                return pic_cache[i]
            c = arr[i]["cell"][0][:geom["rows"]].astype(float)
            pic_cache[i] = (float(c.mean()), float((c > 900).mean()))
            return pic_cache[i]

        for kind, i, r0, b0, dist, gx in z:
            i, r0, b0 = int(i), int(r0), int(b0)
            rec = arr[i]
            cells = rec["cell"][:, r0:r0 + 3, b0:b0 + 4].reshape(4, 12)
            k = int(np.argmin(np.abs(ot - rec["t_ns"] / 1e9)))
            pm, pc = frame_stats(i)
            rows.append(dict(rec=n, kind=int(kind), frame=i, t_ns=int(rec["t_ns"]), r0=r0, b0=b0, dist=float(dist), gx=float(gx), cells=cells, gain=int(rec["gain"]),
                             protos=_pad(protos_of(rec, True)), declared=_pad(P_decl), grey=grey_of(rec, geom), grey_decl=grey_decl,
                             x=float(ox[k]), y=float(oy[k]), pic_mean=pm, pic_clip=pc, hand=hand,
                             surface=surface_of(n, ox[k], oy[k], map_id), learned=int(rec["learned"]), map=map_id))
        # horizon patches: the picture above the horizon, from the frames themselves
        ok = [i for i in range(12, len(arr), 20) if (arr[i]["flags"] & 8)]
        for i in ok:
            rec = arr[i]
            img = frames.half(int(rec["t_ns"]))
            if img is None or img.shape[1] != geom["w"]:
                continue
            rgb = img[..., ::-1]
            b0 = int(rng.randint(0, geom["bands"] - 4))
            y_top = int(rng.randint(14, HORIZON_V - 6))
            cells = cell_features_py(rgb, geom["x0"] + b0 * geom["band_w"], y_top).reshape(4, 12)
            k = int(np.argmin(np.abs(ot - rec["t_ns"] / 1e9)))
            pm, pc = frame_stats(i)
            rows.append(dict(rec=n, kind=3, frame=i, t_ns=int(rec["t_ns"]), r0=-1, b0=b0, dist=0.0, gx=0.0, cells=cells, gain=int(rec["gain"]), protos=_pad(protos_of(rec, True)),
                             declared=_pad(P_decl), grey=grey_of(rec, geom), grey_decl=grey_decl, x=float(ox[k]), y=float(oy[k]), pic_mean=pm, pic_clip=pc, hand=hand,
                             surface="horizon", learned=int(rec["learned"]),
                             map=map_id, y_top=y_top))
        print(n, "patches so far", len(rows), file=sys.stderr)
    keys = rows[0].keys()
    d = {k: np.array([r.get(k, 0) for r in rows]) for k in keys if k not in ("y_top",)}
    d["y_top"] = np.array([r.get("y_top", -1) for r in rows])
    np.savez_compressed(out_path, **d)
    print("table", out_path, len(rows))


def grey_of(rec, geom):
    """The picture's own grey estimate, as the follower made it (floor_grey: the median chroma cu, cv of all its cells), from the dump."""
    return np.array(rec["grey"], dtype=np.float32)


def _pad(P):
    out = np.zeros((6, 6), np.int16)
    out[:len(P)] = P
    return out


LIGHT = {"normal": 0, "sun": 1, "shade": 2, "wb": 3, "none": 0}
SURFACE = {"lab": 0, "hallway": 1, "horizon": 2}


def pick_sample(d, light):
    """The patches kept in the committed set: all hallway floor, the nofloor ones and the lab floor under sun, shade and a shifted white balance (the rare
    lightings), a random part of the rest; foot and horizon patches a random part. Deterministic."""
    rng = np.random.RandomState(11)
    keep = []
    kind, surf = d["kind"], d["surface"]

    def some(mask, n):
        idx = np.nonzero(mask)[0]
        return list(rng.permutation(idx)[:n])

    keep += some((kind == 0) & (surf == "hallway"), 10 ** 6)
    keep += some((kind == 2), 10 ** 6)
    for lt, n in (("sun", 220), ("wb", 10 ** 6), ("shade", 10 ** 6), ("normal", 260)):
        keep += some((kind == 0) & (surf == "lab") & (light == lt), n)
    for lt, n in (("normal", 100), ("shade", 100), ("wb", 100), ("sun", 10)):
        keep += some((kind == 1) & (light == lt), n)
    keep += some(kind == 3, 160)
    return np.array(sorted(set(int(i) for i in keep)))


def cmd_pack(args):
    """pack TABLE.npz OUTDIR DUMPDIR: OUTDIR/floor_set.bin (what pi/slam/test_floor_set.cpp reads) and OUTDIR/floor_set_crops.npz (the patches' pixels and labels)."""
    import struct
    table, outdir, dumpdir = args[0], args[1], args[2]
    z = np.load(table)
    d = {k: z[k] for k in z.files}
    light = np.load(table.replace(".npz", "_light.npy"))
    sel = pick_sample(d, light)
    os.makedirs(outdir, exist_ok=True)
    # the foreign model: the lab's, at the end of the last lab run before the hallway (20261210-213838)
    geom, arr = read_dump(os.path.join(dumpdir, "20261210-213838.fdmp"))
    lab = protos_of(arr[-1], True)
    buf = bytearray(b"FSET1\0\0\0")
    buf += struct.pack("<ii", len(sel), len(lab))
    fm = np.zeros((6, 6), "<i2")
    fm[:len(lab)] = lab
    buf += fm.tobytes()
    buf += np.array(arr[-1]["grey"], "<i2").tobytes()
    crops, meta = [], []
    frames = {}
    geoms = {}
    for i in sel:
        rec = str(d["rec"][i])
        buf += struct.pack("<BBBB", int(d["kind"][i]), SURFACE[str(d["surface"][i])], LIGHT[str(light[i])], int(d["hand"][i]))
        buf += np.array(d["grey"][i], "<i2").tobytes()
        for key in ("protos", "declared"):
            P = d[key][i].astype("<i2")
            n = int((np.abs(P).sum(axis=1) > 0).sum())
            buf += struct.pack("<hh", n, 0) + P.tobytes()
        cells = d["cells"][i].astype("<i2")
        if d["kind"][i] != 3:  # the follower saw the frame after the exposure gain
            c = cells.astype(np.int32)
            g = int(d["gain"][i])
            if g not in (256, 0):
                c[0] = c[0] * 256 // g
                c[3] = c[3] * 256 // g
            cells = c.astype("<i2")
        buf += cells.tobytes()
        if rec not in frames:
            frames[rec] = Frames(os.path.join(RECS, rec))
            geoms[rec] = read_dump(os.path.join(dumpdir, rec + ".fdmp"))[0]
        g = geoms[rec]
        half = frames[rec].half(int(d["t_ns"][i]))
        if d["kind"][i] == 3:
            x0 = g["x0"] + int(d["b0"][i]) * g["band_w"]
            y0 = int(d["y_top"][i])
        else:
            x0 = g["x0"] + int(d["b0"][i]) * g["band_w"]
            y0 = g["h"] - g["cell_h"] * (int(d["r0"][i]) + 3)
        crop = np.zeros((6, 32, 3), np.uint8) if half is None else half[y0:y0 + 6, x0:x0 + 32, ::-1]
        crops.append(crop)
        meta.append((int(d["kind"][i]), SURFACE[str(d["surface"][i])], LIGHT[str(light[i])], int(d["t_ns"][i]), int(d["r0"][i]), int(d["b0"][i]), float(d["gx"][i])))
    with open(os.path.join(outdir, "floor_set.bin"), "wb") as f:
        f.write(bytes(buf))
    np.savez_compressed(os.path.join(outdir, "floor_set_crops.npz"), crops=np.array(crops), meta=np.array(meta, dtype=np.float64), recs=np.array([str(d["rec"][i]) for i in sel]))
    print("packed", len(sel), "patches:", {KIND_NAMES[k]: int((d["kind"][sel] == k).sum()) for k in range(4)}, "bytes", len(buf))


def main():
    cmd = sys.argv[1]
    {"dump": cmd_dump, "label": cmd_label, "table": cmd_table, "pack": cmd_pack}[cmd](sys.argv[2:])


if __name__ == "__main__":
    main()
