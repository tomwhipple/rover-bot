#!/usr/bin/env python3
"""Where the twin's mast camera (and its range sensor's site) really is once the model has settled on its wheels and caster: its height above the floor,
the elevation of its optical axis above the horizontal, how far ahead of the pan axis it is, and the body's pitch (docs/2026-12-12-drive-scale.md section 2,
docs/2026-12-14-new-head-geometry.md). Numbers only; no render.

    twin_geom_probe.py [WORLD] [--mount old|new] [--cam-height-m H] [--cam-tilt-up-deg T] [--cam-ahead-m A] [--tof-ahead-m A] [--tof-left-m L]
"""
import argparse
import math
import pathlib
import sys

import mujoco
import numpy as np

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import rover_twin  # noqa: E402


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("world", nargs="?", default="lab_2026_12_07")
    ap.add_argument("--mount", choices=sorted(rover_twin.MOUNTS), default=None, help="the named mount of rover_twin.MOUNTS")
    ap.add_argument("--cam-height-m", type=float, default=None)
    ap.add_argument("--cam-tilt-up-deg", type=float, default=None)
    ap.add_argument("--cam-ahead-m", type=float, default=None)
    ap.add_argument("--tof-ahead-m", type=float, default=None)
    ap.add_argument("--tof-left-m", type=float, default=None)
    a = ap.parse_args()
    if a.mount:
        for k, v in rover_twin.MOUNTS[a.mount].items():
            if getattr(a, k, None) is None and k in vars(a):
                setattr(a, k, v)
    m = mujoco.MjModel.from_xml_path(str(HERE / "worlds" / (a.world + ".xml")))
    if a.cam_height_m is not None or a.cam_tilt_up_deg is not None or a.cam_ahead_m is not None:
        rover_twin.set_mast_camera(m, a.cam_height_m, a.cam_tilt_up_deg, a.cam_ahead_m)
    if a.tof_ahead_m is not None or a.tof_left_m is not None:
        rover_twin.set_range_site(m, a.tof_ahead_m, a.tof_left_m)
    d = mujoco.MjData(m)
    for _ in range(int(3.0 / m.opt.timestep)):
        mujoco.mj_step(m, d)
    cid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_CAMERA, "mast")
    pos = d.cam_xpos[cid]
    z = d.cam_xmat[cid].reshape(3, 3)[:, 2]  # the camera looks along -z
    look = -z
    elev = math.degrees(math.asin(look[2] / np.linalg.norm(look)))
    root = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "base") if mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "base") >= 0 else 1
    r = d.xmat[root].reshape(3, 3)
    pitch = math.degrees(math.asin(-r[2, 0]))  # the body's x axis' elevation: negative = nose down
    print("camera height %.4f m, optical axis %.2f deg above the horizontal; body %d x axis elevation %.2f deg (negative: nose down); body z %.4f"
          % (pos[2], elev, root, pitch, d.xpos[root][2]))
    # where the lens and the range site are along the pan axis' frame (the pan body at pan 0: its x is the head's direction)
    pan = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "pan")
    pr = d.xmat[pan].reshape(3, 3)
    lens_local = pr.T @ (pos - d.xpos[pan])
    sid = m.site("range").id
    site_local = pr.T @ (d.site_xpos[sid] - d.xpos[pan])
    print("lens %.1f mm ahead of the pan axis, %.1f mm to its left, %.1f mm above the pan body's origin; range site %.1f mm ahead, %.1f mm left, %.1f mm above it; "
          "pan axis %.4f m above the floor (the pan body's origin)" % (1000 * lens_local[0], 1000 * lens_local[1], 1000 * lens_local[2], 1000 * site_local[0],
                                                                       1000 * site_local[1], 1000 * site_local[2], d.xpos[pan][2]))
    return 0


if __name__ == "__main__":
    sys.exit(main())
