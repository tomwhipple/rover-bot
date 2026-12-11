#!/usr/bin/env python3
"""Where the twin's mast camera sees the floor, and a picture of it: the lens height and tilt are rover_twin.py's --cam-height-m and
--cam-tilt-up-deg (the model's own camera, 0.280 m up and level, when neither is given).

    cam_probe.py WORLD OUT.png [--cam-height-m M] [--cam-tilt-up-deg D] [--at X Y] [--yaw-deg D]

Puts the rover at the pose, renders the mast camera once (on the CPU unless MUJOCO_GL says otherwise) and prints the ranges ahead
of the rover's axle at which the picture's bottom and top rows meet the floor. A still render, not a run of the twin."""
import argparse
import math
import os
import pathlib
import sys

os.environ.setdefault("MUJOCO_GL", "egl")
HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import mujoco  # noqa: E402
import numpy as np  # noqa: E402
import rover_twin  # noqa: E402


def floor_ranges(model, data, cam="mast"):
    """(bottom row's range, top row's range) along the floor, from the camera's foot point, in metres; None where a row misses the floor
    (the top row of a level camera looks above the horizon)."""
    cid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_CAMERA, cam)
    pos, mat = data.cam_xpos[cid].copy(), data.cam_xmat[cid].reshape(3, 3)
    half = math.tan(math.radians(float(model.cam_fovy[cid])) / 2.0)
    out: list[float | None] = []
    for row_y in (-half, half):
        d = mat @ np.array([0.0, row_y, -1.0])
        d /= np.linalg.norm(d)
        geomid = np.zeros(1, dtype=np.int32)
        dist = mujoco.mj_ray(model, data, pos, d, None, 1, -1, geomid)
        if dist < 0:
            out.append(None)
            continue
        hit = pos + d * dist
        out.append(float(math.hypot(hit[0] - pos[0], hit[1] - pos[1])))
    return out


def place(model, at, yaw_deg, lens_m):
    """MjData with the rover at (x, y) facing yaw_deg, its body lowered or raised so that the lens is `lens_m` above the floor (the rover's
    own height, as it settles on its wheels, is what the twin's TWIN_CAMERA height is measured on)."""
    data = mujoco.MjData(model)
    qadr = model.joint("root").qposadr[0]
    yaw = math.radians(yaw_deg)
    data.qpos[qadr], data.qpos[qadr + 1] = at
    data.qpos[qadr + 3:qadr + 7] = (math.cos(yaw / 2), 0.0, 0.0, math.sin(yaw / 2))
    mujoco.mj_forward(model, data)
    cid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_CAMERA, "mast")
    data.qpos[qadr + 2] += lens_m - float(data.cam_xpos[cid][2])
    mujoco.mj_forward(model, data)
    return data


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("world")
    ap.add_argument("out")
    ap.add_argument("--cam-height-m", type=float, default=None)
    ap.add_argument("--cam-tilt-up-deg", type=float, default=None)
    ap.add_argument("--at", nargs=2, type=float, default=(0.0, 0.0), metavar=("X", "Y"))
    ap.add_argument("--yaw-deg", type=float, default=0.0)
    args = ap.parse_args()
    model = mujoco.MjModel.from_xml_path(str(HERE / "worlds" / (args.world + ".xml")))
    if args.cam_height_m is not None or args.cam_tilt_up_deg is not None:
        rover_twin.set_mast_camera(model, args.cam_height_m, args.cam_tilt_up_deg)
    data = place(model, args.at, args.yaw_deg, args.cam_height_m if args.cam_height_m is not None else rover_twin.MODEL_CAM_HEIGHT_M)
    cid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_CAMERA, "mast")
    near, far = floor_ranges(model, data)
    print("lens height %.3f m; floor from %s m ahead of the lens (bottom row), top row %s"
          % (float(data.cam_xpos[cid][2]), "%.3f" % near if near is not None else "-", "%.3f" % far if far is not None else "sky"))
    renderer = mujoco.Renderer(model, int(model.vis.global_.offheight), int(model.vis.global_.offwidth))
    renderer.update_scene(data, camera="mast")
    from PIL import Image
    Image.fromarray(renderer.render()).save(args.out)
    renderer.close()


if __name__ == "__main__":
    main()
