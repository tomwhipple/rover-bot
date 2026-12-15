#!/usr/bin/env python3
"""The twin's mast camera as the model defines it: vertical field of view, render size, and the focal length in pixels that gives at
648 x 486 (the size of the recorded frames), against the front end's 632 px. Usage: twin_cam_numbers.py WORLD_XML"""
import math
import sys

import mujoco


def main():
    model = mujoco.MjModel.from_xml_path(sys.argv[1])
    cid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_CAMERA, "mast")
    fovy = float(model.cam_fovy[cid])
    w, h = int(model.vis.global_.offwidth), int(model.vis.global_.offheight)
    print("mast camera fovy %.3f deg, render %d x %d" % (fovy, w, h))
    for ww, hh in ((w, h), (648, 486)):
        f = 0.5 * hh / math.tan(math.radians(fovy) / 2)
        print("  at %d x %d: focal %.1f px (the front end's model: 632 at 648 wide, %.1f here)" % (ww, hh, f, 632.0 * ww / 648.0))
    print("  the twin's focal over the model's: %.3f" % ((0.5 * 486 / math.tan(math.radians(fovy) / 2)) / 632.0))


main()
