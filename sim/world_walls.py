#!/usr/bin/env python3
"""Writes the shapes of a twin world that the sonar can hit, as a text file the mapper's scoring reads.

    world_walls.py WORLD OUT

WORLD is a name in sim/worlds/ (doorway, patches, ...). OUT gets one line per shape in the world's own
frame: `box cx cy hx hy` (axis-aligned, half sizes) or `cyl cx cy r`. A shape is kept when it stands on the
floor and reaches the sonar's height (0.24 m: the range site rides on the pan head at 0.237 m), so the
table's top at 0.70 m is left out and its legs are in. Planes (floors) and rotated boxes are not shapes
here: a rotated one stops the script (there is none in the worlds).
Needs mujoco (the repo's Python).
"""
import pathlib
import sys

import mujoco

SONAR_Z = 0.24
HERE = pathlib.Path(__file__).resolve().parent


def shapes(model):
    return [line for _name, line in shapes_named(model)]


def shapes_named(model):
    """[(geom name, line)] of the shapes (see shapes())."""
    out = []
    for g in range(model.ngeom):
        if model.geom_bodyid[g] != 0:  # the world body only: the rover is not part of the world
            continue
        kind = int(model.geom_type[g])
        box, cyl = int(mujoco.mjtGeom.mjGEOM_BOX), int(mujoco.mjtGeom.mjGEOM_CYLINDER)
        if kind not in (box, cyl):
            continue
        pos, size = model.geom_pos[g], model.geom_size[g]
        half_z = size[2] if kind == box else size[1]
        if not (pos[2] - half_z <= SONAR_Z <= pos[2] + half_z):
            continue
        quat = model.geom_quat[g]
        if abs(abs(quat[0]) - 1.0) > 1e-6:
            raise SystemExit("geom %s is rotated: not supported" % mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, g))
        name = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, g) or ("geom%d" % g)
        if kind == box:
            out.append((name, "box %.4f %.4f %.4f %.4f" % (pos[0], pos[1], size[0], size[1])))
        else:
            out.append((name, "cyl %.4f %.4f %.4f" % (pos[0], pos[1], size[0])))
    return out


def main():
    if len(sys.argv) != 3:
        print(__doc__)
        return 2
    world = sys.argv[1]
    model = mujoco.MjModel.from_xml_path(str(HERE / "worlds" / (world + ".xml")))
    lines = shapes(model)
    pathlib.Path(sys.argv[2]).write_text(
        "# the twin's world '%s': the shapes the sonar can hit (sim/world_walls.py), world frame, metres\n" % world
        + "\n".join(lines) + "\n")
    print("%s: %d shapes" % (world, len(lines)))
    return 0


if __name__ == "__main__":
    sys.exit(main())
