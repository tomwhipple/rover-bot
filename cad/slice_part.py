"""Slice this repo's printed parts with the robot repo's OrcaSlicer driver.

    python3 cad/slice_part.py imu_holder    # build/gcode/imu_holder.{3mf,gcode}

ROBOT_DIR is the robot checkout (default: beside this repo). STLs come from build/cad, settings
from cad/print_settings.json; a project saved in the GUI is read back into that file on the next
run, as in the robot repo (its docs/slicing.md).
"""
import os
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
ROBOT = os.environ.get("ROBOT_DIR") or os.path.join(os.path.dirname(ROOT), "robot")
sys.path.insert(0, os.path.join(ROBOT, "cad"))
import slice as robot_slice  # noqa: E402

settings = os.path.join(ROOT, "cad", "print_settings.json")
robot_slice.REPO = ROOT
robot_slice.STL_DIR = os.path.join(ROOT, "build", "cad")
robot_slice.SETTINGS = settings
robot_slice.load_settings.__defaults__ = (settings,)
robot_slice.save_settings.__defaults__ = (settings,)
if "--outdir" not in sys.argv:
    sys.argv += ["--outdir", os.path.join(ROOT, "build", "gcode")]
robot_slice.main()
