"""The twin's mast camera can be the real rover's (rover-bot#149, docs/2026-12-10-go-home.md): rover_twin.py --cam-height-m and --cam-tilt-up-deg.

The model's own camera is 0.280 m up and level, so its picture holds no floor nearer than about 0.73 m ahead of the lens; the real rover's, 0.165 m up and
4.7 degrees up at pan 0, sees floor from about 0.56 m. Read from the model (a still, no twin process)."""
import math
import pathlib
import sys

import pytest

SIM = pathlib.Path(__file__).resolve().parent.parent
sys.path.insert(0, str(SIM))
mujoco = pytest.importorskip("mujoco")
import cam_probe  # noqa: E402
import rover_twin  # noqa: E402
import slam_drive  # noqa: E402

WORLD = "lab_2026_12_07_home_mid"


def model_with(height, tilt):
    model = mujoco.MjModel.from_xml_path(str(SIM / "worlds" / (WORLD + ".xml")))
    if height is not None or tilt is not None:
        rover_twin.set_mast_camera(model, height, tilt)
    return model


def near_floor(model, lens_m, x=-1.95):
    data = cam_probe.place(model, (x, 0.0), 0.0, lens_m)
    return cam_probe.floor_ranges(model, data)[0], data


def test_defaults_leave_the_model_alone():
    near, data = near_floor(model_with(None, None), 0.280)
    assert near == pytest.approx(0.280 / math.tan(math.radians(42.06 / 2)), abs=0.01)   # about 0.73 m
    assert 0.71 < near < 0.75


def test_real_mount_sees_floor_from_0_56_m():
    model = model_with(0.165, 4.7)
    near, data = near_floor(model, 0.165)
    # the bottom row looks (42.06 / 2 - 4.7) = 16.3 degrees down from 0.165 m up
    assert near == pytest.approx(0.165 / math.tan(math.radians(42.06 / 2 - 4.7)), abs=0.01)
    assert 0.54 < near < 0.58
    cid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_CAMERA, "mast")
    forward = -data.cam_xmat[cid].reshape(3, 3)[:, 2]          # the camera looks along -z of its own frame
    assert forward[0] > 0.99 and forward[2] == pytest.approx(math.sin(math.radians(4.7)), abs=1e-3)   # along the rover's +x, 4.7 degrees up
    assert abs(forward[1]) < 1e-6


def test_the_roverslam_settings_say_the_same_camera():
    assert slam_drive.REAL_MOUNT_SLAM["slam_cam_height_mm"] == "165"
    assert slam_drive.REAL_MOUNT_SLAM["slam_cam_tilt_decideg"] == "-47"        # tenths of a degree DOWN: up 4.7 is -47
    assert slam_drive.REAL_MOUNT_TWIN == ("--cam-height-m", "0.165", "--cam-tilt-up-deg", "4.7")


def test_the_triangle_is_whole_in_the_picture_from_0_85_m():
    """The tape's base (0.087 m, a third of the triangle's 0.26 m height, nearer than its centroid; the point away) lies within the floor the picture holds."""
    model = model_with(0.165, 4.7)
    near, _ = near_floor(model, 0.165, x=-1.1 - 0.85)
    # the lens is 0.13 m ahead of the axle: the base is 0.85 - 0.087 - 0.13 = 0.63 m from the lens, the floor starts at 0.56
    assert near < 0.85 - 0.087 - 0.13
