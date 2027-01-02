"""The twin's mast camera can be the real rover's (rover-bot#149, docs/2026-12-10-go-home.md): rover_twin.py --cam-height-m and --cam-tilt-up-deg, and since
rover-bot#226 --mount old|new (the pan head: 0.119 m up, level, 27 mm ahead of the axis, the range sensor 21 mm to its left).

The model's own camera is 0.280 m up and level, so its picture holds no floor nearer than about 0.73 m ahead of the lens; the old mast's, 0.165 m up and
4.7 degrees up at pan 0, sees floor from about 0.56 m; the new head's, 0.119 m up and level, from about 0.31 m. Read from the model (a still, no twin
process)."""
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


def model_with(height, tilt, ahead=None):
    model = mujoco.MjModel.from_xml_path(str(SIM / "worlds" / (WORLD + ".xml")))
    if height is not None or tilt is not None or ahead is not None:
        rover_twin.set_mast_camera(model, height, tilt, ahead)
    return model


def near_floor(model, lens_m, x=-1.95):
    data = cam_probe.place(model, (x, 0.0), 0.0, lens_m)
    return cam_probe.floor_ranges(model, data)[0], data


def test_defaults_leave_the_model_alone():
    near, data = near_floor(model_with(None, None), 0.280)
    assert near == pytest.approx(0.280 / math.tan(math.radians(42.06 / 2)), abs=0.01)   # about 0.73 m
    assert 0.71 < near < 0.75


def test_old_mast_sees_floor_from_0_56_m():
    model = model_with(0.165, 4.7)
    near, data = near_floor(model, 0.165)
    # the bottom row looks (42.06 / 2 - 4.7) = 16.3 degrees down from 0.165 m up
    assert near == pytest.approx(0.165 / math.tan(math.radians(42.06 / 2 - 4.7)), abs=0.01)
    assert 0.54 < near < 0.58
    cid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_CAMERA, "mast")
    forward = -data.cam_xmat[cid].reshape(3, 3)[:, 2]          # the camera looks along -z of its own frame
    assert forward[0] > 0.99 and forward[2] == pytest.approx(math.sin(math.radians(4.7)), abs=1e-3)   # along the rover's +x, 4.7 degrees up
    assert abs(forward[1]) < 1e-6


def test_new_head_sees_floor_from_0_30_m():
    model = model_with(0.119, 0.0, 0.027)
    near, data = near_floor(model, 0.119)
    assert near == pytest.approx(0.119 / math.tan(math.radians(42.06 / 2)), abs=0.01)   # level: half the vertical field below the horizon
    assert 0.28 < near < 0.32
    cid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_CAMERA, "mast")
    forward = -data.cam_xmat[cid].reshape(3, 3)[:, 2]
    assert forward[0] > 0.99 and abs(forward[2]) < 1e-3 and abs(forward[1]) < 1e-6   # level and straight ahead
    assert model.cam_pos[cid][0] == pytest.approx(0.027)                              # 27 mm ahead of the pan axis, on it sideways
    assert model.cam_pos[cid][1] == pytest.approx(0.0)


def test_the_range_sensor_site_is_where_the_head_puts_it():
    model = mujoco.MjModel.from_xml_path(str(SIM / "worlds" / (WORLD + ".xml")))
    rover_twin.set_range_site(model, 0.023, 0.021)
    site = model.site("range").id
    assert model.site_pos[site][0] == pytest.approx(0.023) and model.site_pos[site][1] == pytest.approx(0.021)   # 23 mm ahead, 21 mm to the left
    assert rover_twin.MOUNTS["new"]["tof_height_m"] == pytest.approx(0.119)                                        # at the lens's height


def test_the_roverslam_settings_say_the_same_camera():
    old_twin, old_slam = slam_drive.mount_profile("old")
    assert old_slam["slam_cam_height_mm"] == "165"
    assert old_slam["slam_cam_mount"] == "pan" and old_slam["slam_mount_pitch_decideg"] == "-47"   # tenths of a degree DOWN: up 4.7 is -47 (the axis is vertical on the twin)
    assert old_slam["slam_mount_height_mm"] == "165" and old_slam["slam_mount_lens_ahead_mm"] == "50"
    assert old_slam["slam_cam_ahead_mm"] == "130"            # the pan axis 80 mm + the lens 50 mm
    assert old_twin == ("--cam-height-m", "0.165", "--cam-tilt-up-deg", "4.7")
    new_twin, new_slam = slam_drive.mount_profile("new")
    assert new_slam["slam_cam_height_mm"] == "119" and new_slam["slam_cam_tilt_decideg"] == "0"
    assert new_slam["slam_cam_mount"] == "pan" and new_slam["slam_mount_height_mm"] == "119" and new_slam["slam_mount_pitch_decideg"] == "0"   # the real rover's code path, the head's zeros
    assert new_slam["slam_floor_corner_min_eig_milli"] == "5000" and old_slam["slam_floor_corner_min_eig_milli"] == "5000"
    assert new_slam["slam_floor_scale_permille"] == "1000" and "slam_floor_scale_permille" not in old_slam   # the rehearsal's floor scale at the new head (rover-bot#226; 2600 was the fixed pattern's)
    assert new_slam["slam_cam_ahead_mm"] == "107"            # the pan axis 80 mm + the lens 27 mm
    assert (new_slam["slam_tof_ahead_mm"], new_slam["slam_tof_left_mm"], new_slam["slam_tof_height_mm"]) == ("23", "21", "119")
    assert new_twin == ("--mount", "new")
    assert rover_twin.MOUNTS["new"]["cam_height_m"] == pytest.approx(0.119) and rover_twin.MOUNTS["new"]["cam_ahead_m"] == pytest.approx(0.027)
    # the real rover's profile on the twin is the new head
    assert slam_drive.REAL_MOUNT_SLAM is slam_drive.NEW_MOUNT_SLAM and slam_drive.REAL_MOUNT_TWIN is slam_drive.NEW_MOUNT_TWIN


def test_the_floor_look_and_its_scale_go_together_per_mount():
    """The new head's plain carpet has no fixed pattern and its scale is not the one measured with it (2600 would over-read 2.6 times); the old mast keeps both as they were."""
    import explore_run
    twin = tuple(explore_run.REHEARSAL_TWIN)
    assert slam_drive.OLD_FLOOR_PRESET in twin
    new_twin, new_slam = slam_drive.mount_profile("new")
    t, s = slam_drive.mount_floor("new", twin + new_twin, new_slam)
    assert slam_drive.NEW_HEAD_FLOOR_PRESET in t and slam_drive.OLD_FLOOR_PRESET not in t
    assert s["slam_floor_corner_min_eig_milli"] == "0" and s["slam_floor_scale_permille"] != "2600" and s["slam_twin_floor_scale_permille"] != "1650"
    old_twin, old_slam = slam_drive.mount_profile("old")
    t2, s2 = slam_drive.mount_floor("old", twin + old_twin, old_slam)
    assert t2 == twin + old_twin and s2 == old_slam
    res = ("--floor-preset", "resolvable-carpet-2026-12-12")                     # another floor: unchanged at the new head
    t3, s3 = slam_drive.mount_floor("new", res + new_twin, new_slam)
    assert t3 == res + new_twin and s3 == new_slam
    assert "plain-carpet-2026-12-14" in rover_twin.FLOOR_PRESETS and rover_twin.FLOOR_PRESETS["plain-carpet-2026-12-14"]["image_fixed"] == 0.0
    # the old mast on the pattern-free floor ("old-plain"): the same preset and threshold, its own rehearsal scale; both mounts' twin profile reads the one scale
    op_twin, op_slam = slam_drive.mount_profile("old-plain")
    t4, s4 = slam_drive.mount_floor("old-plain", twin + op_twin, op_slam)
    assert slam_drive.NEW_HEAD_FLOOR_PRESET in t4 and slam_drive.OLD_FLOOR_PRESET not in t4 and s4["slam_floor_corner_min_eig_milli"] == "0"
    assert s4["slam_floor_scale_permille"] == slam_drive.OLD_MAST_PLAIN_FLOOR_SCALE_PERMILLE   # (the two may come out equal: each is its own fit)
    assert s["slam_floor_scale_permille"] == slam_drive.NEW_HEAD_PLAIN_FLOOR_SCALE_PERMILLE
    assert s4["slam_twin_floor_scale_permille"] == s["slam_twin_floor_scale_permille"] == slam_drive.TWIN_PROFILE_PLAIN_FLOOR_SCALE_PERMILLE


def test_the_triangle_is_whole_in_the_picture_from_0_85_m():
    """The tape's base (0.087 m, a third of the triangle's 0.26 m height, nearer than its centroid; the point away) lies within the floor the picture holds."""
    model = model_with(0.165, 4.7)
    near, _ = near_floor(model, 0.165, x=-1.1 - 0.85)
    # the old mast's lens is 0.13 m ahead of the axle: the base is 0.85 - 0.087 - 0.13 = 0.63 m from the lens, the floor starts at 0.56
    assert near < 0.85 - 0.087 - 0.13
    # the new head's lens is 0.107 m ahead of the axle, the floor starts at 0.30: the base is 0.66 m from the lens
    model = model_with(0.119, 0.0, 0.027)
    near, _ = near_floor(model, 0.119, x=-1.1 - 0.85)
    assert near < 0.85 - 0.087 - 0.107
