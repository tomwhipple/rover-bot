"""robo/robot.json starts the adapter from the build its launcher names ({build}, robo-control
docs/interfaces.md section 3), not from a path of this repo."""
from __future__ import annotations

import json
import re

import pytest
from conftest import REPO


def test_the_adapter_is_the_roverd_of_the_launchers_build():
    description = json.loads((REPO / "robo" / "robot.json").read_text())
    adapter = next(s for s in description["launch"]["sim"] if s["name"] == "adapter")
    assert adapter["cmd"][0] == "{build}/roverd/roverd"


def test_there_is_no_override_channel_and_no_standoff_arc():
    """The firmware only slows the approach: the drive command has no override, and a stand-off
    of 0 makes the console draw no "forward stops inside N cm" arc."""
    description = json.loads((REPO / "robo" / "robot.json").read_text())
    assert [c["name"] for c in description["intent_channels"]] == ["linear", "angular", "pan"]
    assert description["geometry"]["standoff_cm"] == 0


def _conf_default(key: str) -> int:
    """A whole-number setting's default, as pi/rover_conf.hpp gives it."""
    text = (REPO / "pi" / "rover_conf.hpp").read_text()
    m = re.search(r'\{"' + re.escape(key) + r'",\s*"(-?\d+)"\}', text)
    assert m, f"{key} has no default in pi/rover_conf.hpp"
    return int(m.group(1))


def test_the_time_of_flight_sensor_is_where_the_settings_put_it():
    """The console places the sensor's zones from the description (robo-control docs/interfaces.md section 3, rover-bot#228): the
    numbers are the settings' defaults on main (the head's design until the fitting is measured), so they move together."""
    g = json.loads((REPO / "robo" / "robot.json").read_text())["geometry"]
    tof_height = _conf_default("slam_tof_height_mm") or _conf_default("slam_mount_height_mm")  # 0: the lens's height
    assert g["tof_x_m"] == pytest.approx(_conf_default("slam_tof_ahead_mm") / 1000)
    assert g["tof_y_m"] == pytest.approx(_conf_default("slam_tof_left_mm") / 1000)
    assert g["tof_height_m"] == pytest.approx(tof_height / 1000)
    assert g["mast_lens_x_m"] == pytest.approx(_conf_default("slam_mount_lens_ahead_mm") / 1000)
    # The pan axis ahead of the wheels' axle: slam_cam_ahead_mm is that and the lens ahead of the axis.
    assert g["mast_x_m"] == pytest.approx((_conf_default("slam_cam_ahead_mm") - _conf_default("slam_mount_lens_ahead_mm")) / 1000)
    fov = re.search(r"double fov_deg = ([\d.]+);", (REPO / "pi" / "slam" / "tof_geometry.hpp").read_text())
    assert fov and g["tof_fov_deg"] == pytest.approx(float(fov.group(1)))
    assert g["tof_camera"] == "mast"


def test_the_simulated_stack_carries_the_twins_tof_frames_and_keeps_the_sonar():
    """rover-bot#228 Next 3: the default recipe's twin writes the sensor's frames and the mapper reads them, but the twin keeps its
    sonar (no --range-model tof) and the mapper's map and stop stay off the sensor (slam_range_sensor = none in slam_twin.conf: with
    `auto`, a frame source would switch them to the sensor)."""
    sim = {s["name"]: s for s in json.loads((REPO / "robo" / "robot.json").read_text())["launch"]["sim"]}
    tof = "{run_dir}/sim_tof.bin"
    twin, mapper = sim["twin"]["cmd"], sim["mapper"]["cmd"]
    assert twin[twin.index("--sim-tof") + 1] == tof
    assert "--range-model" not in twin
    assert tof in sim["twin"]["ready_file"]
    assert mapper[mapper.index("--sim-tof") + 1] == tof
    assert "--range-sensor" not in mapper
    conf = (REPO / "sim" / "slam_twin.conf").read_text()
    assert re.search(r"^slam_range_sensor = none$", conf, re.M)


def test_the_simulated_twin_wears_the_mount_the_mapper_is_set_for():
    """The recipe's twin and roverslam's settings for the simulated stack (sim/slam_twin.conf) are one camera: the twin's `--mount new`
    puts the lens where slam_cam_height_mm says and the ToF sensor where robot.json's geometry does. They drifted once (the twin on the
    old mast, 165 mm and 4.7 degrees up, under a mapper set for the new head), so "parked at home" was 0.7 m off."""
    sim = {s["name"]: s for s in json.loads((REPO / "robo" / "robot.json").read_text())["launch"]["sim"]}
    twin = sim["twin"]["cmd"]
    assert twin[twin.index("--mount") + 1] == "new"
    assert "--cam-height-m" not in twin and "--cam-tilt-up-deg" not in twin  # flags that would override the mount
    conf = (REPO / "sim" / "slam_twin.conf").read_text()
    m_height = re.search(r"^slam_cam_height_mm = (\d+)$", conf, re.M)
    assert m_height
    height = int(m_height.group(1))
    assert re.search(r"^slam_cam_tilt_decideg = 0$", conf, re.M)
    m_mounts = re.search(r"^MOUNTS\b.*?^}", (REPO / "sim" / "rover_twin.py").read_text(), re.M | re.S)
    assert m_mounts
    new = re.search(r'"new": dict\(cam_height_m=([\d.]+), cam_tilt_up_deg=([\d.]+)', m_mounts.group(0))
    assert new and float(new.group(1)) * 1000 == pytest.approx(height) and float(new.group(2)) == 0.0
    g = json.loads((REPO / "robo" / "robot.json").read_text())["geometry"]
    assert g["tof_height_m"] * 1000 == pytest.approx(height)


def _conf_pairs(text: str) -> dict[str, str]:
    return {k: v.strip() for k, v in re.findall(r"^(\w+)\s*=(.*)$", text, re.M)}


def test_the_simulated_mapper_has_the_settings_the_gates_twin_tests_give_it():
    """sim/slam_twin.conf is what the gate's twin tests give roverslam for the real rover's mount (slam_drive.REAL_MOUNT_SLAM) and for
    Go home (console_run.HOME_TWIN_CONF): every key, the same value, so the simulated rover's mapper runs the mounted model the twin's
    `--mount new` head needs (the lens swings 27 mm ahead of the pan axis)."""
    import importlib.util
    import sys
    spec = importlib.util.spec_from_file_location("slam_drive_for_conf_test", REPO / "sim" / "slam_drive.py")
    assert spec and spec.loader
    sys.path.insert(0, str(REPO / "sim"))  # slam_drive imports its neighbour ports
    try:
        slam_drive = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(slam_drive)
    finally:
        sys.path.remove(str(REPO / "sim"))
    m = re.search(r"^HOME_TWIN_CONF = (\{.*\})$", (REPO / "sim" / "console_run.py").read_text(), re.M)
    assert m
    import ast
    home_twin_conf = ast.literal_eval(m.group(1))  # console_run imports numpy and the explore driver: read the literal
    conf = _conf_pairs((REPO / "sim" / "slam_twin.conf").read_text())
    for name, want in (("REAL_MOUNT_SLAM", slam_drive.REAL_MOUNT_SLAM), ("HOME_TWIN_CONF", home_twin_conf)):
        for key, value in want.items():
            assert conf.get(key) == value, f"{key}: sim/slam_twin.conf has {conf.get(key)!r}, {name} has {value!r}"
    assert slam_drive.REAL_MOUNT_TWIN == ("--mount", "new")
