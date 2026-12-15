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
