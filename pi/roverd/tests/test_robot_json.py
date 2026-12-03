"""robo/robot.json starts the adapter from the build its launcher names ({build}, robo-control
docs/interfaces.md section 3), not from a path of this repo."""
from __future__ import annotations

import json
import re

from conftest import REPO


def test_the_adapter_is_the_roverd_of_the_launchers_build():
    description = json.loads((REPO / "robo" / "robot.json").read_text())
    adapter = next(s for s in description["launch"]["sim"] if s["name"] == "adapter")
    assert adapter["cmd"][0] == "{build}/roverd/roverd"


def test_the_creep_channel_is_a_motion_flag_and_the_standoff_is_stop_cm():
    description = json.loads((REPO / "robo" / "robot.json").read_text())
    creep = next(c for c in description["intent_channels"] if c["name"] == "creep")
    assert (creep["min"], creep["max"], creep["default"], creep["hold"]) == (0, 1, 0, False)
    header = (REPO / "firmware" / "rover" / "rover_core.h").read_text()
    found = re.search(r"constexpr int STOP_CM = (\d+);", header)
    assert found is not None
    assert description["geometry"]["standoff_cm"] == int(found.group(1))
