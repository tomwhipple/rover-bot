"""robo/robot.json starts the adapter from the build its launcher names ({build}, robo-control
docs/interfaces.md section 3), not from a path of this repo."""
from __future__ import annotations

import json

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
