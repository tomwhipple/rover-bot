"""pi/roverd/local.sh, the adapter robo/robot.json launches: the roverd built for the robo-control checkout
that launches it (ROBO_CONTROL_BUILD), else build/roverd."""
from __future__ import annotations

import json
import os
import subprocess
from pathlib import Path

from conftest import REPO

LOCAL = REPO / "pi" / "roverd" / "local.sh"


def env_without_build() -> dict[str, str]:
    return {k: v for k, v in os.environ.items() if k != "ROBO_CONTROL_BUILD"}


def test_robot_json_starts_the_adapter_through_it():
    description = json.loads((REPO / "robo" / "robot.json").read_text())
    adapter = next(s for s in description["launch"]["sim"] if s["name"] == "adapter")
    assert adapter["cmd"][0] == "{repo}/pi/roverd/local.sh"


def test_it_runs_the_roverd_in_the_build_robo_control_names(tmp_path: Path):
    fake = tmp_path / "roverd" / "roverd"
    fake.parent.mkdir()
    fake.write_text('#!/bin/sh\necho "fake roverd: $*"\n')
    fake.chmod(0o755)
    out = subprocess.run([str(LOCAL), "--serial", "a b", "--simulated"], capture_output=True, text=True,
                         env=dict(env_without_build(), ROBO_CONTROL_BUILD=str(tmp_path)), timeout=30)
    assert (out.returncode, out.stdout) == (0, "fake roverd: --serial a b --simulated\n"), out.stderr


def test_without_one_it_runs_build_roverd():
    out = subprocess.run(["sh", "-x", str(LOCAL), "--version"], capture_output=True, text=True,
                         env=env_without_build(), timeout=30)
    assert f"exec {REPO}/build/roverd/roverd --version" in out.stderr, out.stderr
