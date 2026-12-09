"""tools/drive_check.py against roverd and the fake firmware, in a bus namespace and on ports of their
own (the rig's). The tool is told --simulated: it refuses that on the default namespace, where the
real rover is, and the tests never run it there."""
from __future__ import annotations

import json
import os
import subprocess
import sys
import time
from pathlib import Path

import pytest

import robo_v1_pb2 as pb
from conftest import REPO
from test_roverd import expected_wheels, trimmed

ROBO_CONTROL = Path(os.environ.get("ROBO_CONTROL_DIR", REPO.parent / "robo-control")).resolve()
if not (ROBO_CONTROL / "robo" / "bus").is_dir():
    pytest.skip(f"robo-control not found at {ROBO_CONTROL} (set ROBO_CONTROL_DIR)", allow_module_level=True)
sys.path[:0] = [str(ROBO_CONTROL), str(REPO / "tools")]

import drive_check  # noqa: E402

pytestmark = pytest.mark.timeout(90)


def run_tool(rig, tmp_path, *args: str, simulated: bool = True) -> subprocess.Popen:
    ns = rig.bus.prefix.split("/")[0]
    assert ns != "robo"
    env = dict(os.environ, ROBO_NS=ns, ROBO_ZENOH_MODE="peer", ROBO_ZENOH_SCOUTING="0",
               ROBO_ZENOH_CONNECT=rig.endpoint,
               PYTHONPATH=os.pathsep.join([str(ROBO_CONTROL), os.environ.get("PYTHONPATH", "")]))
    env.pop("ROBO_ZENOH_LISTEN", None)
    cmd = [sys.executable, str(REPO / "tools" / "drive_check.py"), "--json", str(tmp_path / "result.json"),
           *(["--simulated"] if simulated else []), *args]
    return subprocess.Popen(cmd, env=env, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)


def finish(proc: subprocess.Popen, timeout: float = 60) -> tuple[int, str]:
    try:
        out, _ = proc.communicate(timeout=timeout)
    except subprocess.TimeoutExpired:
        proc.kill()
        out, _ = proc.communicate()
        raise AssertionError(f"drive_check did not finish:\n{out}")
    return proc.returncode, out


def sent_nothing(rig) -> None:
    time.sleep(0.3)
    assert rig.fake.received("V") == []
    assert rig.bus.msgs("control/request") == []
    assert rig.bus.msgs("cmd/intent") == []


# ---- the pure pieces ----

@pytest.mark.parametrize("linear,angular", [(0.3, 0), (-0.3, 0), (0, 0.3), (0, -0.3), (1, 0), (1, 1),
                                            (0.7, -0.6), (0.1, 0)])
def test_expected_wheels_match_roverd_mix(linear, angular):
    assert drive_check.expected_wheels(linear, angular, 150) == expected_wheels(linear, angular, 150)


def test_expected_wheels_convention():
    assert drive_check.expected_wheels(0.3, 0, 150) == (45, 45)
    assert drive_check.expected_wheels(-0.3, 0, 150) == (-45, -45)
    assert drive_check.expected_wheels(0, 0.3, 150) == (-45, 45)  # positive angular turns left
    assert drive_check.expected_wheels(0, -0.3, 150) == (45, -45)


@pytest.mark.parametrize("trim", [0, 150, -150, 300, -300, 7])
def test_trimmed_matches_roverd(trim):
    for lin, ang in [(0.3, 0), (-0.3, 0), (0, 0.3), (0, -0.3), (1, 0), (0.01, 0)]:
        w = expected_wheels(lin, ang, 150)
        assert drive_check.trimmed(w, trim) == trimmed(w, trim)


def test_refusal_codes():
    assert drive_check.refusal_codes(["FIRMWARE_ERROR: 2 bad V arguments", "CONTROL_TAKEN: x"]) == {2}
    assert drive_check.refusal_codes(["FIRMWARE_ERROR: 4 low pack"]) == {4}
    assert drive_check.refusal_codes(["HOMED: 4 low pack"]) == set()


def test_verdicts():
    v = drive_check.verdict
    fwd, spin = (45, 45), (-45, 45)
    assert v(fwd, [(0.0, 0.0), (45.0, 45.0)], set(), []) == "PASS"
    assert v(fwd, [(45.0, 46.0)], set(), []) == "PASS"           # within 1
    assert v(fwd, [(45.0, 47.0)], set(), []) == "FAIL"           # magnitude off
    assert v(fwd, [(-45.0, -45.0)], set(), []) == "FAIL"         # wrong sign
    assert v(fwd, [(0.0, 0.0)], set(), []) == "FAIL"             # nothing applied
    assert v(fwd, [(45.0, 0.0)], set(), []) == "FAIL"            # one wheel only
    assert v(fwd, [(45.0, 45.0)], set(), ["FIRMWARE_ERROR: 4 low pack"]) == "FAIL"
    assert v((90, 90), [(75.0, 75.0)], {"SLOWED"}, []) == "SLOWED"  # capped for range, not a fault
    assert v((-90, 90), [(-75.0, 75.0)], {"SLOWED"}, []) == "FAIL"  # a spin is never slowed
    assert v(spin, [(-45.0, 45.0)], set(), []) == "PASS"


# ---- refusals: nothing reaches the firmware or the bus ----

def test_refuses_without_wheels_up(rig, tmp_path):
    rc, out = finish(run_tool(rig, tmp_path))
    assert rc == 2 and "--wheels-up" in out and "Nothing sent" in out
    sent_nothing(rig)


def test_refuses_a_real_run_in_another_namespace(rig, tmp_path):
    rc, out = finish(run_tool(rig, tmp_path, "--wheels-up", simulated=False))
    assert rc == 2 and "real rover is on the default namespace" in out
    sent_nothing(rig)


@pytest.mark.parametrize("args", [["--level", "0.05"], ["--level", "1.5"], ["--seconds", "10"]])
def test_refuses_bad_options(rig, tmp_path, args):
    rc, _ = finish(run_tool(rig, tmp_path, "--wheels-up", *args))
    assert rc == 2
    sent_nothing(rig)


def test_refuses_low_pack(rig_factory, tmp_path):
    rig = rig_factory(fake={})
    rig.fake.mv = 9000
    time.sleep(0.3)
    rc, out = finish(run_tool(rig, tmp_path, "--wheels-up"))
    assert rc == 2 and "LOW_PACK" in out and "Nothing sent" in out
    sent_nothing(rig)


@pytest.mark.parametrize("mv,why", [(10400, "LOW_PACK"), (13000, "outside 10.5..12.9 V")])
def test_refuses_pack_outside_the_window(rig, tmp_path, mv, why):
    rig.fake.mv = mv
    time.sleep(0.3)
    rc, out = finish(run_tool(rig, tmp_path, "--wheels-up"))
    assert rc == 2 and why in out and "Nothing sent" in out
    sent_nothing(rig)


@pytest.mark.parametrize("role", [pb.ROLE_HUMAN, pb.ROLE_AGENT])
def test_refuses_when_anyone_holds_control(rig, tmp_path, role):
    rig.bus.take_and_wait("someone", role, "someone")
    rc, out = finish(run_tool(rig, tmp_path, "--wheels-up"))
    assert rc == 2 and "holds control" in out
    assert rig.fake.received("V") == []
    assert rig.bus.msgs("control/state")[-1].holder_id == "someone"


# ---- runs ----

def test_full_run_passes(rig, tmp_path):
    rc, out = finish(run_tool(rig, tmp_path, "--wheels-up", "--seconds", "0.6", "--pause", "0.4"), 80)
    assert rc == 0, out
    assert "drive-check: ok" in out and "cannot see the wheels" in out
    res = json.loads((tmp_path / "result.json").read_text())
    assert res["ok"] and [m["verdict"] for m in res["moves"]] == ["PASS"] * 4
    assert [m["name"] for m in res["moves"]] == ["forward", "reverse", "spin left", "spin right"]
    drives = {tuple(int(x) for x in p.split()[1:3]) for p in rig.fake.received("V")}
    assert {(45, 45), (-45, -45), (-45, 45), (45, -45)} <= drives
    pans = [int(p.split()[1]) for p in rig.fake.received("P")]
    assert -60 in pans and 60 in pans and pans[-1] == 0
    # It ends released, with the wheels stopped.
    assert rig.bus.msgs("control/state")[-1].holder_id == ""
    rig.bus.wait("state", lambda s: all(a.applied == 0 for a in s.actuators if a.name != "pan"),
                 since=time.monotonic() - 0.2)


def test_full_run_passes_with_roverds_trim(rig_factory, tmp_path):
    """With a drive_trim the check expects the trimmed PWM (Info's limits), as its own Intents are trimmed (rover-bot#29)."""
    rig = rig_factory(conf="drive_trim = 150\n")
    rc, out = finish(run_tool(rig, tmp_path, "--wheels-up", "--no-pan", "--seconds", "0.5", "--pause", "0.4"), 60)
    assert rc == 0, out
    assert "drive trim 150" in out
    res = json.loads((tmp_path / "result.json").read_text())
    assert [m["verdict"] for m in res["moves"]] == ["PASS"] * 4
    drives = {tuple(int(x) for x in p.split()[1:3]) for p in rig.fake.received("V")}
    assert {(38, 45), (-38, -45), (-38, 45), (38, -45)} <= drives


def test_no_pan_skips_the_sweep(rig, tmp_path):
    rc, out = finish(run_tool(rig, tmp_path, "--wheels-up", "--no-pan", "--seconds", "0.5", "--pause", "0.4"), 60)
    assert rc == 0, out
    assert not any(int(p.split()[1]) not in (0,) for p in rig.fake.received("P"))


def test_forward_close_to_an_obstacle_is_slowed_to_the_creep(rig, tmp_path):
    rig.fake.cm = 10
    rc, out = finish(run_tool(rig, tmp_path, "--wheels-up", "--no-pan", "--level", "0.6", "--seconds", "0.5", "--pause", "0.4"), 60)
    assert rc == 1, out
    assert "SLOWED" in out and "open space" in out
    res = json.loads((tmp_path / "result.json").read_text())
    assert [m["verdict"] for m in res["moves"]] == ["SLOWED", "PASS", "PASS", "PASS"]
    assert res["moves"][0]["applied"] == [60, 60]
    assert not res["ok"]


def test_aborts_when_the_pack_drops_to_low_pack(rig, tmp_path):
    proc = run_tool(rig, tmp_path, "--wheels-up", "--no-pan", "--seconds", "3", "--pause", "0.4")
    t = time.monotonic()
    end = t + 30
    while time.monotonic() < end and not any(p.split()[1] != "0" for p in rig.fake.received("V")):
        time.sleep(0.02)
    rig.fake.mv = 9000
    rc, out = finish(proc, 40)
    assert rc == 1 and "ABORTED" in out and "LOW_PACK" in out, out
    rig.bus.wait_event("STOP", timeout=5)
    time.sleep(0.5)
    assert rig.bus.msgs("state")[-1].mode == "LOW_PACK"
    assert rig.fake.received("V")[-1].split()[1:3] == ["0", "0"] or rig.fake.received("S")
    assert rig.bus.msgs("control/state")[-1].holder_id == ""
