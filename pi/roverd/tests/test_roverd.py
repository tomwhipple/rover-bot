"""roverd against a fake firmware on a pty: assertions on the bytes the firmware received and on
the bus messages (robo-control docs/interfaces.md sections 1, 2, 4, 5)."""
from __future__ import annotations

import math
import os
import re
import signal
import socket
import struct
import subprocess
import time
import uuid

import pytest

import robo_v1_pb2 as pb
from conftest import ROVERD_BIN, Bus, start_roverd, stop_roverd
from fake_firmware import BAD_LINE, CMD_TIMEOUT, LOW_PACK, MOVING, RAIL, FakeFirmware, frame

pytestmark = pytest.mark.timeout(60)

HUMAN, AGENT = pb.ROLE_HUMAN, pb.ROLE_AGENT


def f32(x: float) -> float:
    return struct.unpack("f", struct.pack("f", x))[0]


def lround(x: float) -> int:
    return int(math.copysign(math.floor(abs(x) + 0.5), x))


def expected_wheels(linear: float, angular: float, pwm_max: int) -> tuple[int, int]:
    lin = max(-1.0, min(1.0, f32(linear)))
    ang = max(-1.0, min(1.0, f32(angular)))
    left, right = (lin - ang) * pwm_max, (lin + ang) * pwm_max
    m = max(abs(left), abs(right))
    if m > pwm_max:
        left, right = left * pwm_max / m, right * pwm_max / m
    return lround(left), lround(right)


def drives(fake, since: float = 0.0) -> list[tuple[int, int, int]]:
    out: list[tuple[int, int, int]] = []
    for p in fake.received("V", since):
        left, right, seq = (int(x) for x in p.split()[1:])
        out.append((left, right, seq))
    return out


def actuator(state, name):
    return next(a for a in state.actuators if a.name == name)


def sensor(state, name):
    return next(s for s in state.sensors if s.name == name)


# ---- CLI ----

def test_cli_version_and_usage():
    out = subprocess.run([str(ROVERD_BIN), "--version"], capture_output=True, text=True)
    assert out.returncode == 0 and out.stdout.startswith("roverd ")
    assert subprocess.run([str(ROVERD_BIN)], capture_output=True).returncode == 2
    assert subprocess.run([str(ROVERD_BIN), "--serial", "x", "--camera", "nourl"], capture_output=True).returncode == 2
    assert subprocess.run([str(ROVERD_BIN), "--bogus"], capture_output=True).returncode == 2
    for bad in ("tilt=3", "pan=91", "pan=-91", "pan=", "pan=x", "0"):
        out = subprocess.run([str(ROVERD_BIN), "--serial", "x", "--home", bad], capture_output=True, text=True)
        assert out.returncode == 2 and "--home" in out.stderr, bad


# ---- Info, hello ----

def test_info(rig_factory):
    rig = rig_factory(fake={"version": "2.1.0-fake", "pwm_max": 120, "timeout_ms": 250})
    assert rig.fake.received("?"), "roverd asks for the hello at start"
    info = rig.bus.wait("info", lambda m: m.firmware_version != "")
    assert info.robot_id == "rover"
    assert info.kind == "diff_drive"
    assert info.firmware_version == "2.1.0-fake"
    assert info.adapter_version.startswith("roverd ")
    assert info.description_commit == "abc123"
    assert info.simulated is True
    assert dict(info.cameras) == {"mast": "http://127.0.0.1:8081/stream", "overview": "http://127.0.0.1:8082/x"}
    assert dict(info.limits) == {"pwm_max": "120", "slow_cm": "80", "creep_cm": "10", "creep_pwm": "60", "min_mv": "10500",
                                 "timeout_ms": "250", "drive_trim": "0", "firmware_restarts": "0"}
    assert info.header.seq >= 1 and info.header.source_time_ns > 0
    # Every 2 s.
    time.sleep(4.3)
    times = [r.mono for r in rig.bus.got("info")]
    gaps = [b - a for a, b in zip(times, times[1:])]
    assert max(gaps) < 2.3, gaps
    assert any(1.8 < g < 2.2 for g in gaps), gaps
    seqs = [m.header.seq for m in rig.bus.msgs("info")]
    assert seqs == list(range(seqs[0], seqs[0] + len(seqs)))


def test_hello_retried_until_answered(rig_factory):
    rig = rig_factory()
    rig.fake.answer_hello = False
    # Re-plug the serial port so roverd starts over without a hello.
    t = time.monotonic()
    rig.fake.replace_pty()
    rig.bus.wait_event("SERIAL_OPEN", since=t, timeout=3)
    rig.fake.wait_received("?", count=3, since=t, timeout=4)
    stamps = [ts for ts, _ in rig.fake.received_timed("?", since=t)]
    assert all(0.8 < b - a < 1.3 for a, b in zip(stamps, stamps[1:])), stamps
    rig.fake.answer_hello = True
    rig.bus.wait_event("FIRMWARE_HELLO", since=t, timeout=3)
    time.sleep(1.5)
    n = len(rig.fake.received("?", since=t))
    time.sleep(1.5)
    assert len(rig.fake.received("?", since=t)) == n, "no more ? once the hello arrived"


# ---- State ----

def test_state_mapping_and_cadence(rig):
    fake, bus = rig.fake, rig.bus
    bus.wait("state", lambda m: m.mode == "IDLE")
    t = time.monotonic()
    time.sleep(2.0)
    states = bus.got("state", since=t + 0.2)
    window = states[-1].mono - states[0].mono
    rate = (len(states) - 1) / window
    assert 18 <= rate <= 22, rate
    s = states[-1].msg
    assert s.mode == "IDLE"
    assert [a.name for a in s.actuators] == ["left_wheel", "right_wheel", "pan"]
    assert all(not a.has_measured for a in s.actuators)
    assert sensor(s, "range").value == 200 and sensor(s, "range").valid
    assert sensor(s, "pack").value == pytest.approx(11.1) and sensor(s, "pack").valid
    assert s.pack_v == pytest.approx(11.1)
    assert s.loop_time_ms == pytest.approx(1.5)
    assert 0 <= s.firmware_link_age_ms < 100
    assert list(s.flags) == []
    assert actuator(s, "pan").applied == 0
    assert bus.events("SERIAL_LOST") == [] and len(bus.events("SERIAL_OPEN")) <= 1, "port stays open"

    # One State per T line: in simulated mode sim_time_ns is the firmware's millis().
    sent = set(fake.t_sent)
    got = [m.msg.header.sim_time_ns // 1_000_000 for m in bus.got("state") if m.msg.mode != "NO_LINK"]
    assert len(got) == len(set(got)), "one State per T line"
    assert set(got) <= sent
    lo, hi = min(got), max(got)
    assert set(got) == {ms for ms in sent if lo <= ms <= hi}

    # Range 999 = no echo.
    fake.cm = 999
    bus.wait("state", lambda m: sensor(m, "range").value == 999 and not sensor(m, "range").valid)
    fake.cm = 200


def test_mode_priority_and_flags(rig):
    fake, bus = rig.fake, rig.bus
    cases = [
        (MOVING, "MOVING", ["MOVING"]),
        (LOW_PACK | MOVING, "LOW_PACK", ["MOVING", "LOW_PACK"]),
        (CMD_TIMEOUT, "IDLE", ["CMD_TIMEOUT"]),
        (0, "IDLE", []),
    ]
    for flags, mode, names in cases:
        fake.extra_flags = flags
        t = time.monotonic()
        s = bus.wait("state", lambda m: list(m.flags) == names, since=t)
        assert s.mode == mode, (flags, s.mode)
    # NO_LINK outranks everything.
    fake.extra_flags = LOW_PACK
    bus.wait("state", lambda m: m.mode == "LOW_PACK")
    fake.silent = True
    bus.wait("state", lambda m: m.mode == "NO_LINK", timeout=2)


def test_rail_sensor_and_flag(rig_factory):
    """Firmware 2.2.0: T's eleventh field is the board's 5 V rail, a `rail` sensor in volts once it is
    known. RAIL is a flag like the others, a report that makes no mode. Firmware 2.1.0's ten fields:
    no rail."""
    rig = rig_factory(fake={"version": "2.2.0-fake", "rail": 4980})
    fake, bus = rig.fake, rig.bus
    info = bus.wait("info", lambda m: m.firmware_version == "2.2.0-fake")
    assert info.limits["rail_min"] == "4750" and info.limits["rail_max"] == "5250"
    s = bus.wait("state", lambda m: any(x.name == "rail" for x in m.sensors))
    assert [x.name for x in s.sensors] == ["range", "pack", "rail"]
    assert sensor(s, "rail").value == pytest.approx(4.98) and sensor(s, "rail").valid
    assert s.mode == "IDLE" and list(s.flags) == []
    # The pack is the firmware's own figure, as the range is: roverd corrects nothing.
    assert sensor(s, "pack").value == pytest.approx(11.1) and s.pack_v == pytest.approx(11.1)
    # A sag the firmware reports: the sensor follows it. The flag is the firmware's to raise.
    fake.rail = 4600
    s = bus.wait("state", lambda m: sensor(m, "rail").value == pytest.approx(4.6), since=time.monotonic())
    assert sensor(s, "rail").valid and "RAIL" not in s.flags
    # The firmware's 0 says it has not measured the rail: no reading, not a reading of 0 V.
    fake.rail = 0
    t = time.monotonic()
    bus.wait("state", lambda m: all(x.name != "rail" for x in m.sensors), since=t)
    # NO_LINK: the last rail is there, invalid, like the pack.
    fake.rail = 4980
    bus.wait("state", lambda m: any(x.name == "rail" for x in m.sensors), since=t)
    fake.silent = True
    off = bus.wait("state", lambda m: m.mode == "NO_LINK", since=t, timeout=2)
    assert not sensor(off, "rail").valid and not sensor(off, "pack").valid
    # RAIL is a flag with one event when it rises, and nothing else: the mode stays IDLE.
    fake.extra_flags = RAIL
    fake.silent = False
    t = time.monotonic()
    s = bus.wait("state", lambda m: list(m.flags) == ["RAIL"], since=t)
    assert s.mode == "IDLE" and sensor(s, "rail").valid
    ev = bus.wait_event("RAIL", since=t)
    assert ev.severity == pb.SEVERITY_WARNING and ev.text == "firmware flag set"
    time.sleep(0.5)
    assert len(bus.events("RAIL", since=t)) == 1
    fake.extra_flags = 0
    bus.wait("state", lambda m: list(m.flags) == [], since=t)
    # Firmware 2.1.0: ten fields, so no rail sensor, and a hello without the rail limits.
    old = rig_factory(fake={"version": "2.1.0-fake"})
    s = old.bus.wait("state", lambda m: m.mode == "IDLE")
    assert [x.name for x in s.sensors] == ["range", "pack"]
    old_info = old.bus.wait("info", lambda m: m.firmware_version == "2.1.0-fake")
    assert "rail_min" not in old_info.limits and "rail_max" not in old_info.limits


def test_rail_uncalibrated_is_not_valid(rig_factory):
    """A hello that says rail_cal=0: the rail's value goes out, not valid; one log line says why and
    how to calibrate. rail_cal=1: valid, and no such line."""
    rig = rig_factory(fake={"version": "2.2.0-fake", "rail": 4650, "rail_cal": 0})
    info = rig.bus.wait("info", lambda m: m.firmware_version == "2.2.0-fake")
    assert info.limits["rail_cal"] == "0"
    s = rig.bus.wait("state", lambda m: any(x.name == "rail" for x in m.sensors))
    assert sensor(s, "rail").value == pytest.approx(4.65) and not sensor(s, "rail").valid
    assert sensor(s, "pack").valid  # the pack is the firmware's, and the firmware's own: not in question
    time.sleep(0.5)
    assert rig.log_text().count("rail is uncalibrated") == 1
    assert "docs/2026-12-07-rail-telemetry.md" in rig.log_text()
    cal = rig_factory(fake={"version": "2.2.0-fake", "rail": 4980, "rail_cal": 1})
    s = cal.bus.wait("state", lambda m: any(x.name == "rail" for x in m.sensors))
    assert sensor(s, "rail").valid
    assert "rail is uncalibrated" not in cal.log_text()


def test_commanded_vs_applied(rig):
    fake, bus = rig.fake, rig.bus
    bus.take_and_wait("console")
    fake.cm = 5  # inside CREEP_CM: forward creeps, it is not refused
    t = time.monotonic()
    for _ in range(10):
        bus.intent("console", linear=0.5, angular=0.0)
        time.sleep(0.05)
    s = bus.wait("state", lambda m: "SLOWED" in m.flags, since=t)
    assert s.mode == "MOVING"
    assert actuator(s, "left_wheel").commanded == 75 and actuator(s, "right_wheel").commanded == 75
    assert actuator(s, "left_wheel").applied == 60 and actuator(s, "right_wheel").applied == 60
    fake.cm = 200
    t = time.monotonic()
    for _ in range(6):
        bus.intent("console", linear=-0.5, angular=0.0)
        time.sleep(0.05)
    # A state is a snapshot of one T line: the first MOVING one can still carry the previous
    # command's wheels, so wait for the one that shows the reverse applied.
    s = bus.wait("state", lambda m: m.mode == "MOVING" and actuator(m, "left_wheel").applied == -75, since=t)
    assert actuator(s, "left_wheel").applied == -75 and actuator(s, "left_wheel").active
    assert actuator(s, "left_wheel").commanded == -75


def test_slowed_by_range_is_a_flag_not_an_event(rig):
    fake, bus = rig.fake, rig.bus
    bus.take_and_wait("console")
    fake.cm = 30  # cap 85 at 30 cm
    t = time.monotonic()
    for _ in range(10):
        bus.intent("console", linear=1.0, angular=0.0)
        time.sleep(0.05)
    s = bus.wait("state", lambda m: "SLOWED" in m.flags, since=t)
    assert s.mode == "MOVING"
    assert actuator(s, "left_wheel").commanded == 150 and actuator(s, "left_wheel").applied == 85
    assert bus.events("SLOWED", since=t) == []
    assert all(len(p.split(" ")) == 4 for p in fake.received("V", since=t))


def test_no_link_when_firmware_silent(rig):
    fake, bus = rig.fake, rig.bus
    bus.wait("state", lambda m: m.mode == "IDLE")
    fake.silent = True
    t = time.monotonic()
    first = bus.wait("state", lambda m: m.mode == "NO_LINK", since=t, timeout=2)
    lag = next(r.mono for r in bus.got("state", t) if r.msg.mode == "NO_LINK") - t
    assert 0.4 < lag < 1.1, lag
    assert not sensor(first, "range").valid and first.firmware_link_age_ms >= 500
    bus.wait_event("NO_LINK", since=t)
    time.sleep(2.0)
    no_link = [r for r in bus.got("state", t) if r.msg.mode == "NO_LINK"]
    rate = (len(no_link) - 1) / (no_link[-1].mono - no_link[0].mono)
    assert 1.6 < rate < 2.4, rate
    assert all(r.msg.mode == "NO_LINK" for r in bus.got("state", no_link[0].mono))
    stamps = [r.msg.header.source_time_ns for r in bus.got("state", t)]
    assert stamps == sorted(stamps)
    t2 = time.monotonic()
    fake.silent = False
    bus.wait("state", lambda m: m.mode == "IDLE", since=t2)
    bus.wait_event("LINK_OK", since=t2)


# ---- control ----

def test_take_deny_preempt_matrix(rig):
    bus, fake = rig.bus, rig.fake
    t = time.monotonic()
    bus.take("agent1", AGENT, "agent one")
    cs = bus.wait("control/state", lambda m: m.holder_id == "agent1", since=t)
    assert cs.holder_role == AGENT and cs.holder_label == "agent one" and not cs.stopped
    held_since = cs.held_since_ns
    assert abs(held_since - time.time_ns()) < 2e9
    assert bus.wait_event("CONTROL_TAKEN", since=t).severity == pb.SEVERITY_INFO

    # Agent vs agent: denied.
    t = time.monotonic()
    bus.take("agent2", AGENT)
    ev = bus.wait_event("CONTROL_DENIED", since=t)
    assert "agent2" in ev.text and "agent1" in ev.text

    # Re-take by the holder keeps held_since.
    t = time.monotonic()
    bus.take("agent1", AGENT, "agent one")
    bus.wait_event("CONTROL_TAKEN", since=t)
    cs = bus.wait("control/state", since=t)
    assert cs.holder_id == "agent1" and cs.held_since_ns == held_since

    # Human pre-empts the agent; the agent's drive is stopped.
    t = time.monotonic()
    bus.take("console", HUMAN, "console")
    ev = bus.wait_event("CONTROL_TAKEN", since=t)
    assert "console" in ev.text and "agent1" in ev.text
    cs = bus.wait("control/state", lambda m: m.holder_id == "console", since=t)
    assert cs.holder_role == HUMAN and cs.held_since_ns > held_since
    fake.wait_received("S", since=t)

    # Agent while a human holds: denied.
    t = time.monotonic()
    bus.take("agent1", AGENT)
    bus.wait_event("CONTROL_DENIED", since=t)
    time.sleep(0.3)
    assert bus.msgs("control/state")[-1].holder_id == "console"

    # Human from human: granted.
    t = time.monotonic()
    bus.take("console2", HUMAN, "other console")
    bus.wait("control/state", lambda m: m.holder_id == "console2", since=t)

    # Release by a non-holder is ignored; by the holder frees control and stops.
    t = time.monotonic()
    bus.release("console")
    time.sleep(0.4)
    assert not bus.events("CONTROL_RELEASED", since=t)
    assert bus.msgs("control/state")[-1].holder_id == "console2"
    t = time.monotonic()
    bus.release("console2")
    bus.wait_event("CONTROL_RELEASED", since=t)
    cs = bus.wait("control/state", lambda m: m.holder_id == "", since=t)
    assert cs.held_since_ns == 0 and cs.holder_role == pb.ROLE_UNSPECIFIED
    fake.wait_received("S", since=t)


def test_control_state_periodic(rig):
    t = time.monotonic()
    time.sleep(1.6)
    n = len(rig.bus.got("control/state", t))
    assert 3 <= n <= 4, n


def test_intents_from_non_holder_never_reach_serial(rig):
    bus, fake = rig.bus, rig.fake
    t = time.monotonic()
    for _ in range(10):  # control is free
        bus.intent("stranger", linear=1.0)
        time.sleep(0.02)
    bus.take_and_wait("console")
    for _ in range(20):
        bus.intent("stranger", linear=1.0, angular=0.5, pan=10)
        time.sleep(0.02)
    time.sleep(0.3)
    assert fake.received("V", t) == [] and fake.received("P", t) == []
    bus.intent("console", linear=0.25)
    fake.wait_received("V", since=t)


def test_exactly_one_v_per_intent(rig):
    bus, fake = rig.bus, rig.fake
    bus.take_and_wait("console")
    t = time.monotonic()
    n = 60
    for i in range(n):
        bus.intent("console", linear=(i % 5) / 5, angular=0.0)
        time.sleep(0.05)
    time.sleep(0.5)
    v = drives(fake, t)
    assert len(v) == n
    seqs = [s for _, _, s in v]
    assert seqs == list(range(seqs[0], seqs[0] + n)), "roverd's own V counter, one per relayed Intent"
    assert [(l, r) for l, r, _ in v] == [expected_wheels((i % 5) / 5, 0.0, 150) for i in range(n)]
    # Nothing is synthesised once the intents stop.
    time.sleep(1.0)
    assert len(fake.received("V", t)) == n
    s = bus.wait("state", since=time.monotonic())
    assert s.last_intent_seq == bus._seq["cmd/intent"]


def trimmed(wheels: tuple[int, int], trim: int) -> tuple[int, int]:
    left, right = wheels
    t = abs(trim)
    slow = lambda v: 0 if v == 0 else int(math.copysign(max(1, (abs(v) * (1000 - t) * 2 + 1000) // 2000), v))
    return (slow(left), right) if trim > 0 else (left, slow(right)) if trim < 0 else (left, right)


@pytest.mark.parametrize("trim", [150, -150])
def test_drive_trim(rig_factory, trim):
    rig = rig_factory(conf=f"drive_trim = {trim}\n")
    bus, fake = rig.bus, rig.fake
    assert f"drive trim {trim}" in rig.log_text()
    info = bus.wait("info", lambda m: m.firmware_version != "")
    assert info.limits["drive_trim"] == str(trim)
    assert info.limits["pwm_max"] == "150", "the firmware's limits are still there"
    bus.take_and_wait("console")
    for lin, ang in [(1.0, 0.0), (-0.5, 0.0), (0.0, 1.0), (0.3, -0.2)]:
        t = time.monotonic()
        bus.intent("console", linear=lin, angular=ang)
        (v,) = fake.wait_received("V", since=t)
        left, right, _ = (int(x) for x in v.split()[1:])
        assert (left, right) == trimmed(expected_wheels(lin, ang, 150), trim)
    # State reports what was sent: the trimmed values. A State published before roverd handled this Intent still
    # carries the previous one's wheels, so wait for the one that says it has (last_intent_seq).
    t = time.monotonic()
    bus.intent("console", linear=1.0, angular=0.0)
    state = bus.wait("state", lambda s: s.last_intent_seq == bus._seq["cmd/intent"], since=t)
    want = trimmed((150, 150), trim)
    assert (actuator(state, "left_wheel").commanded, actuator(state, "right_wheel").commanded) == want


def test_drive_trim_default_is_zero_on_the_twin(rig):
    assert "drive trim 0 (the default under --simulated" in rig.log_text()
    assert rig.bus.wait("info", lambda m: m.firmware_version != "").limits["drive_trim"] == "0"


ROVER_DRIVE_TRIM = 150  # protocol.hpp's: the real rover's default (rover-bot#29, docs/2026-12-09-drive-trim.md)


@pytest.mark.parametrize("conf", ["", "drive_trim = auto\n"])
def test_drive_trim_default_on_the_real_rover(rig_factory, conf):
    """Without --simulated a missing (or auto) drive_trim is the real rover's: make deploy never rewrites /etc/rover.conf,
    so a rover whose file leaves the key out gets it with the new roverd."""
    rig = rig_factory(conf=conf, simulated=False)
    assert f"drive trim {ROVER_DRIVE_TRIM} (the default on the real rover" in rig.log_text()
    info = rig.bus.wait("info", lambda m: m.firmware_version != "")
    assert info.limits["drive_trim"] == str(ROVER_DRIVE_TRIM) and not info.simulated


def test_drive_trim_in_the_settings_wins_on_the_real_rover(rig_factory):
    rig = rig_factory(conf="drive_trim = 0\n", simulated=False)
    assert "drive trim 0 (drive_trim in the settings)" in rig.log_text()


@pytest.mark.parametrize("role", [HUMAN, AGENT])
def test_own_trim_intents_are_not_trimmed(rig_factory, role):
    """rover-bot#29: the trims never stack. drive_trim applies to every controller's Intents (a person's console, an agent's
    open-loop drive) except one that carries own_trim = 1, which trims the wheels itself (roverslam's explorer): its mix goes
    to the firmware untouched. own_trim 0 or absent is trimmed."""
    trim = ROVER_DRIVE_TRIM
    rig = rig_factory(conf=f"drive_trim = {trim}\n")
    bus, fake = rig.bus, rig.fake
    bus.wait("info", lambda m: m.firmware_version != "")
    bus.take_and_wait("ctl", role)
    for lin, ang in [(0.6, 0.0), (0.6, 0.048), (-0.5, 0.0), (0.0, 0.45), (0.3, -0.2)]:
        for own, want in [(1.0, expected_wheels(lin, ang, 150)), (None, trimmed(expected_wheels(lin, ang, 150), trim)),
                          (0.0, trimmed(expected_wheels(lin, ang, 150), trim))]:
            t = time.monotonic()
            if own is None:
                bus.intent("ctl", linear=lin, angular=ang, pan=0.0)
            else:
                bus.intent("ctl", linear=lin, angular=ang, pan=0.0, own_trim=own)
            (v,) = fake.wait_received("V", since=t)
            left, right, _ = (int(x) for x in v.split()[1:])
            assert (left, right) == want, (lin, ang, own)


def test_bad_drive_trim_refuses_to_start(tmp_path):
    conf = tmp_path / "bad.conf"
    for bad in ("301", "-301", "1.5", "x"):
        conf.write_text(f"drive_trim = {bad}\n")
        out = subprocess.run([str(ROVERD_BIN), "--serial", "x"], capture_output=True, text=True,
                             env=dict(os.environ, ROVER_CONF=str(conf)))
        assert out.returncode == 1 and "bad setting" in out.stderr, bad


def test_mixing_uses_hello_pwm_max(rig_factory):
    rig = rig_factory(fake={"pwm_max": 120})
    bus, fake = rig.bus, rig.fake
    bus.wait("info", lambda m: m.firmware_version != "")
    bus.take_and_wait("console")
    cases = [(1, 0), (0, 1), (0, -1), (0.5, 0.25), (1, 1), (0.75, 0.5), (-0.5, 0.75),
             (2, 0), (0, -3), (0.25, -0.125), (-1, -1), (0.3, 0.3)]
    t = time.monotonic()
    for lin, ang in cases:
        bus.intent("console", linear=lin, angular=ang)
        time.sleep(0.03)
    fake.wait_received("V", count=len(cases), since=t)
    got = [(l, r) for l, r, _ in drives(fake, t)]
    want = [expected_wheels(lin, ang, 120) for lin, ang in cases]
    assert got == want
    # Spot checks of the convention: positive angular turns left (right wheel faster).
    assert got[1] == (-120, 120)
    assert got[3] == (30, 90)
    assert got[5] == (24, 120)  # (30, 150) scaled together
    # Absent channels are zero.
    t = time.monotonic()
    bus.intent("console", angular=0.5)
    fake.wait_received("V", since=t)
    assert drives(fake, t)[0][:2] == (-60, 60)


def test_pan_only_on_change(rig):
    bus, fake = rig.bus, rig.fake
    bus.take_and_wait("console")
    t = time.monotonic()
    seq: list[dict[str, float]] = [dict(pan=0), dict(pan=0), dict(pan=10), dict(), dict(pan=10.4), dict(pan=250),
           dict(linear=0.1), dict(pan=-250), dict(pan=-20)]
    for ch in seq:
        bus.intent("console", **ch)
        time.sleep(0.04)
    fake.wait_received("V", count=len(seq), since=t)
    time.sleep(0.2)
    assert fake.received("P", t) == ["P 0", "P 10", "P 90", "P -90", "P -20"]
    s = bus.wait("state", since=time.monotonic())
    assert actuator(s, "pan").commanded == -20 and actuator(s, "pan").applied == -20
    # Each P follows the V of the same Intent.
    order = [p.split()[0] for p in fake.received(None, t) if p[0] in "VP"]
    assert order[:2] == ["V", "P"]


def test_stop_forgets_the_pan_target(rig):
    bus, fake = rig.bus, rig.fake
    bus.take_and_wait("console")
    t = time.monotonic()
    bus.intent("console", pan=30)
    fake.wait_received("P", since=t)
    bus.stop("console", "STOP button")
    fake.wait_received("S", since=t)
    s = bus.wait("state", since=time.monotonic())
    assert actuator(s, "pan").commanded == actuator(s, "pan").applied
    bus.take_and_wait("console")
    t2 = time.monotonic()
    bus.intent("console", pan=30)
    assert fake.wait_received("P", since=t2) == ["P 30"], "the same angle is sent again after a stop"


def test_stop_latches_until_retake(rig):
    bus, fake = rig.bus, rig.fake
    bus.take_and_wait("console")
    for _ in range(5):
        bus.intent("console", linear=0.5)
        time.sleep(0.05)
    t = time.monotonic()
    for _ in range(3):  # a Stop is sent 3 times 50 ms apart
        bus.stop("watchdog", "operator pressed stop")
        time.sleep(0.05)
    fake.wait_received("S", since=t)
    s_time = fake.received_timed("S", t)[0][0]
    assert s_time - t < 0.2
    ev = bus.wait_event("STOP", since=t)
    assert ev.text == "watchdog: operator pressed stop"
    time.sleep(0.2)
    assert len(bus.events("STOP", since=t)) == 1
    cs = bus.wait("control/state", lambda m: m.stopped, since=t)
    assert cs.holder_id == "console"
    t2 = time.monotonic()
    for _ in range(20):
        bus.intent("console", linear=0.5)
        time.sleep(0.05)
    assert fake.received("V", t2) == []
    t3 = time.monotonic()
    bus.take("console")
    bus.wait("control/state", lambda m: not m.stopped and m.holder_id == "console", since=t3)
    bus.intent("console", linear=0.5)
    fake.wait_received("V", since=t3)


# ---- HOME ----

def serial_since(fake, t: float) -> list[str]:
    return [p for p in fake.received(None, t) if p[0] in "VPS"]


def test_home_from_holder(rig):
    bus, fake = rig.bus, rig.fake
    assert bus.wait("state", lambda m: m.mode == "IDLE").at_home, "stopped and centred is home"
    bus.take_and_wait("console")
    t0 = time.monotonic()
    for _ in range(6):
        bus.intent("console", linear=0.5, pan=50)
        time.sleep(0.05)
    bus.wait("state", lambda m: m.mode == "MOVING" and actuator(m, "pan").applied == 50 and not m.at_home,
             since=t0)
    t = time.monotonic()
    bus.home("console")
    fake.wait_received("P", since=t)
    assert serial_since(fake, t)[:2] == ["S", "P 0"]
    homed = bus.wait_event("HOMED", since=t)
    codes = [e.code for e in bus.events(since=t) if e.code.startswith("HOME")]
    assert codes == ["HOME", "HOMED"], codes
    assert bus.events("HOME", since=t)[0].severity == pb.SEVERITY_INFO and homed.severity == pb.SEVERITY_INFO
    s = bus.wait("state", lambda m: m.at_home, since=t)
    assert actuator(s, "left_wheel").applied == 0 and actuator(s, "pan").applied == 0
    assert actuator(s, "pan").commanded == 0
    # Home is a heartbeat: the lease outlives three seconds without an Intent after it.
    for _ in range(2):
        time.sleep(1.5)
        bus.home("console")
    time.sleep(1.0)
    assert not bus.events("CONTROL_EXPIRED", since=t)
    # Once home, the holder's Intents are relayed again.
    t2 = time.monotonic()
    bus.intent("console", linear=0.25, pan=0)
    fake.wait_received("V", since=t2)
    assert fake.received("P", since=t2) == [], "home pan already sent"


def test_home_denied(rig):
    bus, fake = rig.bus, rig.fake
    t = time.monotonic()
    bus.home("console")  # control is free
    ev = bus.wait_event("HOME_DENIED", since=t)
    assert ev.severity == pb.SEVERITY_WARNING and "console" in ev.text
    bus.take_and_wait("console")
    t = time.monotonic()
    bus.home("stranger")
    ev = bus.wait_event("HOME_DENIED", since=t)
    assert "stranger" in ev.text and "control" in ev.text
    bus.stop("bystander")
    bus.wait("control/state", lambda m: m.stopped, since=t)
    fake.wait_received("S", since=t)
    time.sleep(0.1)
    t2 = time.monotonic()
    bus.home("console")
    ev = bus.wait_event("HOME_DENIED", since=t2)
    assert "stop" in ev.text
    time.sleep(0.3)
    assert serial_since(fake, t) == ["S"], "only the Stop's S reached the firmware"
    assert not bus.events("HOME", since=t)


def test_home_timeout_and_intents_while_homing(rig):
    bus, fake = rig.bus, rig.fake
    bus.take_and_wait("console")
    t0 = time.monotonic()
    bus.intent("console", pan=50)
    bus.wait("state", lambda m: actuator(m, "pan").applied == 50, since=t0)
    fake.hold_pan = True  # the pan never gets home
    t = time.monotonic()
    bus.home("console")
    fake.wait_received("P", since=t)
    for _ in range(40):  # 2 s of a stale stick and pan setpoint
        bus.intent("console", linear=0.5, pan=50)
        time.sleep(0.05)
    assert serial_since(fake, t) == ["S", "P 0"], "no Intent relayed while homing"
    assert bus.msgs("control/state")[-1].holder_id == "console", "Intents still count as heartbeats"
    ev = bus.wait_event("HOME_TIMEOUT", since=t, timeout=3)
    when = next(r.mono for r in bus.got("event", t) if r.msg.code == "HOME_TIMEOUT") - t
    assert 2.9 < when < 3.5, when
    assert ev.severity == pb.SEVERITY_WARNING and "pan 50" in ev.text
    assert not bus.events("HOMED", since=t)
    assert not bus.wait("state", since=time.monotonic()).at_home
    t2 = time.monotonic()
    bus.intent("console", linear=0.5, pan=50)
    fake.wait_received("V", since=t2)
    fake.wait_received("P", since=t2)   # (the pan setpoint follows the drive command's: not there yet when V is, on a loaded machine)
    assert fake.received("P", since=t2) == ["P 50"]
    fake.hold_pan = False


def test_home_option(rig_factory):
    rig = rig_factory(args=["--home", "pan=-30"])
    bus, fake = rig.bus, rig.fake
    assert not bus.wait("state", lambda m: m.mode == "IDLE").at_home, "pan 0 is not home at -30"
    assert "home pan -30" in rig.log_text()
    bus.take_and_wait("console")
    t = time.monotonic()
    bus.home("console")
    bus.wait_event("HOMED", since=t)
    assert serial_since(fake, t)[:2] == ["S", "P -30"]
    s = bus.wait("state", lambda m: m.at_home, since=t)
    assert actuator(s, "pan").applied == -30


def test_lease_expiry(rig):
    bus, fake = rig.bus, rig.fake
    bus.take_and_wait("console")
    for _ in range(10):
        bus.intent("console", linear=0.2)
        time.sleep(0.05)
    last = time.monotonic()
    ev = bus.wait_event("CONTROL_EXPIRED", since=last, timeout=5)
    assert "console" in ev.text
    # (the event is published as the lease lapses and the stop line goes to the serial port a moment later; on a loaded machine the test
    # looked before it arrived. Its arrival time, not the time of looking, is what the bound below is on.)
    fake.wait_received("S", since=last, timeout=5)
    s_at = fake.received_timed("S", last)[0][0] - last
    assert 2.9 < s_at < 3.4, s_at
    cs = bus.wait("control/state", lambda m: m.holder_id == "", since=last)
    assert not cs.stopped
    # The expired holder's intents are now dropped.
    t = time.monotonic()
    bus.intent("console", linear=0.2)
    time.sleep(0.3)
    assert fake.received("V", t) == []


def test_bad_lines_ignored(rig):
    bus, fake = rig.bus, rig.fake
    bus.wait("state", lambda m: m.mode == "IDLE")
    fake.silent = True
    time.sleep(0.1)
    t = time.monotonic()
    good = frame("T 777000 11000 321 0 0 45 0 100 0")
    bad = bytearray(frame("T 777050 11000 123 0 0 45 0 100 0"))
    bad[-3:-1] = b"00"
    fake.send_raw(bytes(bad))
    fake.send_raw(b"\x00\xffnoise*ZZ\n$T 1 2*\n")
    fake.send_raw(b"x" * 400 + b"\n")
    fake.send_raw(good[:9])
    time.sleep(0.05)
    fake.send_raw(good[9:])
    s = bus.wait("state", lambda m: sensor(m, "range").value == 321, since=t)
    assert actuator(s, "pan").applied == 45
    time.sleep(0.2)
    assert not any(sensor(m, "range").value == 123 for m in bus.msgs("state", t))
    ev = bus.wait_event("SERIAL_BAD_LINE", since=t, timeout=6)
    assert "bad line" in ev.text
    fake.silent = False
    assert fake.rx_bad == [], "everything roverd sent had a valid checksum"


def test_flag_rising_edge_one_event(rig):
    bus, fake = rig.bus, rig.fake
    bus.wait("state", lambda m: m.mode == "IDLE")
    t = time.monotonic()
    fake.extra_flags = BAD_LINE | MOVING
    time.sleep(1.0)
    fake.extra_flags = 0
    time.sleep(0.3)
    bad = bus.events("BAD_LINE", since=t)
    assert len(bad) == 1 and bad[0].severity == pb.SEVERITY_WARNING
    assert bus.events("MOVING", since=t) == []
    fake.extra_flags = BAD_LINE
    bus.wait("event", lambda e: e.code == "BAD_LINE", since=time.monotonic())
    assert len(bus.events("BAD_LINE", since=t)) == 2
    fake.extra_flags = 0


def test_ready_once_a_subscriber_is_listening(rig):
    ev = rig.bus.wait_event("READY", timeout=3)
    assert ev.severity == pb.SEVERITY_INFO and ev.text.startswith("roverd ")
    time.sleep(0.5)
    assert len(rig.bus.events("READY")) == 1


def test_shutdown_event_on_sigterm(rig):
    rig.bus.wait_event("READY", timeout=3)
    t = time.monotonic()
    rig.proc.send_signal(signal.SIGTERM)
    ev = rig.bus.wait_event("SHUTDOWN", since=t, timeout=5)
    assert ev.severity == pb.SEVERITY_WARNING and "stopping" in ev.text
    assert rig.proc.wait(10) == 0
    assert rig.fake.received("S", since=t), "motors stopped before the bus is told"


def test_firmware_error_event(rig):
    t = time.monotonic()
    rig.fake.send_line("E 7 pan out of range")
    ev = rig.bus.wait_event("FIRMWARE_ERROR", since=t)
    assert ev.text == "7 pan out of range"


def _host_clock_synced() -> bool:
    """What robo::bus::clock_synced() answers here (robo-control core/include/robo/bus_env.hpp): the
    kernel's NTP flag (adjtimex, read only: what chrony and timesyncd keep), else timesyncd's marker."""
    try:
        import ctypes
        rc = ctypes.CDLL(None).adjtimex(ctypes.create_string_buffer(512))
    except (OSError, AttributeError):
        rc = -1
    return rc != 5 if rc >= 0 else os.path.exists("/run/systemd/timesync/synchronized")


def _wall_minus_mono_ns() -> int:
    """time.time_ns() - time.monotonic_ns(), from the most tightly bracketed of many readings: a thread
    switch inside one bracket skews that reading only."""
    best = (2**63, 0)
    for _ in range(200):
        a = time.monotonic_ns()
        w = time.time_ns()
        b = time.monotonic_ns()
        best = min(best, (b - a, w - (a + b) // 2))
    return best[1]


def test_source_time(rig_factory):
    """A State's source time is when the firmware stamped its T line, on the host clock: millis()
    unwrapped across its 32-bit wrap and started over when the firmware reboots. Each State is held to
    the fake firmware's own record of when it stamped that line, so how late a loaded machine delivers
    lines and States changes how many there are, never whether the times are right."""
    wrap = 2**32
    rig = rig_factory(fake={"millis_start": 1_000_000})  # boot 0: up a while when roverd starts
    bus, fake = rig.bus, rig.fake

    def fw_ms(m) -> int:  # the line's millis(), unwrapped by roverd (sim_time_ns, as --simulated)
        return m.header.sim_time_ns // 1_000_000

    def wait_fw(lo: int, hi: int) -> None:
        bus.wait("state", lambda m: m.mode != "NO_LINK" and lo <= fw_ms(m) < hi, timeout=30)

    wait_fw(1_000_500, wrap)
    fake.reboot(millis_start=wrap - 1500)  # boot 1: millis() wraps 1.5 s in
    wait_fw(wrap + 1000, 2 * wrap)
    fake.reboot()  # boot 2: millis() starts over
    wait_fw(1000, 1_000_000)
    off = _wall_minus_mono_ns()
    with fake.lock:
        stamped = dict(fake.t_stamped)

    rx = [r for r in bus.got("state") if r.msg.mode != "NO_LINK"]
    stamps = [r.msg.header.source_time_ns for r in rx]
    assert all(b > a for a, b in zip(stamps, stamps[1:])), "strictly increasing"
    errs: dict[int, list[tuple[int, float]]] = {}  # boot -> (millis, ms after the line was stamped)
    for r in rx:
        lag_ms = (r.wall_ns - r.msg.header.source_time_ns) / 1e6
        assert lag_ms > -2, f"a State's time is after it arrived: {lag_ms} ms"
        ms = fw_ms(r.msg)
        assert ms in stamped, f"millis() {ms} was never sent: unwrapped wrong ({sorted(errs)})"
        boot, mono_ns = stamped[ms]
        assert boot >= max(errs, default=0), f"a State of boot {boot} after boot {max(errs)}"
        errs.setdefault(boot, []).append((ms, (r.msg.header.source_time_ns - mono_ns - off) / 1e6))
    assert sorted(errs) == [0, 1, 2], sorted(errs)
    assert any(ms >= wrap for ms, _ in errs[1]), "boot 1 crossed the wrap"
    for boot, e in errs.items():
        first = e[0][0]
        # The offset (host - firmware) is the minimum over a 10 s window, so it follows the
        # least-delayed line: a time is never before the line was stamped, and within the window it
        # only gets closer. Consecutive States are as far apart as in firmware time less what the
        # estimate improved by: arrival jitter never widens a gap. Under 1 ms is millis() rounding.
        assert all(err > -2 for _, err in e), (boot, e)
        assert all(b < a + 1 for (_, a), (ms, b) in zip(e, e[1:]) if ms - first < 9000), (boot, e)
        assert e[-1][1] < 150, f"boot {boot}: {e[-1][1]:.1f} ms after the line was stamped"
    assert rx[-1].msg.header.synced is _host_clock_synced(), "Header.synced is this host's clock state"


def _restart_events(bus, since: float) -> list:
    return bus.events("FIRMWARE_RESTART", since)


def test_firmware_restart_is_announced(rig_factory):
    """The firmware's clock starting over is a restart of the controller: counted, announced once as
    FIRMWARE_RESTART with the cause its hello gave, shown in Info, and the pan it lost is sent again."""
    rig = rig_factory(fake={"version": "2.3.0-fake", "reset": "PWR", "mcusr": "01", "r2": "00",
                            "millis_start": 600_000})
    bus, fake = rig.bus, rig.fake
    info = bus.wait("info", lambda m: m.firmware_version == "2.3.0-fake")
    # The first boot is not a restart under roverd; its cause is in Info, and reset/mcusr/r2 are not "limits".
    assert info.limits["firmware_restarts"] == "0"
    assert info.limits["last_reset"] == "power-on"
    assert not {"reset", "mcusr", "r2"} & set(info.limits)
    time.sleep(0.3)
    assert not bus.events("FIRMWARE_RESTART")
    bus.take_and_wait("console")
    bus.intent("console", linear=0.0, angular=0.0, pan=30)
    fake.wait_received("P", count=1)
    t = time.monotonic()
    fake.reboot(reset="EXT", mcusr="00", r2="02")
    ev = bus.wait_event("FIRMWARE_RESTART", since=t)
    assert ev.severity == pb.SEVERITY_WARNING
    assert "external reset" in ev.text and "restart 1" in ev.text, ev.text
    # The pan the firmware forgot goes out again without waiting for an Intent; the hello was not asked for.
    assert fake.wait_received("P", count=1, since=t)[-1] == "P 30"
    assert not fake.received("?", since=t), "the boot hello came unasked"
    info = bus.wait("info", lambda m: m.limits.get("firmware_restarts") == "1", since=t)
    assert info.limits["last_reset"] == "external reset"
    # The 2 s of BOOT in T are no second event, and BOOT is not an event of its own.
    time.sleep(2.6)
    assert len(_restart_events(bus, t)) == 1
    assert not bus.events("BOOT", t) and not bus.events("FLAG_128", t)
    # A second restart counts a second time, with a different cause.
    t2 = time.monotonic()
    fake.reboot(reset="BOR", mcusr="04")
    ev = bus.wait_event("FIRMWARE_RESTART", since=t2)
    assert "brown-out" in ev.text and "restart 2" in ev.text, ev.text


def test_firmware_restart_without_hello_asks_for_it(rig_factory):
    """A restart whose hello was lost is still seen (the clock), roverd asks for the hello, and the
    event carries the cause once it comes. When it never comes the event says the cause is unknown."""
    rig = rig_factory(fake={"version": "2.3.0-fake", "reset": "PWR", "millis_start": 600_000})
    bus, fake = rig.bus, rig.fake
    bus.wait("info", lambda m: m.firmware_version == "2.3.0-fake")
    time.sleep(2.2)  # past the first boot's BOOT
    t = time.monotonic()
    fake.reboot(reset="WDT", mcusr="08", hello=False)
    ev = bus.wait_event("FIRMWARE_RESTART", since=t)
    assert fake.received("?", since=t), "roverd asked for the hello"
    assert "watchdog" in ev.text and "restart 1" in ev.text, ev.text
    # Never answered: the cause is unknown after the wait, not an empty or a stale one.
    fake.answer_hello = False
    time.sleep(2.2)
    t2 = time.monotonic()
    fake.reboot(reset="EXT", mcusr="02", hello=False)
    ev = bus.wait_event("FIRMWARE_RESTART", since=t2, timeout=4)
    assert "unknown" in ev.text and "restart 2" in ev.text, ev.text
    assert len(_restart_events(bus, t2)) == 1


def test_firmware_restart_old_firmware_by_clock(rig_factory):
    """Firmware 2.2.0 has no reset fields and no BOOT flag: the clock alone finds the restart, and the
    cause is said to be unknown."""
    rig = rig_factory(fake={"version": "2.2.0-fake", "rail": 4900, "rail_cal": 1, "millis_start": 600_000})
    bus, fake = rig.bus, rig.fake
    info = bus.wait("info", lambda m: m.firmware_version == "2.2.0-fake")
    assert "last_reset" not in info.limits and info.limits["firmware_restarts"] == "0"
    t = time.monotonic()
    fake.reboot()
    ev = bus.wait_event("FIRMWARE_RESTART", since=t)
    assert "unknown" in ev.text and "restart 1" in ev.text, ev.text
    assert len(_restart_events(bus, t)) == 1


def test_serial_reopen(rig):
    bus, fake = rig.bus, rig.fake
    bus.wait("state", lambda m: m.mode == "IDLE")
    t = time.monotonic()
    fake.replace_pty()
    bus.wait_event("SERIAL_LOST", since=t, timeout=3)
    bus.wait_event("SERIAL_OPEN", since=t, timeout=3)
    fake.wait_received("?", since=t)
    bus.wait("state", lambda m: m.mode == "IDLE", since=time.monotonic(), timeout=3)


def test_shutdown_sends_stop(rig_factory):
    rig = rig_factory()
    t = time.monotonic()
    rig.proc.send_signal(signal.SIGTERM)
    assert rig.proc.wait(5) == 0
    rig.fake.wait_received("S", since=t)


# ---- did anything that could have moved the rover get through? (State.adapter_instance, motion_commands) ----

def commands(bus) -> int:
    """State.motion_commands from a State sent after everything already sent was handled."""
    time.sleep(0.2)
    return bus.wait("state", since=time.monotonic()).motion_commands


def test_a_restart_is_a_new_instance(tmp_path):
    seen = []
    for name in ("first", "second"):  # roverd stopped and started again
        rig = start_roverd(tmp_path, name=name)
        try:
            seen.append(rig.bus.wait("state"))
        finally:
            stop_roverd(rig)
    first, second = seen
    assert first.adapter_instance and second.adapter_instance
    assert first.adapter_instance != second.adapter_instance
    assert first.motion_commands == second.motion_commands == 1, "nothing relayed yet, and 0 would mean: does not say"


def test_every_command_to_the_board_counts_and_no_refused_one(rig_factory):
    rig = rig_factory(fake={"version": "2.3.0-fake", "reset": "PWR", "millis_start": 600_000})
    bus, fake = rig.bus, rig.fake
    bus.wait("info", lambda m: m.firmware_version == "2.3.0-fake")
    instance = bus.wait("state").adapter_instance
    assert fake.received("?") and commands(bus) == 1, "the question for the hello is no command"

    def step(n: int, what: str, do) -> None:
        before = commands(bus)
        do()
        assert commands(bus) == before + n, what

    # Control is free: nothing gets through.
    step(0, "an Intent without control", lambda: bus.intent("stranger", linear=1.0))
    step(0, "a Home without control", lambda: bus.home("stranger"))
    step(0, "a take", lambda: bus.take_and_wait("agent", AGENT))
    # Each kind that gets through, and whoever sends it.
    step(1, "a drive", lambda: bus.intent("agent", linear=0.2))
    step(1, "a drive of zeros", lambda: bus.intent("agent", linear=0.0))
    step(2, "a pan is a V and a P", lambda: bus.intent("agent", pan=30))
    step(1, "the pan it has already", lambda: bus.intent("agent", pan=30))
    step(0, "another's Intent", lambda: bus.intent("stranger", linear=1.0))
    step(1, "a take-over stops the rover", lambda: bus.take_and_wait("console"))
    step(0, "a denied take", lambda: bus.take("agent", AGENT))
    step(1, "a second sender, with a number of its own", lambda: bus.intent("console", seq=2, linear=0.0))
    step(2, "HOME is an S and a P", lambda: bus.home("console"))
    bus.wait_event("HOMED")
    step(1, "a Stop", lambda: bus.stop("bystander"))
    step(0, "an Intent under a latched stop", lambda: bus.intent("console", linear=0.5))
    step(0, "a Home under a latched stop", lambda: bus.home("console"))
    bus.take_and_wait("console")
    step(1, "a release", lambda: bus.release("console"))
    bus.take_and_wait("console")
    bus.intent("console", pan=20)
    t = time.monotonic()
    before = commands(bus)
    bus.wait_event("CONTROL_EXPIRED", since=t, timeout=5)
    assert commands(bus) == before + 1, "the deadman's stop"
    # ... and what roverd sends of itself: the pan again, after the controller restarted.
    bus.take_and_wait("console")
    bus.intent("console", pan=20)
    step(1, "the pan sent again", lambda: (fake.reboot(reset="EXT", mcusr="02"), bus.wait_event("FIRMWARE_RESTART")))

    assert commands(bus) == 1 + len([p for p in fake.received() if p[0] in "VPS"])
    assert {s.adapter_instance for s in bus.msgs("state")} == {instance}


def test_a_dropped_intent_while_homing_does_not_count(rig):
    bus, fake = rig.bus, rig.fake
    bus.take_and_wait("console")
    bus.intent("console", pan=50)
    bus.wait("state", lambda m: actuator(m, "pan").applied == 50)
    fake.hold_pan = True  # the pan never gets home
    bus.home("console")
    before = commands(bus)
    bus.intent("console", linear=0.5)
    assert commands(bus) == before
    fake.hold_pan = False


# ---- where the adapter is ----

def test_info_says_which_host_and_endpoints(rig):
    info = rig.bus.wait("info")
    assert info.hostname == socket.gethostname()
    assert list(info.endpoints) == [rig.endpoint]          # a concrete listen endpoint is reported as is


def _port_in_use(port: int) -> bool:
    with socket.socket(socket.AF_INET6, socket.SOCK_STREAM) as s:
        s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)   # as Zenoh does: TIME_WAIT is not "in use"
        try:
            s.bind(("::", port))
        except OSError:
            return True
    return False


def test_default_port_then_fallback_when_taken(tmp_path):
    """Without ROBO_ZENOH_LISTEN roverd listens on every interface on 7447; a second roverd on the same
    machine warns and listens on a free port instead. The only test that binds the fixed port."""
    if _port_in_use(7447):
        pytest.skip("port 7447 is in use on this machine")
    first = start_roverd(tmp_path, port=7447, listen=False, name="first")
    second = None
    try:
        info = first.bus.wait("info")
        assert info.endpoints and all(e.endswith(":7447") for e in info.endpoints), list(info.endpoints)
        assert "listening on tcp/[::]:7447" in first.log_text()

        ns = "t" + uuid.uuid4().hex[:12]
        fake = FakeFirmware(tmp_path / "second-tty")
        env = dict(os.environ, ROBO_NS=ns, ROBO_ZENOH_MODE="peer", ROBO_ZENOH_SCOUTING="0")
        env.pop("ROBO_ZENOH_LISTEN", None)
        env.pop("ROBO_ZENOH_CONNECT", None)
        log = tmp_path / "second.log"
        with open(log, "wb") as fh:
            proc = subprocess.Popen([str(ROVERD_BIN), "--serial", str(tmp_path / "second-tty")], env=env,
                                    stdout=subprocess.DEVNULL, stderr=fh)
        try:
            deadline = time.monotonic() + 10
            m = None
            while time.monotonic() < deadline and m is None:
                assert proc.poll() is None, log.read_text()
                m = re.search(r"listening on tcp/\[::\]:(\d+)", log.read_text())
                time.sleep(0.05)
            assert m, log.read_text()
            port = int(m.group(1))
            text = log.read_text()
            assert port != 7447 and "cannot listen on tcp/[::]:7447" in text, text
            bus = Bus(f"tcp/127.0.0.1:{port}", ns)
            try:
                info2 = bus.wait("info", timeout=5)
                assert info2.endpoints and all(e.endswith(f":{port}") for e in info2.endpoints)
            finally:
                bus.close()
            assert proc.poll() is None
            proc.send_signal(signal.SIGTERM)
            assert proc.wait(10) == 0
        finally:
            if proc.poll() is None:
                proc.kill()
                proc.wait()
            fake.close()
    finally:
        assert stop_roverd(first) == 0
