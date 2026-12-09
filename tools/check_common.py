"""What the on-hardware checks (`hw_check.py`, `drive_check.py`) share: the recorder of what the rover
publishes, the controller with its 20 Hz intent stream, and the helpers that read a State.

Needs robo-control on PYTHONPATH (its root and build/gen/py); the Makefile sets it.
"""
from __future__ import annotations

import argparse
import math
import threading
import time
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Callable

import robo_v1_pb2 as pb
from robo import bus as busmod
from robo.controller import Controller, RobotDescription

REPO = Path(__file__).resolve().parent.parent
PAN_LIMIT = 60.0
PAN_RATE = 62.5  # deg/s, the firmware's


class Abort(Exception):
    pass


def ms(ns: float) -> float:
    return ns / 1e6


@dataclass
class Rx:
    t_ns: int  # local receive time (UTC ns)
    msg: Any


class Recorder:
    """Everything the rover publishes, with local receive times. Bus callbacks land here. A subclass's
    on_state sets `unsafe` (a reason) to make the check abort; it runs under the lock."""

    def __init__(self) -> None:
        self.lock = threading.Lock()
        self.states: list[Rx] = []
        self.events: list[Rx] = []
        self.controls: list[Rx] = []
        self.info: Rx | None = None
        self.unsafe: str | None = None

    def on_state(self, msg: Any, rx: Rx) -> None:
        pass

    def on_message(self, key: str, msg: Any) -> None:
        topic = busmod.topic_of(key)[1]
        rx = Rx(time.time_ns(), msg)
        with self.lock:
            if topic == "state":
                self.states.append(rx)
                self.on_state(msg, rx)
            elif topic == "event":
                self.events.append(rx)
            elif topic == "control/state":
                self.controls.append(rx)
            elif topic == "info":
                self.info = rx

    def state(self) -> Rx | None:
        with self.lock:
            return self.states[-1] if self.states else None

    def control(self) -> Any:
        with self.lock:
            return self.controls[-1].msg if self.controls else None

    def states_since(self, t_ns: int) -> list[Rx]:
        with self.lock:
            return [r for r in self.states if r.t_ns >= t_ns]

    def events_since(self, t_ns: int) -> list[Rx]:
        with self.lock:
            return [r for r in self.events if r.t_ns >= t_ns]

    def wait(self, pred: Callable[[], Any], timeout: float, what: str) -> Any:
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            self.check_safe()
            v = pred()
            if v:
                return v
            time.sleep(0.01)
        raise TimeoutError(f"timed out after {timeout:.1f} s waiting for {what}")

    def wait_event(self, code: str, since: int, timeout: float) -> Rx:
        def find() -> Rx | None:
            return next((r for r in self.events_since(since) if r.msg.code == code), None)
        return self.wait(find, timeout, f"event {code}")

    def check_safe(self) -> None:
        if self.unsafe is not None:
            raise Abort(self.unsafe)


def trimmed(wheels: tuple[int, int], drive_trim: int) -> tuple[int, int]:
    """roverd's trim (pi/roverd/src/protocol.cpp), which every Intent of these checks gets (rover-bot#29): positive slows the
    left wheel, negative the right, by |drive_trim| / 1000, rounded to nearest; a nonzero wheel stays nonzero."""
    t = max(-300, min(300, drive_trim))

    def slow(v: int) -> int:
        return 0 if v == 0 else int(math.copysign(max(1, (abs(v) * (1000 - abs(t)) * 2 + 1000) // 2000), v))

    left, right = wheels
    return (slow(left), right) if t > 0 else (left, slow(right)) if t < 0 else (left, right)


def info_drive_trim(info: pb.Info | None) -> int:
    """roverd's drive_trim as its Info reports it in limits (0 when it does not)."""
    return int(dict(info.limits).get("drive_trim", "0")) if info is not None else 0


def actuator(s: pb.State, name: str) -> Any:
    return next((a for a in s.actuators if a.name == name), None)


def sensor(s: pb.State, name: str) -> Any:
    return next((x for x in s.sensors if x.name == name), None)


def pan_of(s: pb.State) -> float:
    a = actuator(s, "pan")
    return a.applied if a else float("nan")


def ev_str(r: Rx) -> str:
    return f"{r.msg.code}: {r.msg.text}"


@dataclass
class Result:
    num: int
    name: str
    status: str = "FAIL"
    evidence: list[str] = field(default_factory=list)
    data: dict[str, Any] = field(default_factory=dict)

    def note(self, line: str) -> None:
        self.evidence.append(line)
        print(f"    {line}", flush=True)


class ControllerCheck:
    """An agent controller on the bus whose Intents go out at 20 Hz while ticking, and the helpers
    every check uses: a fresh State, take, release, a pan move."""

    def __init__(self, args: argparse.Namespace, label: str, rec: Recorder) -> None:
        self.args = args
        self.desc = RobotDescription.load(REPO / "robo" / "robot.json")
        self.rec = rec
        self.bus = busmod.Bus()
        self.bus.subscribe(busmod.robot_key(self.desc.id, "**"), self.rec.on_message)
        self.ctl = Controller(self.bus, self.desc, role=pb.ROLE_AGENT, label=label)
        self.results: list[Result] = []
        self._ticking = threading.Event()
        self._quit = threading.Event()
        self._ticker = threading.Thread(target=self._tick_loop, name="intent", daemon=True)
        self._ticker.start()

    # -- the controller's 20 Hz intent stream -------------------------------------------------------
    def _tick_loop(self) -> None:
        period = 1.0 / 20
        nxt = time.monotonic()
        while not self._quit.is_set():
            if self.rec.unsafe is not None:
                self._zero_motion()
            if self._ticking.is_set():
                self.ctl.tick()
            nxt += period
            time.sleep(max(0.0, nxt - time.monotonic()))

    def _zero_motion(self) -> None:
        self.ctl.set_motion_engaged(False)
        for c in self.desc.motion_channels:
            self.ctl.set_motion(c.name, 0.0)

    def result(self, num: int, name: str) -> Result:
        print(f"\n[{num}] {name}", flush=True)
        r = Result(num, name)
        self.results.append(r)
        return r

    # -- helpers ------------------------------------------------------------------------------------
    def fresh_state(self) -> pb.State:
        rx = self.rec.wait(lambda: (s := self.rec.state()) and time.time_ns() - s.t_ns < 500e6 and s,
                           3, "a fresh State")
        return rx.msg

    def take(self) -> None:
        c = self.rec.control()
        if c and c.holder_id and c.holder_id != self.ctl.id and c.holder_role == pb.ROLE_HUMAN:
            raise Abort(f"a human holds control ({c.holder_label}); not taking it")
        self.ctl.take()
        self._ticking.set()
        self.rec.wait(lambda: (c := self.rec.control()) and c.holder_id == self.ctl.id and not c.stopped,
                      3, "ControlState naming this controller as holder")

    def release(self) -> None:
        self._zero_motion()
        self.ctl.release()
        self._ticking.clear()
        self.rec.wait(lambda: (c := self.rec.control()) and not c.holder_id, 3, "ControlState with no holder")

    def move_pan(self, target: float, timeout: float = 4.0) -> tuple[float, float]:
        """Pan to target; returns (seconds from leaving the start to arriving, by State source times;
        seconds from the command to arrival, by this clock)."""
        if abs(target) > PAN_LIMIT:
            raise ValueError(f"pan {target} beyond +-{PAN_LIMIT}")
        start = pan_of(self.fresh_state())
        t_cmd = time.time_ns()
        self.ctl.set_position("pan", target)
        arrived = self.rec.wait(
            lambda: next((r for r in self.rec.states_since(t_cmd) if abs(pan_of(r.msg) - target) < 0.5), None),
            timeout + abs(target - start) / PAN_RATE, f"pan at {target}")
        states = self.rec.states_since(t_cmd)
        left = next((r for r in states if abs(pan_of(r.msg) - start) >= 0.5), arrived)
        # The last State still at the start bounds the departure from below.
        before = [r for r in states if r.t_ns < left.t_ns and abs(pan_of(r.msg) - start) < 0.5]
        t0 = before[-1].msg.header.source_time_ns if before else left.msg.header.source_time_ns
        return ((arrived.msg.header.source_time_ns - t0) / 1e9, (arrived.t_ns - t_cmd) / 1e9)

    def home_and_release(self) -> None:
        """Take (clears a latched stop), HOME, wait for HOMED (or at_home), release."""
        print("\n[-] HOME and release", flush=True)
        t0 = time.time_ns()
        self.take()
        if self.ctl.home():
            try:
                self.rec.wait_event("HOMED", t0, 4)
            except TimeoutError:
                pass
        s = self.rec.wait(lambda: next((x for x in self.rec.states_since(t0) if x.msg.at_home), None),
                          4, "at_home").msg
        self.release()
        c = self.rec.control()
        print(f"    pan {pan_of(s):g}, at_home {s.at_home}; then released: ControlState holder {c.holder_id!r}",
              flush=True)
