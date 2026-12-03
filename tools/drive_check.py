#!/usr/bin/env python3
"""The powered drive check of the real rover (`make drive-check`): the counterpart of `make hw-check`.
The drive motors must be POWERED, the rover's wheels OFF THE GROUND, and a person watching them.

Talks to roverd on the default bus namespace as an agent controller, takes control, sweeps the head
(0, -60, +60, 0) and drives each of forward, reverse, spin left and spin right for --seconds at
--level, with --pause between. For each move it reads the States of that window and compares the
wheel PWM the firmware applied with the PWM the adapter's mix gives for the command
(left = (linear - angular) * pwm_max, right = (linear + angular) * pwm_max, scaled down together
when either exceeds pwm_max). It ends with HOME and a release.

It cannot see the wheels. Its verdict is about the command path and what the firmware applied; which
way each wheel turned, and whether the head swept the full range (the firmware has no pan feedback),
the person watching confirms.

Safety: it sends nothing unless --wheels-up is given. It also sends nothing when a human or anyone
holds control, the firmware reports NO_LINK or LOW_PACK, or the pack is outside 10.5..12.9 V. It aborts
(motion zero, Stop, release) the moment a State reports LOW_PACK or NO_LINK, or a wheel applied while
zero was commanded.

Needs robo-control on PYTHONPATH (its root and build/gen/py); the Makefile sets it.
"""
from __future__ import annotations

import argparse
import json
import math
import statistics
import sys
import time
from pathlib import Path
from typing import Any

import robo_v1_pb2 as pb
from check_common import (PAN_LIMIT, REPO, Abort, ControllerCheck, Recorder, Rx, actuator, ev_str, sensor)
from robo import bus as busmod

LOW_PACK_V = 10.5
MAX_PACK_V = 12.9
LABEL = "drive check (agent)"
TOL = 1.0
# After motion is zeroed the firmware may still show the last command for a State or two (the Intent
# reaches roverd within 50 ms, the firmware's own timeout is 300 ms).
ZERO_GRACE_S = 0.7

# (name, linear, angular, what the watcher should see; signs of the level)
MOVES = [
    ("forward", 1, 0, "both wheels roll forward (the top of each wheel moves toward the front)"),
    ("reverse", -1, 0, "both wheels roll backward (the top of each wheel moves toward the back)"),
    ("spin left", 0, 1, "the left wheel rolls backward and the right wheel forward (the rover would turn "
                        "counter-clockwise seen from above)"),
    ("spin right", 0, -1, "the left wheel rolls forward and the right wheel backward (the rover would turn "
                          "clockwise seen from above)"),
]


def lround(x: float) -> int:
    return int(math.copysign(math.floor(abs(x) + 0.5), x))


def expected_wheels(linear: float, angular: float, pwm_max: int) -> tuple[int, int]:
    """roverd's mix (pi/roverd/src/protocol.cpp)."""
    lin = max(-1.0, min(1.0, linear))
    ang = max(-1.0, min(1.0, angular))
    left, right = (lin - ang) * pwm_max, (lin + ang) * pwm_max
    m = max(abs(left), abs(right))
    if m > pwm_max:
        left, right = left * pwm_max / m, right * pwm_max / m
    return lround(left), lround(right)


def refusal_codes(events: list[str]) -> set[int]:
    """The firmware's error codes in FIRMWARE_ERROR events ('3 blocked', '4 low pack')."""
    out: set[int] = set()
    for e in events:
        code, _, rest = e.partition(": ")
        if code == "FIRMWARE_ERROR" and rest.split(" ")[0].isdigit():
            out.add(int(rest.split(" ")[0]))
    return out


def verdict(expected: tuple[int, int], applied: list[tuple[float, float]], flags: set[str],
            events: list[str]) -> str:
    """PASS: the applied PWM matched the expectation for both wheels at some point and nothing was
    refused. BLOCKED: the firmware refused forward motion inside the stop distance (flag BLOCKED or
    error 3); only a command that drives forward (left + right > 0) can be. SLOWED: a forward command
    the firmware scaled down for range (flag SLOWED), so the applied PWM is under the expectation.
    Anything else FAIL."""
    codes = refusal_codes(events)
    forward = expected[0] + expected[1] > 0
    if 4 in codes or "LOW_PACK" in flags:
        return "FAIL"
    if 3 in codes or "BLOCKED" in flags:
        return "BLOCKED" if forward else "FAIL"
    matched = any(abs(l - expected[0]) <= TOL and abs(r - expected[1]) <= TOL for l, r in applied)
    if matched:
        return "PASS"
    return "SLOWED" if forward and "SLOWED" in flags else "FAIL"


class DriveRecorder(Recorder):
    def __init__(self) -> None:
        super().__init__()
        self.zero_after: int | None = None  # from this local time on, no wheel may be applied
        self.watching = False  # set once the preconditions held; before that they are reported, not aborted

    def on_state(self, msg: Any, rx: Rx) -> None:
        if self.unsafe is not None or not self.watching:
            return
        if msg.mode in ("NO_LINK", "LOW_PACK") or "LOW_PACK" in msg.flags:
            self.unsafe = (f"{msg.mode}: flags {list(msg.flags)}, pack {msg.pack_v:.2f} V "
                           f"(the drive motors lost power or the link dropped)")
            return
        if self.zero_after is not None and rx.t_ns >= self.zero_after:
            l, r = actuator(msg, "left_wheel").applied, actuator(msg, "right_wheel").applied
            if l != 0 or r != 0:
                self.unsafe = f"a wheel is applied (left {l:g}, right {r:g}) while zero motion was commanded"


class DriveCheck(ControllerCheck):
    def __init__(self, args: argparse.Namespace) -> None:
        self.drec = DriveRecorder()
        super().__init__(args, LABEL, self.drec)
        robot = json.loads((REPO / "robo" / "robot.json").read_text())
        self.pwm_max = int(next(a for a in robot["actuators"] if a["name"] == "left_wheel")["max"])
        self.moves: list[dict[str, Any]] = []

    def _pwm(self, s: pb.State, name: str) -> tuple[float, float]:
        a = actuator(s, name)
        return a.commanded, a.applied

    # -- refusals: nothing has been sent ------------------------------------------------------------
    def preconditions(self) -> str | None:
        """None when the rover may be driven; else why not."""
        try:
            s = self.fresh_state()
            info = self.rec.wait(lambda: self.rec.info, 5, "Info").msg
            self.rec.wait(lambda: self.rec.control(), 3, "ControlState")
        except TimeoutError as e:
            return str(e)
        c = self.rec.control()
        print(f"precondition: mode {s.mode}, flags {list(s.flags)}, pack {s.pack_v:.2f} V, "
              f"range {getattr(sensor(s, 'range'), 'value', float('nan')):g} cm, "
              f"control holder {c.holder_label!r} ({c.holder_id or 'none'})")
        if bool(info.simulated) != self.args.simulated:
            return (f"Info.simulated is {bool(info.simulated)} but --simulated is {self.args.simulated}")
        limit = dict(info.limits).get("pwm_max")
        if limit is not None and int(limit) != self.pwm_max:
            return f"the firmware's pwm_max is {limit}, robo/robot.json says {self.pwm_max}"
        if c.holder_id:
            who = "a human" if c.holder_role == pb.ROLE_HUMAN else "another controller"
            return f"{who} holds control ({c.holder_label!r}, {c.holder_id}); not taking it"
        if s.mode in ("NO_LINK", "LOW_PACK") or "LOW_PACK" in s.flags:
            return (f"the rover reports {s.mode} (flags {list(s.flags)}): the drive motors are not powered or "
                    f"the link is down")
        if not LOW_PACK_V <= s.pack_v <= MAX_PACK_V:
            return f"pack {s.pack_v:.2f} V is outside {LOW_PACK_V}..{MAX_PACK_V} V"
        return None

    # -- the steps ----------------------------------------------------------------------------------
    def check_rest(self) -> None:
        r = self.result(1, "Info and the rest state")
        info = self.rec.info.msg  # type: ignore[union-attr]
        s = self.fresh_state()
        r.note(f"Info: adapter {info.adapter_version!r}, firmware {info.firmware_version!r}, "
               f"description_commit {info.description_commit!r}, limits {dict(info.limits)}")
        r.note(f"State: mode {s.mode}, flags {list(s.flags)}, pack {s.pack_v:.2f} V, wheels applied "
               f"{actuator(s, 'left_wheel').applied:g}/{actuator(s, 'right_wheel').applied:g}")
        r.note("watch for: both wheels at rest")
        r.status = "PASS" if (actuator(s, "left_wheel").applied == 0 and actuator(s, "right_wheel").applied == 0
                              and bool(info.description_commit)) else "FAIL"

    def check_take(self) -> None:
        r = self.result(2, "take control as an agent")
        t0 = time.time_ns()
        self.take()
        self.drec.zero_after = time.time_ns()
        time.sleep(0.2)  # a take disarms motion until a neutral Intent has gone out
        c = self.rec.control()
        ev = self.rec.wait_event("CONTROL_TAKEN", t0, 3)
        r.note(f"ControlState: holder {c.holder_id!r} role {c.holder_role} stopped {c.stopped}; Event {ev_str(ev)}")
        r.status = "PASS" if c.holder_id == self.ctl.id and c.holder_role == pb.ROLE_AGENT else "FAIL"

    def check_pan(self) -> None:
        r = self.result(len(self.results) + 1, f"pan sweep 0, -{PAN_LIMIT:g}, +{PAN_LIMIT:g}, 0")
        r.note(f"watch for: the head turns to the right to its full -{PAN_LIMIT:g} (it used to stop about 16 "
               f"degrees right of centre at a cable), then to the left to +{PAN_LIMIT:g}, then back to centre.")
        r.note("The firmware has no pan feedback: 'applied' is its own count, not a measurement. The watcher "
               "or the camera confirms the head reached each end.")
        ok = True
        for target in (0.0, -PAN_LIMIT, PAN_LIMIT, 0.0):
            self.move_pan(target)
            time.sleep(0.2)
            a = actuator(self.fresh_state(), "pan")
            r.note(f"pan -> {target:+g}: commanded {a.commanded:g}, applied {a.applied:g}")
            ok = ok and abs(a.applied - target) < 0.5 and abs(a.commanded - target) < 0.5
        r.status = "PASS" if ok else "FAIL"

    def drive(self, name: str, sl: int, sa: int, see: str) -> None:
        level = self.args.level
        linear, angular = sl * level, sa * level
        exp = expected_wheels(linear, angular, self.pwm_max)
        r = self.result(len(self.results) + 1,
                        f"{name} (linear {linear:+g}, angular {angular:+g}) for {self.args.seconds:g} s")
        r.note(f"expected PWM left/right {exp[0]:+d}/{exp[1]:+d}")
        r.note(f"watch for: {see}")
        before = self.rec.states_since(time.time_ns() - 500_000_000)
        pack_before = statistics.mean(x.msg.pack_v for x in before) if before else self.fresh_state().pack_v
        self.drec.zero_after = None
        self.ctl.set_motion("linear", linear)
        self.ctl.set_motion("angular", angular)
        t0 = time.time_ns()
        self.ctl.set_motion_engaged(True)
        try:
            end = time.monotonic() + self.args.seconds
            while time.monotonic() < end:
                self.rec.check_safe()
                time.sleep(0.02)
        finally:
            self._zero_motion()
            t1 = time.time_ns()
            self.drec.zero_after = t1 + int(ZERO_GRACE_S * 1e9)
        end = time.monotonic() + self.args.pause
        while time.monotonic() < end:
            self.rec.check_safe()
            time.sleep(0.02)
        states = [x for x in self.rec.states_since(t0) if x.t_ns <= t1]
        if not states:
            raise Abort("no State arrived during the move")
        wheels = [(self._pwm(x.msg, "left_wheel"), self._pwm(x.msg, "right_wheel")) for x in states]
        cmd = sorted({(l[0], rr[0]) for l, rr in wheels})
        app = sorted({(l[1], rr[1]) for l, rr in wheels})
        modes = sorted({x.msg.mode for x in states})
        flags = sorted({f for x in states for f in x.msg.flags})
        evs = [ev_str(e) for e in self.rec.events_since(t0) if e.t_ns <= t1 + int(self.args.pause * 1e9)]
        packs = [x.msg.pack_v for x in states]
        r.note(f"{len(states)} States: commanded (left, right) {cmd}; applied {app}; modes {modes}; flags {flags}")
        r.note("events: " + ("; ".join(evs) or "none"))
        r.note(f"pack: before {pack_before:.2f} V, minimum during the move {min(packs):.2f} V, "
               f"sag {pack_before - min(packs):.2f} V")
        v = verdict(exp, app, set(flags), evs)
        moving = [a for a in app if a != (0.0, 0.0)]
        shown = max(moving, key=lambda a: abs(a[0]) + abs(a[1])) if moving else (0.0, 0.0)
        if v == "SLOWED":
            r.note("SLOWED: the firmware capped forward speed because the range sensor reads inside the slow "
                   "distance. Point the head at open space or clear the area in front of the rover, then run again.")
        if v == "BLOCKED":
            r.note("BLOCKED: the firmware refused forward motion because the range sensor reads inside the "
                   f"{int(self._standoff())} cm stand-off. Point the head at open space (the pan is at 0) or "
                   "clear the area in front of the rover, then run again.")
        r.status = v
        r.data = {"expected": exp, "commanded": cmd, "applied": app, "modes": modes, "flags": flags,
                  "events": evs, "pack_before": pack_before, "pack_min": min(packs)}
        self.moves.append({"name": name, "expected": exp, "applied": shown, "pack_min": min(packs), "verdict": v})

    def _standoff(self) -> float:
        return float(json.loads((REPO / "robo" / "robot.json").read_text())["geometry"]["standoff_cm"])

    # -- the run ------------------------------------------------------------------------------------
    def run(self) -> int:
        print(f"drive-check: namespace {busmod.namespace()}, robot {self.desc.id}, controller {self.ctl.id} ({LABEL})")
        why = self.preconditions()
        if why:
            print(f"drive-check: {why}. Nothing sent.")
            self._quit.set()
            self.bus.close()
            return 2
        self.drec.watching = True
        print("\nThe rover's wheels must be off the ground and someone must be watching them: this check "
              "turns each wheel (--wheels-up was given).", flush=True)
        failed: str | None = None
        try:
            self.check_rest()
            self.check_take()
            if not self.args.no_pan:
                self.check_pan()
            for name, sl, sa, see in MOVES:
                self.drive(name, sl, sa, see)
            self.home_and_release()
        except Abort as e:
            failed = f"ABORTED: {e}"
        except Exception as e:  # any failure ends the run the safe way
            failed = f"ERROR: {type(e).__name__}: {e}"
        finally:
            self._zero_motion()
            if failed:
                print(f"\ndrive-check {failed}", flush=True)
                self.ctl.stop("drive check aborted", wait=True)
                if self.ctl.holds_control:
                    self.ctl.release()
                self._ticking.clear()
            self._quit.set()
            self._ticker.join(1)
            time.sleep(0.3)
            c = self.rec.control()
            print(f"\nfinal ControlState: holder {c.holder_id!r}, stopped {c.stopped}" if c else "")
            self.bus.close()
        return self.summary(failed)

    def summary(self, failed: str | None) -> int:
        print("\nsummary")
        for r in self.results:
            print(f"  [{r.num:2}] {r.status:7}  {r.name}")
        if failed:
            print(f"  {failed}")
        print("\n  step         expected L/R   applied L/R   min pack V  verdict")
        for m in self.moves:
            print(f"  {m['name']:<12} {m['expected'][0]:+5d}/{m['expected'][1]:+5d}   "
                  f"{m['applied'][0]:+5g}/{m['applied'][1]:+5g}   {m['pack_min']:9.2f}  {m['verdict']}")
        print("\nThis check cannot see the wheels: a PASS says the command reached the firmware and the "
              "firmware applied the PWM asked for. The person watching confirms by eye, in each step:")
        for name, _, _, see in MOVES:
            print(f"  - {name}: {see}")
        if any(m["verdict"] == "BLOCKED" for m in self.moves):
            print("  A BLOCKED step drove nothing: the range sensor was inside the stand-off. Point the head "
                  "at open space or clear the area in front, and run again.")
        passed = len(self.moves) == len(MOVES) and all(m["verdict"] == "PASS" for m in self.moves)
        ok = passed and not failed and not any(r.status == "FAIL" for r in self.results)
        if self.args.json:
            Path(self.args.json).parent.mkdir(parents=True, exist_ok=True)
            Path(self.args.json).write_text(json.dumps(
                {"controller": self.ctl.id, "failed": failed, "level": self.args.level, "ok": ok,
                 "moves": self.moves, "results": [r.__dict__ for r in self.results]}, indent=2, default=str))
        print(f"\ndrive-check: {'ok' if ok else 'NOT ok'}")
        return 0 if ok else 1


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--wheels-up", action="store_true",
                    help="the rover's wheels are off the ground and a person is watching them (required)")
    ap.add_argument("--no-pan", action="store_true", help="skip the pan sweep")
    ap.add_argument("--level", type=float, default=0.3, help="drive level, 0.1..1.0 (default 0.3)")
    ap.add_argument("--seconds", type=float, default=1.5, help="seconds of each move, 0.3..5 (default 1.5)")
    ap.add_argument("--pause", type=float, default=1.0, help="seconds at rest after each move, 0.3..5 (default 1)")
    ap.add_argument("--simulated", action="store_true",
                    help="run against a simulated rover, which must be in a namespace other than robo "
                         "(the real rover is on robo and is refused with this flag)")
    ap.add_argument("--json", default=str(REPO / "build" / "drive-check" / "result.json"))
    args = ap.parse_args()
    if not 0.1 <= args.level <= 1.0:
        ap.error("--level must be in 0.1..1.0")
    if not 0.3 <= args.seconds <= 5 or not 0.3 <= args.pause <= 5:
        ap.error("--seconds and --pause must be in 0.3..5")
    if not args.wheels_up:
        print("drive-check: refusing to send anything without --wheels-up. This check turns the drive wheels: "
              "the rover's wheels must be off the ground (on a stand) and a person must watch them. Nothing sent.")
        return 2
    real = busmod.namespace() == "robo"
    if args.simulated and real:
        print("drive-check: --simulated on the default namespace robo, where the real rover is. Nothing sent.")
        return 2
    if not args.simulated and not real:
        print(f"drive-check: ROBO_NS={busmod.namespace()}: the real rover is on the default namespace, robo. "
              f"Nothing sent.")
        return 2
    return DriveCheck(args).run()


if __name__ == "__main__":
    sys.exit(main())
