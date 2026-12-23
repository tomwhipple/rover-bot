#!/usr/bin/env python3
"""A console's side, without a window, starts and stops the rover's exploring on the simulated twin (rover-bot#46, robo-control#98).

The chain is the rover's own (sim/explore_run.py has the same parts): the twin, `roverd --simulated`, and `roverslam` WITHOUT
`--explore`: its explore service is idle until asked. The console's side is robo-control's own classes, as the console uses them
and with no window: `robo.mapcontrol.MapControl` sends the MapCommands and reads the MapStatus, `robo.console.mapmodel.MapModel` takes
the map's tiles and the pose. A "person" is a second bus client that takes control or presses Stop as the console's buttons do.

    console_run.py short OUTDIR       the scenario the gate runs (sim/tests/test_console_explore.py): refused while a person holds
                                      control, start / map grows / pose moves / stop, a person's TAKE, a Stop, save, new map
    console_run.py long OUTDIR        one exploring run of a lived world from a console-side start to its end, the status sequence
                                      recorded (opt-in: `make explore-console`, 3 to 8 minutes)

Times: the stops are measured on the twin's truth log (truth.csv: the true wheel PWM at every frame, on the boot clock of the
requests), in the twin's simulated seconds from the request to the first row with both wheels at 0.
"""
import argparse
import json
import os
import pathlib
import re
import signal
import socket
import subprocess
import sys
import time
import typing
import uuid

import numpy as np

HERE = pathlib.Path(__file__).resolve().parent
REPO = HERE.parent
sys.path.insert(0, str(HERE))
import explore_run  # noqa: E402
import ports  # noqa: E402
import slam_drive  # noqa: E402
import starved  # noqa: E402

ROBOT = explore_run.ROBOT

# roverslam's settings for a go-home run on the twin: the home fix on (auto is off on the twin). The twin's own mast camera is 0.267 m up and
# level, its picture holds the floor only from about 0.71 m ahead and its detector finds the triangle only from 1.3 m (docs/2026-12-10-go-home.md);
# go-home runs use the real rover's mount (slam_drive.REAL_MOUNT_TWIN and REAL_MOUNT_SLAM: the new pan head since rover-bot#226; slam_drive.mount_profile("old")
# is the mast to 2026-12-12) with the shipped staging distance.
HOME_TWIN_CONF = {"slam_home_marker": "fix"}


class Client(explore_run.Monitor):
    """The console's side: the Monitor's subscriptions and second controller, plus the console's own model and MapControl."""

    def __init__(self, ns, endpoints):
        self.ctl_rows = []      # (boot_ns, holder_id, role, stopped): the Monitor's `control` list, whose name MapControl takes here
        super().__init__(ns, endpoints)
        from robo import mapcontrol
        from robo.console.mapmodel import MapModel
        self.statuses = []      # (boot_ns, MapStatus)
        self.poses = []         # (boot_ns, x, y)
        self.model = MapModel()
        self.mapctl: typing.Any = mapcontrol.MapControl(lambda c: self.bus.publish(self.robo_bus.map_command_key(ROBOT), c), requester="console_run")
        self.control = self.mapctl  # type: ignore[assignment]  # (the console's name for it; the Monitor's list of that name is ctl_rows here)
        self.bus.subscribe(self.robo_bus.map_status_key(ROBOT), self._on_status)
        self.bus.subscribe(self.robo_bus.pose_key(ROBOT), self._on_pose)
        self.bus.subscribe(self.robo_bus.robot_key(ROBOT, "map/tiles"), self._on_model_tiles)

    def _on_control(self, key, m):
        with self.lock:
            self.ctl_rows.append((self.now(), m.holder_id, m.holder_role, m.stopped))

    def holder(self):
        with self.lock:
            return self.ctl_rows[-1] if self.ctl_rows else None

    def driving_now(self):
        """The explorer's newest Intent says drive (not a stop or a sweep) and is under 0.2 s old."""
        with self.lock:
            last = self.intents[-1] if self.intents else None
        return last is not None and last[1] == "roverslam-explore" and (abs(last[2]) > 0.2 or abs(last[3]) > 0.3) and self.now() - last[0] < 2e8

    def _on_status(self, key, m):
        with self.lock:
            self.statuses.append((self.now(), m))
            self.mapctl.apply_status(m)

    def _on_pose(self, key, m):
        with self.lock:
            self.poses.append((self.now(), m.map_pose.x_m, m.map_pose.y_m))

    def _on_model_tiles(self, key, m):
        with self.lock:
            self.model.apply_tiles(m)

    @property
    def status(self):
        with self.lock:
            return self.mapctl.status or self.pb.MapStatus()

    def reply(self, cmd):
        """The mapper's answer to cmd, once it is in a status: (accepted, refusal, text), or None."""
        with self.lock:
            for _, s in reversed(self.statuses):
                if s.reply_to == cmd.request_id:
                    return s.reply_accepted, s.reply_refusal, s.reply_text
        return None

    def release(self, cid):
        pb = self.pb
        self.bus.publish(self.robo_bus.robot_key(ROBOT, "control/request"), pb.ControlRequest(
            controller_id=cid, role=pb.ROLE_HUMAN, action=pb.ControlRequest.ACTION_RELEASE, label=cid))

    def map_revision(self):
        with self.lock:
            return self.model.revision

    def last_pose(self):
        with self.lock:
            return self.poses[-1] if self.poses else None

    def explorer_taken_after(self, boot_ns):
        """TAKE requests of the explorer's id at or after boot_ns."""
        with self.lock:
            return [r for r in self.requests if r[0] >= boot_ns and r[1] == "roverslam-explore" and r[2] == self.pb.ControlRequest.ACTION_TAKE]

    def explorer_intents_after(self, boot_ns):
        with self.lock:
            return [t for t, cid, *_ in self.intents if cid == "roverslam-explore" and t >= boot_ns]


class Chain:
    """The twin, roverd and roverslam (no --explore), and a Client on their session. Close it with .close()."""

    def __init__(self, out, *, world, start, roverd, roverslam, lib, maps_dir=None, slam_extra=(), twin_extra=(),
                 record_dir=None, record_keep_mb=None, gyro=True, jpeg=(10, True), conf_extra=None, imu=False):
        """record_dir: the service's slam_record_dir (a recording for each exploring run), in its conf, and without --no-record.
        gyro: the twin's simulated gyro (sim/rover_twin.py --sim-sensors, no dropouts) goes to roverslam, as the real rover's hub gives
        its own. Without it the filter turns on the wheels and the camera alone, and in the twin's blank-walled rooms a pivot facing a wall
        loses the camera: the heading's sd (never reduced by anything) adds up over the runs of one process until the pose is LOST on the
        third or fourth (rover-bot#77, docs/2026-12-08-third-run-pose-lost.md). gyro=False is that worst case, for a test that wants it.
        jpeg: (quality, grey) of the twin's stream: the home marker is yellow, so a run that looks for it needs colour (the default is grey, small).
        conf_extra: more settings of roverslam's conf (a dict).
        imu: roverslam without --no-imu, for a test that gives it an IMU of its own (--sim-imu-hang: the twin's hanging bus, with gyro=False)."""
        self.out = pathlib.Path(out)
        self.out.mkdir(parents=True, exist_ok=False)
        self.world, self.start = world, start
        self.procs: "list[typing.Any]" = []
        self.watch: "starved.Watch | None" = None
        self.client: typing.Any = None
        self.slam: typing.Any = None
        ns = "console" + uuid.uuid4().hex[:8]
        zport = ports.reserve_port()
        env = dict(os.environ, ROBO_NS=ns, ROBO_ZENOH_MODE="peer", ROBO_ZENOH_SCOUTING="0",
                   ROBO_ZENOH_LISTEN="tcp/127.0.0.1:%d" % zport, ROVER_CONF="/dev/null")
        env.pop("ROBO_ZENOH_CONNECT", None)
        env.setdefault("MUJOCO_GL", "egl")
        env.setdefault("PYOPENGL_PLATFORM", "egl")
        self.pose_file = str(self.out / "pose.json")
        sensors_file = str(self.out / "sim_sensors.bin")
        if gyro:
            twin_extra = (*twin_extra, "--sim-sensors", sensors_file)
            slam_extra = (*slam_extra, "--sim-sensors", sensors_file)
        twin_cmd = [sys.executable, str(HERE / "rover_twin.py"), "--lib", lib, "--world", world,
                    "--start", *[str(v) for v in start], "--dump-pose-file", self.pose_file, "--pose-period", "0.05",
                    "--truth-log", str(self.out / "truth.csv"), "--jpeg-quality", str(jpeg[0]), *(["--jpeg-gray"] if jpeg[1] else []),
                    "--wheel-mismatch", "0.0", "--pan-kp", "5.0", *twin_extra]
        try:
            twin, _ = slam_drive.start(twin_cmd, env, self.out / "twin.log", stdout=subprocess.PIPE)
            self.procs.append(twin)
            line = twin.stdout.readline().decode()
            m = re.match(r"READY pty=(\S+) http=(\d+)", line)
            if not m:
                raise RuntimeError("twin did not start: %r (see %s)" % (line, self.out / "twin.log"))
            pty, http = m.group(1), int(m.group(2))
            rd, _ = slam_drive.start([roverd, "--serial", pty, "--camera", "mast=http://127.0.0.1:%d/mast.mjpg" % http,
                                      "--simulated", "--description-commit", "console_run"], env, self.out / "roverd.log")
            self.procs.append(rd)
            deadline = time.monotonic() + 10
            while time.monotonic() < deadline:
                try:
                    socket.create_connection(("127.0.0.1", zport), timeout=0.2).close()
                    break
                except OSError:
                    time.sleep(0.1)
            sport = ports.reserve_port()
            self.ns, self.endpoints = ns, ["tcp/127.0.0.1:%d" % zport]   # (for a second console that joins later: test_home_trail_twin.py)
            self.client = Client(ns, self.endpoints)
            slam_env = dict(env, ROBO_ZENOH_LISTEN="tcp/127.0.0.1:%d" % sport)
            conf_path = self.out / "slam.conf"
            conf = dict(slam_drive.TWIN_CAMERA, **slam_drive.FAST_HEAD)
            if record_dir is not None:
                conf["slam_record_dir"] = str(record_dir)
            if record_keep_mb is not None:
                conf["slam_record_keep_mb"] = str(record_keep_mb)
            conf.update(conf_extra or {})
            conf_path.write_text("".join("%s = %s\n" % kv for kv in conf.items()))
            slam_env["ROVER_CONF"] = str(conf_path)
            args = [roverslam, *([] if record_dir is not None else ["--no-record"]), "--require-bus", *([] if imu else ["--no-imu"]), "--url", "http://127.0.0.1:%d/mast.mjpg" % http,
                    "--bus-connect", "tcp/127.0.0.1:%d" % zport, "--status", "0", "--map-full", "8",
                    "--explore-trace", str(self.out / "trace.csv")]
            args += ["--maps-dir", str(maps_dir), "--no-keyframes"] if maps_dir else ["--no-save"]
            args += list(slam_extra)
            self.slam, _ = slam_drive.start(args, slam_env, self.out / "roverslam.log")
            self.procs.append(self.slam)
            self.watch = starved.Watch(self.procs, self.out)
        except BaseException:
            self.close()
            raise
        self.wall0 = time.monotonic()

    def sim_t(self):
        p = explore_run.read_pose(self.pose_file)
        return p["t"] if p else 0.0

    def log_tail(self, name, n=2500):
        try:
            return (self.out / name).read_text(errors="replace")[-n:]
        except OSError as exc:
            return "(%s: %s)" % (name, exc)

    def wait(self, pred, timeout, what):
        """Polls pred() until it is true; fails with `what` when roverslam dies or the (wall) timeout passes."""
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            if pred():
                return
            if self.slam.poll() is not None:
                raise AssertionError("roverslam exited (%s) while waiting for: %s\n--- roverslam.log tail:\n%s\n--- roverd.log tail:\n%s" % (
                    self.slam.returncode, what, self.log_tail("roverslam.log"), self.log_tail("roverd.log")))
            time.sleep(0.05)
        raise AssertionError("timed out waiting for: %s; status %s\n--- roverslam.log tail:\n%s" % (
            what, str(self.client.status).replace("\n", " "), self.log_tail("roverslam.log")))

    def driving_and_moving(self, what, timeout=240):
        """Waits until the status says DRIVING, the explorer's Intents say drive and the console's pose has moved 0.12 m since."""
        c, pb = self.client, self.client.pb
        self.wait(lambda: c.status.activity == pb.ACTIVITY_DRIVING and c.driving_now(), timeout, what + ": driving")
        p = c.last_pose()
        self.wait(lambda: c.driving_now() and np.hypot(c.last_pose()[1] - p[1], c.last_pose()[2] - p[2]) > 0.12, 60, what + ": the body has moved")
        # the Stop or TAKE that follows goes at once: when the twin's own truth shows the wheels driving a leg right now (the
        # status and the Intents also say drive at a breakaway ramp and in a sweep, with the body at rest)
        truth_path = self.out / "truth.csv"
        self.wait(lambda: explore_run.driving_in_leg(explore_run.read_truth_tail(truth_path)), timeout, what + ": the truth log shows a leg being driven")

    def close(self):
        if self.watch is not None:
            self.watch.stop()
        if self.client is not None:
            self.client.close()
            self.client = None
        for p in reversed(self.procs):
            if p.poll() is None:
                p.send_signal(signal.SIGTERM)
        for p in self.procs:
            try:
                p.wait(15)
            except subprocess.TimeoutExpired:
                p.kill()


def explore_when_fit(ch, lim, tries=6):
    """A start the rover is asked for again while it answers REFUSAL_ROBOT_UNFIT. That refusal says the twin's state is not fresh enough to
    drive on; on a machine busy with other gates the twin's stream is late for a moment, and the run to be tested has not begun. Any other answer
    (accepted, or refused for another reason) is returned as it is, and so is the last one when the robot stays unfit: the caller's checks judge it."""
    c = ch.client
    pb = c.pb
    cmd = c.control.explore(lim)
    for _ in range(tries):
        ch.wait(lambda: c.reply(cmd) is not None, 10, "the answer to a start")
        ok, refusal, _text = c.reply(cmd)
        if ok or refusal != pb.REFUSAL_ROBOT_UNFIT:
            break
        time.sleep(2.0)
        cmd = c.control.explore(lim)
    return cmd


def limits_for(pb, start, time_limit_s=600.0, speed_cap=0.0, box=True):
    """The limits of a start. box=False asks for no box (rover-bot#193): the run has none and covers the whole map."""
    if not box:
        return pb.ExploreLimits(has_box=False, time_limit_s=time_limit_s, speed_cap_mps=speed_cap)
    bx = explore_run.box_in_start_frame(start)
    return pb.ExploreLimits(has_box=True, box_min_x_m=bx[0], box_min_y_m=bx[1], box_max_x_m=bx[2], box_max_y_m=bx[3],
                            time_limit_s=time_limit_s, speed_cap_mps=speed_cap)


def stop_time(truth, boot_ns):
    """Twin seconds from boot_ns to the first row with both wheels at 0, and whether the wheels were driving a leg in the last rows before (explore_run.driving_in_leg)."""
    sim_of = lambda boot: float(np.interp(boot, truth["boot"], truth["sim"]))  # noqa: E731
    after = truth["boot"] >= boot_ns
    moving = explore_run.moving_before(truth, boot_ns)
    still = after & (truth["lpwm"] == 0) & (truth["rpwm"] == 0)
    t = float(truth["sim"][np.argmax(still)] - sim_of(boot_ns)) if still.any() else None
    return dict(sim_s_to_zero_pwm=t, moving_before=moving)


def sequence(client, truth=None):
    """The status as the console saw it, each change of (state, activity, end): [(wall_s, sim_s or None, text)]."""
    out, last, t0 = [], None, None
    with client.lock:
        rows = list(client.statuses)
    pb = client.pb
    for boot, s in rows:
        key = (s.explore_state, s.activity, s.end_reason, s.refusal)
        if key == last:
            continue
        last = key
        if t0 is None:
            t0 = boot
        sim = float(np.interp(boot, truth["boot"], truth["sim"])) if truth is not None and len(truth["boot"]) else None
        out.append(dict(wall_s=round((boot - t0) / 1e9, 2), sim_s=None if sim is None else round(sim, 2),
                        state=pb.ExploreState.Name(s.explore_state), activity=pb.ExploreActivity.Name(s.activity),
                        end=pb.ExploreEnd.Name(s.end_reason), refusal=pb.MapRefusal.Name(s.refusal), frontiers_left=s.frontiers_left,
                        text=s.end_text))
    return out


# ---------------------------------------------------------------- the short scenario (the gate's)

def run_short(outdir, roverd, roverslam, lib, quiet=True):
    """Returns a dict of what happened; the test asserts on it. World doorway, start east, a maps directory of its own."""
    start = explore_run.STARTS["east"]
    out = pathlib.Path(outdir) / "short"
    maps = pathlib.Path(outdir) / "maps"
    maps.mkdir(parents=True, exist_ok=True)
    res: dict[str, typing.Any] = dict(marks={})
    ch = Chain(out, world="doorway", start=start, roverd=roverd, roverslam=roverslam, lib=lib, maps_dir=maps)
    try:
        c = ch.client
        pb = c.pb
        lim = limits_for(pb, start)
        ch.wait(lambda: c.control.present() and c.holder() is not None and c.last_pose() is not None and ch.sim_t() > 0.5, 90,
                "the mapper's status, the control state and a pose")
        res["idle_status"] = c.status.explore_state == pb.EXPLORE_IDLE

        # 1. a person holds control: the start is refused, with the reason, and nothing took control
        c.take("person", True)
        ch.wait(lambda: c.holder() and c.holder()[1] == "person", 10, "the person holds control")
        t_refused = c.now()
        cmd = c.control.explore(lim)
        ch.wait(lambda: c.reply(cmd) is not None, 10, "the answer to a start while a person holds control")
        ok, refusal, text = c.reply(cmd)
        res["refused"] = dict(accepted=ok, refusal=pb.MapRefusal.Name(refusal), text=text, state=pb.ExploreState.Name(c.status.explore_state),
                              end=pb.ExploreEnd.Name(c.status.end_reason), holder=c.holder()[1])
        time.sleep(1.0)
        res["refused"]["explorer_takes"] = len(c.explorer_taken_after(t_refused))
        c.release("person")
        ch.wait(lambda: c.holder() is not None and not c.holder()[1], 10, "control is free again")

        # 2. a start: exploring, the map grows, the pose moves; then a stop request
        rev0 = c.map_revision()
        p0 = c.last_pose()
        cmd = explore_when_fit(ch, lim)
        ch.wait(lambda: c.reply(cmd) is not None, 10, "the answer to the start")
        res["start"] = dict(zip(("accepted", "refusal", "text"), c.reply(cmd)))
        ch.wait(lambda: c.status.explore_state == pb.EXPLORE_EXPLORING and c.holder()[1] == "roverslam-explore", 30, "exploring, holding control")
        res["seen_exploring"] = True
        ch.driving_and_moving("the first run")
        ch.wait(lambda: c.map_revision() > rev0 + 1, 60, "the map grows")
        p1 = c.last_pose()
        res["map_revisions"] = [rev0, c.map_revision()]
        res["pose_moved_m"] = float(np.hypot(p1[1] - p0[1], p1[2] - p0[2]))
        res["frontiers_left"] = c.status.frontiers_left if c.status.frontiers_known else None
        res["limits_in_force"] = dict(time_limit_s=c.status.limits.time_limit_s, has_box=c.status.limits.has_box)
        t_stop = c.now()
        cmd = c.control.stop_exploring()
        res["marks"]["stop_request"] = t_stop
        ch.wait(lambda: c.status.explore_state == pb.EXPLORE_ENDED, 30, "the run ends after the stop request")
        res["stop_request_end"] = pb.ExploreEnd.Name(c.status.end_reason)
        res["stop_request_answer"] = c.reply(cmd)
        ch.wait(lambda: c.holder() is not None and not c.holder()[1], 20, "the stop request released control")
        res["released_after_stop"] = True

        # 3. a person's TAKE while exploring: it ends at once and does not resume
        cmd = explore_when_fit(ch, lim)
        ch.wait(lambda: c.reply(cmd) is not None and c.reply(cmd)[0], 10, "the second start is accepted")
        ch.driving_and_moving("the second run")
        t_take = c.take("person", True)
        res["marks"]["person_take"] = t_take
        ch.wait(lambda: c.status.explore_state == pb.EXPLORE_ENDED, 20, "a person's TAKE ends the run")
        res["take_end"] = dict(end=pb.ExploreEnd.Name(c.status.end_reason), text=c.status.end_text)
        time.sleep(1.0)
        c.release("person")
        ch.wait(lambda: c.holder() is not None and not c.holder()[1], 10, "the person let go")
        t_free = c.now()
        time.sleep(6.0)
        res["resumed"] = dict(takes=len(c.explorer_taken_after(t_take)), state=pb.ExploreState.Name(c.status.explore_state),
                              holder=c.holder()[1], intents_after_600ms=len([t for t in c.explorer_intents_after(t_take) if t > t_take + 6e8]),
                              free_for_s=(c.now() - t_free) / 1e9)

        # 4. the console's ordinary Stop (cmd/stop): the same; and the latch refuses the next start until a person takes control
        cmd = explore_when_fit(ch, lim)
        ch.wait(lambda: c.reply(cmd) is not None and c.reply(cmd)[0], 10, "the third start is accepted")
        ch.driving_and_moving("the third run")
        t_press = c.stop("console")
        res["marks"]["stop_button"] = t_press
        ch.wait(lambda: c.status.explore_state == pb.EXPLORE_ENDED, 20, "a Stop ends the run")
        res["stop_end"] = dict(end=pb.ExploreEnd.Name(c.status.end_reason), text=c.status.end_text)
        cmd = c.control.explore(lim)
        ch.wait(lambda: c.reply(cmd) is not None, 10, "the answer to a start with a Stop latched")
        res["latched"] = dict(zip(("accepted", "refusal", "text"), c.reply(cmd)))
        res["latched"]["refusal"] = pb.MapRefusal.Name(res["latched"]["refusal"])
        c.take("person", True)
        ch.wait(lambda: c.holder() and c.holder()[1] == "person" and not c.holder()[3], 10, "a person's TAKE clears the latch")
        c.release("person")
        ch.wait(lambda: c.holder() is not None and not c.holder()[1], 10, "free")

        # 5. save, then a new map: roverslam ends with code 75 and leaves the marker for the next start
        cmd = c.control.save_map("twin room")
        ch.wait(lambda: c.reply(cmd) is not None, 30, "the answer to a save")
        res["save"] = dict(zip(("accepted", "refusal", "text"), c.reply(cmd)))
        res["save"]["refusal"] = pb.MapRefusal.Name(res["save"]["refusal"])
        ch.wait(lambda: c.status.map_name == "twin room", 10, "the status has the map's name")
        res["saved_revision"] = int(c.status.saved_revision)
        res["map_id"] = c.status.map_id
        cmd = c.control.new_map()
        ch.wait(lambda: c.reply(cmd) is not None, 10, "the answer to a new map")
        res["new_map"] = dict(zip(("accepted", "refusal", "text"), c.reply(cmd)))
        res["new_map"]["refusal"] = pb.MapRefusal.Name(res["new_map"]["refusal"])
        try:
            ch.slam.wait(30)
        except subprocess.TimeoutExpired:
            pass
        res["slam_exit"] = ch.slam.returncode
        res["marker"] = (maps / ".start-new").exists()
        names = list(maps.glob("*/name"))
        res["name_file"] = names[0].read_text() if names else None
        res["sequence_wall"] = sequence(c)
        res["intents_controllers"] = sorted({cid for _, cid, *_ in c.intents})
    finally:
        ch.close()
    truth = explore_run.read_truth(out / "truth.csv")
    for name, boot in res["marks"].items():
        res["marks"][name] = dict(boot=boot, **stop_time(truth, boot))
    return res


# ---------------------------------------------------------------- the long run

def run_long(outdir, roverd, roverslam, lib, world="doorway_lived", start=None, sim_limit_s=900.0, wall_limit_s=2400.0, quiet=False):
    """One exploring run of a lived world from a console-side start to its end (a status ENDED), the status sequence recorded
    with the twin's seconds, and the run scored as explore_run does (coverage, contacts)."""
    start = start or explore_run.STARTS["east"]
    out = pathlib.Path(outdir) / ("console_" + world)
    res: dict[str, typing.Any] = dict(name="console_" + world, world=world, start=list(start))
    ch = Chain(out, world=world, start=start, roverd=roverd, roverslam=roverslam, lib=lib, maps_dir=None)
    tiles, intents = [], []
    try:
        c = ch.client
        pb = c.pb
        ch.wait(lambda: c.control.present() and c.holder() is not None and c.last_pose() is not None and ch.sim_t() > 0.5, 90, "the mapper")
        cmd = c.control.explore(limits_for(pb, start, time_limit_s=3000.0))
        ch.wait(lambda: c.reply(cmd) is not None, 10, "the answer to the start")
        res["start_answer"] = dict(zip(("accepted", "refusal", "text"), c.reply(cmd)))
        wall0 = time.monotonic()
        ended = "wall limit"
        while time.monotonic() - wall0 < wall_limit_s:
            time.sleep(0.5)
            if c.status.explore_state == pb.EXPLORE_ENDED:
                ended = "the status says ENDED"
                break
            if ch.slam.poll() is not None:
                ended = "roverslam exited (%s)" % ch.slam.returncode
                break
            if ch.sim_t() >= sim_limit_s:
                ended = "sim limit"
                break
        res.update(ended=ended, sim_end=ch.sim_t(), wall_s=time.monotonic() - wall0)
        res["final_status"] = dict(end=pb.ExploreEnd.Name(c.status.end_reason), text=c.status.end_text, frontiers_left=c.status.frontiers_left,
                                   time_s=c.status.explore_time_s, path_m=c.status.path_m)
        time.sleep(1.0)
        with c.lock:
            tiles = list(c.tiles)
            intents = list(c.intents)
            res["control"] = [dict(boot=t, holder=h, role=r, stopped=s) for t, h, r, s in c.ctl_rows]
            res["requests"] = [dict(boot=t, controller=cc, action=a, role=r) for t, cc, a, r in c.requests]
        res["status_rows"] = len(c.statuses)
        status_client = c
        if ch.slam.poll() is None:
            ch.slam.send_signal(signal.SIGTERM)
        try:
            ch.slam.wait(40)
        except subprocess.TimeoutExpired:
            ch.slam.kill()
        time.sleep(0.6)
        res["slam_exit"] = ch.slam.returncode
    finally:
        ch.close()
    truth = explore_run.read_truth(out / "truth.csv")
    res["status_sequence"] = sequence(status_client, truth)
    explore_run.score_run(out, res, world, start, tiles, intents, quiet=quiet)
    (out / "result.json").write_text(json.dumps(res, indent=1, default=float))
    return res


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("which", choices=("short", "long"))
    ap.add_argument("outdir")
    ap.add_argument("--world", default="doorway_lived")
    ap.add_argument("--roverd", default=str(REPO / "build/roverd/roverd"))
    ap.add_argument("--roverslam", default=str(REPO / "build/roverslam/roverslam"))
    ap.add_argument("--lib", default=str(REPO / "build/librover_core.so"))
    args = ap.parse_args()
    pathlib.Path(args.outdir).mkdir(parents=True, exist_ok=True)
    if args.which == "short":
        res = run_short(args.outdir, args.roverd, args.roverslam, args.lib)
    else:
        res = run_long(args.outdir, args.roverd, args.roverslam, args.lib, world=args.world)
    print(json.dumps(res, indent=1, default=float))
    return 0


if __name__ == "__main__":
    sys.exit(main())
