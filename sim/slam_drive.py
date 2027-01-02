#!/usr/bin/env python3
"""Drives a scripted scenario on the simulated twin and records it the way the rover is recorded.

The chain is the rover's own, each part the real program: the twin (rover_twin.py: firmware core, MuJoCo
rover, its mast camera as an MJPEG stream) behind a pty, `roverd` on that pty publishing State on a
loopback Zenoh session, this script as the controller sending Intents, and `roverslam --record` taking
the stream and the bus into a recording. So the recording's format has one source, roverslam's recorder
(pi/slam/recorder.hpp, pi/vision/recording.hpp), and State is the one roverd encodes. Next to the
recording the twin's `--truth-log` writes the true pose at every frame it rendered, on the same boot
clock as the frame's X-Sensor-Boot-Ns.

    slam_drive.py SCENARIO OUTDIR [--roverd PATH] [--roverslam PATH] [--service]    (one scenario, in real time)
    slam_drive.py --list

`--service` (or run_scenario(service=True)) starts roverslam the way the Pi's unit does, `--require-bus` (the unit records each
exploring run through slam_record_dir; here `--no-record` as well, nothing is recorded), and the pose it publishes on the bus is what a test reads
(sim/tests/test_pose_bus.py, which also gives roverslam the twin's camera settings, TWIN_CAMERA).

OUTDIR/SCENARIO/ gets `rec/` (the recording), `truth.csv` (see rover_twin.py --truth-log), `run.txt`
(the scenario's settings and what the run did). Needs the repo's Python (mujoco, zenoh, PIL, protobuf's
robo_v1_pb2 on PYTHONPATH: `make slam-twin-data` sets all that), the firmware library and roverd and
roverslam built (`make rover-core-lib roverd roverslam`). Rendering is the twin's: CPU EGL (Mesa llvmpipe)
works here. One scenario at a time: it runs in real time and renders.
"""
import argparse
import json
import math
import os
import pathlib
import re
import signal
import subprocess
import sys
import time
import typing
import uuid

HERE = pathlib.Path(__file__).resolve().parent
REPO = HERE.parent
sys.path.insert(0, str(HERE))
import ports  # noqa: E402
import starved  # noqa: E402

PWM_MAX = 150  # the firmware's (roverd: linear 1.0 is 150)

# Scenario = world (sim/worlds/NAME.xml), start pose, wheel mismatch and a script of steps. Steps:
#   ("wait", s)                       stopped
#   ("fwd", level, s)                 straight at level (-1..1) for s seconds
#   ("fwd_to", level, "x"|"y", v)     straight until the true x (or y) passes v (either direction), at most 40 s
#   ("turn_to", yaw_deg)              pivot to this heading (true pose, closed loop), then stop
#   ("pan", deg)                      the head
# Room A of the doorway world: x -3..0, y -2..2; the carpet patch is x -2.8..-0.4, y -1.4..-0.6, the hard
# one x -2.8..-0.4, y 0.6..1.4 (sim/worlds/parts/patches.xml). Level 0.6 is PWM 90.
L = 0.6
SCENARIOS: "dict[str, dict[str, typing.Any]]" = {
    # a straight line, 1.6 m, on each floor: the bare floor of room A, the carpet patch and the hard patch
    "line_bare": dict(world="patches", start=(-2.7, 0.0, 0.0),
                      script=[("wait", 1.5), ("fwd_to", L, "x", -1.1), ("wait", 1.5)]),
    "line_carpet": dict(world="patches", start=(-2.7, -1.0, 0.0),
                        script=[("wait", 1.5), ("fwd_to", L, "x", -1.1), ("wait", 1.5)]),
    "line_hard": dict(world="patches", start=(-2.7, 1.0, 0.0),
                      script=[("wait", 1.5), ("fwd_to", L, "x", -1.1), ("wait", 1.5)]),
    # the same lines with the head sweeping +-20 degrees at 80 degrees a second all through the drive (the real
    # wander's cruise; docs/2026-12-06-slam-odometry-real-floor.md): the floor fit must still be a body measurement
    "line_bare_sweep": dict(world="patches", start=(-2.7, 0.0, 0.0), pan_kp=5.0,
                            script=[("wait", 1.5), ("fwd_to_sweep", L, "x", -1.1, 20.0, 80.0), ("wait", 1.5)]),
    "line_carpet_sweep": dict(world="patches", start=(-2.7, -1.0, 0.0), pan_kp=5.0,
                              script=[("wait", 1.5), ("fwd_to_sweep", L, "x", -1.1, 20.0, 80.0), ("wait", 1.5)]),
    "line_hard_sweep": dict(world="patches", start=(-2.7, 1.0, 0.0), pan_kp=5.0,
                            script=[("wait", 1.5), ("fwd_to_sweep", L, "x", -1.1, 20.0, 80.0), ("wait", 1.5)]),
    # a square, four legs and four left turns of 90 degrees
    # (the squares start at x -1.9: from x -2.5 the third leg ended 0.5 m from the west wall, where the floor
    # fit was lost and the third pivot ran on the wheels alone, which says more about the wall than the filter)
    "square_bare": dict(world="patches", start=(-1.9, -0.4, 0.0),
                        script=[("wait", 1.5)] + [s for k in range(4) for s in (
                            ("fwd", L, 3.5), ("turn_to", 90.0 * (k + 1)))] + [("wait", 1.5)]),
    "square_carpet": dict(world="patches", start=(-1.9, -1.3, 0.0),
                          script=[("wait", 1.5)] + [s for k in range(4) for s in (
                              ("fwd", L, 3.5), ("turn_to", 90.0 * (k + 1)))] + [("wait", 1.5)]),
    "square_hard": dict(world="patches", start=(-1.9, 0.7, 0.0),
                        script=[("wait", 1.5)] + [s for k in range(4) for s in (
                            ("fwd", L, 3.0), ("turn_to", 90.0 * (k + 1)))] + [("wait", 1.5)]),
    # south across the carpet patch's width (bare floor, carpet, bare floor) and back: two entries, two exits
    "edge_cross": dict(world="patches", start=(-1.5, -0.1, -90.0),
                       script=[("wait", 1.5), ("fwd_to", L, "y", -1.65), ("wait", 0.8),
                               ("fwd_to", -L, "y", -0.1), ("wait", 1.5)]),
    # the right wheel 8 % weak: a straight line and a square on the bare floor
    "mismatch_line": dict(world="patches", start=(-2.7, 0.0, 0.0), mismatch=0.08,
                          script=[("wait", 1.5), ("fwd_to", L, "x", -1.1), ("wait", 1.5)]),
    "mismatch_square": dict(world="patches", start=(-1.9, -0.4, 0.0), mismatch=0.08,
                            script=[("wait", 1.5)] + [s for k in range(4) for s in (
                                ("fwd", L, 3.5), ("turn_to", 90.0 * (k + 1)))] + [("wait", 1.5)]),
    # Mapping tours of room A of the doorway world (x -3..0, y -2..2, table legs by the north wall, the
    # partition with its 0.32 m doorway at x = 0): stop, sweep the head +-70 degrees at 55 deg/s, drive a
    # leg, stop and sweep again, as the real wanders do (docs/2026-12-06-sonar-map.md). "tour_a" is the one
    # the mapper was tuned on, "tour_b" was held out.
    "tour_a": dict(world="doorway", start=(-2.5, 0.0, 0.0),
                   script=[("wait", 1.0), ("sweep", 70.0, 55.0),
                           ("fwd_to", L, "x", -1.7), ("wait", 0.8), ("sweep", 70.0, 55.0),
                           ("turn_to", 90.0), ("fwd_to", L, "y", 0.9), ("wait", 0.8), ("sweep", 70.0, 55.0),
                           ("turn_to", 180.0), ("fwd_to", L, "x", -2.4), ("wait", 0.8), ("sweep", 70.0, 55.0),
                           ("turn_to", -90.0), ("fwd_to", L, "y", -0.9), ("wait", 0.8), ("sweep", 70.0, 55.0)]),
    "tour_b": dict(world="doorway", start=(-1.0, -1.2, 90.0),
                   script=[("wait", 1.0), ("sweep", 70.0, 55.0),
                           ("fwd_to", L, "y", 0.0), ("wait", 0.8), ("turn_to", 0.0), ("wait", 0.5), ("sweep", 70.0, 55.0),
                           ("fwd_to", L, "x", -0.7), ("wait", 0.8), ("sweep", 70.0, 55.0),
                           ("turn_to", 90.0), ("fwd_to", L, "y", 1.1), ("wait", 0.8), ("sweep", 70.0, 55.0)]),
    # A person at the console drives (rover-bot#46, docs/2026-12-10-mapping-while-driven.md): no run, a slow drive, a stop with the head panned 40
    # degrees, a turn, another leg, and at the end a stop with a wide sweep of the head. Level 0.3 is slow enough for sharp frames.
    "hand_drive": dict(world="doorway_lived", start=(-2.5, 0.0, 0.0), human=True,
                       script=[("wait", 1.5), ("fwd", 0.3, 7.0), ("wait", 1.5), ("pan", 40.0), ("wait", 2.0), ("pan", 0.0), ("wait", 0.5),
                               ("turn_to", 90.0), ("wait", 0.5), ("fwd", 0.3, 4.0), ("wait", 1.5), ("sweep", 70.0, 55.0), ("wait", 1.0)]),
    # into a 3 cm kerb across the path, driven for 4 s after the body stops against it
    "kerb": dict(world="kerb", start=(-2.5, 0.0, 0.0),
                 script=[("wait", 1.5), ("fwd", L, 8.0), ("wait", 1.5)]),
}


# The twin's camera as the odometry record uses it: the front end reads the twin's floor 4.5 % long at the
# modelled height 0.28 m, so its height is 267 mm and it is taken as calibrated
# (docs/2026-12-06-slam-odometry-twin.md). Without this roverslam runs on the rover's placeholders.
# The twin's State and image share a clock (no pan lag), and its motors and floor fit are not the real rover's
# (OdomConfig::twin()).
# The tours in the doorway world with skirting boards and posters on its walls (worlds/parts/walldetail.xml; docs/2026-12-06-floor-follower.md).
SCENARIOS["tour_a_lived"] = dict(SCENARIOS["tour_a"], world="doorway_lived")
SCENARIOS["tour_b_lived"] = dict(SCENARIOS["tour_b"], world="doorway_lived")

# The rehearsal lab (worlds/lab_2026_12_07.xml; docs/2026-12-07-lab-rehearsal.md): a straight drive across the room at the taped legs' level (0.6),
# the run's recording is what `sim/floor_stats.py` measures against the real taped legs.
SCENARIOS["lab_line"] = dict(world="lab_2026_12_07", start=(-2.6, 0.0, 0.0), pan_kp=5.0,
                             script=[("wait", 1.5), ("fwd_to", L, "x", -0.6), ("wait", 1.5)])  # 2.0 m from the start (-2.6)

# With the twin's head made fast (--pan-kp) its pan follows the command: no lag to model (the default head's servo is tau 0.19 s).
FAST_HEAD = {"slam_pan_lag_ms": "0", "slam_pan_tau_ms": "0"}

# The real rover's camera mount on the twin (rover_twin.py --cam-height-m 0.165 --cam-tilt-up-deg 4.7) and the settings that say so to roverslam:
# the lens 165 mm up and 4.7 degrees up from level at pan 0 (docs/2026-12-06-board-ground-truth.md), so the floor starts about 0.55 m ahead where
# the model's own 0.280 m level camera (declared as 267 mm below) sees none nearer than 0.73 m. The twin's head has no tilted pan axis, so a level mount with a tilt that is
# negative (down) is exactly this camera; the real rover's shipped slam_cam_mount = pan describes the same camera (up 4.7, rolled 2.1) with the pan's
# tilted axis, which the twin does not have.
OLD_MOUNT_TWIN = ("--cam-height-m", "0.165", "--cam-tilt-up-deg", "4.7")
# slam_twin_floor_scale_permille: the front end reads this twin's floor (and the filter its legs) 1.4 to 1.6 times too SHORT at the real mount (truth path over
# the pose's, measured over the legs of 16 go-home runs); 1650 puts the legs of a go-home run within about 10 % of the truth. A calibration of the twin's camera like
# TWIN_CAMERA's 267 mm, not the real rover's factor (slam_floor_scale_permille, 1150).
# slam_range_sensor none: the real rover has no sonar (burned 2026-12-07); the twin's default simulated sonar would stop it 0.35 m short of a wall, which
# the camera-only rover does not do.
# Where the twin's camera and range sensor stand along the body and in height with rover_twin.py's own model (the pan axis 80 mm ahead of the axle, the lens 50 mm
# and the range site 55 mm ahead of it, the sensor 165 mm up): since rover-bot#226 the shipped slam_cam_ahead_mm and slam_tof_* are the NEW pan head's, so a profile
# of the old model's geometry says its own.
OLD_PLACE = {"slam_cam_ahead_mm": "130", "slam_tof_ahead_mm": "55", "slam_tof_left_mm": "0", "slam_tof_height_mm": "165"}
# THE REAL ROVER'S CODE PATH ON THE TWIN (rover-bot#226, docs/2026-12-14-new-head-benchmarks.md "The twin's profile"): the twin wearing a real-rover mount
# runs slam_cam_mount = pan like the real rover (the mounted camera model, the floor follower and the station matcher in the head's frame), with the mount's
# own numbers: the shipped defaults for the new head, the old mast's from pi/mounts/mast-2026-12-06.conf as far as the twin carries them. What the twin's
# profile keeps different from the real rover's (the whole list is in the record): the pan's gain 1000 (the twin's pan angle is true; the real head's 1016 is
# its servo's), the floor band's corner threshold 5.0 (TWIN_FLOOR_CORNER: the twin's weak carpet corners are fixed to the picture), the floor scale and
# the range sensor, and no pan axis tilted (the twin's pan axis is vertical).
TWIN_FLOOR_CORNER = {"slam_floor_corner_min_eig_milli": "5000", "slam_mount_gain_permille": "1000"}
OLD_MOUNT_SLAM = dict(OLD_PLACE, slam_cam_mount="pan", slam_cam_height_mm="165", slam_mount_height_mm="165", slam_mount_lens_ahead_mm="50", slam_mount_pitch_decideg="-47",
                      slam_mount_axis_pitch_decideg="0", slam_mount_axis_roll_decideg="0", slam_mount_roll_decideg="0",
                      slam_twin_floor_scale_permille="1650", slam_range_sensor="none", **TWIN_FLOOR_CORNER)

# THE NEW PAN HEAD (rover-bot#226, docs/pan-head.md, docs/2026-12-14-new-head-geometry.md): the lens 119 mm up, LEVEL, 27 mm ahead of the pan axis and on it sideways
# (rover_twin.py --mount new); the simulated VL53L8CX at the lens's height, 21 mm to its left, 23 mm ahead of the axis. The camera is 80 + 27 = 107 mm ahead of the
# axle (the shipped slam_cam_ahead_mm). The floor scale is the twin's calibration at this mount (docs/2026-12-14-new-head-geometry.md, "The twin's floor scale").
NEW_MOUNT_TWIN = ("--mount", "new")
NEW_FLOOR_SCALE_PERMILLE = "1650"  # measured 2026-12-14 (rover-bot#226): truth path / pose path 1.01 on the wall world, seed 3 at this value (docs/2026-12-14-new-head-geometry.md)
# The rehearsal's floor scale (explore_run.py --rehearse-real-profile: the REAL odometry profile on the twin's sensors, which reads the floor with slam_floor_scale_permille;
# the twin's own profile reads slam_twin_floor_scale_permille above). It goes WITH THE FLOOR PRESET (see mount_floor below): on the preset with the fixed pattern
# (plain-carpet-2026-12-07) the shipped 1000 read the new head's travel at 0.57 to 0.68 of the truth and 2600 at 0.88 to 1.03 (docs/2026-12-14-new-head-benchmarks.md, fourth
# part); the pattern was the cause (the late-night part), and on the pattern-free preset (plain-carpet-2026-12-14) 2600 would over-read 2.6 times. 870 on it: three straight twin
# legs (make twin-leg, 2.0 m, pattern-free preset) read 1.15, 1.15, 1.15 of the truth at 1000, so 1000 / 1.15 reads 1.0 (docs/2026-12-14-new-head-benchmarks.md, 2026-12-15 section A).
OLD_FLOOR_PRESET = "plain-carpet-2026-12-07"      # with the fixed pattern: what the old mast's constants (1650) were measured on
NEW_HEAD_FLOOR_PRESET = "plain-carpet-2026-12-14"  # without it: the new head's
NEW_REHEARSAL_FLOOR_SCALE_PERMILLE = "1000"
NEW_HEAD_PLAIN_FLOOR_SCALE_PERMILLE = "870"       # the rehearsal's (explore-run) scale on the pattern-free preset: settled by three legs, as above; the pose reads 1.01 to 1.08 of the truth in 4 runs
# The twin PROFILE (slam_odom_profile = twin: go-home runs and map accuracy) reads slam_twin_floor_scale_permille and its pose read 0.89 to 0.94 (new head, 5 seeds) and 0.75 to 0.89
# (old mast, 5 seeds) of the truth at the rehearsal's scales 870 and 760 (2026-12-15, section 4 of the record): both want about 950.
TWIN_PROFILE_PLAIN_FLOOR_SCALE_PERMILLE = "950"


def mount_floor(mount, twin_extra, slam):
    """The ONE place that decides the floor look and its scale together for a mount: (twin arguments, roverslam settings) with, at the new head, the pattern-free plain
    carpet in place of the one with the fixed pattern and what goes with it (the floor band's corner threshold the real rover's, 0.3, and the twin profile's scale);
    the old mast and every run with another floor preset (the resolvable carpet) come back unchanged. The rehearsal's own scale (slam_floor_scale_permille) is
    NEW_MOUNT_SLAM's. Callers that put a plain-carpet preset on a mount pass their arguments through here."""
    twin_extra, slam = tuple(twin_extra), dict(slam)
    if mount not in ("new", "old-plain") or OLD_FLOOR_PRESET not in twin_extra:
        return twin_extra, slam
    if mount == "old-plain":  # the old mast on the pattern-free floor (2026-12-15): the corner threshold 0.3 too (at 5.0 this floor leaves no floor fit), its scale settled by its own legs
        slam.update(slam_floor_corner_min_eig_milli="0", slam_twin_floor_scale_permille=TWIN_PROFILE_PLAIN_FLOOR_SCALE_PERMILLE,
                    slam_floor_scale_permille=OLD_MAST_PLAIN_FLOOR_SCALE_PERMILLE)  # the rehearsal (explore-run) reads the second (as the new head's); the first is the twin profile's (go-home, map accuracy)
    else:
        slam.update(slam_floor_corner_min_eig_milli="0", slam_twin_floor_scale_permille=TWIN_PROFILE_PLAIN_FLOOR_SCALE_PERMILLE,
                    slam_floor_scale_permille=NEW_HEAD_PLAIN_FLOOR_SCALE_PERMILLE)
    return tuple(NEW_HEAD_FLOOR_PRESET if a == OLD_FLOOR_PRESET else a for a in twin_extra), slam
NEW_MOUNT_SLAM = {"slam_cam_ahead_mm": "107", "slam_floor_scale_permille": NEW_REHEARSAL_FLOOR_SCALE_PERMILLE, "slam_tof_ahead_mm": "23", "slam_tof_left_mm": "21", "slam_tof_height_mm": "119", "slam_cam_height_mm": "119",
                  "slam_cam_tilt_decideg": "0", "slam_cam_mount": "pan", "slam_mount_height_mm": "119", "slam_mount_lens_ahead_mm": "27", "slam_mount_pitch_decideg": "0",
                  "slam_mount_axis_pitch_decideg": "0", "slam_mount_axis_roll_decideg": "0", "slam_mount_roll_decideg": "0",
                  "slam_twin_floor_scale_permille": NEW_FLOOR_SCALE_PERMILLE, "slam_range_sensor": "none", **TWIN_FLOOR_CORNER}
# The real rover's profile on the twin is the new head; the old mast stays as a named profile for runs that compare the two (--mount old).
REAL_MOUNT_TWIN = NEW_MOUNT_TWIN
REAL_MOUNT_SLAM = NEW_MOUNT_SLAM
OLD_MAST_PLAIN_FLOOR_SCALE_PERMILLE = "760"  # three straight twin legs, old mast, pattern-free preset, read 1.31, 1.32, 1.30 at 1000: 1000 / 1.31 (docs/2026-12-14-new-head-benchmarks.md, 2026-12-15)
# The mounts whose rehearsal shakes the camera with its gyro by default (explore_run.py; --camera-shake and --no-camera-shake override). It belongs to the scales above:
# 870 and 760 were fitted with the picture still, so a mount goes in here in the change that puts in its scale fitted with the shake, not before
# (docs/2027-01-02-rehearsal-camera-shake.md has the procedure).
REHEARSAL_SHAKE_MOUNTS: "tuple[str, ...]" = ()
# "old-plain": the old mast on the pattern-free floor (mount_floor swaps the preset and sets the scale); "old" stays as it was measured, with the pattern
MOUNT_PROFILES = {"old": (OLD_MOUNT_TWIN, OLD_MOUNT_SLAM), "old-plain": (OLD_MOUNT_TWIN, OLD_MOUNT_SLAM), "new": (NEW_MOUNT_TWIN, NEW_MOUNT_SLAM)}


def mount_profile(name):
    """(twin arguments, roverslam settings) of the named real-rover mount on the twin: "old" (the mast to 2026-12-12) or "new" (the pan head)."""
    return MOUNT_PROFILES[name]


TWIN_CAMERA = dict(OLD_PLACE, slam_cam_height_mm="267", slam_cam_mount="level", slam_cam_calibrated="1", slam_pan_lag_ms="10", slam_pan_tau_ms="190", slam_odom_profile="twin")


def read_pose(path):
    try:
        with open(path) as f:
            return json.load(f)
    except (FileNotFoundError, ValueError):
        return None


class Controller:
    """The controller on the bus: takes control of roverd and sends Intents at 20 Hz."""

    def __init__(self, endpoint, ns, pose_file, human=False):
        import zenoh
        import robo_v1_pb2 as pb
        self.pb = pb
        cfg = zenoh.Config()
        cfg.insert_json5("mode", '"peer"')
        cfg.insert_json5("connect/endpoints", json.dumps([endpoint]))
        cfg.insert_json5("scouting/multicast/enabled", "false")
        cfg.insert_json5("scouting/gossip/enabled", "false")
        self.session = zenoh.open(cfg)
        self.prefix = "%s/robot/rover/" % ns
        self.seq = {}
        self.pose_file = pose_file
        self.human = human  # a person at a console (ROLE_HUMAN, its own id and label): what a hand drive is (rover-bot#46)
        self.cid = "console-person" if human else "slam_drive"
        self.log = []
        self.pan = None  # the head's last commanded angle, degrees (None: never asked)
        self._sim_t = 0.0

    def _header(self, topic):
        self.seq[topic] = self.seq.get(topic, 0) + 1
        return self.pb.Header(source_time_ns=time.time_ns(), seq=self.seq[topic])

    def take(self):
        pb = self.pb
        self.session.put(self.prefix + "control/request", pb.ControlRequest(
            header=self._header("control/request"), controller_id=self.cid, role=pb.ROLE_HUMAN if self.human else pb.ROLE_AGENT,
            action=pb.ControlRequest.ACTION_TAKE, label="console person" if self.human else "slam_drive").SerializeToString())
        time.sleep(0.5)

    def release(self):
        """Gives control back (the explorer, which is refused while anyone holds it, can then take it)."""
        pb = self.pb
        self.session.put(self.prefix + "control/request", pb.ControlRequest(
            header=self._header("control/request"), controller_id=self.cid, role=pb.ROLE_HUMAN if self.human else pb.ROLE_AGENT,
            action=pb.ControlRequest.ACTION_RELEASE, label="console person" if self.human else "slam_drive").SerializeToString())
        time.sleep(0.5)

    def intent(self, linear=0.0, angular=0.0, pan=None):
        ch = {"linear": linear, "angular": angular}
        if pan is not None:
            self.pan = pan
        if self.pan is not None:  # the head keeps the angle last asked for through the drive's Intents
            ch["pan"] = self.pan
        self.session.put(self.prefix + "cmd/intent", self.pb.Intent(
            header=self._header("cmd/intent"), controller_id=self.cid, channels=ch).SerializeToString())

    def sim_now(self):
        """The twin's time, simulated seconds: the pose dump's `t`. The script's durations are in this time, not the
        wall clock's: the twin runs in real time, and a busy host (the gate's other jobs, other builders') slows it, so a
        wait or a sweep timed by the wall clock would be shorter for the rover than the script says (rover-bot#77).
        The wall clock only bounds a wait (`wall_ceiling`), for a twin that has stopped."""
        p = read_pose(self.pose_file)
        if p:
            self._sim_t = p["t"]
        return self._sim_t

    @staticmethod
    def wall_ceiling(seconds):
        return time.monotonic() + 120.0 + 20.0 * seconds

    def hold(self, seconds, linear=0.0, angular=0.0, pan=None, until=None):
        end, ceiling = self.sim_now() + seconds, self.wall_ceiling(seconds)
        while self.sim_now() < end and time.monotonic() < ceiling:
            self.intent(linear, angular, pan)
            time.sleep(0.05)
            if until is not None and until():
                return True
        return False

    def pose(self):
        for _ in range(40):
            p = read_pose(self.pose_file)
            if p:
                return p
            time.sleep(0.05)
        raise RuntimeError("no pose from the twin")

    def run(self, steps):
        for st in steps:
            kind = st[0]
            self.log.append("%.2f %s %s" % (time.monotonic(), kind, st[1:]))
            if kind == "wait":
                self.hold(st[1])
            elif kind == "fwd":
                self.hold(st[2], linear=st[1])
            elif kind == "fwd_to":
                lvl, axis, v = st[1], st[2], st[3]
                p0 = self.pose()[axis]
                sign = 1 if v > p0 else -1
                self.hold(40.0, linear=lvl, until=lambda: sign * (self.pose()[axis] - v) >= 0)
            elif kind == "fwd_to_sweep":
                self.fwd_to_sweep(*st[1:])
            elif kind == "turn_to":
                self.turn_to(st[1])
            elif kind == "pan":
                self.hold(1.5, pan=st[1])
            elif kind == "sweep":
                self.sweep(st[1], st[2])
            else:
                raise ValueError(kind)

    def fwd_to_sweep(self, lvl, axis, v, half_deg, rate):
        """Drives to v on an axis at level lvl while the head sweeps +-half_deg at rate degrees a second (a triangle
        wave from the centre), as the real wander's cruise pans the head."""
        p0 = self.pose()[axis]
        sign = 1 if v > p0 else -1
        t0, ceiling = self.sim_now(), self.wall_ceiling(40.0)
        period = 4.0 * half_deg / rate

        def pan_now():
            ph = ((self.sim_now() - t0) % period) / period
            tri = 4.0 * ph if ph < 0.25 else (2.0 - 4.0 * ph if ph < 0.75 else 4.0 * ph - 4.0)
            return half_deg * tri

        while self.sim_now() - t0 < 40.0 and time.monotonic() < ceiling:
            self.intent(linear=lvl, pan=pan_now())
            time.sleep(0.05)
            if sign * (self.pose()[axis] - v) >= 0:
                break
        self.pan_to(0.0, rate)

    def pan_to(self, deg, rate):
        """Moves the commanded pan to deg at rate degrees a second of simulated time, a new command every 50 ms, the
        wheels stopped."""
        start = self.pan if self.pan is not None else 0.0
        seconds = max(0.05, abs(deg - start) / rate)
        t0, ceiling = self.sim_now(), self.wall_ceiling(seconds)
        while time.monotonic() < ceiling:
            frac = (self.sim_now() - t0) / seconds
            if frac >= 1.0:
                break
            self.intent(pan=start + (deg - start) * frac)
            time.sleep(0.05)
        self.intent(pan=deg)

    def sweep(self, half_deg, rate):
        """A head sweep standing still, as in the real wanders: centre, to -half, to +half, back to centre."""
        self.pan_to(-half_deg, rate)
        self.pan_to(half_deg, rate)
        self.pan_to(0.0, rate)
        self.hold(0.3)

    def turn_to(self, target_deg):
        """Pivot to a heading on the true pose: fast while far, slow near, stop short of it by the coast."""
        for _ in range(4):
            def err():
                e = target_deg - self.pose()["yaw_deg"]
                return (e + 180.0) % 360.0 - 180.0
            e = err()
            if abs(e) < 2.0:
                break
            level = 0.45 if abs(e) > 25 else 0.3
            # positive angular = left (the right wheel faster)
            self.hold(12.0, angular=math.copysign(level, e),
                      until=lambda: abs(err()) < (6.0 if level > 0.4 else 3.0) or err() * e < 0)
            self.hold(0.7)


def start(cmd, env, log_path, **kw):
    fh = open(log_path, "wb")
    return subprocess.Popen(cmd, env=env, stdout=kw.get("stdout", fh), stderr=fh), fh


class SlamRig:
    """The roverslam of a run, which a test may kill and start again while the drive goes on (`during`): each start
    is a new process with its own log (roverslam.log, roverslam.2.log, ...), the arguments the run gave and its own."""

    def __init__(self, binary, base_args, env, out, procs):
        self.binary, self.base_args, self.env, self.out, self.procs = binary, base_args, env, out, procs
        self.current: typing.Any = None
        self.ctl: typing.Any = None  # the run's Controller (set by run_scenario)
        self.starts = 0
        self.logs = []

    def launch(self, extra_args):
        self.starts += 1
        log = self.out / ("roverslam.log" if self.starts == 1 else "roverslam.%d.log" % self.starts)
        self.logs.append(log)
        proc, _ = start([self.binary, *self.base_args, *extra_args], self.env, log)
        self.procs.append(proc)
        self.current = proc
        return proc

    def kill(self):
        """SIGKILL, as a power cut would end it for the program: no handler runs. Returns the exit status."""
        self.current.send_signal(signal.SIGKILL)
        return self.current.wait(10)


def run_scenario(scenario, outdir, *, roverd, roverslam, lib, jpeg_quality=80, jpeg_gray=False,
                 wheel_mismatch=None, pan_noise=0.0, service=False, on_bus_ready=None, quiet=False, slam_conf=None,
                 slam_args=(), during=None, sensors=False, twin_extra=(), bus_listen=False, run_recordings=False,
                 before_stop=None):
    """Runs one scenario in real time and returns {"out": its directory, "ns": the bus namespace, "end": the
    twin's end pose}. `service` runs roverslam as the unit on the Pi does (no recording, the bus required);
    otherwise it records to OUTDIR/SCENARIO/rec. `on_bus_ready(ns, endpoints)` is called once roverd's session
    is up and before roverslam starts (endpoints: roverd's and roverslam's, to connect to), so that a subscriber
    is there for its first pose. With `bus_listen` it is called as on_bus_ready(ns, endpoints, listen), `listen` an
    endpoint for the client to LISTEN on (and not connect to roverslam's): roverslam connects to it as it starts, so the
    client is joined before roverslam publishes its first message. `slam_conf` is a
    dict of /etc/rover.conf settings for roverslam alone (the twin's camera, see TWIN_CAMERA); `slam_args` are
    more command-line arguments for roverslam (--map-full, --map-dump, ...); without --maps-dir a run saves nothing
    (--no-save). `during(rig)`, when given, runs on a thread while the scenario's script plays, and may kill roverslam and
    start it again through the SlamRig (it then runs as the service does, not recording). `before_stop()`, when given, is
    called once the script has ended and before roverslam is stopped, so that a client that fetches from roverslam's
    HTTP endpoint (the keyframe pictures) can finish while it is still serving."""
    sc = SCENARIOS[scenario]
    out = pathlib.Path(outdir) / scenario
    out.mkdir(parents=True, exist_ok=False)
    ns = "slamdrive" + uuid.uuid4().hex[:8]
    # Ports and the pty are this run's; nothing is shared with a roverd or twin of anyone else's.
    import socket
    zport = ports.reserve_port()
    env = dict(os.environ, ROBO_NS=ns, ROBO_ZENOH_MODE="peer", ROBO_ZENOH_SCOUTING="0",
               ROBO_ZENOH_LISTEN="tcp/127.0.0.1:%d" % zport, ROVER_CONF="/dev/null")
    env.pop("ROBO_ZENOH_CONNECT", None)
    env.setdefault("MUJOCO_GL", "egl")  # the twin renders on the CPU (Mesa llvmpipe); a given setting wins
    env.setdefault("PYOPENGL_PLATFORM", "egl")
    pose_file = str(out / "pose.json")
    twin_cmd = [sys.executable, str(HERE / "rover_twin.py"), "--lib", lib, "--world", sc["world"],
                "--start", *[str(v) for v in sc["start"]], "--dump-pose-file", pose_file, "--pose-period", "0.05",
                "--truth-log", str(out / "truth.csv"), "--jpeg-quality", str(jpeg_quality),
                "--wheel-mismatch", str(wheel_mismatch if wheel_mismatch is not None else sc.get("mismatch", 0.0)),
                "--pan-noise", str(pan_noise)]
    if jpeg_gray:
        twin_cmd.append("--jpeg-gray")
    if sensors:  # the twin's simulated gyro (rover_twin.py SimSensors) through roverslam's --sim-sensors; the recording has it
        twin_cmd += ["--sim-sensors", str(out / "sim_sensors.bin")]
        slam_args = (*slam_args, "--sim-sensors", str(out / "sim_sensors.bin"))
    twin_cmd += list(twin_extra)
    if "pan_kp" in sc:
        twin_cmd += ["--pan-kp", str(sc["pan_kp"])]
    procs: "list[typing.Any]" = []
    watch = None
    try:
        twin, twin_log = start(twin_cmd, env, out / "twin.log", stdout=subprocess.PIPE)
        procs.append(twin)
        line = twin.stdout.readline().decode()
        m = re.match(r"READY pty=(\S+) http=(\d+)", line)
        if not m:
            raise RuntimeError("twin did not start: %r (see %s)" % (line, out / "twin.log"))
        pty, http = m.group(1), int(m.group(2))
        roverd_proc, _ = start([roverd, "--serial", pty, "--camera", "mast=http://127.0.0.1:%d/mast.mjpg" % http,
                                "--simulated", "--description-commit", "slam_drive"], env, out / "roverd.log")
        procs.append(roverd_proc)
        deadline = time.monotonic() + 10
        while time.monotonic() < deadline:
            try:
                socket.create_connection(("127.0.0.1", zport), timeout=0.2).close()
                break
            except OSError:
                time.sleep(0.1)
        if roverd_proc.poll() is not None:
            raise RuntimeError("roverd exited (%s) before its bus port %d was open; roverd.log tail:\n%s" % (
                roverd_proc.returncode, zport, (out / "roverd.log").read_text(errors="replace")[-2500:]))
        ctl = Controller("tcp/127.0.0.1:%d" % zport, ns, pose_file, human=bool(sc.get("human")))
        ctl.take()
        # roverslam connects to roverd's session and listens on a loopback port of its own (the same port is
        # roverd's): peers reach each other directly, so a subscriber that is not roverd (a test's client) needs
        # no gossip, which only advertises addresses on real interfaces (the gate's network namespace has none)
        sport = ports.reserve_port()
        slam_env = dict(env, ROBO_ZENOH_LISTEN="tcp/127.0.0.1:%d" % sport)
        if slam_conf:
            if any(a in twin_cmd for a in ("--pan-kp",)):  # a fast head follows its command: no servo lag to model
                slam_conf = dict(slam_conf, **FAST_HEAD)
            conf_path = out / "slam.conf"
            conf_path.write_text("".join("%s = %s\n" % kv for kv in slam_conf.items()))
            slam_env["ROVER_CONF"] = str(conf_path)
        if on_bus_ready is not None and bus_listen:
            # The client listens, and roverslam connects to it as it opens its session: the client has joined before
            # roverslam can publish anything. A client that connects to roverslam's own port, which is not open until
            # roverslam starts, retries after a second or more and, on a busy host, misses the first messages (the
            # first map message, which the schema says is a full map: rover-bot#77).
            lport = ports.reserve_port()
            listen_ep = "tcp/127.0.0.1:%d" % lport
            slam_env["ROBO_ZENOH_CONNECT"] = "tcp/127.0.0.1:%d,%s" % (zport, listen_ep)   # the environment's wins over --bus-connect
            on_bus_ready(ns, ["tcp/127.0.0.1:%d" % zport, "tcp/127.0.0.1:%d" % sport], listen_ep)
        elif on_bus_ready is not None:
            on_bus_ready(ns, ["tcp/127.0.0.1:%d" % zport, "tcp/127.0.0.1:%d" % sport])
        # The unit's arguments on the Pi are `--no-record --require-bus --status 60` (pi/roverslam.service); the
        # twin has no IMU, so --no-imu. Otherwise it records, as it always did here.
        mode = ["--no-record", "--require-bus"] if service or during is not None else ["--record", str(out / "rec")]
        if run_recordings:  # the unit as deployed: slam_record_dir (in slam_conf) records each run, and a hand drive (rover-bot#46)
            mode = ["--require-bus"]
        # A run saves nothing unless it is given a maps directory: the tests must not write to the machine's /var/lib/rover.
        save_args = [] if any(a == "--maps-dir" for a in slam_args) else ["--no-save"]
        rig = SlamRig(roverslam, [*mode, "--url", "http://127.0.0.1:%d/mast.mjpg" % http, "--no-imu", "--bus-connect",
                                  "tcp/127.0.0.1:%d" % zport, "--status", "0", *save_args], slam_env, out, procs)
        rig.ctl = ctl  # a `during` thread may move the rover while roverslam is down (the script has ended by then)
        rig.launch(list(slam_args))
        slam = rig.current
        watch = starved.Watch(procs, out)
        time.sleep(1.0)
        t0 = time.monotonic()
        helper = None
        if during is not None:
            import threading
            helper = threading.Thread(target=during, args=(rig,), name="slam-rig", daemon=True)
            helper.start()
        ctl.run(sc["script"])
        ctl.hold(0.3)
        elapsed = time.monotonic() - t0
        if helper is not None:
            helper.join(timeout=120)
        if before_stop is not None:
            before_stop()
        watch.stop()
        slam = rig.current
        slam.send_signal(signal.SIGTERM)
        try:
            slam.wait(15)
        except subprocess.TimeoutExpired:
            slam.kill()
        end = ctl.pose()
        (out / "run.txt").write_text("scenario %s\nworld %s\nstart %s\nmismatch %s\nscript %s\nran %.1f s\nend pose %s\n"
                                     % (scenario, sc["world"], sc["start"], sc.get("mismatch", 0), sc["script"],
                                        elapsed, end))
        if not quiet:
            print("%s: %.1f s, end pose x %.3f y %.3f yaw %.1f" % (scenario, elapsed, end["x"], end["y"], end["yaw_deg"]))
        return {"out": out, "ns": ns, "end": end, "slam_exit": slam.returncode, "rig": rig}
    finally:
        if watch is not None:
            watch.stop()
        for p in reversed(procs):
            if p.poll() is None:
                p.send_signal(signal.SIGTERM)
        for p in procs:
            try:
                p.wait(10)
            except subprocess.TimeoutExpired:
                p.kill()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("scenario", nargs="?")
    ap.add_argument("outdir", nargs="?")
    ap.add_argument("--list", action="store_true")
    ap.add_argument("--roverd", default=str(REPO / "build/roverd/roverd"))
    ap.add_argument("--roverslam", default=str(REPO / "build/roverslam/roverslam"))
    ap.add_argument("--lib", default=str(REPO / "build/librover_core.so"))
    ap.add_argument("--jpeg-quality", type=int, default=80)
    ap.add_argument("--jpeg-gray", action="store_true", help="grey JPEGs (smaller; the front end decodes grey)")
    ap.add_argument("--wheel-mismatch", type=float, default=None)
    ap.add_argument("--pan-noise", type=float, default=0.0)
    ap.add_argument("--sensors", action="store_true", help="the twin's simulated gyro (needs slam_odom_profile=twin: it is set)")
    ap.add_argument("--service", action="store_true",
                    help="run roverslam as the service does (no recording, the bus required) instead of recording")
    ap.add_argument("--slam-arg", action="append", default=[], help="an argument for roverslam (repeat; a value is another --slam-arg), e.g. --slam-arg=--maps-dir")
    ap.add_argument("--twin-arg", action="append", default=[], help="an argument for rover_twin.py (repeat), e.g. --twin-arg=--pan-kp --twin-arg=5")
    args = ap.parse_args()
    if args.list:
        for k, v in SCENARIOS.items():
            print("%-16s world %-8s start %s mismatch %s" % (k, v["world"], v["start"], v.get("mismatch", 0)))
        return 0
    if args.scenario not in SCENARIOS or not args.outdir:
        ap.error("SCENARIO (see --list) and OUTDIR")
    run_scenario(args.scenario, args.outdir, roverd=args.roverd, roverslam=args.roverslam, lib=args.lib,
                 jpeg_quality=args.jpeg_quality, jpeg_gray=args.jpeg_gray, wheel_mismatch=args.wheel_mismatch,
                 pan_noise=args.pan_noise, service=args.service, slam_conf=TWIN_CAMERA if args.sensors else None,
                 sensors=args.sensors, slam_args=tuple(args.slam_arg), twin_extra=tuple(args.twin_arg))
    return 0


if __name__ == "__main__":
    sys.exit(main())
