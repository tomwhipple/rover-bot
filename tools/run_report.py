#!/usr/bin/env python3
"""A plain-text report of one exploring run, from its recording alone (rover-bot#46).

    tools/run_report.py RUN_DIR [--out DIR] [--trace FILE] [--lab-root DIR] [--session NAME] [--no-frames]
    make slam-report REC=<id>|last       (the run from the lab's sessions; slam-fetch's copy only when the lab cannot give it)

RUN_DIR is a recording the service made for one run (pi/slam/run_recording.hpp): explore-trace.csv (the explorer's trace, 10 rows a second;
`--trace` names it when it is somewhere else, as in a recording made by hand with --explore-trace), odom.csv (the filter's row for each camera
frame), meta.txt, events.bin (the IMU's reports) and run.txt (the MapCommand's limits, the map, how it ended). The report is printed and written
to OUT/report.txt (OUT defaults to RUN_DIR/report). `make slam-report REC=` gives it the run as robo-control's reader extracts it from the lab's
sessions (tools/slam_run.py view, into ~/rover-data/lab-runs/<id>); the report's second line says where the run came from: the lab's sessions
(lab-record.txt, with its holes) or a copy of the rover's own files, the fallback until rover-bot#163 step 10 retires slam-fetch.

It says: the time line of the explorer's phases; for each straight leg its length by the estimate, how well the heading (the filter's, with the
gyro) held against the wanted one after the first second, the peak turn rate, and how it ended (goal, range stop at N cm, stuck, the run's end);
for each pivot what was asked and what was turned, the overshoot and the reversals; every stuck and range stop with the readings that caused it;
the gaps in the gyro; the wheel gains (min, max, end). The trace's headings and turn rates are radians; they are printed in degrees.

When a lab-camera session covers the run (~/lab-sessions/robo/<session>/video/lab-emeet-*.frames.csv beside the .mjpg files, rows
`capture_ns,offset,length`; the recording's meta.txt, or for a run from the lab's sessions its run.txt, has started_wall_ns and started_boot_ns,
which put the run's boot-clock times on the wall clock), the frames at each leg's start, middle and end and at each stuck or stop are written to OUT/frames/ as JPEGs, so that a claim of
"stuck" can be checked by eye: the estimate may say the rover did not move while the lab camera shows that it did.
"""
from __future__ import annotations

import argparse
import csv
import glob
import math
import os
import struct
import sys
from dataclasses import dataclass, field

STOP_CM = 32.0           # the explorer's sonar stop (ExploreConfig::stop_cm)
GYRO_GAP_MS = 50.0       # slam_gyro_gap_ms: no gyro integration across a gap longer than this
TURN_RATE_DEADBAND = 0.14  # rad/s: under this a pivot's rate is not "turning" when counting reversals
SETTLE_S = 0.8           # a pivot's heading is read this long after its command ends (the rover coasts on)
EV_IMU, EV_IMU_RESTART, EV_STREAM = 16, 17, 18

NAN = float("nan")


def wrap(a: float) -> float:
    return (a + math.pi) % (2 * math.pi) - math.pi


def deg(a: float) -> float:
    return math.degrees(a)


def num(row: dict, key: str) -> float:
    try:
        return float(row[key])
    except (KeyError, ValueError, TypeError):
        return NAN


def inum(row: dict, key: str) -> int:
    v = num(row, key)
    return 0 if math.isnan(v) else int(v)


def read_csv(path: str) -> list[dict]:
    with open(path, newline="") as f:
        return list(csv.DictReader(f))


def read_kv(path: str) -> dict[str, str]:
    out: dict[str, str] = {}
    try:
        with open(path) as f:
            for line in f:
                if "=" in line:
                    k, v = line.rstrip("\n").split("=", 1)
                    out[k] = v
    except OSError:
        pass
    return out


@dataclass
class Row:
    t: float
    phase: str
    x: float
    y: float
    h: float
    v: float
    w: float
    flags: int
    rng: float
    pan: float
    lin: float
    ang: float
    legs: int
    stations: int
    stucks: int
    gyro: int
    want: float
    leg_m: float
    # the camera's reading and the last stop's (docs/2026-12-09-camera-stops-real.md; a trace from before it has none of these: stop_n is -1)
    stop_n: int = -1
    stop_by: str = ""
    stop_range_cm: float = NAN
    stop_bearing: float = NAN
    stop_need_cm: float = NAN
    stop_along_m: float = NAN
    stop_frame_ms: float = NAN
    cam_foot_cm: float = NAN
    cam_vouch: int = -1
    home: str = ""  # going home (rover-bot#149): "approach", "search", "final" or "parked"; empty when the run was not going home


def load_trace(path: str) -> list[Row]:
    rows = []
    for r in read_csv(path):
        rows.append(Row(num(r, "t_s"), r.get("phase", ""), num(r, "x"), num(r, "y"), num(r, "heading"), num(r, "v"), num(r, "w"),
                        int(num(r, "flags")) if not math.isnan(num(r, "flags")) else 0, num(r, "range_cm"), num(r, "pan"), num(r, "cmd_lin"),
                        num(r, "cmd_ang"), inum(r, "legs"), inum(r, "stations"), inum(r, "stucks"),
                        int(num(r, "gyro")) if not math.isnan(num(r, "gyro")) else 1, num(r, "want"), num(r, "leg_m"),
                        inum(r, "stop_n") if "stop_n" in r else -1, r.get("stop_by", "") if r.get("stop_by", "") != "none" else "",
                        num(r, "stop_range_cm"), num(r, "stop_bearing"), num(r, "stop_need_cm"), num(r, "stop_along_m"), num(r, "stop_frame_ms"),
                        num(r, "cam_foot_cm"), inum(r, "cam_vouch") if "cam_vouch" in r else -1, r.get("home", "") or ""))
    return rows


@dataclass
class Segment:
    phase: str
    i0: int
    i1: int  # inclusive
    rows: list[Row] = field(default_factory=list)

    @property
    def t0(self) -> float:
        return self.rows[0].t

    @property
    def t1(self) -> float:
        return self.rows[-1].t


def segments(rows: list[Row]) -> list[Segment]:
    out: list[Segment] = []
    start = 0
    for i in range(1, len(rows) + 1):
        if i == len(rows) or rows[i].phase != rows[start].phase:
            out.append(Segment(rows[start].phase, start, i - 1, rows[start:i]))
            start = i
    return out


# ---------------------------------------------------------------------------------------------------------------------
@dataclass
class Event:
    """Something to look at in the lab camera: a leg's start, middle, end, a stuck, a range stop."""
    name: str
    t_boot: float
    what: str


class Report:
    def __init__(self, run_dir: str, trace_path: str, out_dir: str) -> None:
        self.dir = run_dir
        self.out = out_dir
        self.lines: list[str] = []
        self.meta = read_kv(os.path.join(run_dir, "meta.txt"))
        self.run = read_kv(os.path.join(run_dir, "run.txt"))
        self.trace = load_trace(trace_path)
        self.trace_path = trace_path
        odom_path = os.path.join(run_dir, "odom.csv")
        self.odom = read_csv(odom_path) if os.path.exists(odom_path) else []
        self.odom_t = [num(r, "t_ns") / 1e9 for r in self.odom]
        self.segs = segments(self.trace)
        # who chose where to go next and why (rover-bot#148): the run's explore-decisions.csv, or the one beside a trace named by hand
        dec_path = os.path.join(run_dir, "explore-decisions.csv")
        if not os.path.exists(dec_path):
            dec_path = trace_path + ".decisions.csv"
        self.decisions = read_csv(dec_path) if os.path.exists(dec_path) else []
        self.events: list[Event] = []
        self.stucks = 0
        self.range_stops = 0
        self.camera_stop_frames: list[tuple[int, float, str]] = []  # (number, the frame's sensor time in ms on the boot clock, what it said)

    def p(self, text: str = "") -> None:
        self.lines.append(text)

    # -- the clocks -------------------------------------------------------------------------------------------
    def wall_of(self, t_boot: float) -> float | None:
        # the recorder's own pair (meta.txt), else the run's (run.txt): a run from the lab's sessions has only the latter
        for kv in (self.meta, self.run):
            try:
                return int(kv["started_wall_ns"]) / 1e9 + (t_boot - int(kv["started_boot_ns"]) / 1e9)
            except (KeyError, ValueError):
                continue
        return None

    def source(self) -> str:
        """Where the run directory came from, in words: the lab's sessions (robo-control's reader wrote lab-record.txt)
        or a copy of the rover's own files (slam-fetch, retired by rover-bot#163 step 10)."""
        rec: dict[str, list[str]] = {}
        try:
            with open(os.path.join(self.dir, "lab-record.txt")) as f:
                for line in f:
                    if "=" in line:
                        k, v = line.rstrip("\n").split("=", 1)
                        rec.setdefault(k, []).append(v)
        except OSError:
            return ("a copy of the rover's own run directory (slam-fetch), not the lab's record: a fallback until "
                    "rover-bot#163 step 10 retires slam-fetch")
        sessions = ", ".join(os.path.basename(s.rstrip("/")) for s in rec.get("session", [])) or "?"
        holes = (rec.get("holes") or ["?"])[0]
        return "the lab's sessions (%s), %s hole(s)%s" % (sessions, holes, "" if holes == "0" else ": see lab-record.txt")

    def rel(self, t: float) -> float:
        return t - self.trace[0].t

    # -- the parts --------------------------------------------------------------------------------------------
    def header(self) -> None:
        tr = self.trace
        self.p("RUN REPORT: %s" % os.path.basename(os.path.abspath(self.dir)))
        self.p("  from %s" % self.source())
        w0 = self.wall_of(tr[0].t)
        when = ""
        if w0 is not None:
            import datetime
            when = " (starts %s UTC)" % datetime.datetime.fromtimestamp(w0, datetime.timezone.utc).strftime("%Y-%m-%d %H:%M:%S")
        self.p("  the explorer's trace: %d rows over %.1f s%s, from %s" % (len(tr), tr[-1].t - tr[0].t, when, self.trace_path))
        if self.run:
            for k, label in (("started_by", "started by"), ("requester", "requester"), ("asked_box", "box asked (min x y, max x y)"),
                             ("asked_time_limit_s", "time limit asked, s"), ("asked_speed_cap_mps", "speed cap asked, m/s"), ("box", "box in force"),
                             ("time_limit_s", "time limit in force, s"), ("cruise_mps", "cruise speed, m/s"), ("map_id", "map"), ("map_dir_name", "map directory"),
                             ("end_reason", "ended"), ("end_text", "end text"), ("path_m", "path, m (the explorer's)"), ("stucks", "stucks"),
                             ("range_sensor", "range sensor"), ("range_stops", "range stops"),
                             ("director", "who chooses where next"), ("rank", "the own rule ranks by"), ("decisions", "decisions"),
                             ("decisions_asked", "decisions asked of the director"), ("choices_director", "chosen by the director"),
                             ("choices_late", "own pick, the director late"), ("choices_invalid", "own pick, the choice invalid"),
                             ("choices_none_heard", "own pick, no director heard"), ("director_differed", "the director chose other than the rover's own"),
                             ("wait_total_s", "stood waiting for the director, s"), ("wait_max_s", "longest wait, s"),
                             ("range_stops_camera", "range stops by the camera"), ("camera_blind_legs", "legs the camera could not vouch for"),
                             ("camera_nofloor_stops", "stops for a picture with no floor in it")):
                if k in self.run and self.run[k] != "":
                    self.p("  %-30s %s" % (label, self.run[k]))
        else:
            self.p("  (no run.txt: the limits and the end reason are not known)")
        if self.meta:
            frames = self.meta.get("frames_written") or self.meta.get("frames_received") or "?"
            self.p("  recording: %s frames, imu %s, %s s" % (frames, self.meta.get("imu_status", "?"), self.meta.get("duration_s", "?")))
        self.p()

    def timeline(self) -> None:
        self.p("TIME LINE (seconds from the first trace row; x, y in m and heading in degrees in the map's frame, the estimate's)")
        for s in self.segs:
            a, b = s.rows[0], s.rows[-1]
            extra = ""
            if s.phase in ("turn", "drive", "backoff"):
                extra = "  %+.1f deg -> %+.1f deg, %.2f m" % (deg(a.h), deg(b.h), math.hypot(b.x - a.x, b.y - a.y))
            gy = sum(1 for r in s.rows if r.gyro == 0)
            if gy:
                extra += "  (gyro away in %d of %d rows)" % (gy, len(s.rows))
            self.p("  %6.1f s  %5.1f s  %-8s at (%.2f, %.2f) %+.0f deg%s" % (self.rel(s.t0), s.t1 - s.t0 + 0.1, s.phase, a.x, a.y, deg(a.h), extra))
        self.p()

    def go_home(self) -> None:
        """GO HOME (rover-bot#149, docs/2026-12-10-go-home.md): the phases of the trace's `home` column, and run.txt's home_run_* counters (the park error
        the run estimated: the owner tapes the real place after a run and compares, so every run measures its own drift)."""
        hk = {k[len("home_run_"):]: v for k, v in self.run.items() if k.startswith("home_run_")}
        phased = [r for r in self.trace if r.home]
        if not hk and not phased:
            return
        self.p("GO HOME")
        if hk:
            self.p("  mode %s, went home %s, parked %s, marker %s, park error estimated %s m" %
                   (hk.get("mode", "?"), "yes" if hk.get("went_home") == "1" else "no", "yes" if hk.get("parked") == "1" else "NO",
                    "SEEN" if hk.get("marker_seen") == "1" else "not seen", hk.get("park_error_m", "?")))
            self.p("  seconds: approach %s, search %s, final %s" % (hk.get("approach_s", "?"), hk.get("search_s", "?"), hk.get("final_s", "?")))
            self.p("  goto plans %s (legs %s, no way %s); approach legs %s, near looks %s, staging fallbacks %s (bearing %s deg)" %
                   (hk.get("goto_plans", "?"), hk.get("goto_legs", "?"), hk.get("goto_no_way", "?"), hk.get("approach_legs", "?"),
                    hk.get("near_looks", "?"), hk.get("stage_fallbacks", "?"), hk.get("stage_bearing_deg", "?")))
            self.p("  sightings %s (dropped by a frame change %s, replans after a fix %s); search pivots %s; final legs %s, tape feet exempted %s; "
                   "not seen %s, park pivots %s" %
                   (hk.get("sightings", "?"), hk.get("sightings_dropped", "?"), hk.get("replans_after_fix", "?"), hk.get("search_pivots", "?"),
                    hk.get("final_legs", "?"), hk.get("feet_exempt", "?"), hk.get("not_seen", "?"), hk.get("park_pivots", "?")))
            if "scale" in hk:
                self.p("  the pose's scale (true travel over the pose's): from the fixes x%s (%s stretches), the final leg x%s (%s updates from the marker's own range)" %
                       (hk.get("scale", "?"), hk.get("scale_stretches", "?"), hk.get("leg_scale", "?"), hk.get("servo_updates", "?")))
            if "leg_stalls" in hk:
                self.p("  final leg: %s stalls (the marker's range not closing as the pose travelled); at the park the pose %s m from where the leg would end "
                       "on the marker" % (hk.get("leg_stalls", "?"), hk.get("park_off_m", "?")))
        if self.run.get("end_text"):
            self.p("  ended: %s" % self.run["end_text"])
        start = 0
        for i in range(1, len(phased) + 1):
            if i == len(phased) or phased[i].home != phased[start].home:
                a, b = phased[start], phased[i - 1]
                self.p("  %6.1f s  %5.1f s  %-8s from (%.2f, %.2f) %+.0f deg to (%.2f, %.2f) %+.0f deg, %.2f m" %
                       (self.rel(a.t), b.t - a.t + 0.1, a.home, a.x, a.y, deg(a.h), b.x, b.y, deg(b.h), math.hypot(b.x - a.x, b.y - a.y)))
                start = i
        self.p()

    def _ranges(self, rows: list[Row]) -> str:
        return " ".join("%.0f" % r.rng for r in rows if not math.isnan(r.rng))

    def _odom_near(self, t: float) -> dict | None:
        """The filter's row for the frame just before t."""
        if not self.odom:
            return None
        lo, hi = 0, len(self.odom_t)
        while lo < hi:
            mid = (lo + hi) // 2
            if self.odom_t[mid] <= t:
                lo = mid + 1
            else:
                hi = mid
        return self.odom[max(0, lo - 1)]

    def _stuck_readings(self, seg: Segment) -> str:
        last = [r for r in seg.rows if r.t > seg.t1 - 1.0]
        mean_v = sum(r.v for r in last) / max(1, len(last))
        mean_lin = sum(r.lin for r in last) / max(1, len(last))
        flagged = next((r for r in seg.rows if r.flags & 1), None)
        bits = ["the last second: wheels asked %.2f, the estimate's speed %.3f m/s" % (mean_lin, mean_v)]
        if flagged is not None:
            bits.append("STUCK flag from +%.1f s into the leg" % (flagged.t - seg.t0))
        o = self._odom_near(seg.t1)
        if o is not None:
            bits.append("filter: stuck for %.1f s, floor fit %.3f m/s against %.3f expected, gains %.3f/%.3f, wheels driven %s" % (
                num(o, "stuck_s"), num(o, "meas_v_mps"), num(o, "pred_v_mps"), num(o, "gain_l"), num(o, "gain_r"),
                "yes" if o.get("driven") == "1" else "no"))
        return "; ".join(bits)

    def legs(self) -> None:
        self.p("STRAIGHT LEGS (drive phases)")
        n = 0
        total_est = 0.0
        for k, s in enumerate(self.segs):
            if s.phase != "drive" or len(s.rows) < 3:
                continue
            n += 1
            a, b = s.rows[0], s.rows[-1]
            length = math.hypot(b.x - a.x, b.y - a.y)
            total_est += length
            have_want = not math.isnan(a.want)
            want = a.want if have_want else a.h
            late = [wrap(r.h - want) for r in s.rows if r.t - s.t0 > 1.0]
            first = [abs(wrap(r.h - want)) for r in s.rows if r.t - s.t0 <= 1.0]
            peak_w = max(abs(r.w) for r in s.rows if not math.isnan(r.w))
            nxt = self.segs[k + 1] if k + 1 < len(self.segs) else None
            end, kind, detail = self._leg_end(s, nxt, length)
            planned = " (%.2f m planned)" % a.leg_m if not math.isnan(a.leg_m) and a.leg_m > 0 else ""
            held = "heading within %.1f deg of the wanted after the first second (mean %+.1f)" % (
                deg(max(abs(d) for d in late)) if late else NAN, deg(sum(late) / len(late)) if late else NAN)
            self.p("  leg %d at %.1f s: %.1f s, %.2f m by the estimate%s; %s%s; moved off the wanted heading %.1f deg in the first second; "
                   "peak turn rate %.0f deg/s; ended: %s" % (
                       n, self.rel(s.t0), s.t1 - s.t0 + 0.1, length, planned, held, "" if have_want else " (wanted = the heading it started on: this trace has no wanted heading)",
                       deg(max(first)) if first else NAN, deg(peak_w), end))
            if detail:
                self.p("      %s" % detail)
            why = self._chosen_by(s.t0)
            if why:
                self.p("      %s" % why)
            tag = "leg%02d" % n
            self.events.append(Event(tag + "-start", s.t0, "leg %d starts" % n))
            if kind in ("stuck", "range"):
                self.events.append(Event(tag + "-mid", (s.t0 + s.t1) / 2, "leg %d, half way" % n))
                self.events.append(Event(tag + ("-stuck" if kind == "stuck" else "-rangestop"), s.t1,
                                         "leg %d: %s" % (n, "STUCK" if kind == "stuck" else "range stop")))
                if nxt is not None and nxt.phase == "backoff":
                    self.events.append(Event(tag + "-backed", nxt.t1, "leg %d: after backing off" % n))
            else:
                self.events.append(Event(tag + "-end", s.t1, "leg %d ends" % n))
        if n == 0:
            self.p("  none")
        else:
            self.p("  %d leg(s), %.2f m by the estimate in all; %d stuck, %d range stop(s)" % (n, total_est, self.stucks, self.range_stops))
        self.p()

    def _chosen_by(self, t: float) -> str:
        """The newest decision made at or before t (a leg's start): who chose the frontier, which, how long the rover stood, and the words."""
        best = None
        for d in self.decisions:
            if num(d, "t_s") <= t + 0.05:
                best = d
        if best is None:
            return ""
        asked = inum(best, "asked")
        stood = ", stood %.1f s waiting for the director" % num(best, "waited_s") if asked else ""
        decision = "decision %s" % best["decision"] if asked else "not asked"
        return "frontier #%s chosen by %s (%s%s): %s" % (best["taken_id"], best["source"], decision, stood, best["reason"])

    def decisions_section(self) -> None:
        """Every decision of the run, and the totals: by source, how often the director differed from the rover's own pick, the waits."""
        if not self.decisions:
            return
        self.p("WHERE NEXT: who chose, and why (the explorer's decisions: explore-decisions.csv)")
        by: dict[str, int] = {}
        waits: list[float] = []
        differed = 0
        for d in self.decisions:
            src = d["source"]
            by[src] = by.get(src, 0) + 1
            asked = inum(d, "asked")
            if asked:
                waits.append(num(d, "waited_s"))
            if src == "director" and d["taken_id"] != d["own_id"]:
                differed += 1
            self.p("  %8.1f s  %-10s %s  of %s offered (%s reachable), the rover's own pick #%s, took #%s%s%s: %s" % (
                self.rel(num(d, "t_s")), src, ("decision %s" % d["decision"]) if asked else "not asked", d["offered"], d["reachable"], d["own_id"],
                d["taken_id"], ", stood %.1f s" % num(d, "waited_s") if asked else "", ", %s" % d["director"] if d.get("director") else "", d["reason"]))
        mean = sum(waits) / len(waits) if waits else 0.0
        self.p("  %d decision(s), %d asked of the director; by source: %s; the director's choice differed from the rover's own %d time(s); "
               "stood waiting %.1f s in all (mean %.2f s, longest %.2f s)" % (
                   len(self.decisions), len(waits), ", ".join("%s %d" % kv for kv in sorted(by.items())), differed, sum(waits), mean,
                   max(waits) if waits else 0.0))
        self.p()

    def _camera_stop(self, s: Segment, nxt: Segment, length: float) -> tuple[str, str, str] | None:
        """A leg that a stop ended (the trace's stop_n rose between its last row and the first rows after it) by the camera: the camera's own reading,
        as the explorer logged it: nearest floor end, its bearing, the stop distance in force. None for any other end (or a trace with no stop columns)."""
        before = s.rows[-1].stop_n
        if before < 0:
            return None
        after = max((r for r in nxt.rows[:4]), key=lambda r: r.stop_n)
        if after.stop_n <= before or after.stop_by != "camera":
            return None
        frame = " (the camera frame is at %.3f s on the boot clock)" % (after.stop_frame_ms / 1000.0) if not math.isnan(after.stop_frame_ms) and after.stop_frame_ms > 0 else ""
        words = "camera stop: nearest floor end %.2f m at bearing %+.0f deg, stop distance %.2f m, %.2f m into the leg%s" % (
            after.stop_range_cm / 100.0, after.stop_bearing, after.stop_need_cm / 100.0, after.stop_along_m, "" if nxt.phase == "backoff" else ", no back-off (it had not moved)")
        self.range_stops += 1
        if not math.isnan(after.stop_frame_ms) and after.stop_frame_ms > 0 and all(f[1] != after.stop_frame_ms for f in self.camera_stop_frames):
            self.camera_stop_frames.append((len(self.camera_stop_frames) + 1, after.stop_frame_ms, words))
        return words, "range", "the camera, not the sonar (the sonar column is 0 with no sonar)%s; it vouched for the way on the last frame before: %s" % (
            frame, {1: "yes", 0: "no", -1: "not in the trace"}.get(s.rows[-1].cam_vouch, "?"))

    def _leg_end(self, s: Segment, nxt: Segment | None, length: float) -> tuple[str, str, str]:
        """(words, kind, the readings): kind is stuck, range, goal, limit, other."""
        last = s.rows[-1]
        if nxt is None:
            return "the trace ends in the leg", "other", ""
        cs = self._camera_stop(s, nxt, length)
        if cs is not None:
            return cs
        if nxt.phase == "backoff":
            stuck_before = last.stucks
            stuck_after = max(r.stucks for r in nxt.rows[:3])
            near = [r for r in s.rows[-4:] + nxt.rows[:2] if not math.isnan(r.rng) and 0 < r.rng]
            low = min((r.rng for r in near), default=NAN)
            if stuck_after > stuck_before:
                self.stucks += 1
                return "STUCK (the explorer's stuck count rose to %d; the estimate moved %.2f m in the leg)" % (stuck_after, length), "stuck", self._stuck_readings(s)
            if not math.isnan(low) and low < STOP_CM:
                self.range_stops += 1
                return "range stop at %.0f cm" % low, "range", "sonar over the last 0.6 s and the first backing off, cm: %s (the stop is under %.0f cm twice in a row, with the head centred)" % (
                    self._ranges(s.rows[-6:] + nxt.rows[:2]), STOP_CM)
            return "backed off, no stuck count and no short range in the trace (lost, or a pivot's give-up)", "other", \
                "sonar, cm: %s" % self._ranges(s.rows[-6:] + nxt.rows[:2])
        if nxt.phase == "finish":
            why = self.run.get("end_reason")
            return "the run ended while driving (%s)" % (why or "reason not recorded"), "limit", ""
        planned = last.leg_m
        if not math.isnan(planned) and planned > 0:
            if length >= planned - 0.08:
                return "goal (%.2f m of %.2f m planned)" % (length, planned), "goal", ""
            if nxt.phase == "turn":
                return "heading error: it turned again after %.2f m of %.2f m planned" % (length, planned), "other", ""
            return "short of the goal (%.2f m of %.2f m planned): abandoned (no progress, or the map changed under the leg)" % (length, planned), "other", ""
        return "goal, or abandoned: this trace has no planned length (next phase: %s)" % nxt.phase, "goal", ""

    def pivots(self) -> None:
        self.p("PIVOTS (turn phases)")
        n = 0
        for k, s in enumerate(self.segs):
            if s.phase != "turn" or len(s.rows) < 2:
                continue
            n += 1
            a, b = s.rows[0], s.rows[-1]
            nxt = self.segs[k + 1] if k + 1 < len(self.segs) else None
            settle = b.h
            if nxt is not None:
                after = [r for r in nxt.rows if r.t - b.t <= SETTLE_S] or nxt.rows[:1]
                settle = after[-1].h
            turned = wrap(settle - a.h)
            has_want = not math.isnan(a.want)
            asked = wrap(a.want - a.h) if has_want else NAN
            ws = [r.w for r in s.rows if not math.isnan(r.w)]
            rev, sign = 0, 0
            for w in ws:
                sg = (w > TURN_RATE_DEADBAND) - (w < -TURN_RATE_DEADBAND)
                if sg and sign and sg != sign:
                    rev += 1
                if sg:
                    sign = sg
            direction = 1 if (asked if has_want else turned) >= 0 else -1
            peak = max(h_ for h_ in [direction * wrap(r.h - a.h) for r in s.rows + (nxt.rows[:8] if nxt else [])])
            over_peak = peak - abs(asked) if has_want else NAN  # the furthest it went, past what was asked
            gy = sum(1 for r in s.rows if r.gyro == 0)
            ended = ""
            if nxt is not None and nxt.phase == "backoff" and max(r.stucks for r in nxt.rows[:3]) > b.stucks:
                ended = "; BLOCKED: the pivot stalled and the explorer backed off"
                self.stucks += 1
                self.events.append(Event("pivot%02d-blocked" % n, s.t1, "pivot %d blocked" % n))
            self.p("  pivot %d at %.1f s: %.1f s, from %+.1f deg; asked %s; turned %+.1f deg by the estimate (%.1f deg at the command's end, then it coasted to %+.1f deg); "
                   "overshoot %s; %d reversal(s); peak rate %.0f deg/s%s%s" % (
                       n, self.rel(s.t0), s.t1 - s.t0 + 0.1, deg(a.h),
                       ("%+.1f deg (to %+.1f)" % (deg(asked), deg(wrap(a.want)))) if has_want else "(not in this trace: no wanted heading)",
                       deg(turned), deg(wrap(b.h - a.h)), deg(settle),
                       ("%+.1f deg past what was asked (the settled heading against the target: %+.1f deg)" % (deg(over_peak), deg(wrap(settle - a.want)))) if has_want
                       else ("%+.1f deg of coast after the command ended" % deg(wrap(settle - b.h))),
                       rev, deg(max(abs(w) for w in ws)) if ws else NAN, (" (gyro away in %d rows)" % gy) if gy else "", ended))
        if n == 0:
            self.p("  none")
        self.p()

    def stops(self) -> None:
        self.p("EVERY STUCK AND RANGE STOP, with the readings")
        any_ = False
        for k, s in enumerate(self.segs):
            if s.phase != "drive":
                continue
            nxt = self.segs[k + 1] if k + 1 < len(self.segs) else None
            if nxt is None or (nxt.phase != "backoff" and s.rows[-1].stop_n < 0):  # (a camera stop that had not moved has no back-off)
                continue
            saved = (self.stucks, self.range_stops)  # (the counters are the legs section's)
            _, kind, detail = self._leg_end(s, nxt, math.hypot(s.rows[-1].x - s.rows[0].x, s.rows[-1].y - s.rows[0].y))
            self.stucks, self.range_stops = saved
            if kind in ("stuck", "range"):
                any_ = True
                a = s.rows[-1]
                self.p("  +%.1f s: %s at (%.2f, %.2f), heading %+.0f deg, after %.2f m by the estimate" % (
                    self.rel(s.t1), "STUCK" if kind == "stuck" else "RANGE STOP", a.x, a.y, deg(a.h),
                    math.hypot(a.x - s.rows[0].x, a.y - s.rows[0].y)))
                self.p("      %s" % detail)
        if not any_:
            self.p("  none")
        self.p()

    def corrections(self, path: str | None) -> None:
        """Every pose fix the station corrector offered the filter: applied, watched, or refused with its reason (roverslam --corrections-trace)."""
        self.p("POSE CORRECTIONS (stations matched against the earlier ones; a place fix lowers the filter's sd, a refusal says why)")
        if path is None or not os.path.exists(path):
            self.p("  none: no corrections trace (roverslam --corrections --pose-fix on --corrections-trace FILE; --corrections FILE here)")
            self.p()
            return
        rows = [r for r in read_csv(path) if r.get("kind") == "P" and r.get("ok") == "1"]
        stations = [r for r in read_csv(path) if r.get("kind") == "S"]
        self.p("  %d stations, %d accepted pair matches" % (len(stations), len(rows)))
        ck = {k: v for k, v in self.run.items() if k.startswith("corr_") or k == "corrections_mode"}
        if ck:  # the corrector's own record of this run (roverslam slam_corrections = shadow|on; corrections.csv beside odom.csv)
            self.p("  corrector mode %s: %s candidates, %s accepted, %s refused, %s edges (%s rejected by the graph), %s changes of the correction; it %s have moved the map by %s m in all (largest step %s m)" % (
                ck.get("corrections_mode", "?"), ck.get("corr_candidates", "?"), ck.get("corr_pairs_accepted", "?"), ck.get("corr_pairs_refused", "?"), ck.get("corr_edges_added", "?"),
                ck.get("corr_edges_rejected_by_graph", "?"), ck.get("corr_c_changes", "?"), "would" if ck.get("corrections_mode") == "shadow" else "did",
                ck.get("corr_would_move_total_m", "?"), ck.get("corr_would_move_max_m", "?")))
            self.p("  home sightings as anchors: %s used, %s stale; matches outweighed by an anchor: %s; correction now (x y h): %s" % (
                ck.get("corr_anchors_used", "0"), ck.get("corr_anchors_stale", "0"), ck.get("corr_anchor_matches_outweighed", "0"), ck.get("corr_c_now", "?")))
        moves = [num(r, "would_move_m") for r in stations if r.get("would_move_m")]
        if moves:
            self.p("  stations the correction would have moved by more than 5 cm: %d of %d (largest %.2f m)" % (sum(1 for m in moves if m > 0.05), len(moves), max(moves)))
        applied = [r for r in rows if r.get("fix") == "1"]
        watched = [r for r in rows if r.get("fix") == "2"]
        refused: dict[str, int] = {}
        for r in rows:
            if r.get("fix") == "0" and r.get("fix_why"):  # (no reason: the pose-fix gate was off, which is not a refusal)
                refused[r["fix_why"]] = refused.get(r["fix_why"], 0) + 1
        self.p("  fixes passed the gate: %d; only watched: %d; refused: %d" % (len(applied), len(watched), sum(refused.values())))
        for why, n in sorted(refused.items(), key=lambda kv: -kv[1]):
            self.p("      refused %3d x  %s" % (n, why))
        for r in applied:
            self.p("  station %s is where station %s was: heading %+.1f deg from the gyro's, place at %.1f sd, %s inliers, %s keyframe pairs" % (
                r.get("station"), r.get("other"), deg(num(r, "head_dev")), math.sqrt(max(0.0, num(r, "nis"))), r.get("inliers"), r.get("kf_pairs")))
        self.p()

    def gyro(self) -> None:
        self.p("GYRO")
        gy = [r for r in self.trace if r.gyro == 0]
        self.p("  the explorer saw the gyro away in %d of %d trace rows (%.1f %%)" % (len(gy), len(self.trace), 100.0 * len(gy) / max(1, len(self.trace))))
        runs, cur = [], None
        for r in self.trace:
            if r.gyro == 0:
                cur = cur or [r.t, r.t]
                cur[1] = r.t
            elif cur:
                runs.append(cur)
                cur = None
        if cur:
            runs.append(cur)
        for a, b in runs[:12]:
            self.p("    away from +%.1f s for %.1f s" % (self.rel(a), b - a + 0.1))
        if len(runs) > 12:
            self.p("    ... and %d more" % (len(runs) - 12))
        ev = os.path.join(self.dir, "events.bin")
        if os.path.exists(ev):
            gaps, restarts, stream = gyro_events(ev, self.trace[0].t, self.trace[-1].t)
            if gaps is None:
                self.p("  (events.bin could not be read)")
            else:
                big = [g for g in gaps if g[1] > GYRO_GAP_MS / 1000.0]
                self.p("  gyro samples in events.bin: %d gap(s) over %.0f ms in the run%s" % (
                    len(big), GYRO_GAP_MS, ", the longest %.0f ms at +%.1f s" % (max(g[1] for g in big) * 1000, self.rel(max(big, key=lambda g: g[1])[0])) if big else ""))
                for t, d in sorted(big, key=lambda g: -g[1])[:8]:
                    self.p("    +%.2f s: %.0f ms without a gyro sample" % (self.rel(t), d * 1000))
                self.p("  IMU restarts in the run: %d%s; camera stream notes: %d" % (len(restarts), "".join(" (+%.1f s cause %d)" % (self.rel(t), c) for t, c in restarts[:6]), len(stream)))
        else:
            self.p("  (no events.bin: the raw gyro gaps are not known)")
        self.p()

    def gains(self) -> None:
        self.p("WHEEL GAINS (the filter's, m/s per volt)")
        if not self.odom:
            self.p("  (no odom.csv)")
            self.p()
            return
        t0, t1 = self.trace[0].t, self.trace[-1].t
        rows = [r for r, t in zip(self.odom, self.odom_t) if t0 - 1 <= t <= t1 + 1] or self.odom
        for side, key in (("left", "gain_l"), ("right", "gain_r")):
            v = [num(r, key) for r in rows if not math.isnan(num(r, key))]
            if v:
                self.p("  %-5s start %.3f, min %.3f, max %.3f, end %.3f" % (side, v[0], min(v), max(v), v[-1]))
        driven = sum(1 for r in rows if r.get("driven") == "1")
        stuck = sum(1 for r in rows if int(num(r, "flags") if not math.isnan(num(r, "flags")) else 0) & 1)
        self.p("  %d filter rows in the run, %d with the wheels driven, %d flagged STUCK" % (len(rows), driven, stuck))
        self.p()


def gyro_events(path: str, t0: float, t1: float):
    """(the gaps between gyro samples in [t0, t1] as (start, length s), IMU restarts as (t, cause), stream notes) from events.bin."""
    gaps: list[tuple[float, float]] = []
    restarts: list[tuple[float, int]] = []
    stream: list[float] = []
    try:
        data = open(path, "rb").read()
    except OSError:
        return None, None, None
    pos, last = 0, None
    n = len(data)
    while pos + 16 <= n:
        t_ns, kind, _res, ln = struct.unpack_from("<qHHI", data, pos)
        pos += 16
        if pos + ln > n:
            break
        t = t_ns / 1e9
        if kind == EV_IMU and ln >= 1 and data[pos] == 0x02:
            if t0 <= t <= t1:
                if last is not None and t - last > 0:
                    gaps.append((last, t - last))
                last = t
            elif t < t0:
                last = t
        elif kind == EV_IMU_RESTART and t0 <= t <= t1 and ln >= 1:
            restarts.append((t, data[pos]))
        elif kind == EV_STREAM and t0 <= t <= t1:
            stream.append(t)
        pos += ln
    return gaps, restarts, stream


# ---------------------------------------------------------------------------------------------------------------------
class LabVideo:
    """The lab camera's frames of a session: (capture time s, file, offset, length), sorted."""

    def __init__(self, session_dir: str) -> None:
        self.dir = session_dir
        self.rows: list[tuple[float, str, int, int]] = []
        video = os.path.join(session_dir, "video")
        for idx in sorted(glob.glob(os.path.join(video, "lab-emeet-*.frames.csv"))):
            name = os.path.basename(idx)[: -len(".frames.csv")]
            cands = [c for c in glob.glob(os.path.join(video, name + ".*")) if not c.endswith(".csv")]
            if not cands:
                continue
            try:
                with open(idx, newline="") as f:
                    for r in csv.DictReader(f):
                        self.rows.append((int(r["capture_ns"]) / 1e9, cands[0], int(r["offset"]), int(r["length"])))
            except (OSError, ValueError, KeyError):
                continue
        self.rows.sort()

    def span(self) -> tuple[float, float] | None:
        return (self.rows[0][0], self.rows[-1][0]) if self.rows else None

    def nearest(self, t: float) -> tuple[float, str, int, int] | None:
        if not self.rows:
            return None
        lo, hi = 0, len(self.rows)
        while lo < hi:
            mid = (lo + hi) // 2
            if self.rows[mid][0] < t:
                lo = mid + 1
            else:
                hi = mid
        cands = self.rows[max(0, lo - 1): lo + 1]
        return min(cands, key=lambda r: abs(r[0] - t))

    def jpeg(self, row: tuple[float, str, int, int]) -> bytes:
        with open(row[1], "rb") as f:
            f.seek(row[2])
            return f.read(row[3])


def find_session(root: str, t0: float, t1: float, name: str | None) -> LabVideo | None:
    """The lab session whose lab-camera frames cover [t0, t1] (wall seconds), or the one called `name`."""
    root = os.path.expanduser(root)
    if name:
        cands = [os.path.join(root, name)]
    else:
        try:
            cands = [os.path.join(root, d) for d in sorted(os.listdir(root))]
        except OSError:
            return None
    best = None
    for c in cands:
        if not glob.glob(os.path.join(c, "video", "lab-emeet-*.frames.csv")):
            continue
        lv = LabVideo(c)
        sp = lv.span()
        if sp is None:
            continue
        if name or (sp[0] <= t0 + 1 and sp[1] >= t1 - 1):
            best = lv  # (the newest that covers it)
    return best


def frame_change(a: bytes, b: bytes) -> float | None:
    """The share of pixels that changed between two JPEGs, when Pillow is there (a hint for the eye, not a test)."""
    try:
        import io

        from PIL import Image, ImageChops
    except ImportError:
        return None
    try:
        ia = Image.open(io.BytesIO(a)).convert("L").resize((160, 120))
        ib = Image.open(io.BytesIO(b)).convert("L").resize((160, 120))
        d = ImageChops.difference(ia, ib).point(lambda v: 255 if v > 30 else 0)
        hist = d.histogram()  # 256 counts of the grey levels: the changed pixels are those at 255
        return float(hist[255]) / float(160 * 120)
    except Exception:  # noqa: BLE001 (a frame that cannot be decoded is only a missing hint)
        return None


def rover_frame(run_dir: str, ms: float) -> tuple[float, bytes] | None:
    """The rover's own camera frame nearest to `ms` (its sensor time on the boot clock) from the recording's frames.idx and frames.bin
    (pi/vision/recording.hpp: 32-byte records int64 sensor_boot_ns, int64 arrival_ns, uint64 offset, uint32 size, uint32 flags). (ms off, JPEG bytes)."""
    idx_path, bin_path = os.path.join(run_dir, "frames.idx"), os.path.join(run_dir, "frames.bin")
    if not (os.path.exists(idx_path) and os.path.exists(bin_path)):
        return None
    with open(idx_path, "rb") as f:
        idx = f.read()
    best = None
    for k in range(len(idx) // 32):
        boot, _arr, off, size, _flags = struct.unpack_from("<qqQII", idx, 32 * k)
        d = abs(boot / 1e6 - ms)
        if best is None or d < best[0]:
            best = (d, off, size)
    if best is None or best[0] > 100.0:
        return None
    with open(bin_path, "rb") as f:
        f.seek(best[1])
        return best[0], f.read(best[2])


def camera_stop_frames(rep: Report, run_dir: str) -> None:
    """The rover's own frame at every camera stop, to OUT/frames/camera-stopNN.jpg: the picture the stop was made on (no boundary drawn: that is
    `slam-replay --floor --floor-overlay`, tools/camera_stops.py)."""
    if not rep.camera_stop_frames:
        return
    rep.p("ROVER CAMERA FRAMES AT THE CAMERA STOPS")
    os.makedirs(os.path.join(rep.out, "frames"), exist_ok=True)
    for n, ms, words in rep.camera_stop_frames:
        got = rover_frame(run_dir, ms)
        if got is None:
            rep.p("  stop %d: no frame within 0.1 s of %.3f s in frames.idx (%s)" % (n, ms / 1000.0, words))
            continue
        path = os.path.join(rep.out, "frames", "camera-stop%02d.jpg" % n)
        with open(path, "wb") as f:
            f.write(got[1])
        rep.p("  camera-stop%02d.jpg  %s (frame %+.0f ms from it)" % (n, words, got[0]))
    rep.p()


def lab_frames(rep: Report, root: str, session: str | None) -> None:
    rep.p("LAB CAMERA FRAMES")
    w0, w1 = rep.wall_of(rep.trace[0].t), rep.wall_of(rep.trace[-1].t)
    if w0 is None or w1 is None:
        rep.p("  none: neither meta.txt nor run.txt has started_wall_ns and started_boot_ns, so the run cannot be put on the lab camera's clock")
        rep.p()
        return
    lv = find_session(root, w0, w1, session)
    if lv is None:
        rep.p("  none: no lab session under %s has lab-emeet frames over this run (%.0f to %.0f, wall seconds)" % (root, w0, w1))
        rep.p()
        return
    rep.p("  session %s, camera lab-emeet, %d frames; JPEGs in %s" % (os.path.basename(lv.dir), len(lv.rows), os.path.join(rep.out, "frames")))
    os.makedirs(os.path.join(rep.out, "frames"), exist_ok=True)
    written: dict[str, bytes] = {}
    for ev in rep.events:
        wall = rep.wall_of(ev.t_boot)
        row = lv.nearest(wall) if wall is not None else None
        if wall is None or row is None or abs(row[0] - wall) > 2.0:
            rep.p("  %-18s +%.1f s  %s: no lab frame within 2 s" % (ev.name, rep.rel(ev.t_boot), ev.what))
            continue
        data = lv.jpeg(row)
        path = os.path.join(rep.out, "frames", ev.name + ".jpg")
        with open(path, "wb") as f:
            f.write(data)
        written[ev.name] = data
        rep.p("  %-18s +%.1f s  %s (frame %+.2f s from it)" % (ev.name + ".jpg", rep.rel(ev.t_boot), ev.what, row[0] - wall))
    # for each leg: did the picture change between its start and its end or stop? (a hint; look at the frames)
    for ev in rep.events:
        if ev.name.endswith("-start"):
            tag = ev.name[:-6]
            for suffix in ("-stuck", "-rangestop", "-end"):
                if tag + suffix in written and ev.name in written:
                    ch = frame_change(written[ev.name], written[tag + suffix])
                    if ch is not None:
                        rep.p("  %s: %.1f %% of the picture's pixels changed between its start and its %s (a hint only: look at the two frames)" % (
                            tag, 100 * ch, suffix[1:]))
                    break
    rep.p()


# ---------------------------------------------------------------------------------------------------------------------
def find_trace(run_dir: str, explicit: str | None) -> str | None:
    if explicit:
        return explicit
    for name in ("explore-trace.csv", "trace.csv"):
        p = os.path.join(run_dir, name)
        if os.path.exists(p):
            return p
    return None


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0].strip(), formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("run_dir")
    ap.add_argument("--out", help="where report.txt and frames/ go (default RUN_DIR/report)")
    ap.add_argument("--trace", help="the explorer's trace, when it is not RUN_DIR/explore-trace.csv")
    ap.add_argument("--lab-root", default="~/lab-sessions/robo", help="where the lab sessions are (default %(default)s)")
    ap.add_argument("--session", help="the lab session to take frames from (default: the one that covers the run)")
    ap.add_argument("--no-frames", action="store_true", help="no lab camera frames")
    ap.add_argument("--corrections", help="roverslam's --corrections-trace file (default RUN_DIR/corr.csv): the pose fixes applied and refused")
    args = ap.parse_args(argv)
    run_dir = args.run_dir
    if not os.path.isdir(run_dir):
        print("run_report: %s is not a directory" % run_dir, file=sys.stderr)
        return 2
    trace = find_trace(run_dir, args.trace)
    if trace is None or not os.path.exists(trace):
        print("run_report: no explorer trace: %s has no explore-trace.csv (--trace FILE names one)" % run_dir, file=sys.stderr)
        return 2
    out = args.out or os.path.join(run_dir, "report")
    os.makedirs(out, exist_ok=True)
    rep = Report(run_dir, trace, out)
    if len(rep.trace) < 2:
        print("run_report: the trace %s holds no run" % trace, file=sys.stderr)
        return 2
    rep.header()
    rep.timeline()
    rep.legs()
    rep.go_home()
    rep.decisions_section()
    rep.pivots()
    rep.stops()
    corr_default = os.path.join(run_dir, "corr.csv")
    if not os.path.exists(corr_default):
        corr_default = os.path.join(run_dir, "corrections.csv")  # the corrector's own record (shadow or on)
    rep.corrections(args.corrections or corr_default)
    rep.gyro()
    rep.gains()
    camera_stop_frames(rep, run_dir)
    if not args.no_frames:
        lab_frames(rep, args.lab_root, args.session)
    text = "\n".join(rep.lines) + "\n"
    with open(os.path.join(out, "report.txt"), "w") as f:
        f.write(text)
    sys.stdout.write(text)
    return 0


if __name__ == "__main__":
    sys.exit(main())
