#!/usr/bin/env python3
"""Repeated VISION_LOST stops of an Explore: how often a leg to nearly one heading is stopped at one place (rover-bot#332).

    python tools/lost_legs.py [--each] [--min N] FILE...

FILE is an `explore-trace.csv` (a recorded run of the rover or the twin: poses, so "one place" is measured) or a roverslam log
(no poses: the place is taken as the same until a leg ends in some other way than VISION_LOST, so a log can count too many, not too few,
as long as each leg that ends otherwise has moved the rover). Text only: no picture is read.

A stop here is a turn or a drive that ends in a station with VISION_LOST set and LOST clear. Stops are one GROUP while each
is within --place (0.20 m) of the group's first and its leg's heading within --heading (30 degrees) of the group's first: not a
chain, so a slow drift opens a new group. In a trace the go-home part of a run is left out (`home` is set) and other stops
in between do not break a group. For each file: the VISION_LOST stops, the largest group, and with --each its place and times.
The last line is the sum: files, stops, and how many groups are of 2, of 3, and of more than 3.
"""

from __future__ import annotations

import argparse
import csv
import math
import re
import sys
from dataclasses import dataclass
from pathlib import Path

VISION_LOST = 4
LOST = 8


@dataclass
class Stop:
    t: float  # seconds of the trace, or the line number of a log
    x: float
    y: float
    heading: float  # the leg's, degrees
    in_turn: bool
    moved: float  # metres driven on the leg


@dataclass
class Group:
    stops: list[Stop]


def wrap_deg(a: float) -> float:
    return (a + 180.0) % 360.0 - 180.0


def trace_stops(path: Path) -> list[Stop]:
    out: list[Stop] = []
    prev = ""
    x0 = y0 = 0.0
    leg = math.nan  # from the last row under way: a station's row has the leg before's
    with path.open(newline="") as f:
        for r in csv.DictReader(f):
            try:
                phase, flags = r["phase"], int(r["flags"])
                x, y = float(r["x"]), float(r["y"])
                want, t = math.degrees(float(r["want"])), float(r["t_s"])
            except (KeyError, TypeError, ValueError):
                continue  # (a row cut short by the end of the run)
            if phase in ("turn", "drive") and prev not in ("turn", "drive"):
                x0, y0 = x, y
            if phase == "settle" and prev in ("turn", "drive") and flags & VISION_LOST and not flags & LOST and not r.get("home"):
                out.append(Stop(t, x, y, leg, prev == "turn", math.hypot(x - x0, y - y0)))
            if phase in ("turn", "drive"):
                leg = want
            prev = phase
    return out


LEG = re.compile(r"explore: leg [\d.]+ m to heading (-?\d+) deg")
LOOK = re.compile(r"explore: looking at the frontier from here, bearing (-?\d+) deg")


def log_groups(path: Path, heading_deg: float) -> list[Group]:
    """A log has no poses: the rover is taken to stand at one place until a leg ends in some other way than VISION_LOST."""
    done: list[Group] = []
    here: list[Group] = []
    to: float | None = None  # the leg or look under way
    is_leg = False
    for n, line in enumerate(path.read_text(errors="replace").splitlines()):
        m = LEG.search(line)
        look = LOOK.search(line)
        if m or look:
            if to is not None and is_leg:  # the leg before this one was not lost: the rover has moved on
                done += here
                here = []
            to, is_leg = float((m or look).group(1)), m is not None  # type: ignore[union-attr]
        elif "explore: VISION_LOST: stop and sweep" in line and to is not None:
            s = Stop(n, math.nan, math.nan, to, False, math.nan)
            for g in here:
                if abs(wrap_deg(to - g.stops[0].heading)) <= heading_deg:
                    g.stops.append(s)
                    break
            else:
                here.append(Group([s]))
            to = None
    return done + here


def trace_groups(stops: list[Stop], place_m: float, heading_deg: float) -> list[Group]:
    groups: list[Group] = []
    for s in stops:
        for g in groups:
            a = g.stops[0]
            if math.hypot(s.x - a.x, s.y - a.y) <= place_m and abs(wrap_deg(s.heading - a.heading)) <= heading_deg:
                g.stops.append(s)
                break
        else:
            groups.append(Group([s]))
    return groups


def main() -> int:
    ap = argparse.ArgumentParser(description="repeated VISION_LOST stops at one place, from traces or logs")
    ap.add_argument("files", nargs="+", type=Path)
    ap.add_argument("--place", type=float, default=0.20, help="metres (traces only)")
    ap.add_argument("--heading", type=float, default=30.0, help="degrees")
    ap.add_argument("--min", type=int, default=0, help="print only the files whose largest group is at least this")
    ap.add_argument("--each", action="store_true", help="print the stops of every group of 3 or more")
    a = ap.parse_args()
    files = stops_n = twos = threes = more = 0
    for path in a.files:
        groups = trace_groups(trace_stops(path), a.place, a.heading) if path.suffix == ".csv" else log_groups(path, a.heading)
        n = sum(len(g.stops) for g in groups)
        top = max((len(g.stops) for g in groups), default=0)
        files += 1
        stops_n += n
        twos += sum(len(g.stops) == 2 for g in groups)
        threes += sum(len(g.stops) == 3 for g in groups)
        more += sum(len(g.stops) > 3 for g in groups)
        if top < a.min:
            continue
        print(f"{path}: {n} VISION_LOST stops, at most {top} at one place to one heading")
        if a.each:
            for g in groups:
                if len(g.stops) < 3:
                    continue
                for s in g.stops:
                    where = "" if math.isnan(s.x) else f" ({s.x:.2f}, {s.y:.2f}) {'in the turn' if s.in_turn else f'after {s.moved:.2f} m'}"
                    print(f"    {s.t:9.1f}  heading {s.heading:4.0f}{where}")
    print(f"{files} files, {stops_n} stops; groups of 2: {twos}, of 3: {threes}, of more: {more}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
