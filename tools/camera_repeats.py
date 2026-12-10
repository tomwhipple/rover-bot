#!/usr/bin/env python3
"""Which objects did the camera stop the rover at, and how many times (rover-bot#123, docs/2026-12-09-close-approach.md).

usage: python3 -I tools/camera_repeats.py RECORDING_DIR [RECORDING_DIR ...] [--radius M]
Reads each run's explore-trace.csv. For every camera stop (the trace's stop_n steps up with stop_by = camera) it puts the foot the rover stopped at
in the map's frame (the pose, the foot's range from the lens plus the lens' 0.13 m ahead of the axle, along the heading plus the foot's bearing), joins
the stops whose feet are within RADIUS (0.35 m) into one object, and prints per object: how many legs went for it, from where, how far each travelled, and
where the leg was planned to end (start + leg_m along the heading) relative to the foot: a leg planned to end BEYOND the foot is a leg aimed at
the floor behind the object, one that ends short of it is aimed at a frontier on this side.
"""
import csv
import math
import sys

LENS_AHEAD_M = 0.13


def stops(path):
    rows = list(csv.DictReader(open(path)))
    out = []
    last_stop_n = 0
    leg_start = None  # (x, y, heading, leg_m, t, leg_no) at the first drive row of the leg
    prev_phase = ""
    for r in rows:
        ph = r["phase"]
        if ph == "drive" and prev_phase != "drive":
            leg_start = (float(r["x"]), float(r["y"]), float(r["heading"]), float(r["leg_m"]), float(r["t_s"]), int(r["legs"]))
        prev_phase = ph
        n = int(r["stop_n"])
        if n > last_stop_n:
            last_stop_n = n
            if r["stop_by"] != "camera":
                continue
            x, y, h = float(r["x"]), float(r["y"]), float(r["heading"])
            rng = float(r["stop_range_cm"]) / 100.0
            brg = math.radians(float(r["stop_bearing"]))
            d = rng + LENS_AHEAD_M
            fx, fy = x + d * math.cos(h + brg), y + d * math.sin(h + brg)
            ls = leg_start or (x, y, h, 0.0, 0.0, 0)
            planned_end = (ls[0] + ls[3] * math.cos(ls[2]), ls[1] + ls[3] * math.sin(ls[2]))
            # where the planned end is along the leg's line relative to the foot (+: beyond it)
            ux, uy = math.cos(ls[2]), math.sin(ls[2])
            foot_along = (fx - ls[0]) * ux + (fy - ls[1]) * uy
            beyond = ls[3] - foot_along
            out.append(dict(t=float(r["t_s"]), leg=int(r["legs"]), foot=(fx, fy), start=(ls[0], ls[1]), heading=math.degrees(ls[2]),
                            planned=ls[3], travelled=float(r["stop_along_m"]), rng=rng, beyond=beyond, planned_end=planned_end,
                            foot_along=foot_along))
    return out


def cluster(ss, radius):
    objs = []
    for s in ss:
        for o in objs:
            if any(math.hypot(s["foot"][0] - m["foot"][0], s["foot"][1] - m["foot"][1]) <= radius for m in o):
                o.append(s)
                break
        else:
            objs.append([s])
    # an object may have bridged two clusters: merge until stable
    merged = True
    while merged:
        merged = False
        for i in range(len(objs)):
            for j in range(i + 1, len(objs)):
                if any(math.hypot(a["foot"][0] - b["foot"][0], a["foot"][1] - b["foot"][1]) <= radius for a in objs[i] for b in objs[j]):
                    objs[i].extend(objs[j])
                    del objs[j]
                    merged = True
                    break
            if merged:
                break
    return objs


BODY_FRONT_M = 0.10  # the body's front ahead of the axle (the repo's figure)
REST_GAP_M = 0.08
TRIGGER_M = REST_GAP_M + 0.33 * 0.20  # the close approach's trigger from the front: the rest gap and the run-on (0.33 s of 0.20 m/s)


def replay(d, ss):
    """What the close approach would have let each stopped leg do, from the stop's own foot (the nearest view the recording has; the rule remembers
    the foot from the first frame that sees it, so the place it would act on is the same or better). A replay cannot show the driving."""
    print("== replay of %s (rest gap %.2f m, trigger %.3f m from the front, body front %.2f m ahead of the axle)" % (d, REST_GAP_M, TRIGGER_M, BODY_FRONT_M))
    print("   leg   t s   planned  old stop  new limit  extra   leg now      rest gap at the leg's end  (foot along the leg from the axle)")
    done = 0
    for s in sorted(ss, key=lambda s: s["t"]):
        limit = s["foot_along"] - BODY_FRONT_M - TRIGGER_M  # the axle's travel at which the new rule stops
        limit = max(limit, 0.0)
        extra = min(limit, s["planned"]) - s["travelled"]
        finishes = s["planned"] <= limit
        if finishes:
            done += 1
        rest = s["foot_along"] - BODY_FRONT_M - (s["planned"] if finishes else limit)
        print("   %3d %7.1f  %6.2f  %7.2f   %7.2f  %+6.2f   %-11s  %+6.2f m" % (s["leg"], s["t"], s["planned"], s["travelled"], limit, extra,
                                                                               "completes" if finishes else "stops later", rest - (0.0 if finishes else TRIGGER_M)))
    print("   %d of %d stopped legs would have been driven to their planned end (their end is farther than %.3f m from the foot's near side)" %
          (done, len(ss), TRIGGER_M))


def main():
    args = [a for a in sys.argv[1:]]
    do_replay = "--replay" in args
    if do_replay:
        args.remove("--replay")
    radius = 0.35
    if "--radius" in args:
        k = args.index("--radius")
        radius = float(args[k + 1])
        del args[k:k + 2]
    for d in args:
        ss = stops(d.rstrip("/") + "/explore-trace.csv")
        if do_replay:
            replay(d, ss)
            continue
        objs = cluster(ss, radius)
        objs.sort(key=lambda o: -len(o))
        print("== %s: %d camera stops, %d objects (feet within %.2f m)" % (d, len(ss), len(objs), radius))
        print("   count  centre (x, y)    legs: [t s, leg, start (x, y) heading, planned m, travelled m, foot range m, planned end beyond foot m]")
        for o in objs:
            cx = sum(s["foot"][0] for s in o) / len(o)
            cy = sum(s["foot"][1] for s in o) / len(o)
            print("   %3d    (%5.2f, %5.2f)" % (len(o), cx, cy))
            for s in sorted(o, key=lambda s: s["t"]):
                print("          t %6.1f leg %2d from (%5.2f, %5.2f) %+4.0f deg, planned %.2f, travelled %.2f, foot at %.2f, end beyond foot %+.2f"
                      % (s["t"], s["leg"], s["start"][0], s["start"][1], s["heading"], s["planned"], s["travelled"], s["rng"], s["beyond"]))


if __name__ == "__main__":
    main()
