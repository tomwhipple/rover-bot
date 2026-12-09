#!/usr/bin/env python3
"""Every camera stop of a real explore run, with the frames that caused it (rover-bot#123, docs/2026-12-09-camera-stops-real.md).

usage: python3 -I tools/camera_stops.py REC_DIR WORK_DIR [--save-frames DIR]

REC_DIR  a service recording (explore-trace.csv, meta.txt, odom.csv)
WORK_DIR the replay's output (tools/camera_stops_run.sh): range.csv (slam-replay --range-csv), fe.csv (--csv) and ovl/ (--floor-overlay)

For every drive -> backoff in the trace (a camera stop; the trace has no other kind of back-off on a run with 0 stucks) it finds the frames
the explorer's stop rule (camera_stop.hpp, explorer.hpp drive()) judged, from the replayed range CSV: the nearest foot in the corridor, where
in the picture it is, the status, the gyro's pitch over the frame pair, the head's pitch since the leg began, the speed and the stop distance.
"""
import csv
import math
import os
import shutil
import sys

_OVL = {}
CORRIDOR_HALF = 0.16
TRUST = 1.0
STOP = 0.62
LEAD_S = 0.5
SPEED_FLOOR = 0.20
SPEED_CEIL = 0.80


def read_meta(path):
    m = {}
    for line in open(path):
        if "=" in line:
            k, v = line.rstrip("\n").split("=", 1)
            m[k] = v
    return m


def read_range(path, gain):
    """frames: list of dict(t_ms, status, pan, x, y, heading, bands=[(state, foot_row, reach_row, x, y)])"""
    frames = []
    cur = None
    for line in open(path):
        if line.startswith("F "):
            p = line.split()
            # F t status... cols pan x y heading sonar_cm sonar_n have_pose ; the status may hold spaces
            tail = p[-8:]
            status = " ".join(p[2:-8])
            cur = dict(t_ms=int(p[1]), status=status, cols=int(tail[0]), pan=float(tail[1]), x=float(tail[2]), y=float(tail[3]),
                       heading=float(tail[4]), bands=[])
            frames.append(cur)
        elif line.startswith("B ") and cur is not None:
            p = line.split()
            cur["bands"].append((int(p[3]), int(p[4]), int(p[5]), float(p[8]), float(p[9]), int(p[2])))
    for f in frames:
        f["rel"] = gain * f["pan"]
    return frames


def corridor(f):
    """The explorer's range straight ahead for a frame: (answered, foot, range_m, band, ay, at_bottom, clear_to)"""
    if f["status"] != "used" or not f["cols"]:
        return dict(answered=False, foot=False, range_m=0.0, clear_to=0.0, band=-1, ay=0.0, row=-1, at_bottom=False, nfoot=0)
    c, s = math.cos(f["rel"]), math.sin(f["rel"])
    best = 1e9
    bb = -1
    bay = 0.0
    brow = -1
    nfoot = nclear = 0
    clear_min = 1e9
    for state, foot, reach, x, y, b in f["bands"]:
        if state == 0:
            continue
        ax = c * x - s * y
        ay = s * x + c * y
        if abs(ay) > CORRIDOR_HALF:
            continue
        if state == 2:
            nfoot += 1
            if ax < best:
                best, bb, bay, brow = ax, b, ay, foot
        else:
            nclear += 1
            clear_min = min(clear_min, ax)
    r = dict(answered=nfoot + nclear > 0, foot=nfoot > 0, range_m=best if nfoot else (clear_min if nclear else 0.0),
             clear_to=clear_min if nclear else 0.0, band=bb, ay=bay, row=brow, at_bottom=(nfoot > 0 and brow == 0), nfoot=nfoot)
    return r


def eff_speed(v):
    return min(SPEED_CEIL, max(v, SPEED_FLOOR))


def stop_range(v):
    return STOP + LEAD_S * max(v, 0.0)


def read_trace(path):
    rows = list(csv.DictReader(open(path)))
    for r in rows:
        r["t"] = float(r["t_s"])
        r["v"] = float(r["v"])
    return rows


def read_fe(path):
    out = []
    for r in csv.DictReader(open(path)):
        out.append((int(r["t_ns"]) // 1000000, float(r["rot_pitch_deg"]), float(r["rot_roll_deg"]), float(r["dt_ms"]), int(r["rot_source"])))
    return out


def classify_hint(pitch_rate, head_pitch, status_prev, rng, row):
    return ""


def analyse(rec, work, gain):
    tr = read_trace(os.path.join(rec, "explore-trace.csv"))
    frames = read_range(os.path.join(work, "range.csv"), gain)
    fe = read_fe(os.path.join(work, "fe.csv"))
    fe_t = [f[0] for f in fe]
    for f in frames:
        f["cor"] = corridor(f)
    t0_ms = frames[0]["t_ms"]
    stops = []
    # legs: a drive phase begins at i; the stop is the drive -> backoff transition
    leg_start = None
    for i in range(1, len(tr)):
        if tr[i]["phase"] == "drive" and tr[i - 1]["phase"] != "drive":
            leg_start = tr[i]["t"]
        if tr[i]["phase"] == "backoff" and tr[i - 1]["phase"] == "drive":
            stops.append(dict(i=i, t=tr[i]["t"], leg_start=leg_start, v=tr[i - 1]["v"], leg=int(tr[i]["legs"]), pan=float(tr[i]["pan"])))
    res = []
    for s in stops:
        t_ms = s["t"] * 1000.0
        # the frames up to the stop (the stop is judged in the tick after the second frame arrives: allow 0.25 s of latency)
        prior = [f for f in frames if f["t_ms"] <= t_ms and f["t_ms"] >= t_ms - 1500]
        v_eff = eff_speed(s["v"])
        need = stop_range(v_eff)
        # the trailing run of frames the rule counts
        run = []
        for f in reversed(prior):
            c = f["cor"]
            ok = f["status"] == "used" and c["foot"] and c["range_m"] <= TRUST and c["range_m"] < need
            if ok:
                run.append(f)
            else:
                break
        run.reverse()
        # the frame's gyro pitch over its pair, and the head's pitch since the leg began
        def pitch_at(t):
            k = min(range(len(fe_t)), key=lambda j: abs(fe_t[j] - t))
            return fe[k]
        head = 0.0
        if s["leg_start"] is not None:
            for j, (tt, p, r, dt, src) in enumerate(fe):
                if s["leg_start"] * 1000.0 <= tt <= t_ms:
                    head += p
        last = run[-1] if run else (prior[-1] if prior else None)
        pf = pitch_at(last["t_ms"]) if last else (0, 0, 0, 0, 0)
        rate = pf[1] / (pf[3] / 1000.0) if pf[3] > 0 else 0.0
        res.append(dict(stop=s, run=run, last=last, need=need, v_eff=v_eff, head_pitch=head, pitch_rate=rate, roll=pf[2], prior=prior,
                        since_leg=(s["t"] - s["leg_start"]) if s["leg_start"] is not None else -1))
    return res, frames, t0_ms


def drive_phases(tr):
    """[(first row, last row)] of each run of 'drive' rows in the trace"""
    out = []
    i = 0
    while i < len(tr):
        if tr[i]["phase"] == "drive":
            j = i
            while j + 1 < len(tr) and tr[j + 1]["phase"] == "drive":
                j += 1
            out.append((i, j))
            i = j + 1
        else:
            i += 1
    return out


def would_stop(tr, frames):
    """For each drive phase the service ran: would the stop rule fire on the replayed frames (two judged frames in a row with a foot nearer
    than the stop distance), and the actual: did the phase end in a back-off. Returns [(phase index, would, actual, seconds into the leg, range)]"""
    out = []
    ts = [r["t"] for r in tr]
    for (i, j) in drive_phases(tr):
        t_a, t_b = tr[i]["t"], tr[j]["t"]
        actual = j + 1 < len(tr) and tr[j + 1]["phase"] == "backoff"
        cnt = 0
        fired = None
        for f in frames:
            t = f["t_ms"] / 1000.0
            if t < t_a:
                continue
            if t > t_b + 0.2:
                break
            c = f["cor"]
            k = min(len(tr) - 1, max(0, int((t - tr[0]["t"]) / 0.1035)))
            v = eff_speed(tr[k]["v"])
            if f["status"] == "used" and c["foot"] and c["range_m"] <= TRUST and c["range_m"] < stop_range(v):
                cnt += 1
                if cnt >= 2:
                    fired = (t - t_a, c["range_m"])
                    break
            else:
                cnt = 0
        out.append((i, fired is not None, actual, fired[0] if fired else -1.0, fired[1] if fired else 0.0))
    return out


def frame_file(work, f, t0_ms):
    """the overlay picture of a frame"""
    d = os.path.join(work, "ovl")
    global _OVL
    if _OVL.get(d) is None:
        _OVL[d] = {}
        for n in os.listdir(d):
            parts = n.split("_")
            if len(parts) >= 3 and parts[1].isdigit():
                _OVL[d][int(parts[1])] = os.path.join(d, n)
    names = _OVL[d]
    want = f["t_ms"] - t0_ms
    # the overlay's time is the frame's since the first frame, to the millisecond or a rounding off
    for dt in (0, 1, -1, 2, -2):
        if want + dt in names:
            return names[want + dt]
    return None


def main():
    args = sys.argv[1:]
    save = None
    if "--save-frames" in args:
        k = args.index("--save-frames")
        save = args[k + 1]
        del args[k:k + 2]
    rec, work = args[0], args[1]
    meta = read_meta(os.path.join(rec, "meta.txt"))
    gain = 1.016
    res, frames, t0_ms = analyse(rec, work, gain)
    name = os.path.basename(rec.rstrip("/"))
    ws = would_stop(read_trace(os.path.join(rec, "explore-trace.csv")), frames)
    n_would = sum(1 for w in ws if w[1])
    n_act = sum(1 for w in ws if w[2])
    both = sum(1 for w in ws if w[1] and w[2])
    print("== %s: %d drive phases; the service stopped %d; the replayed rule would stop %d (%d of the same)" % (name, len(ws), n_act, n_would, both))
    if "--summary" in sys.argv:
        return
    print("== %s: %d camera stops (drive -> backoff in the trace)" % (name, len(res)))
    hdr = "stop  t_s   leg  since_leg  v    need   n_frames  range_m  bearing  band row bottom  status(last)  pitch_rate  head_pitch  frame"
    print(hdr)
    for k, r in enumerate(res):
        s = r["stop"]
        c = r["last"]["cor"] if r["last"] else None
        bearing = math.degrees(math.atan2(c["ay"], c["range_m"])) if c and c["foot"] else float("nan")
        fp = frame_file(work, r["last"], t0_ms) if r["last"] else None
        print("%2d  %7.2f  %3d  %6.2f  %5.2f  %5.2f  %3d  %6.2f  %6.1f  %3d %3d %d  %-12s  %7.1f  %7.1f   %s" % (
            k + 1, s["t"], s["leg"], r["since_leg"], s["v"], r["need"], len(r["run"]), c["range_m"] if c else 0, bearing,
            c["band"] if c else -1, c["row"] if c else -1, 1 if c and c["at_bottom"] else 0, r["last"]["status"] if r["last"] else "-",
            r["pitch_rate"], r["head_pitch"], os.path.basename(fp) if fp else "-"))
        if "--series" in sys.argv:
            parts = []
            for f in r["prior"][-9:]:
                cc = f["cor"]
                parts.append("%+.2f %s %s" % ((f["t_ms"] - s["t"] * 1000.0) / 1000.0, f["status"].split()[0][:5],
                                              ("%.2f/%d" % (cc["range_m"], cc["nfoot"])) if cc["foot"] else ("clr%.1f" % cc["clear_to"] if cc["answered"] else "-")))
            print("     frames before the stop: " + "; ".join(parts))
        if save and r["prior"]:
            os.makedirs(save, exist_ok=True)
            for j, f in enumerate((r["run"] or r["prior"])[-2:]):
                p = frame_file(work, f, t0_ms)
                if p:
                    shutil.copy(p, os.path.join(save, "stop%02d_%d_%s.png" % (k + 1, j + 1, name)))


if __name__ == "__main__":
    main()
