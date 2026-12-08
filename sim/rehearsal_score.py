"""What an exploring run of the lab rehearsal did, against the twin's truth (docs/2026-12-07-lab-rehearsal.md).

`score(out, truth, shapes, names, start, trace, log)` is called by explore_run.score_run for a run made with `rehearse=True`. It reads
what the run wrote (the explorer's trace, a row each 100 ms; the truth log, a row each camera frame; roverslam's log; the whole-process
recording's odom.csv when there is one) and returns, per run:

  pose            the filter's pose against the true one in the start frame: position and heading error at the end and the worst (after 5 s)
  false_stucks    rows where the filter said STUCK while the true speed was over 0.03 m/s, and the episodes
  missed_stucks   episodes where the wheels were driven and the body really still (true speed under 1 cm/s) for over 2 s: when STUCK came
  legs            each drive leg's heading error against the heading it wanted (the true heading; mean and worst after the first second)
  pivots          each turn's true heading against the one it wanted at the end of it
  backoffs        each back-off: the reason (from the log, in order), the true heading swing, the distance reversed; for a range stop, the true
                  distance from the sonar to what it stopped for
  contacts        each time the true body touched a shape: what, how fast, for how long, with the wheels driven or not
  gains           the filter's wheel gains and deadband over the run (odom.csv)
"""
import csv
import math
import re

import numpy as np

BODY_R = 0.10
SONAR_AHEAD_M = 0.135       # the range sensor ahead of the body's centre (the pan axis 0.08, the sensor 0.055 beyond it)
TRUE_MOVING = 0.03          # m/s: "moving" for a false STUCK
TRUE_STILL = 0.01           # m/s: "not moving" for a missed STUCK
PUSH_S = 2.0                # a push of over this many seconds should have been flagged
CONTACT_M = 0.005


def wrap(a):
    return (np.asarray(a) + math.pi) % (2 * math.pi) - math.pi


def episodes(mask, t, gap=0.3):
    """[(start, end)] of the runs of true in mask over times t, runs less than `gap` seconds apart joined."""
    out = []
    i, n = 0, len(mask)
    while i < n:
        if not mask[i]:
            i += 1
            continue
        j = i
        while j + 1 < n:
            if mask[j + 1]:
                j += 1
            else:
                k = j + 1
                while k < n and not mask[k] and t[k] - t[j] < gap:
                    k += 1
                if k < n and mask[k] and t[k] - t[j] < gap:
                    j = k
                else:
                    break
        out.append((float(t[i]), float(t[j])))
        i = j + 1
    return out


def true_motion(truth, window=2):
    """(speed m/s, yaw rate rad/s) of the truth log's rows, by a central difference over +-window rows (about 0.13 s)."""
    n = len(truth["sim"])
    i0 = np.clip(np.arange(n) - window, 0, n - 1)
    i1 = np.clip(np.arange(n) + window, 0, n - 1)
    dt = np.maximum(truth["sim"][i1] - truth["sim"][i0], 1e-6)
    return np.hypot(truth["x"][i1] - truth["x"][i0], truth["y"][i1] - truth["y"][i0]) / dt, (truth["yaw"][i1] - truth["yaw"][i0]) / dt


def trace_arrays(trace):
    f = lambda k: np.array([float(r[k]) for r in trace])  # noqa: E731
    return dict(t=f("t_s"), x=f("x"), y=f("y"), th=f("heading"), v=f("v"), w=f("w"), flags=np.array([int(r["flags"]) for r in trace]),
                want=f("want"), phase=[r["phase"] for r in trace], legs=f("legs"))


def sphere_trace(sdf, x, y, th, start_m, max_m=4.0):
    """The distance along a ray from (x, y) at angle th to the nearest shape (sdf), or None past max_m."""
    d = start_m
    for _ in range(80):
        px, py = x + d * math.cos(th), y + d * math.sin(th)
        s = float(sdf(px, py))
        if s < 0.004:
            return d - start_m
        d += max(s, 0.004)
        if d - start_m > max_m:
            return None
    return d - start_m


BACKOFF_REASONS = (
    (r"explore: STUCK \(blocked at the level cap\)", "stuck-blocked"),
    (r"explore: STUCK: backing off", "stuck"),
    (r"explore: moving, then still with the wheels driven: hit something", "hit"),
    (r"explore: range [\d.]+ cm: stopped", "range"),
    (r"explore: pivot blocked at the cap", "pivot-blocked"),
    (r"explore: lost with a wall", "lost"),
)


def backoff_reasons(log):
    out = []
    for line in log.splitlines():
        for pat, name in BACKOFF_REASONS:
            if re.search(pat, line):
                out.append(name)
                break
    return out


def score(out, truth, shapes, names, start, trace, log, sdf=None, to_start=None):
    """See the module doc. `sdf(shapes, x, y)` and `to_start(start, x, y)` are explore_run's (passed to avoid importing the script)."""
    if sdf is None or to_start is None:
        import explore_run as er
        sdf, to_start = er.sdf_shapes, er.to_start_frame
    res: dict = {}
    if not trace:
        return dict(error="no trace")
    tr = trace_arrays(trace)
    boot_s = truth["boot"] / 1e9
    yaw0 = math.radians(start[2])
    # the truth at the trace's times, in the start frame
    ok = (tr["t"] >= boot_s[0]) & (tr["t"] <= boot_s[-1])
    tx_w, ty_w, tyaw = (np.interp(tr["t"], boot_s, truth[k]) for k in ("x", "y", "yaw"))
    tx, ty = to_start(start, tx_w, ty_w)
    tth = tyaw - yaw0
    sp, yr = true_motion(truth)
    vtrue = np.interp(tr["t"], boot_s, sp)
    sim_of = lambda t: float(np.interp(t, boot_s, truth["sim"]))  # noqa: E731
    sim0 = float(truth["sim"][0])
    # ---- pose against truth
    perr = np.hypot(tr["x"] - tx, tr["y"] - ty)
    herr = np.degrees(wrap(tr["th"] - tth))
    late = ok & (tr["t"] - tr["t"][0] > 5.0)
    res["pose"] = dict(end_pos_m=float(perr[ok][-1]), end_head_deg=float(herr[ok][-1]),
                       max_pos_m=float(perr[late].max()) if late.any() else None,
                       max_head_deg=float(np.abs(herr[late]).max()) if late.any() else None,
                       median_pos_m=float(np.median(perr[ok])), at_sim_s=[sim_of(t) - sim0 for t in tr["t"][ok][-1:]])
    # ---- STUCK: false (the filter says stuck while it moves) and missed (pushed over 2 s and not flagged)
    stuck = (tr["flags"] & 1) != 0
    fm = stuck & (vtrue > TRUE_MOVING) & ok
    res["false_stucks"] = dict(rows=int(fm.sum()), seconds=float(fm.sum() * 0.1), stuck_rows=int(stuck.sum()),
                               episodes=[dict(sim_s=sim_of(a) - sim0, dur_s=b - a + 0.1) for a, b in episodes(fm, tr["t"])])
    driven = (truth["lpwm"] != 0) | (truth["rpwm"] != 0)
    still = driven & (sp < TRUE_STILL) & (np.abs(yr) < 0.05)
    missed, pushes = [], []
    for a, b in episodes(still, boot_s, gap=0.4):
        if b - a < PUSH_S:
            continue
        sel = (tr["t"] >= a) & (tr["t"] <= b + 0.2) & stuck
        lat = float(tr["t"][sel][0] - a) if sel.any() else None
        i = int(np.searchsorted(boot_s, a))
        d = sdf(shapes, np.array([truth["x"][i]]), np.array([truth["y"][i]]))
        near = min(range(len(shapes)), key=lambda k: float(sdf([shapes[k]], np.array([truth["x"][i]]), np.array([truth["y"][i]]))[0]))
        rec = dict(sim_s=sim_of(a) - sim0, dur_s=b - a, flagged_after_s=lat, clearance_m=float(d[0]) - BODY_R, nearest=names[near])
        pushes.append(rec)
        if lat is None or lat > PUSH_S:
            missed.append(rec)
    res["missed_stucks"] = dict(pushes=pushes, missed=missed, n_pushes=len(pushes), n_missed=len(missed))
    # ---- legs: the true heading against the wanted one
    legs, pivots, backoffs = [], [], []
    ph = tr["phase"]
    i, n = 0, len(ph)
    reasons = backoff_reasons(log)
    bo_i = 0
    while i < n:
        j = i
        while j + 1 < n and ph[j + 1] == ph[i]:
            j += 1
        sl = slice(i, j + 1)
        if not ok[sl].any():
            i = j + 1
            continue
        if ph[i] == "drive":
            late_l = (tr["t"][sl] - tr["t"][i] >= 1.0) & ok[sl]
            e = np.degrees(wrap(tth[sl] - tr["want"][sl]))
            if late_l.any():
                legs.append(dict(sim_s=sim_of(tr["t"][i]) - sim0, dur_s=float(tr["t"][j] - tr["t"][i]), want_deg=float(np.degrees(tr["want"][i])),
                                 mean_err_deg=float(e[late_l].mean()), max_err_deg=float(np.abs(e[late_l]).max()),
                                 filter_err_deg=float(np.degrees(wrap(tr["th"][sl] - tth[sl]))[late_l].mean()),
                                 length_m=float(np.hypot(tx[j] - tx[i], ty[j] - ty[i]))))
        elif ph[i] == "turn":
            pivots.append(dict(sim_s=sim_of(tr["t"][i]) - sim0, dur_s=float(tr["t"][j] - tr["t"][i]) + 0.1,
                               end_err_deg=float(np.degrees(wrap(tth[j] - tr["want"][j]))),
                               filter_end_err_deg=float(np.degrees(wrap(tr["th"][j] - tr["want"][j]))),
                               turned_deg=float(np.degrees(wrap(tth[j] - tth[i])))))
        elif ph[i] == "backoff":
            swing = float(np.degrees(np.abs(wrap(tth[sl] - tth[i]))).max())
            rev = float(np.hypot(tx[j] - tx[i], ty[j] - ty[i]))
            b = dict(sim_s=sim_of(tr["t"][i]) - sim0, dur_s=float(tr["t"][j] - tr["t"][i]) + 0.1, swing_deg=swing, reversed_m=rev,
                     reason=reasons[bo_i] if bo_i < len(reasons) else "?")
            bo_i += 1
            if b["reason"] == "range":
                k = int(np.searchsorted(boot_s, tr["t"][i]))
                k = min(k, len(boot_s) - 1)
                d = sphere_trace(lambda px, py: sdf(shapes, np.array([px]), np.array([py]))[0], float(truth["x"][k]), float(truth["y"][k]),
                                 float(truth["yaw"][k]), SONAR_AHEAD_M)
                b["true_range_cm"] = None if d is None else 100.0 * d
                b["speed_ms"] = float(sp[k])
            backoffs.append(b)
        i = j + 1
    res["legs"] = dict(n=len(legs), items=legs,
                       mean_abs_err_deg=float(np.mean([abs(l["mean_err_deg"]) for l in legs])) if legs else None,
                       worst_err_deg=float(max(l["max_err_deg"] for l in legs)) if legs else None)
    res["pivots"] = dict(n=len(pivots), items=pivots,
                         mean_abs_end_err_deg=float(np.mean([abs(p["end_err_deg"]) for p in pivots])) if pivots else None,
                         worst_end_err_deg=float(max(abs(p["end_err_deg"]) for p in pivots)) if pivots else None)
    res["backoffs"] = dict(n=len(backoffs), items=backoffs, reasons_in_log=len(reasons),
                           worst_swing_deg=float(max(b["swing_deg"] for b in backoffs)) if backoffs else None)
    # ---- contacts, by shape: what, how fast, how long, driven
    d_all = np.stack([sdf([s], truth["x"], truth["y"]) for s in shapes]) - BODY_R
    dmin = d_all.min(axis=0)
    touch = dmin < CONTACT_M
    contacts = []
    for a, b in episodes(touch, boot_s, gap=1.0):
        i0, i1 = int(np.searchsorted(boot_s, a)), int(np.searchsorted(boot_s, b))
        k = i0 + int(np.argmax(sp[i0:i1 + 1]))
        what = names[int(np.argmin(d_all[:, i0:i1 + 1].min(axis=1)))]
        contacts.append(dict(sim_s=sim_of(a) - sim0, what=what, speed_ms=float(sp[k]), seconds=b - a + 1.0 / 15.0,
                             driven_share=float(driven[i0:i1 + 1].mean()), deepest_m=float(np.min(dmin[i0:i1 + 1]))))
    res["contacts"] = dict(n=len(contacts), items=contacts, min_clearance_m=float(np.min(dmin)))
    # ---- the filter's gains, and the IMU witness's work, from the whole-process recording
    try:
        rows = list(csv.DictReader(open(str(out / "rec" / "odom.csv"))))
        g = lambda k: np.array([float(r[k]) for r in rows])  # noqa: E731
        gl, gr = g("gain_l"), g("gain_r")
        res["gains"] = dict(left=[float(gl.min()), float(gl[-1]), float(gl.max())], right=[float(gr.min()), float(gr[-1]), float(gr.max())],
                            deadband=[float(g("deadband_v").min()), float(g("deadband_v")[-1]), float(g("deadband_v").max())],
                            order="min, end, max", imu_stuck_frames=int(g("imu_stuck").sum()),
                            stuck_frames=int(sum(1 for r in rows if int(r["flags"]) & 1)), slip_frames=int(sum(1 for r in rows if int(r["flags"]) & 2)),
                            frames=len(rows))
    except (FileNotFoundError, KeyError, ValueError):
        res["gains"] = None
    return res
