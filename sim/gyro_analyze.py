#!/usr/bin/env python3
"""The table and the figures of sim/gyro_batch.py's runs (rover-bot#46, docs/2026-12-07-explorer-gyro-dropouts.md).

    gyro_analyze.py RUNSDIR FIGDIR [CONDITION ...]

RUNSDIR/CONDITION/NAME/ per run (explore_run.py's output). Per run: coverage, contacts, the filter's pose error against the truth at the end
and its maximum (trace.csv against truth.csv, both on the boot clock; the error is in the start frame), how it ended, the lost stops and
the head's re-sweeps, the time, and the share of the run's driven time the simulated gyro was away (sim_sensors.bin's flags). One row per
condition (medians and ranges), and a figure per condition (the typical run, by median maximum error, and the worst) of the pose error against
time with the gyro's absence shaded. Needs numpy and matplotlib.
"""
import csv
import json
import math
import pathlib
import re
import statistics
import struct
import sys

import numpy as np

STARTS = {"east": (-2.5, 0.0, 0.0), "se": (-1.0, -1.2, 90.0), "nw": (-0.9, 0.9, 180.0)}


def load_run(d):
    d = pathlib.Path(d)
    res = json.loads((d / "result.json").read_text())
    name = d.name
    st = STARTS[name.split("_")[1]]
    truth = list(csv.DictReader(open(d / "truth.csv")))
    tb = np.array([int(r["boot_ns"]) for r in truth], dtype=np.int64) / 1e9
    tsim = np.array([float(r["sim_t"]) for r in truth])
    tx = np.array([float(r["x"]) for r in truth])
    ty = np.array([float(r["y"]) for r in truth])
    tyaw = np.unwrap(np.array([float(r["yaw"]) for r in truth]))
    lpwm = np.array([int(r["left_pwm"]) for r in truth])
    rpwm = np.array([int(r["right_pwm"]) for r in truth])
    # the truth in the start frame
    c, s = math.cos(-math.radians(st[2])), math.sin(-math.radians(st[2]))
    sx = c * (tx - st[0]) - s * (ty - st[1])
    sy = s * (tx - st[0]) + c * (ty - st[1])
    sh = tyaw - math.radians(st[2])
    tr = list(csv.DictReader(open(d / "trace.csv")))
    out = dict(res=res, name=name, d=d)
    if tr:
        t = np.array([float(r["t_s"]) for r in tr])
        x = np.array([float(r["x"]) for r in tr])
        y = np.array([float(r["y"]) for r in tr])
        h = np.unwrap(np.array([float(r["heading"]) for r in tr]))
        fl = np.array([int(r["flags"]) for r in tr])
        ok = (t >= tb[0]) & (t <= tb[-1])
        t, x, y, h, fl = t[ok], x[ok], y[ok], h[ok], fl[ok]
        ex = x - np.interp(t, tb, sx)
        ey = y - np.interp(t, tb, sy)
        eh = (h - np.interp(t, tb, sh) + math.pi) % (2 * math.pi) - math.pi
        out.update(t=t, sim=np.interp(t, tb, tsim), pos_err=np.hypot(ex, ey), head_err=np.degrees(eh), flags=fl)
    # the gyro's absence while the wheels were driven
    p = d / "sim_sensors.bin"
    raw = p.read_bytes()
    recs = [struct.unpack_from("<qfIddd", raw, o) for o in range(0, len(raw) - 39, 40)]
    gb = np.array([r[0] for r in recs]) / 1e9
    gf = np.array([r[2] & 1 for r in recs])
    drv = np.interp(gb, tb, ((lpwm != 0) | (rpwm != 0)).astype(float)) > 0.5
    out["away_driven"] = float(gf[drv].mean()) if drv.any() else 0.0
    out["away_all"] = float(gf.mean())
    out["gap_bounds"] = (gb, gf)
    out["tb"], out["tsim"] = tb, tsim
    log = (d / "roverslam.log").read_text()
    out["lost_stops"] = len(re.findall(r"explore: (?:VISION_)?LOST: stop and sweep", log))
    out["resweeps"] = len(re.findall(r"still lost: sweeping the head again", log))
    out["refused"] = re.findall(r"explore: [^\n]*gyro[^\n]*", log)
    return out


def row(r):
    res = r["res"]
    ex = res.get("explorer", {})
    pe = r.get("pos_err")
    return dict(name=r["name"], cov=100 * res["final"]["coverage"], contacts=len(res["contacts"]),
                end=(ex.get("reason") or res.get("ended") or "?"), sim=res["sim_total"],
                err_end=float(pe[-1]) if pe is not None and len(pe) else float("nan"),
                err_max=float(pe.max()) if pe is not None and len(pe) else float("nan"),
                head_end=float(r["head_err"][-1]) if pe is not None and len(pe) else float("nan"),
                head_max=float(np.abs(r["head_err"]).max()) if pe is not None and len(pe) else float("nan"),
                lost=r["lost_stops"], resw=r["resweeps"], away=100 * r["away_driven"], legs=ex.get("legs", 0))


def classify(end):
    e = end.lower()
    if "no frontier" in e or "explored" in e:
        return "done"
    if "lost" in e:
        return "pose lost"
    if "gyro" in e:
        return "gyro"
    if "blocked" in e or "could be driven" in e or "reachable" in e:
        return "blocked"
    if "time" in e:
        return "time"
    return end[:24]


def fmt_cond(cond, rows):
    out = ["| %s | runs | coverage | contacts | pose error at end (m) | max (m) | max heading error (deg) | ended | lost stops / re-sweeps | sim time (s) | gyro away while driven |" % cond,
           "|---|---|---|---|---|---|---|---|---|---|---|"]
    def med(k):
        v = [r[k] for r in rows if not math.isnan(r[k])]
        return v

    ends: dict[str, int] = {}
    for r in rows:
        ends[classify(r["end"])] = ends.get(classify(r["end"]), 0) + 1
    def rng(k, f="%.1f", scale=1.0):
        v = [x * scale for x in med(k)]
        return "%s (%s to %s)" % (f % statistics.median(v), f % min(v), f % max(v)) if v else "n/a"
    out.append("| | %d | %s | %d | %s | %s | %s | %s | %d / %d | %s | %s |" % (
        len(rows), rng("cov"), sum(r["contacts"] for r in rows), rng("err_end", "%.2f"), rng("err_max", "%.2f"), rng("head_max", "%.0f"),
        ", ".join("%d %s" % (n, k) for k, n in sorted(ends.items(), key=lambda kv: -kv[1])), sum(r["lost"] for r in rows), sum(r["resw"] for r in rows),
        rng("sim", "%.0f"), rng("away", "%.0f")))
    return "\n".join(out)


def figure(path, cond, typical, worst):
    import matplotlib  # type: ignore[import-not-found]  # not in the repo's venv: run this script with one that has it
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt  # type: ignore[import-not-found]
    fig, axes = plt.subplots(2, 2, figsize=(12, 6.5), sharex="col")
    for col, (label, r) in enumerate((("typical", typical), ("worst", worst))):
        if "t" not in r:
            continue
        gb, gf = r["gap_bounds"]
        gsim = np.interp(gb, r["tb"], r["tsim"])
        for ax in axes[:, col]:
            ax.fill_between(gsim, 0, 1, where=gf > 0, transform=ax.get_xaxis_transform(), color="#f0b060", alpha=0.35, linewidth=0,
                            label="gyro away")
            ax.grid(alpha=0.3)
        lost = (r["flags"] & 12) != 0
        axes[0, col].plot(r["sim"], r["pos_err"], color="#1f4e9c")
        axes[0, col].plot(r["sim"][lost], r["pos_err"][lost], ".", color="#c0202a", ms=3, label="LOST or VISION_LOST")
        axes[1, col].plot(r["sim"], r["head_err"], color="#1f4e9c")
        axes[1, col].axhline(0, color="k", lw=0.5)
        row_ = row(r)
        axes[0, col].set_title("%s: %s (%.0f %% covered, ended: %s)" % (label, r["name"], row_["cov"], classify(row_["end"])), fontsize=10)
        axes[0, col].set_ylabel("position error (m)")
        axes[1, col].set_ylabel("heading error (deg)")
        axes[1, col].set_xlabel("simulated time (s)")
        axes[0, col].legend(loc="upper left", fontsize=8)
    fig.suptitle("Explorer, %s: the filter's pose against the twin's truth" % cond)
    fig.tight_layout()
    fig.savefig(path, dpi=110)
    plt.close(fig)


def main():
    runs = pathlib.Path(sys.argv[1])
    figs = pathlib.Path(sys.argv[2])
    figs.mkdir(parents=True, exist_ok=True)
    conds = sys.argv[3:] or sorted(p.name for p in runs.iterdir() if p.is_dir())
    for cond in conds:
        loaded = []
        for d in sorted((runs / cond).iterdir()):
            if d.is_dir() and (d / "result.json").exists():
                try:
                    loaded.append(load_run(d))
                except Exception as e:  # a run that did not finish is listed, not hidden
                    print("%s/%s: unreadable (%s)" % (cond, d.name, e))
        if not loaded:
            continue
        rows = [row(r) for r in loaded]
        print("\n### %s\n" % cond)
        print("| run | coverage | contacts | pose err end (m) | max (m) | heading err end / max (deg) | ended | lost stops | re-sweeps | sim s | gyro away driven |")
        print("|---|---|---|---|---|---|---|---|---|---|---|")
        for r in rows:
            print("| %s | %.1f %% | %d | %.2f | %.2f | %.0f / %.0f | %s | %d | %d | %.0f | %.0f %% |" % (
                r["name"], r["cov"], r["contacts"], r["err_end"], r["err_max"], r["head_end"], r["head_max"], r["end"], r["lost"], r["resw"], r["sim"], r["away"]))
        print()
        print(fmt_cond(cond, rows))
        withp = [(row(r)["err_max"], r) for r in loaded if "t" in r]
        if withp:
            withp.sort(key=lambda a: a[0])
            figure(figs / ("%s.png" % cond.replace("+", "-")), cond, withp[len(withp) // 2][1], withp[-1][1])


main()
