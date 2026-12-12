#!/usr/bin/env python3
"""The taped drives of 2026-12-07 against what the estimator made of them (docs/2026-12-12-drive-scale.md). Numbers only.

It reads slam-replay's CSVs (`--csv` the front end's rows, `--odom` the filter's), made with the floor scale at 1000 and at the shipped value:

    drive_scale_real.py LEG:TAPE_MM:RAW_CSV:RAW_ODOM:SHIPPED_ODOM [...]

per leg it prints the tape's distance, the wheel model's (the motor model's speed times dt, over the frames the wheels are driven),
the floor fit's own (the sum of its forward metres over the frames that have a fit, raw: scale 1; over the frames the filter's gate lets
through; and the passing frames' mean times the driven frames, which bridges the failed ones), and the fused estimate (the filter's end pose,
raw and shipped). Standard library only.
"""
import csv
import math
import sys


def rows(path):
    with open(path) as f:
        return list(csv.DictReader(f))


def one(leg, tape, fe_path, raw_path, ship_path):
    fe, raw, ship = rows(fe_path), rows(raw_path), rows(ship_path)
    n = len(raw)
    wheel = sum(float(r["model_v_mps"]) * float(r["dt_ms"]) for r in raw)  # m/s * ms = mm
    driven = [i for i in range(n) if raw[i]["driven"] == "1"]
    # the drive's window: from two frames before the first driven one to eight after the last (the rover coasts); outside it the rover is still
    lo, hi = max(driven[0] - 2, 0), min(driven[-1] + 8, n - 1)
    win = [i for i in range(lo, hi + 1) if fe[i]["floor_valid"] == "1"]
    valid = [float(fe[i]["floor_fwd_mm"]) for i in win]
    used = [float(fe[i]["floor_fwd_mm"]) for i in win if int(raw[i]["used"]) & 1]
    gate = [float(fe[i]["floor_fwd_mm"]) for i in win if int(fe[i]["floor_inliers"]) >= 12 and float(fe[i]["floor_quality"]) >= 0.3]
    # bridged: the passing frames' mean times the frames the wheels were driven (the failed frames take the mean)
    bridged = (sum(gate) / len(gate) * len(driven)) if gate else 0.0
    fused_raw = math.hypot(float(raw[-1]["x_mm"]), float(raw[-1]["y_mm"]))
    fused_ship = math.hypot(float(ship[-1]["x_mm"]), float(ship[-1]["y_mm"]))
    return dict(leg=leg, tape=tape, wheel=wheel, fit_all=sum(valid), fit_gate=sum(gate), fit_used=sum(used), fit_bridged=bridged,
                n_driven=len(driven), n_used=len(used), n_gate=len(gate), fused_raw=fused_raw, fused_ship=fused_ship)


def main():
    out = []
    for a in sys.argv[1:]:
        leg, tape, fe, raw, ship = a.split(":")
        out.append(one(leg, float(tape), fe, raw, ship))
    print("leg  tape  wheel  fit(all valid)  fit(gate 12/0.3)  fit(used)  fit(bridged)  fused@1.00  fused@shipped   driven used gate   [ratios to tape]")
    tot = {k: 0.0 for k in ("tape", "wheel", "fit_all", "fit_gate", "fit_used", "fit_bridged", "fused_raw", "fused_ship")}
    for r in out:
        for k in tot:
            tot[k] += r[k]
        print("%-3s %5.0f %6.0f %8.0f %12.0f %12.0f %12.0f %12.0f %12.0f %8d %5d %4d   %.2f %.2f %.2f %.2f %.2f %.2f" % (
            r["leg"], r["tape"], r["wheel"], r["fit_all"], r["fit_gate"], r["fit_used"], r["fit_bridged"], r["fused_raw"], r["fused_ship"],
            r["n_driven"], r["n_used"], r["n_gate"], r["wheel"] / r["tape"], r["fit_all"] / r["tape"], r["fit_used"] / r["tape"],
            r["fit_bridged"] / r["tape"], r["fused_raw"] / r["tape"], r["fused_ship"] / r["tape"]))
    print("all %5.0f %6.0f %8.0f %12.0f %12.0f %12.0f %12.0f %12.0f   [ratios] %.2f %.2f %.2f %.2f %.2f %.2f" % (
        tot["tape"], tot["wheel"], tot["fit_all"], tot["fit_gate"], tot["fit_used"], tot["fit_bridged"], tot["fused_raw"], tot["fused_ship"],
        tot["wheel"] / tot["tape"], tot["fit_all"] / tot["tape"], tot["fit_used"] / tot["tape"], tot["fit_bridged"] / tot["tape"],
        tot["fused_raw"] / tot["tape"], tot["fused_ship"] / tot["tape"]))
    return 0


if __name__ == "__main__":
    sys.exit(main())
