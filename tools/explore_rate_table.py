#!/usr/bin/env python3
"""One table over camera-only runs (rover-bot#123, docs/2026-12-08-camera-explore-rate.md).

usage: python3 -I tools/explore_rate_table.py DIR [DIR ...]
Each DIR holds s<seed>/<run>/result.json (build/run_batch.sh's output). Prints, per seed and the mean: how the run ended, sim seconds,
coverage, true path, contacts, false free share, the nearest approach (min clearance) to a wall, legs and stations.
"""
import glob
import json
import os
import sys


def rows(d):
    out = []
    for p in sorted(glob.glob(os.path.join(d, "s*", "*", "result.json"))):
        with open(p) as f:
            r = json.load(f)
        ff = r.get("false_free") or {}
        series = r.get("series") or []
        cov = series[-1]["coverage"] if series else r.get("final", {}).get("coverage", 0.0)
        end = str(r.get("ended", ""))
        if r.get("explorer") and r["explorer"].get("reason"):
            end = str(r["explorer"]["reason"])
        out.append(dict(seed=r.get("seed"), end=end[:46], sim=r.get("sim_total", 0), cov=100 * cov, path=r.get("true_path_m", 0),
                        contacts=len(r.get("contacts") or []), ff=100 * ff.get("share", 0), clr=100 * r.get("min_clearance_m", 0),
                        legs=r.get("legs", 0), stations=r.get("stations", 0)))
    return out


def main():
    for d in sys.argv[1:]:
        rs = rows(d)
        print("== %s" % d)
        print("seed  ended                                           sim s  cov %  path m  contacts  false free %  nearest cm  legs  stations")
        for r in sorted(rs, key=lambda x: x["seed"]):
            print("%4s  %-46s %5.0f  %5.1f  %6.2f  %8d  %12.1f  %10.1f  %4d  %8d" %
                  (r["seed"], r["end"], r["sim"], r["cov"], r["path"], r["contacts"], r["ff"], r["clr"], r["legs"], r["stations"]))
        if rs:
            n = len(rs)
            print("mean  %-46s %5.0f  %5.1f  %6.2f  %8d  %12.1f  %10.1f  %4.0f  %8.0f" %
                  ("", sum(r["sim"] for r in rs) / n, sum(r["cov"] for r in rs) / n, sum(r["path"] for r in rs) / n,
                   sum(r["contacts"] for r in rs), sum(r["ff"] for r in rs) / n, min(r["clr"] for r in rs),
                   sum(r["legs"] for r in rs) / n, sum(r["stations"] for r in rs) / n))


if __name__ == "__main__":
    main()
