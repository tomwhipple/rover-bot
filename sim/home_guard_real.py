#!/usr/bin/env python3
"""What the home fix guard (slam_home_guard_base_mm, slam_home_guard_per_m_mm) would have refused among the real fixes of recordings
(docs/2026-12-12-home-fix-guard.md). Numbers only; it reads each recording's home-fixes.csv (the live fixer's own rows: err_m, d_since_m, applied).

    home_guard_real.py REC_DIR [REC_DIR ...] [--rule BASE_M PER_M ...]

A fix is refused by a rule when its size (err_m) is over BASE_M + PER_M * d_since_m. Prints, per rule, how many of the fixes are refused, and the
size and d_since of each refused one, then the fixes' size against the distance driven (the ratio's quartiles). Standard library only.
"""
import csv
import pathlib
import sys


def main():
    args = sys.argv[1:]
    rules = [(0.08, 0.10), (0.10, 0.12)]
    dirs = []
    i = 0
    while i < len(args):
        if args[i] == "--rule":
            rules = []
            i += 1
            while i + 1 < len(args) and not args[i].startswith("--"):
                rules.append((float(args[i]), float(args[i + 1])))
                i += 2
            continue
        dirs.append(args[i])
        i += 1
    rows = []
    for d in dirs:
        p = pathlib.Path(d) / "home-fixes.csv"
        if not p.exists():
            continue
        for rec in csv.DictReader(open(p)):
            rows.append((pathlib.Path(d).name, int(rec["fix_id"]), float(rec["err_m"]), float(rec["d_since_m"]), rec["applied"] in ("1", "true", "True")))
    print("%d fixes in %d recordings (%d applied)" % (len(rows), len({r[0] for r in rows}), sum(1 for r in rows if r[4])))
    if not rows:
        return 1
    ratios = sorted(r[2] / max(r[3], 0.1) for r in rows)
    q = lambda f: ratios[min(int(f * len(ratios)), len(ratios) - 1)]  # noqa: E731
    print("size over distance driven since the last fix (m per m): quartiles %.3f %.3f %.3f, max %.3f" % (q(0.25), q(0.5), q(0.75), ratios[-1]))
    for base, per in rules:
        refused = [r for r in rows if r[2] > base + per * r[3]]
        print("rule %.2f m + %.2f m per m: refuses %d of %d (applied ones: %d)" % (base, per, len(refused), len(rows), sum(1 for r in refused if r[4])))
        for r in refused:
            print("   %s fix %d: size %.3f m after %.2f m driven%s" % (r[0], r[1], r[2], r[3], "" if r[4] else " (not applied)"))
    return 0


if __name__ == "__main__":
    sys.exit(main())
