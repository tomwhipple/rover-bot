#!/usr/bin/env python3
"""What each pre-push gate costs, from the logs that tools/prepush.sh leaves (rover-bot#183; the table in docs/gate-cost.md).

    python3 -I tools/gate_cost.py [--logs build/prepush-logs] [--all] [--since YYYY-MM-DD]

Reads <logs>/<stamp>-<pid>/<gate>.secs (seconds) and prints a Markdown table, one row per gate: runs, minimum, median, maximum and the
latest run, and the failures counted from <gate>.rc (a gate whose rc is not 0). --all also reads the logs of every sibling worktree
(.claude/worktrees/*/build/prepush-logs next to this one), read only. --since keeps the runs whose directory stamp is that day or later.
"""
from __future__ import annotations

import argparse
import pathlib
import statistics
import sys


def read_runs(logs: list[pathlib.Path], since: str) -> dict[str, list[tuple[str, int, bool]]]:
    """gate -> [(stamp, seconds, failed)] in stamp order."""
    out: dict[str, list[tuple[str, int, bool]]] = {}
    for root in logs:
        if not root.is_dir():
            continue
        for run in sorted(root.iterdir()):
            stamp = run.name
            if not run.is_dir() or stamp[:8] < since.replace("-", ""):
                continue
            for secs in run.glob("*.secs"):
                gate = secs.stem
                try:
                    s = int(secs.read_text().strip())
                except ValueError:
                    continue
                rc = run / (gate + ".rc")
                failed = rc.exists() and rc.read_text().strip() not in ("", "0")
                out.setdefault(gate, []).append((stamp, s, failed))
    for runs in out.values():
        runs.sort()
    return out


def table(runs: dict[str, list[tuple[str, int, bool]]]) -> str:
    rows = ["| gate | runs | failed | min s | median s | max s | latest s |", "|---|---|---|---|---|---|---|"]
    for gate in sorted(runs, key=lambda g: -statistics.median(s for _, s, _ in runs[g])):
        secs = [s for _, s, _ in runs[gate]]
        rows.append(f"| {gate} | {len(secs)} | {sum(1 for _, _, f in runs[gate] if f)} | {min(secs)} | {int(statistics.median(secs))} | "
                    f"{max(secs)} | {runs[gate][-1][1]} |")
    return "\n".join(rows)


def main(argv: list[str]) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--logs", default="build/prepush-logs")
    ap.add_argument("--all", action="store_true", help="also the logs of every sibling worktree")
    ap.add_argument("--since", default="0000-00-00")
    args = ap.parse_args(argv)
    logs = [pathlib.Path(args.logs)]
    if args.all:
        here = pathlib.Path(args.logs).resolve().parent.parent
        logs += sorted(here.parent.glob("*/build/prepush-logs"))
    runs = read_runs(logs, args.since)
    if not runs:
        print("no gate logs found in: " + ", ".join(str(p) for p in logs), file=sys.stderr)
        return 1
    print(table(runs))
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
