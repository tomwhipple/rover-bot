#!/usr/bin/env python3
"""What a back-off moves (rover-bot#123 step 5, docs/2026-12-11-contact-backoff.md).

Reads the explorer's trace (explore-trace.csv) of each recording and, for every stretch of phase `backoff`, prints how far the pose moved over it (the
metres along the reversing direction, and the straight distance), how far the heading turned, the commanded level at its end and why the leg stopped
(`stop_by`).  Numbers only.  Usage: python3 -I tools/backoff_survey.py DIR... [--csv]
"""
import csv
import math
import sys


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def backoffs(path):
    rows = list(csv.DictReader(open(path)))
    i, n = 0, len(rows)
    out = []
    while i < n:
        if rows[i]["phase"] != "backoff":
            i += 1
            continue
        j = i
        while j + 1 < n and rows[j + 1]["phase"] == "backoff":
            j += 1
        # the pose just before the stretch, to its last row: what the reverse did
        a = rows[max(i - 1, 0)]
        b = rows[min(j + 1, n - 1)]
        x0, y0, h0 = float(a["x"]), float(a["y"]), float(a["heading"])
        x1, y1, h1 = float(b["x"]), float(b["y"]), float(b["heading"])
        dx, dy = x1 - x0, y1 - y0
        back = -(dx * math.cos(h0) + dy * math.sin(h0))  # metres reversed along the heading it began with
        dist = math.hypot(dx, dy)
        dur = float(rows[j]["t_s"]) - float(rows[i]["t_s"])
        lvl = max(abs(float(r["cmd_lin"])) for r in rows[i:j + 1])
        out.append(dict(t=float(rows[i]["t_s"]), dur=dur, back=back, dist=dist, turn=math.degrees(wrap(h1 - h0)), lvl=lvl,
                        stop=rows[i - 1]["stop_by"] if i else "", prev=rows[i - 1]["phase"] if i else ""))
        i = j + 1
    return out


def main():
    dirs = [a for a in sys.argv[1:] if not a.startswith("--")]
    csv_out = "--csv" in sys.argv
    if csv_out:
        print("rec,t_s,dur_s,back_m,dist_m,turn_deg,max_level,stop_by,from_phase")
    for d in dirs:
        try:
            bs = backoffs(d.rstrip("/") + "/explore-trace.csv")
        except OSError:
            continue
        for b in bs:
            row = (d.rstrip("/").split("/")[-1], b["t"], b["dur"], b["back"], b["dist"], b["turn"], b["lvl"], b["stop"], b["prev"])
            if csv_out:
                print("%s,%.1f,%.2f,%.3f,%.3f,%.1f,%.2f,%s,%s" % row)
            else:
                print("%s t=%8.1f dur=%.2f back=%+.3f m dist=%.3f m turn=%+.1f deg lvl=%.2f stop_by=%s from=%s" % row)


if __name__ == "__main__":
    main()
