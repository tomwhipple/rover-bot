#!/usr/bin/env python3
"""slam-join held to the twin's truth (rover-bot#164, docs/2026-12-14-join-twin.md).

Two saved maps of the twin (sim/map_accuracy.py runs: each run's saved map and truth.csv, begun on the same home marker at the same true start, so the
true transform between their frames is the identity) are joined by `slam-join`, with the home and with the home held out (--no-home), and scored:

  stations   each joined station against the truth at its time (B's ids follow A's in the joined map); the same for the stations as saved (B pasted
             at the identity: what the home claim alone gives)
  origin     B's origin in A's after the join (slam-join's own line): the truth is (0, 0, 0); also with the home held out (--no-home), and with B
             as if begun elsewhere (--no-home, and B's stations matched only from the first 1 m or more from its start: --b-from)
  walls      the occupied cells (log-odds 24 or more, map_accuracy's OCC_AT) against the world's true surfaces: the median distance and the share within
             10 cm; joined, and each map alone
  matches    every accepted cross-map match (slam-join --matches-csv): the true distance between the two cameras (a one-place match claims 0), and the
             heading of T the match says less the heading that the two maps' own saved-pose errors make the right answer (the matcher's heading error)

    join_truth.py --world lab_home RUN_A RUN_B [RUN ...] --out SCRATCH [--conf FILE] [--slam-join PATH] [--json OUT.json]

Each RUN is a directory holding `maps/<map id>/` and `truth.csv` (map_accuracy's seedN/ with run/truth.csv copied beside maps/). Every ordered pair
(A earlier on the command line) is joined. The repo's Python (numpy, mujoco for the world's shapes).
"""
import argparse
import json
import math
import pathlib
import re
import struct
import subprocess
import sys
from typing import Any, Dict

import numpy as np

HERE = pathlib.Path(__file__).resolve().parent
REPO = HERE.parent
sys.path.insert(0, str(HERE))
import map_accuracy as ma  # noqa: E402

RECORD = 4116
ELSEWHERE_M = 1.0  # B "begun elsewhere": its stations matched only from the first this far from its start
HEAD = 32


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def newest_rev(mapdir):
    revs = sorted(p for p in pathlib.Path(mapdir).glob("rev-*") if not p.name.endswith(".tmp"))
    return revs[-1]


def load_rvmap(path):
    """{(tx, ty): int8 64x64} of a saved tiles.rvmap (map_store.hpp's format: 32-byte header, records of 4116 bytes, 12-byte footer)."""
    b = pathlib.Path(path).read_bytes()
    if b[:5] != b"RVMAP":
        raise ValueError("%s: not a saved map" % path)
    n = struct.unpack_from("<I", b, 20)[0]
    out = {}
    for k in range(n):
        o = HEAD + k * RECORD
        tx, ty = struct.unpack_from("<ii", b, o)
        out[(tx, ty)] = np.frombuffer(b, dtype=np.int8, count=4096, offset=o + 16).reshape(64, 64)
    return out


def stations(mapdir):
    """[(id, x, y, h, boot_ns)] of a map's newest revision."""
    st = []
    for ln in (newest_rev(mapdir) / "manifest").read_text().splitlines():
        f = ln.split()
        if f and f[0] == "station":
            st.append((int(f[1]), float(f[2]), float(f[3]), float(f[4]), int(f[14])))
    return st


def the_map(run):
    m = sorted(p for p in (pathlib.Path(run) / "maps").glob("map-*") if p.is_dir())
    if len(m) != 1:
        raise ValueError("%s: %d saved maps" % (run, len(m)))
    return m[0]


def run_join(sj, conf, a, b, extra, out_root=None, csv=None):
    cmd = [sj] + (["--conf", conf] if conf else []) + list(extra)
    if csv:
        cmd += ["--matches-csv", str(csv)]
    cmd += ["--out", str(out_root)] if out_root else ["--dry-run"]
    p = subprocess.run(cmd + [str(a), str(b)], capture_output=True, text=True)
    txt = p.stdout + p.stderr
    r = dict(exit=p.returncode, text=txt)
    m = re.search(r"B's origin in A's origin's frame after the join: \((-?[\d.]+), (-?[\d.]+)\) m, (-?[\d.]+) deg", txt)
    if m:
        r["origin"] = (float(m.group(1)), float(m.group(2)), float(m.group(3)))
    m = re.search(r"largest set that agrees: (\d+) matches \((\d+) of them one place\)", txt)
    if m:
        r["set"], r["set_place"] = int(m.group(1)), int(m.group(2))
    m = re.search(r"(\d+) pairs tried, (\d+) accepted", txt)
    if m:
        r["tried"], r["accepted"] = int(m.group(1)), int(m.group(2))
    m = re.search(r"REFUSED: (.*)", txt)
    if m:
        r["refused"] = m.group(1)
    m = re.search(r"joined: (\S+): ", txt)
    if m:
        r["joined_dir"] = m.group(1)
    return r


def station_errors(st, truth):
    """Position error (m) and heading error (rad) of each station against the truth at its time."""
    t = np.array([s[4] for s in st], dtype=np.float64)
    tx, ty, th = ma.truth_at(truth, t)
    ex = np.array([s[1] for s in st]) - tx
    ey = np.array([s[2] for s in st]) - ty
    eh = np.array([wrap(s[3] - h) for s, h in zip(st, th)])
    return np.hypot(ex, ey), eh, (tx, ty, th)


def wall_scores(tiles, sdf):
    occ = ma.occupied_points(tiles)
    if len(occ) < 10:
        return dict(occupied=int(len(occ)))
    d = np.abs(sdf(occ[:, 0], occ[:, 1]))
    return dict(occupied=int(len(occ)), median_mm=float(np.median(d) * 1000), within_10cm=float(np.mean(d <= 0.10)))


def camera_truth(sx, sy, sh, cx, cy, tx, ty, th):
    """A camera at (cx, cy) in the frame where its station is saved at (sx, sy, sh), carried to the station's true pose (tx, ty, th)."""
    dx, dy = cx - sx, cy - sy
    c, s = math.cos(-sh), math.sin(-sh)
    lx, ly = c * dx - s * dy, s * dx + c * dy
    c, s = math.cos(th), math.sin(th)
    return tx + c * lx - s * ly, ty + s * lx + c * ly


def match_truth(csv_path, sta, stb, tra, trb):
    """Each accepted match: kind, in the set, the true distance between its cameras (m), the matcher's heading error (deg), the set's place
    deviation (m)."""
    ia = {s[0]: k for k, s in enumerate(sta)}
    ib = {s[0]: k for k, s in enumerate(stb)}
    _, eha, (ax_, ay_, ah_) = station_errors(sta, tra)
    _, ehb, (bx_, by_, bh_) = station_errors(stb, trb)
    out = []
    lines = pathlib.Path(csv_path).read_text().splitlines()
    head = lines[0].split(",")
    for ln in lines[1:]:
        r = dict(zip(head, ln.split(",")))
        a, b = ia[int(r["a_station"])], ib[int(r["b_station"])]
        sa, sb = sta[a], stb[b]
        ca = camera_truth(sa[1], sa[2], sa[3], float(r["ax"]), float(r["ay"]), ax_[a], ay_[a], ah_[a])
        cb = camera_truth(sb[1], sb[2], sb[3], float(r["bx"]), float(r["by"]), bx_[b], by_[b], bh_[b])
        right_th = wrap(eha[a] - ehb[b])  # the heading of T a perfect match says, given each map's saved-pose heading error (the true T is 0)
        out.append(dict(a=int(r["a_station"]), b=int(r["b_station"]), kind=r["kind"], agrees=r["agrees"] == "1",
                        true_apart_m=math.hypot(ca[0] - cb[0], ca[1] - cb[1]),
                        head_err_deg=math.degrees(wrap(math.radians(float(r["th_deg"])) - right_th)),
                        th_deg=float(r["th_deg"]), place_dev_m=float(r["place_dev_m"])))
    return out


def summary(v):
    v = np.asarray(v, dtype=float)
    if len(v) == 0:
        return None
    return dict(n=int(len(v)), median=float(np.median(v)), p90=float(np.percentile(v, 90)), max=float(v.max()), mean=float(v.mean()))


def one_pair(args, world, start, ra, rb, k):
    ma_, mb_ = the_map(ra), the_map(rb)
    tra = ma.load_truth(pathlib.Path(ra) / "truth.csv", start)
    trb = ma.load_truth(pathlib.Path(rb) / "truth.csv", start)
    _, sdf = ma.world_in_start_frame(world, start)
    sta, stb = stations(ma_), stations(mb_)
    out_root = pathlib.Path(args.out) / ("pair%d" % k)
    out_root.mkdir(parents=True, exist_ok=True)
    csv = out_root / "matches.csv"
    res: Dict[str, Any] = dict(a=str(ra), b=str(rb), stations_a=len(sta), stations_b=len(stb))
    j = run_join(args.slam_join, args.conf, ma_, mb_, args.join_arg, out_root=out_root, csv=csv)
    jn = run_join(args.slam_join, args.conf, ma_, mb_, list(args.join_arg) + ["--no-home"], csv=out_root / "matches-nohome.csv")
    # B as if begun elsewhere: no home, and B's stations matched only from the first one ELSEWHERE_M or more from where it began
    nfrom = next((k_ for k_, st_ in enumerate(stb) if math.hypot(st_[1], st_[2]) >= ELSEWHERE_M), len(stb))
    (out_root / "elsewhere").mkdir(exist_ok=True)
    je = run_join(args.slam_join, args.conf, ma_, mb_, list(args.join_arg) + ["--no-home", "--b-from", str(nfrom)], out_root=out_root / "elsewhere",
                  csv=out_root / "matches-elsewhere.csv")
    (out_root / "join-elsewhere.txt").write_text(je["text"])
    el: Dict[str, Any] = {k_: v for k_, v in je.items() if k_ != "text"}
    el["b_from"] = nfrom
    if "joined_dir" in je:
        stj = stations(pathlib.Path(je["joined_dir"]))
        e_, _, _ = station_errors([(s_[0], s_[1], s_[2], s_[3], o[4]) for s_, o in zip(stj[len(sta):], stb)], trb)
        el["joined_b_m"] = summary(e_)
        el["joined_b_from_m"] = summary(e_[nfrom:])
    res["elsewhere"] = el
    res["join"] = {k_: v for k_, v in j.items() if k_ != "text"}
    res["no_home"] = {k_: v for k_, v in jn.items() if k_ != "text"}
    (out_root / "join.txt").write_text(j["text"])
    (out_root / "join-nohome.txt").write_text(jn["text"])
    ea, _, _ = station_errors(sta, tra)
    eb, _, _ = station_errors(stb, trb)
    res["saved_a_m"] = summary(ea)
    res["saved_b_m"] = summary(eb)          # B pasted at the identity: the home claim alone
    res["walls_a"] = wall_scores(load_rvmap(newest_rev(ma_) / "tiles.rvmap"), sdf)
    res["walls_b"] = wall_scores(load_rvmap(newest_rev(mb_) / "tiles.rvmap"), sdf)
    if "joined_dir" in j:
        jd = pathlib.Path(j["joined_dir"])
        stj = stations(jd)
        ja, jb = stj[:len(sta)], stj[len(sta):]
        # the joined stations keep their times: each against its own run's truth
        eja, _, _ = station_errors([(s[0], s[1], s[2], s[3], o[4]) for s, o in zip(ja, sta)], tra)
        ejb, _, _ = station_errors([(s[0], s[1], s[2], s[3], o[4]) for s, o in zip(jb, stb)], trb)
        res["joined_a_m"] = summary(eja)
        res["joined_b_m"] = summary(ejb)
        res["walls_joined"] = wall_scores(load_rvmap(newest_rev(jd) / "tiles.rvmap"), sdf)
    if csv.exists():
        res["matches"] = match_truth(csv, sta, stb, tra, trb)
    return res


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("runs", nargs="+")
    ap.add_argument("--world", choices=sorted(ma.WORLDS), required=True)
    ap.add_argument("--out", required=True, help="scratch: the joined maps and slam-join's output")
    ap.add_argument("--conf", default=None, help="slam-join --conf (the runs' camera settings)")
    ap.add_argument("--slam-join", default=str(REPO / "build/tools/slam-join"))
    ap.add_argument("--join-arg", action="append", default=[], metavar="ARG", help="one more slam-join argument (e.g. --place-sd=0.3 as two)")
    ap.add_argument("--json", default=None)
    args = ap.parse_args()
    world, start, _ = ma.WORLDS[args.world]
    pairs = [(i, j) for i in range(len(args.runs)) for j in range(i + 1, len(args.runs))]
    allres = []
    for k, (i, j) in enumerate(pairs):
        r = one_pair(args, world, start, args.runs[i], args.runs[j], k)
        allres.append(r)
        jo, nh = r["join"], r["no_home"]
        f = lambda s: "-" if not s else "%.3f/%.3f" % (s["mean"], s["max"])  # noqa: E731
        w = lambda s: "-" if not s or "median_mm" not in s else "%.0f mm %.0f%%" % (s["median_mm"], 100 * s["within_10cm"])  # noqa: E731
        print("%s + %s: accepted %s, set %s (%s place)%s | B saved %s joined %s m | A saved %s joined %s m | origin %s | no home: %s%s | walls A %s B %s joined %s"
              % (pathlib.Path(args.runs[i]).name, pathlib.Path(args.runs[j]).name, jo.get("accepted"), jo.get("set"), jo.get("set_place"),
                 " REFUSED " + jo["refused"] if "refused" in jo else "", f(r["saved_b_m"]), f(r.get("joined_b_m")), f(r["saved_a_m"]), f(r.get("joined_a_m")),
                 jo.get("origin"), nh.get("origin"), " REFUSED " + nh["refused"] if "refused" in nh else "", w(r["walls_a"]), w(r["walls_b"]),
                 w(r.get("walls_joined"))))
        el = r["elsewhere"]
        print("    begun elsewhere (no home, B matched from station %d): %s" % (el["b_from"], "REFUSED " + el["refused"] if "refused" in el else
              "origin %s, B's stations %s m (from station %d on: %s m)" % (el.get("origin"), f(el.get("joined_b_m")), el["b_from"], f(el.get("joined_b_from_m")))))
    if args.json:
        pathlib.Path(args.json).write_text(json.dumps(allres, indent=1))


if __name__ == "__main__":
    main()
