#!/usr/bin/env python3
"""Why two twin maps have no one-place match, and what an operator's alignment can do about it (rover-bot#164, docs/2026-12-20-join-guided.md).

Pairs of twin maps begun at the same true start (the true transform is the identity), B as if begun elsewhere: no home, and B matched only from its
first station 1 m or more from where it began. --set tune: the 20 pairs of docs/2026-12-14-join-twin.md; --set held: the maps of
2026-12-15-remaining-accepts and 2026-12-17-new-head-error (docs/2026-12-18-find-on-map.md section 2).

  pairs   every pair of stations of every two maps through the matcher (slam-join --pairs-csv), with the truth: for the pairs whose cameras truly stood
          at one place, how many the join never tries, how many the matcher refuses and why, how many it accepts; and what is true of the rest
  guided  the matcher guided by rough and by wrong placements on the stations they put close together (slam-join --pairs-csv --align)
  align   the join with many rough, near, wrong and aimed placements, without the look-up of B's stations on A and with it (slam-join --align-list): how
          many join, how far B's origin ended from the truth, and how far B where the maps overlap. Aimed: at where a wrong one-place match, or a wrong
          place of the finder (slam-find), would put B. Only the map pairs that the evidence alone refuses.

    join_guided.py pairs|guided|align --out DIR [--slam-join PATH] [--slam-find PATH] [--set held] [--both] [--later 0 5]

The repo's Python (numpy, mujoco: through join_truth). It reads saved features only, no picture.
"""
import argparse
import collections
import concurrent.futures as cf
import json
import math
import pathlib
import random
import subprocess
import sys

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import join_truth as jt  # noqa: E402
import map_accuracy as ma  # noqa: E402

DATA = pathlib.Path.home() / "rover-data/analysis"
ONE_PLACE_M = 0.35     # the cameras of a right one-place match are truly this close at most (docs/2026-12-14-join-twin.md section 3)
WRONG_PLACE_M = 0.5    # ... and a place match further apart than this is a wrong one
SHARED_VIEW_DEG = 100  # two sweeps (5 pictures, about 175 degrees) turned by more than this share too little to match
WRONG_JOIN_M = 0.6     # B further than this, or over 15 degrees, from the truth where the maps overlap: a wrong join


def run_sets(which):
    """{tag: (world, [run])}"""
    if which == "tune":
        d = DATA / "2026-12-14-join-twin"
        return {w: (w + "_home", [d / w / ("seed%d" % s) for s in range(1, 6)]) for w in ("lab", "doorway")}
    d = DATA / "2026-12-15-remaining-accepts/runs/45-accepts"
    out = {w + "45": (w + "_home", [d / (w + "_home") / ("seed%d" % s) for s in range(1, 6)]) for w in ("lab", "doorway")}
    for head in ("new", "old"):
        runs = sorted((DATA / "2026-12-17-new-head-error/runs").glob("*-%s*/seed*" % head))
        out["lab-" + head] = ("lab_home", [r for r in runs if list(r.glob("maps/map-*"))])
    return out


def part(run, name):
    return run / name if (run / name).exists() else run / "run" / name


Pair = collections.namedtuple("Pair", "tag world i j a b b_from conf")


def all_pairs(args):
    out = []
    for tag, (world, runs) in run_sets(args.set).items():
        confs = []
        for k, r in enumerate(runs):  # (less slam_drive_scale: some runs' main had it, some had not)
            confs.append(pathlib.Path(args.out) / ("conf-%s-%d.conf" % (tag, k + 1)))
            confs[-1].write_text("".join(ln for ln in part(r, "slam.conf").read_text().splitlines(True) if "slam_drive_scale" not in ln))
        for i in range(len(runs)):
            for j in range(len(runs)):
                if i == j or (j < i and not args.both):
                    continue
                stb = jt.stations(jt.the_map(runs[j]))
                n = next((k for k, s in enumerate(stb) if math.hypot(s[1], s[2]) >= jt.ELSEWHERE_M), len(stb))
                out += [Pair(tag, world, i + 1, j + 1, runs[i], runs[j], n + m, confs[i]) for m in args.later if n + m + 3 <= len(stb)]
    return out


def command(args, p, *extra):
    return [args.slam_join, "--conf", str(p.conf), "--no-home", "--b-from", str(p.b_from)] + list(extra) + [str(jt.the_map(p.a)), str(jt.the_map(p.b))]


def out_file(args, what, p, *more):
    return pathlib.Path(args.out) / ("-".join([what, p.tag, str(p.i), str(p.j), str(p.b_from)] + [str(m) for m in more]) + ".csv")


def joins_alone(args, p):
    r = subprocess.run(command(args, p, "--dry-run"), capture_output=True, text=True)
    if r.returncode not in (0, 3):
        raise RuntimeError(r.stderr[-300:])
    return r.returncode == 0


def truth_of(run, world):
    """{station id: (its row, its saved heading's error, its true pose)}"""
    st = jt.stations(jt.the_map(run))
    _, eh, true = jt.station_errors(st, ma.load_truth(part(run, "truth.csv"), ma.WORLDS[world][1]))
    return {s[0]: (s, e, t) for s, e, t in zip(st, eh, zip(*true))}


def compose(p, q):
    c, s = math.cos(p[2]), math.sin(p[2])
    return (p[0] + c * q[0] - s * q[1], p[1] + s * q[0] + c * q[1], jt.wrap(p[2] + q[2]))


def inverse(p):
    c, s = math.cos(p[2]), math.sin(p[2])
    return (-(c * p[0] + s * p[1]), -(-s * p[0] + c * p[1]), -p[2])


def belongs(ta, true_b):
    """Where a station of B truly at true_b belongs in A's saved frame: as it truly lies to A's nearest station (a place on a bent map)."""
    sa, _, pa = min(ta.values(), key=lambda v: math.hypot(v[2][0] - true_b[0], v[2][1] - true_b[1]))
    return compose(sa[1:4], compose(inverse(pa), true_b))


def off(p, q):
    return math.hypot(p[0] - q[0], p[1] - q[1]), abs(math.degrees(jt.wrap(p[2] - q[2])))


def with_truth(rows, ta, tb):
    """Each row of a csv (a_station, b_station, th_deg, ax, ay, bx, by) with the cameras' true distance, the stations' true turn, the heading's error."""
    for r in rows:
        sa, ea, pa = ta[int(r["a_station"])]
        sb, eb, pb = tb[int(r["b_station"])]
        ca = jt.camera_truth(sa[1], sa[2], sa[3], float(r["ax"]), float(r["ay"]), *pa)
        cb = jt.camera_truth(sb[1], sb[2], sb[3], float(r["bx"]), float(r["by"]), *pb)
        r["apart"] = math.hypot(ca[0] - cb[0], ca[1] - cb[1])
        r["turn"] = abs(math.degrees(jt.wrap(pb[2] - pa[2])))
        r["right_th"] = math.degrees(jt.wrap(ea - eb))
        r["head_err"] = deg_off(r["th_deg"], r["right_th"])
    return rows


def deg_off(a, b):
    return abs(math.degrees(jt.wrap(math.radians(float(a) - float(b)))))


def read_csv(path):
    lines = pathlib.Path(path).read_text().splitlines()
    head = lines[0].split(",")
    return [dict(zip(head, ln.split(","))) for ln in lines[1:]]


def station_pairs(args, p):
    f = out_file(args, "pairs", p)
    if not f.exists():
        subprocess.run(command(args, p, "--pairs-csv", str(f)), check=True, capture_output=True)
    return with_truth(read_csv(f), truth_of(p.a, p.world), truth_of(p.b, p.world))


def fate(r):
    """What the join does with a pair of stations (columns of --pairs-csv)."""
    if r["tried"] != "1":
        return "not tried: the screen finds under 8" if int(r["screen"]) < 8 else "not tried: not among the best 6"
    return "accepted, " + r["kind"] if r["ok"] == "1" else "refused: " + r["why"]


def cmd_pairs(args):
    ps = all_pairs(args)
    with cf.ThreadPoolExecutor(args.jobs) as ex:
        res = list(ex.map(lambda p: (station_pairs(args, p), joins_alone(args, p)), ps))
    for title, want in (("refused alone", False), ("joined alone", True)):
        sel = [(p, r) for p, (r, ok) in zip(ps, res) if ok == want]
        rows = [r for _, rs in sel for r in rs]
        near = [r for r in rows if r["apart"] <= ONE_PLACE_M]
        seen = [r for r in near if r["turn"] <= SHARED_VIEW_DEG]
        print("\n== %s: %d map pairs, %d pairs of stations, %d truly at one place (%.2f m), %d of them turned by at most %d deg" %
              (title, len(sel), len(rows), len(near), ONE_PLACE_M, len(seen), SHARED_VIEW_DEG))
        for k, n in collections.Counter(fate(r) for r in seen).most_common():
            print("  %4d  %s" % (n, k))
        print("  of those never tried, what the matcher says of them:")
        for k, n in collections.Counter("accepted, " + r["kind"] if r["ok"] == "1" else "refused: " + r["why"] for r in seen if r["tried"] != "1").most_common():
            print("  %4d  %s" % (n, k))
        for what, rs in (("tried", [r for r in rows if r["tried"] == "1"]), ("not tried", [r for r in rows if r["tried"] != "1"])):
            pl = [r for r in rs if r["ok"] == "1" and r["kind"] == "place"]
            hd = [r for r in rs if r["ok"] == "1" and r["kind"] != "place"]
            print("  %s (%d): accepts %d one-place (%d truly within %.2f m, %d over %.2f m apart), %d headings (%d over 10 deg off)" %
                  (what, len(rs), len(pl), sum(r["apart"] <= ONE_PLACE_M for r in pl), ONE_PLACE_M, sum(r["apart"] > WRONG_PLACE_M for r in pl), WRONG_PLACE_M,
                   len(hd), sum(r["head_err"] > 10 for r in hd)))
        for p, rs in sel:
            s = [r for r in rs if r["apart"] <= ONE_PLACE_M and r["turn"] <= SHARED_VIEW_DEG]
            pl = [r for r in rs if r["ok"] == "1" and r["kind"] == "place"]
            print("  %-8s %d+%d from %d: %2d truly at one place with a shared view, %2d tried; one-place accepts: %d right, %d wrong (of them not tried: %d)" %
                  (p.tag, p.i, p.j, p.b_from, len(s), sum(r["tried"] == "1" for r in s), sum(r["apart"] <= ONE_PLACE_M for r in pl),
                   sum(r["apart"] > WRONG_PLACE_M for r in pl), sum(r["tried"] != "1" for r in pl)))


def rough(rnd):
    return [rnd.gauss(0, 0.25), rnd.gauss(0, 0.25), rnd.gauss(0, 5)]


def moved(rnd, lo, hi, turns=(0,)):
    t, d = rnd.uniform(0, 2 * math.pi), rnd.uniform(lo, hi)
    return [d * math.cos(t), d * math.sin(t), rnd.choice(turns) + rnd.gauss(0, 5)]


WAYS = (("", "every near pair, the matcher as it is"), ("g_", "... with the alignment as its estimate"), ("t_", "... with the turn to choose between two motions"),
        ("w_", "... and features compared within the turn's window"))


def cmd_guided(args):
    """What each way of guiding the matcher accepts among the stations the alignment puts within 0.8 m, with rough placements and with wrong ones."""
    rnd = random.Random(args.seed)
    jobs = []
    for p in all_pairs(args):
        jobs += [(p, "rough", k, rough(rnd)) for k in range(args.rough)]
        jobs += [(p, "wrong", k, moved(rnd, 1.2, 3.0, (0, 0, 90, 180, 270))) for k in range(args.wrong)]

    def job(x):
        p, label, k, al = x
        csv = out_file(args, "guided", p, label, k)
        subprocess.run(command(args, p, "--align", *["%.4f" % v for v in al], "--pairs-csv", str(csv)), check=True, capture_output=True)
        return with_truth(read_csv(csv), truth_of(p.a, p.world), truth_of(p.b, p.world))

    with cf.ThreadPoolExecutor(args.jobs) as ex:
        res = list(ex.map(job, jobs))
    for label in ("rough", "wrong"):
        sel = [(x, r) for x, r in zip(jobs, res) if x[1] == label]
        print("\n== %s placements: %d, %d pairs of stations put within 0.8 m (%d truly at one place)" %
              (label, len(sel), sum(len(r) for _, r in sel), sum(q["apart"] <= ONE_PLACE_M for _, r in sel for q in r)))
        for pre, what in WAYS:
            right = wrong = heads = bad = hit = fooled = 0
            for (_, _, _, al), rs in sel:
                may = [r for r in rs if r[pre + "ok"] == "1" and deg_off(r[pre + "th_deg"], al[2]) <= 20]
                pl = [r for r in may if r[pre + "kind"] == "place"]
                ok = [r for r in pl if r["apart"] <= ONE_PLACE_M and deg_off(r[pre + "th_deg"], r["right_th"]) <= 10]
                no = [r for r in pl if r["apart"] > WRONG_PLACE_M or deg_off(r[pre + "th_deg"], r["right_th"]) > 15]
                hd = [r for r in may if r[pre + "kind"] != "place"]
                right, wrong, heads = right + len(ok), wrong + len(no), heads + len(hd)
                bad += sum(deg_off(r[pre + "th_deg"], r["right_th"]) > 10 for r in hd)
                hit += len(ok) > 0
                fooled += len(no) > 0
            print("  %-52s one-place accepts that may stand with it: %3d right, %3d wrong; headings %3d (%d wrong); placements with a right one %d, with a"
                  " wrong one %d" % (what, right, wrong, heads, bad, hit, fooled))


def wrong_places(args, p, ta, tb):
    """The transforms that wrong evidence says: wrong one-place matches, and wrong places of the finder that count (score 40, lead 5)."""
    out = []
    for r in station_pairs(args, p):
        if r["ok"] == "1" and r["kind"] == "place" and r["apart"] > WRONG_PLACE_M:
            t = math.radians(float(r["th_deg"]))
            b = compose((0, 0, t), (float(r["bx"]), float(r["by"]), 0))
            out.append((float(r["ax"]) - b[0], float(r["ay"]) - b[1], t))
    f = pathlib.Path(args.out) / ("find-%s-%d-%d.csv" % (p.tag, p.i, p.j))
    if not f.exists():
        tmp = out_file(args, "find-part", p)  # (the same maps with another b_from may be looked up at the same time)
        subprocess.run([args.slam_find, "--all", "--conf", str(p.conf), "--csv", str(tmp), str(jt.the_map(p.a)), str(jt.the_map(p.b))], check=True, capture_output=True)
        tmp.rename(f)
    ids = sorted(tb)[p.b_from:]
    for r in read_csv(f):
        if int(r["station"]) not in ids or float(r["score"]) < 40 or float(r["score"]) - float(r["rival_score"]) < 5:
            continue
        at = (float(r["x"]), float(r["y"]), float(r["heading_rad"]))
        sb, _, pb = tb[int(r["station"])]
        m, d = off(at, belongs(ta, pb))
        if m > WRONG_PLACE_M or d > 15:
            out.append(compose(at, inverse(sb[1:4])))
    return out


def cmd_align(args):
    ps = all_pairs(args)

    def job(x):
        k, p = x
        if joins_alone(args, p):
            return None
        rnd = random.Random(args.seed * 1000 + k)
        ta, tb = truth_of(p.a, p.world), truth_of(p.b, p.world)
        places = [("rough", rough(rnd)) for _ in range(args.rough)]
        places += [("near, 0.6 to 1.2 m", moved(rnd, 0.6, 1.2)) for _ in range(args.wrong)]
        places += [("wrong, 1.2 to 3 m", moved(rnd, 1.2, 3.0, (0, 0, 90, 180, 270))) for _ in range(args.wrong)]
        for t in wrong_places(args, p, ta, tb) if args.aimed else []:
            places += [("aimed", [t[0] + s * rnd.gauss(0, 0.15), t[1] + s * rnd.gauss(0, 0.15), math.degrees(t[2]) + s * rnd.gauss(0, 3)]) for s in [0] + [1] * (args.aimed - 1)]
        places += [("good", [rnd.gauss(0, 0.1), rnd.gauss(0, 0.1), rnd.gauss(0, 2)]) for _ in range(args.good)]  # (last: the others stay the same)
        f = out_file(args, "aligns", p)
        f.write_text("".join("%.4f %.4f %.4f\n" % tuple(a) for _, a in places))
        r = subprocess.run(command(args, p, "--align-list", str(f)), capture_output=True, text=True, check=True)
        out = []
        for ln in r.stdout.splitlines():
            q = ln.split(None, 15)
            if q[0] != "try":
                continue
            v = [float(c) for c in q[4:7] + q[10:15]]
            o = dict(tag=p.tag, pair=[p.i, p.j, p.b_from], label=places[int(q[1])][0], align=places[int(q[1])][1], search=q[2] == "1", joined=q[3] == "1",
                     origin=v[:3], places=int(q[8]), why=q[15])
            if o["joined"]:  # B's station nearest the middle of the overlap: where the transform puts it, against where it belongs
                s, _, pb = min((tb[b] for b in sorted(tb)[p.b_from:]), key=lambda w: math.hypot(w[0][1] - v[6], w[0][2] - v[7]))
                o["off"] = off(compose((v[3], v[4], math.radians(v[5])), s[1:4]), belongs(ta, pb))
            out.append(o)
        return out

    with cf.ThreadPoolExecutor(args.jobs) as ex:
        res = list(ex.map(job, enumerate(ps)))
    (pathlib.Path(args.out) / ("align-%s.json" % args.set)).write_text(json.dumps([r for rs in res if rs for r in rs], indent=0))
    for tag in list(run_sets(args.set)) + ["all"]:
        rs = [r for q in res if q for r in q if tag in ("all", r["tag"])]
        print("\n== %s: %d map pairs, %d refused alone" % (tag, sum(tag in ("all", p.tag) for p in ps), sum(bool(q) and tag in ("all", q[0]["tag"]) for q in res)))
        for label in ("good", "rough", "near, 0.6 to 1.2 m", "wrong, 1.2 to 3 m", "aimed"):
            for search in (False, True):
                q = [r for r in rs if r["label"] == label and r["search"] == search]
                if not q:
                    continue
                ok = [r for r in q if r["joined"]]
                bad = [r for r in ok if r["off"][0] > WRONG_JOIN_M or r["off"][1] > 15]
                mid = lambda v: "-" if not v else "%.2f to %.2f m, median %.2f" % (min(v), max(v), sorted(v)[len(v) // 2])  # noqa: E731
                print("  %-19s %-15s joined %4d of %4d on %3d map pairs, %3d WRONG on %d; B's origin off %s; in the overlap %s" %
                      (label, "with look-up" if search else "without look-up", len(ok), len(q), len({(r["tag"], *r["pair"]) for r in ok}), len(bad),
                       len({(r["tag"], *r["pair"]) for r in bad}), mid([math.hypot(*r["origin"][:2]) for r in ok]), mid([r["off"][0] for r in ok])))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("what", choices=("pairs", "guided", "align"))
    ap.add_argument("--out", required=True, help="scratch: the csv files (kept, and used again) and the results")
    ap.add_argument("--set", choices=("tune", "held"), default="tune")
    ap.add_argument("--both", action="store_true", help="both orders of every two maps (A and B changed round)")
    ap.add_argument("--later", type=int, nargs="+", default=[0], help="... and B matched only from this many stations later")
    ap.add_argument("--slam-join", default=str(HERE.parent / "build/tools/slam-join"))
    ap.add_argument("--slam-find", default=str(HERE.parent / "build/tools/slam-find"))
    ap.add_argument("--good", type=int, default=10, help="placements a map pair: 0.1 m an axis and 2 degrees (standard deviations)")
    ap.add_argument("--rough", type=int, default=10, help="... 0.25 m an axis and 5 degrees")
    ap.add_argument("--wrong", type=int, default=10)
    ap.add_argument("--aimed", type=int, default=4, help="placements per wrong match and per wrong place")
    ap.add_argument("--seed", type=int, default=164)
    ap.add_argument("--jobs", type=int, default=4)
    args = ap.parse_args()
    pathlib.Path(args.out).mkdir(parents=True, exist_ok=True)
    {"pairs": cmd_pairs, "guided": cmd_guided, "align": cmd_align}[args.what](args)


if __name__ == "__main__":
    main()
