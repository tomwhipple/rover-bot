#!/usr/bin/env python3
"""Measures the floor model (v1, and the candidates of docs/2026-12-11-floor-model.md) on the labelled floor set.

usage: floor_set_eval.py TABLE.npz DUMPDIR [--cand NAME ...] [--bad N] [--sheet-dir DIR]

For each patch (4 bands x 3 cell rows, or 12 cells above the horizon) the verdict of a rule on the patch's frame:
  FLOOR     the follower, with the rule's cell test, follows the floor through the patch's rows in at least 3 of its 4 bands (horizon patches: 9 of 12 cells held)
  UNKNOWN   not FLOOR, but at least 9 of the 12 cells are "unknown floor-like" (the rule's soft state)
  NO        neither
under one of three models: CURRENT (the prototypes the layer held at that frame, after its drive-over learning), DECLARED (the prototypes of the run's
first 3 frames only), FOREIGN (for hallway patches: the lab's, from the last lab run before the hallway: a carpet the model has never seen).
"""
import argparse
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from floor_set_lib import V1, follow, in_model, protos_of, read_dump, with_gain  # noqa: E402
from floor_set_stats import lighting, nproto  # noqa: E402

KIND = {0: "floor", 1: "foot", 2: "nofloor", 3: "horizon"}


# ------------------------------------------------------------------ candidates: cell tests
# A rule returns (inm, soft): (R,B) bool arrays. inm: the cell is held (it is floor, as v1's "in the model"); soft: unknown floor-like.

def rule_v1(c, P, prm):
    return in_model(c[0], c[1], c[2], c[3], P), np.zeros(c[0].shape, bool)


def _near_offset(c, P, rows=6, in_c=32):
    """The picture's chroma offset from the model: the median of (cell - nearest prototype) over the near rows' cells v1 holds. (0, 0, False) when too few."""
    near = c[:, :rows, :]
    held = in_model(near[0], near[1], near[2], near[3], P, dict(V1, in_c=in_c))
    if held.sum() < 8:
        return 0, 0, False
    cu, cv = near[1][held], near[2][held]
    d = np.abs(cu[:, None] - P[None, :, 1]) + np.abs(cv[:, None] - P[None, :, 2])
    j = np.argmin(d, axis=1)
    return int(np.median(cu - P[j, 1])), int(np.median(cv - P[j, 2])), True


def make_rule_a(A_c=24, A_t=16, lo=0.45, hi=2.4, wb=True, soft_c=64, soft_t=30):
    """(a) chromaticity relative to the picture's own offset + texture, brightness a weak cue (a wide ratio band)."""
    def rule(c, P, prm):
        ou, ov, ok = _near_offset(c, P) if wb else (0, 0, False)
        inm = np.zeros(c[0].shape, bool)
        soft = np.zeros(c[0].shape, bool)
        for q in P:
            ratio_ok = (c[0] * 256 >= q[0] * 256 * lo) & (c[0] * 256 <= q[0] * 256 * hi)
            chroma = (np.abs(c[1] - ou - q[1]) <= A_c) & (np.abs(c[2] - ov - q[2]) <= A_c)
            inm |= ratio_ok & chroma & (c[3] - q[3] <= A_t)
            soft |= (np.abs(c[1] - ou - q[1]) <= soft_c) & (np.abs(c[2] - ov - q[2]) <= soft_c) & (c[3] - q[3] <= soft_t)
        inm |= in_model(c[0], c[1], c[2], c[3], P)
        return inm, soft & ~inm
    return rule


def make_rule_n(A_c=24, soft_c=48, soft_t=20, soft_lo=0.2, soft_hi=5.0, wb=True, y_up=None):
    """(a, strict) white balance normalised chroma with v1's own brightness and texture limits: the chroma of every cell is taken less the picture's offset
    (from the near rows the model holds), and must be within A_c of a prototype; brightness stays a strong cue (in_y, in_y_dark; y_up widens the bright side:
    the illuminant's scale up to y_up x the prototype). The soft state: chroma within soft_c after the offset, texture within soft_t, brightness anywhere in
    [soft_lo, soft_hi] x the prototype's, never clipped (y < 900)."""
    def rule(c, P, prm):
        ou, ov, ok = (prm["off"] if "off" in prm else _near_offset(c, P)) if wb else (0, 0, False)
        inm = in_model(c[0], c[1], c[2], c[3], P)
        soft = np.zeros(c[0].shape, bool)
        for q in P:
            dy = c[0] - q[0]
            hi = prm["in_y"] if y_up is None else np.maximum(prm["in_y"], (q[0] * (y_up - 1)).astype(int) if hasattr(q[0], "astype") else int(q[0] * (y_up - 1)))
            ybound = np.where(dy >= 0, dy <= hi, -dy <= prm["in_y_dark"])
            chroma = (np.abs(c[1] - ou - q[1]) <= A_c) & (np.abs(c[2] - ov - q[2]) <= A_c)
            inm |= ybound & chroma & (c[3] - q[3] <= prm["in_t"])
            sc = (np.abs(c[1] - ou - q[1]) <= soft_c) & (np.abs(c[2] - ov - q[2]) <= soft_c) & (c[3] - q[3] <= soft_t)
            sy = (c[0] >= q[0] * soft_lo) & (c[0] <= q[0] * soft_hi) & (c[0] < 900)
            soft |= sc & sy
        return inm, soft & ~inm
    return rule


def make_rule_b(S_lo=0.25, S_hi=4.5, B_c=18, B_t=8, soft_c=64, soft_t=30, wb=True):
    """(b) illuminant hypothesis: a prototype scaled in brightness by any factor in [S_lo, S_hi] and shifted along the picture's chroma offset, when
    texture matches tightly and chroma matches tightly; the edge-persistence test is the follower's step rule (a cell joins only through accepted floor)."""
    return make_rule_a(A_c=B_c, A_t=B_t, lo=S_lo, hi=S_hi, wb=wb, soft_c=soft_c, soft_t=soft_t)


def make_rule_d(base, clip_y=880):
    """(d) clipped cells (near the sensor's ceiling) are 'unknown, not obstacle': counted as held when the cell below them in the band is held."""
    def rule(c, P, prm):
        inm, soft = base(c, P, prm)
        clipped = c[0] >= clip_y
        out = inm.copy()
        for r in range(1, c[0].shape[0]):
            out[r] |= clipped[r] & out[r - 1]
        return out, soft & ~out
    return rule


def make_rule_c(base, grow_c=14, grow_t=12, ratio_lo=0.25, ratio_hi=4.5, min_run=3):
    """(c) continuity: a cell that is not held joins when it touches a held cell below it (or beside it) with the same chroma (within grow_c) and texture
    (within grow_t) and a brightness ratio the same across at least min_run neighbouring bands (a shadow's edge is a line, a thing's outline is not)."""
    def rule(c, P, prm):
        inm, soft = base(c, P, prm)
        out = inm.copy()
        R, B = c[0].shape
        for r in range(1, R):
            below = out[r - 1]
            dcu = np.abs(c[1][r] - c[1][r - 1])
            dcv = np.abs(c[2][r] - c[2][r - 1])
            dt = c[3][r] - c[3][r - 1]
            ratio = (c[0][r] + 1.0) / (c[0][r - 1] + 1.0)
            cand = (~out[r]) & below & (dcu <= grow_c) & (dcv <= grow_c) & (dt <= grow_t) & (ratio >= ratio_lo) & (ratio <= ratio_hi)
            # the same ratio (within 25 %) in min_run neighbouring bands
            lr = np.log(ratio)
            agree = np.zeros(B, bool)
            for b in range(B):
                lo_, hi_ = max(0, b - min_run // 2), min(B, b + min_run // 2 + 1)
                seg = lr[lo_:hi_]
                agree[b] = (hi_ - lo_) >= min_run and cand[lo_:hi_].all() and (seg.max() - seg.min()) < 0.25
            out[r] |= agree
        return out, soft & ~out
    return rule


CANDS = {
    "v1": rule_v1,
    "n24": make_rule_n(24),
    "n20": make_rule_n(20),
    "n28": make_rule_n(28),
    "n24up": make_rule_n(24, y_up=2.5),
    "n24nowb": make_rule_n(24, wb=False),
    "a": make_rule_a(),
    "a_nowb": make_rule_a(wb=False),
    "b": make_rule_b(),
    "d": make_rule_d(rule_v1),
    "c": make_rule_c(rule_v1),
    "abcd": make_rule_d(make_rule_c(make_rule_b())),
}


def make_rule_g(A_c=24, soft_c=48, soft_t=20, soft_lo=0.2, soft_hi=5.0, y_up=None):
    """(a, grey) white balance normalised by the picture's own grey estimate: the offset is this picture's median chroma less the median chroma of the
    picture the model was declared in (prm['grey'], prm['grey_ref']), not the floor's: it holds for a floor the model has not seen. Else as make_rule_n."""
    base = make_rule_n(A_c, soft_c, soft_t, soft_lo, soft_hi, True, y_up)

    def rule(c, P, prm):
        if "grey" not in prm:
            return base(c, P, prm)
        ou, ov = int(round(prm["grey"][0] - prm["grey_ref"][0])), int(round(prm["grey"][1] - prm["grey_ref"][1]))
        inm = in_model(c[0], c[1], c[2], c[3], P)
        soft = np.zeros(c[0].shape, bool)
        for q in P:
            dy = c[0] - q[0]
            ybound = np.where(dy >= 0, dy <= prm["in_y"], -dy <= prm["in_y_dark"])
            chroma = (np.abs(c[1] - ou - q[1]) <= A_c) & (np.abs(c[2] - ov - q[2]) <= A_c)
            inm |= ybound & chroma & (c[3] - q[3] <= prm["in_t"])
            sc = (np.abs(c[1] - ou - q[1]) <= soft_c) & (np.abs(c[2] - ov - q[2]) <= soft_c) & (c[3] - q[3] <= soft_t)
            sy = (c[0] >= q[0] * soft_lo) & (c[0] <= q[0] * soft_hi) & (c[0] < 900)
            soft |= sc & sy
        return inm, soft & ~inm
    return rule


def make_rule_v2(wb_c=24, wb_max=40, soft_c=48, soft_t=20, soft_lo=51, soft_hi=1280, soft_clip=900):
    """Model v2 as built (floor_follower.hpp, model = 2): each prototype carries the picture grey estimate it was learned in (columns 4 and 5 of P); this
    frame's grey (prm['grey']) less the prototype's, clamped to +-wb_max, is taken out of the chroma before the wb_c test; brightness and texture as v1.
    The soft cells: shifted chroma within soft_c, texture soft_t, brightness between soft_lo/256 and soft_hi/256 of the prototype's, under soft_clip."""
    def rule(c, P, prm):
        inm = in_model(c[0], c[1], c[2], c[3], P)
        soft = np.zeros(c[0].shape, bool)
        for q in P:
            ou = int(np.clip(prm["grey"][0] - q[4], -wb_max, wb_max))
            ov = int(np.clip(prm["grey"][1] - q[5], -wb_max, wb_max))
            dy = c[0] - q[0]
            ybound = np.where(dy >= 0, dy <= prm["in_y"], -dy <= prm["in_y_dark"])
            du, dv = np.abs(c[1] - ou - q[1]), np.abs(c[2] - ov - q[2])
            inm |= ybound & (du <= wb_c) & (dv <= wb_c) & (c[3] - q[3] <= prm["in_t"])
            soft |= (du <= soft_c) & (dv <= soft_c) & (c[3] - q[3] <= soft_t) & (c[0] * 256 >= q[0] * soft_lo) & (c[0] * 256 <= q[0] * soft_hi) & (c[0] < soft_clip)
        return inm, soft & ~inm
    return rule


CANDS["g24"] = make_rule_g(24)
CANDS["v2"] = make_rule_v2()


def verdict(rule, cells_frame, gain, P, r0, b0, kind, patch_cells, ctx=None):
    """'FLOOR' | 'UNKNOWN' | 'NO' for one patch."""
    prm = dict(V1, **(ctx or {}))
    if len(P) == 0:
        return "NO"
    rows = 36
    c = with_gain(cells_frame, gain)
    prm["off"] = _near_offset(c[:, :rows], P)
    if kind == 3:
        pc = patch_cells.reshape(4, 3, 4).astype(np.int32)
        inm, soft = rule(pc, P, prm)
        if inm.sum() >= 9:
            return "FLOOR"
        return "UNKNOWN" if (inm | soft).sum() >= 9 else "NO"
    inm, soft = rule(c[:, :rows], P, prm)
    fl, foot, reach = follow(c[:, :rows], P, in_override=inm)
    ok = (reach[b0:b0 + 4] >= r0 + 3).sum() >= 3
    if ok:
        return "FLOOR"
    sp = (soft[r0:r0 + 3, b0:b0 + 4]).sum() + (inm[r0:r0 + 3, b0:b0 + 4]).sum()
    return "UNKNOWN" if sp >= 9 else "NO"


def load_all(table, dumpdir):
    z = np.load(table)
    d = {k: z[k] for k in z.files}
    return d


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("table")
    ap.add_argument("dumpdir")
    ap.add_argument("--cand", nargs="*", default=["v1"])
    ap.add_argument("--models", nargs="*", default=["current", "declared"])
    a = ap.parse_args()
    d = load_all(a.table, a.dumpdir)
    n = len(d["kind"])
    cache = {}
    # the lab model for the foreign test: the model at the end of 20261210-213838
    geom, arr = read_dump(os.path.join(a.dumpdir, "20261210-213838.fdmp"))
    lab_model = protos_of(arr[-1], True)
    lab_grey = np.array(arr[-1]["grey"], dtype=np.float32)
    res = {}
    light = np.load(a.table.replace(".npz", "_light.npy"))
    for cand in a.cand:
        rule = CANDS[cand]
        for model in a.models + ["foreign"]:
            out = []
            for i in range(n):
                rec = str(d["rec"][i])
                if model == "foreign" and not (d["surface"][i] == "hallway"):
                    out.append("-")
                    continue
                if rec not in cache:
                    cache[rec] = read_dump(os.path.join(a.dumpdir, rec + ".fdmp"))
                g, arr = cache[rec]
                r = arr[int(d["frame"][i])]
                if model == "current":
                    P = d["protos"][i][: nproto(d["protos"][i])].astype(np.int32)
                elif model == "declared":
                    P = d["declared"][i][: nproto(d["declared"][i])].astype(np.int32)
                else:
                    P = lab_model.astype(np.int32)
                ctx = dict(grey=d["grey"][i], grey_ref=lab_grey if model == "foreign" else d["grey_decl"][i])
                out.append(verdict(rule, r["cell"], int(r["gain"]), P, int(d["r0"][i]), int(d["b0"][i]), int(d["kind"][i]), d["cells"][i], ctx))
            res[(cand, model)] = np.array(out)
    # report
    for (cand, model), v in res.items():
        print("== rule %s, model %s" % (cand, model))
        for k in (0, 1, 2, 3):
            m = (d["kind"] == k) & (v != "-")
            if not m.any():
                continue
            for s in sorted(set(d["surface"][m])):
                ms = m & (d["surface"] == s)
                for l in ("all", "normal", "sun", "shade", "wb"):
                    ml = ms if l == "all" else ms & (light == l)
                    if ml.sum() == 0:
                        continue
                    print("  %-8s %-8s %-6s n %5d  FLOOR %5.1f%%  UNKNOWN %5.1f%%  NO %5.1f%%" % (KIND[k], s, l, ml.sum(), 100 * (v[ml] == "FLOOR").mean(), 100 * (v[ml] == "UNKNOWN").mean(), 100 * (v[ml] == "NO").mean()))


if __name__ == "__main__":
    main()
