#!/usr/bin/env python3
"""Counts of the labelled floor set (the table of floor_set_build.py table) by class, lighting and surface, and the present model's verdicts on it.

usage: floor_set_stats.py TABLE.npz DUMPDIR
Lighting of a patch, against the model the layer then held (nearest prototype by chroma): SUN the patch's brightness is at least 1.5 times the
prototype's, or the cells are near clipping (median y >= 900); SHADE at most 0.67 times; WB the chroma is 20 or more off the prototype in cu or cv (the
white balance moved) with brightness in between; NORMAL otherwise.
"""
import sys

import numpy as np

sys.path.insert(0, __file__.rsplit("/", 1)[0])
from floor_set_lib import follow, in_model, read_dump, with_gain  # noqa: E402

KIND = {0: "floor", 1: "foot", 2: "nofloor", 3: "horizon"}


def lighting(med, P):
    """med (y, cu, cv, t) of the patch, P (n,4) protos: 'sun' | 'shade' | 'wb' | 'normal' and the nearest proto."""
    if len(P) == 0:
        return "none"
    d = np.abs(P[:, 1] - med[1]) + np.abs(P[:, 2] - med[2])
    q = P[int(np.argmin(d))]
    ratio = med[0] / max(q[0], 1)
    if ratio >= 1.5 or med[0] >= 900:
        return "sun"
    if ratio <= 0.67:
        return "shade"
    if abs(med[1] - q[1]) >= 20 or abs(med[2] - q[2]) >= 20:
        return "wb"
    return "normal"


def nproto(P):
    return int((np.abs(P).sum(axis=1) > 0).sum())


def verdict_v1(cells_frame, gain, P, r0, b0, kind):
    """True when the patch is accepted as floor: the follower follows the floor through the patch's rows in at least 3 of its 4 bands
    (horizon patches, which are outside the cell grid: 9 of 12 cells in the model)."""
    return None


def main():
    z = np.load(sys.argv[1])
    d = {k: z[k] for k in z.files}
    n = len(d["kind"])
    light = []
    for i in range(n):
        P = d["protos"][i][: nproto(d["protos"][i])]
        med = np.median(d["cells"][i], axis=1)
        light.append(lighting(med, P))
    light = np.array(light)
    print("class x surface x lighting (patches of 4 bands x 3 rows)")
    for k in range(4):
        m = d["kind"] == k
        print(" %-8s total %5d" % (KIND[k], m.sum()))
        for s in sorted(set(d["surface"][m])):
            ms = m & (d["surface"] == s)
            print("    %-8s %5d  " % (s, ms.sum()) + "  ".join("%s %d" % (l, (ms & (light == l)).sum()) for l in ("normal", "sun", "shade", "wb")))
    np.save(sys.argv[1].replace(".npz", "_light.npy"), light)


if __name__ == "__main__":
    main()
