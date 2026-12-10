#!/usr/bin/env python3
"""Does the far region's image motion follow the floor plane? (rover-bot#123, docs/2026-12-10-floor-seam.md, "Ground-plane consistency under motion")

A direct method, no feature tracking (the real frames are blurred, low-texture carpet and the tracker failed on them). For a pair of frames A and B
from a moving camera and the camera model (height 0.165 m, pitch up about 5 degrees, roll 2.1 degrees, focal 632 px at 648 wide):

  1. FIT the motion on the NEAR floor (a polygon of pixels known to be floor): pitch of A, pitch change, yaw and forward travel (the pose's
     forward travel as a prior), by maximising the zero-normalised cross correlation (ZNCC) between A and B warped back to A through the floor
     plane's homography (pattern search on a half-size pyramid level, then full size).
  2. TEST each other region (the FAR polygon: the carpet beyond a seam; the WALL polygon: a surface just above a wall's foot, the control that is NOT on the
     floor plane) with the translation part of that motion scaled by s (flow = rotation part + s x translation part): s = 1 is the floor plane;
     a surface nearer than the floor hypothesis says needs s > 1 (a wall at distance D seen at a row where the floor would be at d needs s = d / D).
     Reported per region: ZNCC at s = 1, the best s over 0.4 .. 3 and ZNCC there, and the ZNCC of "no motion at all" (s = 0, rotation only) for reference.

The cue is usable when the FAR (floor) region's best s is within its noise of 1 with a ZNCC clearly above the no-motion one, and the WALL region's is
not. For the study, not for the rover. usage: plane_motion.py CONFIG.json (keys: video, out, pairs[a, b, fwd, yaw, near, far, wall])
"""
import csv
import json
import math
import sys

import cv2
import numpy as np

F = 632.0
W, H_IMG = 648, 486
CX, CY = 324.0, 243.0
CAM_H = 0.165
ROLL_DEG = 2.1


def set_image(w, h):
    """The image the pixels below are in: the camera's focal length is 632 px at 648 wide, the principal point the centre."""
    global F, W, H_IMG, CX, CY
    W, H_IMG = w, h
    F = 632.0 * w / 648.0
    CX, CY = w / 2.0, h / 2.0


def basis(phi_deg, roll_deg):
    phi = math.radians(phi_deg)
    ro = math.radians(roll_deg)
    fwd = np.array([math.cos(phi), 0.0, math.sin(phi)])
    down = np.array([math.sin(phi), 0.0, -math.cos(phi)])
    right = np.array([0.0, -1.0, 0.0])
    right2 = right * math.cos(ro) + down * math.sin(ro)
    down2 = down * math.cos(ro) - right * math.sin(ro)
    return right2, down2, fwd


def pixel_to_floor(u, v, phi_deg, roll_deg=ROLL_DEG, height=CAM_H):
    r, d, f = basis(phi_deg, roll_deg)
    xn = (np.asarray(u, dtype=float) - CX) / F
    yn = (np.asarray(v, dtype=float) - CY) / F
    dirv = xn[..., None] * r + yn[..., None] * d + f
    dz = dirv[..., 2]
    with np.errstate(divide="ignore", invalid="ignore"):
        t = np.where(dz < -1e-6, -height / dz, np.nan)
    return dirv[..., 0] * t, dirv[..., 1] * t


def floor_to_pixel(x, y, phi_deg, roll_deg=ROLL_DEG, height=CAM_H):
    r, d, f = basis(phi_deg, roll_deg)
    p = np.stack([x, y, np.full_like(x, -height)], axis=-1)
    zc = p @ f
    with np.errstate(divide="ignore", invalid="ignore"):
        u = CX + F * (p @ r) / zc
        v = CY + F * (p @ d) / zc
    return u, v


class Region:
    """The pixels of A in a mask (every `stride`-th), their floor places under the pitch of the moment, and A's values there."""

    def __init__(self, ga, mask, stride=2):
        ys, xs = np.nonzero(mask[::stride, ::stride])
        self.u = (xs * stride).astype(float)
        self.v = (ys * stride).astype(float)
        self.a = ga[ys * stride, xs * stride].astype(np.float32)


def warp_points(u, v, phi_a, dphi, dyaw, fwd, lat, s=1.0):
    """Where the floor points seen at (u, v) in A land in B: rotation part plus s x the translation part."""
    x, y = pixel_to_floor(u, v, phi_a)
    c, sn = math.cos(math.radians(dyaw)), math.sin(math.radians(dyaw))

    def go(f_, l_):
        xb = c * (x - f_) + sn * (y - l_)
        yb = -sn * (x - f_) + c * (y - l_)
        return floor_to_pixel(xb, yb, phi_a + dphi)

    u0, v0 = go(0.0, 0.0)
    u1, v1 = go(fwd, lat)
    return u0 + s * (u1 - u0), v0 + s * (v1 - v0)


def sample(gb, u, v):
    ok = np.isfinite(u) & np.isfinite(v) & (u >= 0) & (u < W - 1) & (v >= 0) & (v < H_IMG - 1)
    uu = np.where(ok, u, 0).astype(np.float32).reshape(1, -1)
    vv = np.where(ok, v, 0).astype(np.float32).reshape(1, -1)
    val = cv2.remap(gb, uu, vv, cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE).ravel()
    return val, ok


def zncc(a, b, ok):
    if ok.sum() < 30:
        return -1.0
    a = a[ok].astype(np.float64)
    b = b[ok].astype(np.float64)
    a -= a.mean()
    b -= b.mean()
    den = math.sqrt((a * a).sum() * (b * b).sum())
    return float((a * b).sum() / den) if den > 1e-6 else -1.0


def score(reg, gb, p, s=1.0):
    phi_a, dphi, dyaw, fwd, lat = p
    u, v = warp_points(reg.u, reg.v, phi_a, dphi, dyaw, fwd, lat, s)
    val, ok = sample(gb, u, v)
    return zncc(reg.a, val, ok)


def fit(reg, gb, p0, sd, steps0):
    """Pattern search maximising ZNCC - a soft prior on each parameter (sd): the pose's forward travel and yaw are priors, the rest free."""
    p = np.array(p0, dtype=float)
    pr0 = np.array(p0, dtype=float)

    def obj(q):
        pen = sum(((q[i] - pr0[i]) / sd[i]) ** 2 for i in range(5)) * 0.002
        return score(reg, gb, q) - pen

    best = obj(p)
    steps = np.array(steps0, dtype=float)
    for _ in range(40):
        improved = False
        for k in range(5):
            for sg in (1, -1):
                q = p.copy()
                q[k] += sg * steps[k]
                o = obj(q)
                if o > best + 1e-5:
                    best, p, improved = o, q, True
        if not improved:
            steps *= 0.5
            if steps[0] < 0.02:
                break
    return p, best


def scan_s(reg, gb, p, lo=0.4, hi=3.0, n=53):
    ss = np.linspace(lo, hi, n)
    z = np.array([score(reg, gb, p, s) for s in ss])
    k = int(np.argmax(z))
    # a parabola through the best three for the subgrid peak
    s_best = ss[k]
    if 0 < k < n - 1:
        den = z[k - 1] - 2 * z[k] + z[k + 1]
        if abs(den) > 1e-9:
            s_best = ss[k] + 0.5 * (z[k - 1] - z[k + 1]) / den * (ss[1] - ss[0])
    # the width: the s range where ZNCC is within 0.02 of the peak
    near_peak = ss[z >= z[k] - 0.02]
    return dict(s_best=float(s_best), z_best=float(z[k]), z_s1=float(score(reg, gb, p, 1.0)), z_s0=float(score(reg, gb, p, 0.0)),
                s_lo=float(near_peak.min()), s_hi=float(near_peak.max()))


def poly_mask(polys):
    m = np.zeros((H_IMG, W), np.uint8)
    if polys and isinstance(polys[0][0], (int, float)):
        polys = [polys]
    cv2.fillPoly(m, [np.array(p, np.int32) for p in polys], 255)
    return m


def prep(bgr, hp):
    """Grey, a little smoothing and (hp > 0) the coarse brightness taken out: the cue reads texture, not the carpet's overall shading."""
    g = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY).astype(np.float32)
    lo = cv2.GaussianBlur(g, (0, 0), 1.2)
    if hp > 0:
        lo = lo - cv2.GaussianBlur(g, (0, 0), hp)
    return lo


def read_frame(base, fr, i):
    r = fr[i]
    with open(base + ".mjpg", "rb") as f:
        f.seek(int(r["offset"]))
        return cv2.imdecode(np.frombuffer(f.read(int(r["length"])), np.uint8), cv2.IMREAD_COLOR)


def main():
    cfg = json.load(open(sys.argv[1]))
    base = cfg["video"]
    fr = list(csv.DictReader(open(base + ".frames.csv")))
    rows = []
    for pair in cfg["pairs"]:
        ia, ib = pair["a"], pair["b"]
        ga = prep(read_frame(base, fr, ia), cfg.get("hp", 6.0))
        gb = prep(read_frame(base, fr, ib), cfg.get("hp", 6.0))
        out = dict(name=pair.get("name", ""), a=ia, b=ib, fwd_pose=pair["fwd"], yaw_pose=pair.get("yaw", 0.0))
        near = Region(ga, poly_mask(pair["near"]), pair.get("stride", 2))
        out["n_near"] = int(len(near.u))
        p0 = [cfg.get("phi_a", 5.0), 0.0, pair.get("yaw", 0.0), pair["fwd"], 0.0]
        sd = [1.5, 1.0, 2.0, pair.get("fwd_sd", 0.04), 0.03]
        p, zn = fit(near, gb, p0, sd, [0.5, 0.5, 0.8, 0.02, 0.01])
        out["fit"] = dict(phi_a=round(p[0], 2), dphi=round(p[1], 2), dyaw=round(p[2], 2), fwd=round(p[3], 3), lat=round(p[4], 3), zncc_near=round(zn, 3))
        out["near_scan"] = scan_s(near, gb, p)
        for name in ("far", "wall", "ctl"):
            if name in pair:
                reg = Region(ga, poly_mask(pair[name]), pair.get("stride", 2))
                if len(reg.u) < 50:
                    out[name] = dict(error="region too small", n=int(len(reg.u)))
                    continue
                d = scan_s(reg, gb, p)
                x, y = pixel_to_floor(reg.u, reg.v, p[0])
                d["n"] = int(len(reg.u))
                d["dist_med"] = float(np.nanmedian(np.hypot(x, y)))
                out[name] = d
        rows.append(out)
        print(json.dumps(out))
    json.dump(rows, open(cfg["out"], "w"), indent=1)


if __name__ == "__main__":
    main()
