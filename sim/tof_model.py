"""The twin's VL53L8CX time-of-flight sensor (rover-bot#143, docs/2026-12-09-tof-slam-side.md), for `rover_twin.py --sim-tof PATH --range-model tof`.

The rule is the one pi/slam/tof_world.hpp has (the host tests' copy of it) and follows ST's datasheet (DS14161 rev 12, UM3109 rev 7):
  zone      8 x 8 zones over 45 x 45 degrees, each a cone of 5.625 degrees, sampled by sub x sub rays (5 x 5); each ray's nearest hit is the
            floor or a geom; a TARGET is one geom in the zone: its share is the share of the rays that hit it, its range their mean
  detected  a target answers when r / sqrt(share), the range at which a target filling the whole zone gives the same signal, is within the
            sensor's range for its reflectance in the light (table 19: 8 x 8, 15 Hz; mean of typical and minimum; 17 / 54 / 88 % targets, dark
            and 5 kLux; the square root of the reflectance below 17 %), with a logistic edge so that about 90 % of the measurements at the maximum
            range are detections (the datasheet's definition of the range): a 3 % target answers to 0.8 m, a 88 % one to 4 m
  range     the nearest detected target, plus noise: sd = max(4 mm, 1.85 % of the range) (table 20: +-11 mm and +-5 % at 2.7 sigma), 20 % more in
            5 kLux; whole millimetres
  status    5 (valid), or 9 ("range valid with large pulse, may be a merged target") when a second target is within 0.2 m of the first or the
            target fills under half of the zone; nothing detected: 255, range 0
  shiny     a geom whose name contains one of SHINY_WORDS answers only within 20 degrees of its normal (a mirror or glass at a slant sends the
            light away); a dark target is a geom whose material's colour is dark (reflectance = the mean of its rgb), a textured one is 0.5
            and the carpet 0.3
Records (written to PATH, read by `roverslam --sim-tof PATH`, pi/slam/slam_app.hpp sim_tof_main): i64 boot_ns, then u8 side = 8, 7 zero bytes,
u16 range_mm[64], u16 sigma_mm[64], u8 status[64], u8 valid[64], all little endian: 400 bytes (pi/slam/tof_record.hpp).
The numpy and mujoco imports are inside the sampler, so the rule can be tested alone."""
import dataclasses
import math
import random
import struct
from typing import List, Optional, Sequence, Tuple

SIDE = 8
FOV_DEG = 45.0
RATE_HZ = 15.0
SUB = 5
MAX_M = 4.0
SHINY_WORDS = ("mirror", "glass", "window", "screen_shiny")
SHINY_DEG = 20.0

_RHO = (0.17, 0.54, 0.88)
_DARK_M = (1.95, 2.80, 4.00)   # mean of "typical" and "minimum" of table 19, 8 x 8 15 Hz, inner zones, dark
_LIGHT_M = (1.02, 1.20, 1.32)  # ... in 5 kLux


def max_range_m(rho: float, klux: float) -> float:
    """The sensor's range on a target of reflectance rho in klux of ambient light (pi/slam/tof_world.hpp tof_max_range_m)."""
    def along(v):
        if rho <= _RHO[0]:
            return v[0] * math.sqrt(max(rho, 1e-3) / _RHO[0])
        if rho >= _RHO[2]:
            return v[2]
        k = 0 if rho < _RHO[1] else 1
        return v[k] + (v[k + 1] - v[k]) * (rho - _RHO[k]) / (_RHO[k + 1] - _RHO[k])
    dark, light = along(_DARK_M), along(_LIGHT_M)
    if klux <= 5.0:
        return dark + (light - dark) * max(klux, 0.0) / 5.0
    return light * math.sqrt(5.0 / klux)


@dataclasses.dataclass
class TofParams:
    ambient_klux: float = 0.0
    noise_scale: float = 1.0
    detect_edge: float = 0.05
    pitch_deg: float = 0.0       # the mount's pitch (up positive), a mount error to study
    side: int = SIDE             # 8 (8 x 8) or 4 (4 x 4): the real bus will probably give 8 x 8 at 5 Hz or 4 x 4 at 10 Hz, not 15 Hz (the Pi-side report)
    rate_hz: float = RATE_HZ     # frames a second (the ranges of table 19 are for 8 x 8 at 15 Hz; the other modes are not in the model: not established)
    floor_rho: float = 0.30
    height_m: float = 0.165      # above the floor: the old mast's lens height; rover_twin.py --mount new sets 0.119, the new head's (rover-bot#226)


def zone_directions(side: int = SIDE, fov_deg: float = FOV_DEG, pitch_deg: float = 0.0, sub: int = SUB):
    """Unit rays in the head's frame (x forward, y left, z up), shape (side, side, sub * sub, 3); row 0 the top, column 0 the left."""
    import numpy as np
    pz = math.radians(fov_deg / side)
    p = math.radians(pitch_deg)
    out = np.zeros((side, side, sub * sub, 3))
    for i in range(side):
        for j in range(side):
            k = 0
            for a in range(sub):
                for b in range(sub):
                    az = (0.5 * (side - 1) - j) * pz + ((a + 0.5) / sub - 0.5) * pz
                    el = (0.5 * (side - 1) - i) * pz + ((b + 0.5) / sub - 0.5) * pz
                    x, y, z = math.cos(el) * math.cos(az), math.cos(el) * math.sin(az), math.sin(el)
                    out[i, j, k] = (math.cos(p) * x - math.sin(p) * z, y, math.sin(p) * x + math.cos(p) * z)
                    k += 1
    return out


def zone_reading(hits: Sequence[Tuple[int, float, float, bool]], par: TofParams, rng: random.Random) -> Tuple[int, int, int, int]:
    """One zone from its rays' hits: (geom id, distance m, reflectance, answers) for each ray that hit something (the floor is geom id -1).
    Returns (range_mm, sigma_mm, status, valid)."""
    groups: dict = {}
    for gid, dist, rho, ok in hits:
        g = groups.setdefault(gid, [0, 0.0, rho, ok])
        g[0] += 1
        g[1] += dist
        g[3] = g[3] and ok
    n = SUB * SUB
    best: Optional[Tuple[float, float]] = None  # (range, share)
    second = 1e9
    for cnt, tot, rho, ok in groups.values():
        if not ok:
            continue
        share, r = cnt / n, tot / cnt
        if r > MAX_M:
            continue
        rmax = min(MAX_M, max_range_m(rho, par.ambient_klux))
        x = r / math.sqrt(share)
        if par.noise_scale == 0.0:
            det = x <= rmax
        else:
            e = (x - 1.1 * rmax) / (par.detect_edge * rmax)
            det = rng.random() < 1.0 / (1.0 + math.exp(max(-60.0, min(60.0, e))))
        if not det:
            continue
        if best is None or r < best[0]:
            if best is not None:
                second = best[0]
            best = (r, share)
        elif r < second:
            second = r
    if best is None or best[0] < 0.02:
        return 0, 0, 255, 0
    r, share = best
    sd = max(0.004, 0.0185 * r) * (1.0 + 0.2 * min(par.ambient_klux, 5.0) / 5.0)
    meas = max(0.02, r + par.noise_scale * sd * rng.gauss(0.0, 1.0))
    status = 9 if (second - r < 0.2 or share < 0.5) else 5
    return int(round(meas * 1000)), int(round(sd * 1000)), status, 1


RECORD_BYTES = 8 + 8 + SIDE * SIDE * 6


def pack_record(boot_ns: int, rng_mm: Sequence[int], sigma_mm: Sequence[int], status: Sequence[int], valid: Sequence[int], side: int = SIDE) -> bytes:
    """A record is always RECORD_BYTES long; a 4 x 4 frame is the first 8 + 16 * 6 bytes of the payload and the rest zeros."""
    n = side * side
    body = (struct.pack("<q", boot_ns) + bytes([side]) + bytes(7) + struct.pack("<%dH" % n, *rng_mm) + struct.pack("<%dH" % n, *sigma_mm)
            + bytes(status) + bytes(valid))
    return body + bytes(RECORD_BYTES - len(body))


def unpack_record(rec: bytes):
    """(boot_ns, range_mm, sigma_mm, status, valid) from a record (the tests)."""
    side = rec[8]
    n = side * side
    assert len(rec) == RECORD_BYTES and side in (4, 8)
    t = struct.unpack_from("<q", rec, 0)[0]
    r = list(struct.unpack_from("<%dH" % n, rec, 16))
    s = list(struct.unpack_from("<%dH" % n, rec, 16 + 2 * n))
    st = list(rec[16 + 4 * n:16 + 5 * n])
    v = list(rec[16 + 5 * n:16 + 6 * n])
    return t, r, s, st, v


class TofSampler:
    """Casts the zones' rays from a site of the model (the head's range site, x forward, y left) and writes frames to PATH."""

    def __init__(self, model, data, site_id: int, body_exclude: int, path: str, par: TofParams, seed: int = 0):
        import mujoco
        import numpy as np
        self.mujoco, self.np = mujoco, np
        self.model, self.data, self.site_id, self.body_exclude = model, data, site_id, body_exclude
        self.par = par
        self.rng = random.Random(seed * 104729 + 7)
        self.dirs = zone_directions(side=par.side, pitch_deg=par.pitch_deg).reshape(-1, 3)
        self.f = open(path, "wb", buffering=0)
        self.rho = {}
        self.shiny = {}
        for g in range(model.ngeom):
            name = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, g) or ""
            self.shiny[g] = any(w in name for w in SHINY_WORDS)
            self.rho[g] = self._reflectance(g, name)
        self.next_t = 0.0

    def _reflectance(self, g: int, name: str) -> float:
        mid = int(self.model.geom_matid[g])
        if mid >= 0:
            if bool(self.np.any(self.np.asarray(self.model.mat_texid[mid]) >= 0)):  # a textured material: the carpet's, or a picture's
                return self.par.floor_rho if "carpet" in (self.mujoco.mj_id2name(self.model, self.mujoco.mjtObj.mjOBJ_MATERIAL, mid) or "") else 0.5
            rgba = self.model.mat_rgba[mid]
        else:
            rgba = self.model.geom_rgba[g]
        return float(min(0.95, max(0.02, float(rgba[:3].mean()))))

    def frame(self, boot_ns: int) -> bytes:
        np, mj = self.np, self.mujoco
        mat = self.data.site_xmat[self.site_id].reshape(3, 3)
        origin = self.data.site_xpos[self.site_id].copy()
        origin[2] = self.par.height_m  # the sonar's site is 0.28 m up; the sensor sits beside the camera, 0.165 m above the floor
        world = (self.dirs @ mat.T)  # head frame -> world: rows are directions
        n = world.shape[0]
        geomid = np.zeros(n, dtype=np.int32)
        dist = np.zeros(n)
        normal = np.zeros(3 * n)
        mj.mj_multiRay(self.model, self.data, origin, np.ascontiguousarray(world.reshape(-1)), None, True, self.body_exclude, geomid, dist, normal,
                       n, MAX_M + 0.5)
        normal = normal.reshape(n, 3)
        per_zone = SUB * SUB
        rng_mm, sig, stat, val = [], [], [], []
        for z in range(self.par.side * self.par.side):
            hits = []
            for k in range(z * per_zone, (z + 1) * per_zone):
                gid = int(geomid[k])
                if gid < 0 or dist[k] < 0:
                    continue
                ok = True
                if self.shiny.get(gid, False):
                    c = abs(float(np.dot(world[k], normal[k])))
                    ok = c >= math.cos(math.radians(SHINY_DEG))
                is_floor = self.model.geom_bodyid[gid] == 0 and int(self.model.geom_type[gid]) == int(mj.mjtGeom.mjGEOM_PLANE)
                hits.append((-1 if is_floor else gid, float(dist[k]), self.par.floor_rho if is_floor else self.rho.get(gid, 0.5), ok))
            r, s, st, v = zone_reading(hits, self.par, self.rng)
            rng_mm.append(r)
            sig.append(s)
            stat.append(st)
            val.append(v)
        return pack_record(boot_ns, rng_mm, sig, stat, val, self.par.side)

    def step(self, sim_t: float, boot_ns: int) -> None:
        """One frame when it is due (15 a second of simulated time); boot_ns is the time at the end of the read."""
        if sim_t < self.next_t:
            return
        self.next_t = sim_t + 1.0 / self.par.rate_hz if self.next_t == 0.0 else self.next_t + 1.0 / self.par.rate_hz
        self.f.write(self.frame(boot_ns))

    def close(self) -> None:
        self.f.close()
