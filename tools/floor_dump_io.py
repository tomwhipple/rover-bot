"""Reader of slam-replay --floor-dump files (pi/slam/floor_dump.hpp): numpy arrays per followed frame.

  frames = read_dump(path)  -> list of dicts: t_ms, x, y, heading, pan, turn_dps, stuck, protos (n x 5: y cu cv t w), state, foot, reach (bands),
                               y, cu, cv, t (rows x bands int16)
"""
import struct

import numpy as np

BANDS_MAX = 48
PROTOS = 6


def read_dump(path):
    with open(path, "rb") as f:
        data = f.read()
    if not data.startswith(b"FDMP1\n"):
        return [], 0, 0
    pos = 6
    rows, bands = struct.unpack_from("<ii", data, pos)
    pos += 8
    out = []
    head = struct.Struct("<q5dii")
    plen = 6 * 12
    cell = rows * bands * 2
    while pos + head.size <= len(data):
        t_ns, x, y, hd, pan, turn, stuck, n_proto = head.unpack_from(data, pos)
        pos += head.size
        pr = np.zeros((PROTOS, 5), dtype=np.int32)
        for i in range(PROTOS):
            py, pcu, pcv, pt, w = struct.unpack_from("<4hi", data, pos)
            pr[i] = (py, pcu, pcv, pt, w)
            pos += 12
        state = np.frombuffer(data, dtype=np.uint8, count=BANDS_MAX, offset=pos)[:bands].copy()
        pos += BANDS_MAX
        foot = np.frombuffer(data, dtype=np.int8, count=BANDS_MAX, offset=pos)[:bands].astype(np.int32)
        pos += BANDS_MAX
        reach = np.frombuffer(data, dtype=np.int8, count=BANDS_MAX, offset=pos)[:bands].astype(np.int32)
        pos += BANDS_MAX
        arrs = []
        for _ in range(4):
            arrs.append(np.frombuffer(data, dtype=np.int16, count=rows * bands, offset=pos).reshape(rows, bands).astype(np.int32))
            pos += cell
        out.append(dict(t_ms=t_ns // 1000000, x=x, y=y, heading=hd, pan=pan, turn=turn, stuck=stuck, protos=pr[:n_proto], state=state, foot=foot,
                        reach=reach, y4=arrs[0], cu=arrs[1], cv=arrs[2], t4=arrs[3]))
    return out, rows, bands
