"""Writes a map snapshot of the lab's map archive (snap-NNNN.npz and .json) as plain text for the host tests: one line "cx cy value" per known cell
(the int8 log-odds of the rover's own grid, 0.05 m cells, the map's frame), after the header line "cell_m 0.05".

    python -I export_map_cells.py ~/rover-data/map-archive/rover/map-20261210-222933/snap-0014 map-20261210-222933.cells
"""
import json
import sys

import numpy as np

base, out = sys.argv[1], sys.argv[2]
meta = json.load(open(base + ".json"))
occ = np.load(base + ".npz")["occupancy"]
lay = meta["layers"]["occupancy"]
x0, y0 = lay["x0"], lay["y0"]
with open(out, "w") as f:
    f.write("cell_m %.2f\n" % meta["cell_m"])
    for iy in range(occ.shape[0]):
        for ix in range(occ.shape[1]):
            v = int(occ[iy, ix])
            if v != 0:
                f.write("%d %d %d\n" % (x0 + ix, y0 + iy, v))
