"""Check depth spread and local variation on a nearly frontal surface in ASCII PLY.
Usage: python scripts/patch-depth.py X0 X1 Y0 Y1 BIN mesh.ply [mesh.ply ...]
"""
import sys
import numpy as np


def inspect(path, x0, x1, y0, y1, step):
    with open(path, encoding="ascii") as stream:
        n = 0
        for line in stream:
            if line.startswith("element vertex "):
                n = int(line.split()[-1])
            if line.strip() == "end_header":
                break
        if n < 1:
            raise ValueError("Expected mesh vertices")
        x, y, z = np.loadtxt(stream, max_rows=n, usecols=(0, 1, 2)).T
    w, h = round((x1-x0)/step), round((y1-y0)/step)
    u, v = np.floor((x-x0)/step).astype(int), np.floor((y-y0)/step).astype(int)
    keep = (u >= 0) & (u < w) & (v >= 0) & (v < h)
    cells = v[keep]*w+u[keep]
    depth = z[keep]
    order = np.lexsort((depth, cells))
    ids, first, size = np.unique(cells[order], return_index=True, return_counts=True)
    median = np.full(h*w, np.nan)
    median[ids] = (depth[order[first+size//2]]+depth[order[first+(size-1)//2]])/2
    grid = median.reshape(h, w)
    # Local departure from the midpoint of opposite neighbors, across both axes.
    bends = np.concatenate([np.diff(grid, n=2, axis=k).ravel()/2 for k in [0, 1]])
    span = depth[order[first+size-1]]-depth[order[first]]
    print(path, "occupied", len(ids), "/", h*w, "span>0.5", (span>0.5).sum(),
          "local deviation p50/95", np.nanpercentile(abs(bends), [50,95]).round(4))
    return median


if __name__ == "__main__":
    bounds = list(map(float, sys.argv[1:6]))
    reference = None
    for name in sys.argv[6:]:
        values = inspect(name, *bounds)
        if reference is None:
            reference = values
        else:
            delta = abs(values-reference)
            overlap = np.isfinite(delta).sum()
            if not overlap:
                raise ValueError("No common cells")
            print("absolute difference from first p50/95",
                  np.nanpercentile(delta, [50, 95]).round(4),
                  "within 0.05", (delta <= 0.05).sum(), "/", overlap)
