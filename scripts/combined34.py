"""Exploratory fusion. Add only repeat-supported observations with local agreement."""

import sys

import cv2
import numpy as np
from patch34 import Chart, write_mesh


def project(x, y, z, pose, target):
    # Samples on an existing registered grid. Keep the frontmost observed depth per cell.
    u, v, w = (a * x + b * y - c * z + t for a, b, c, t in pose[:3])
    X, Y = target
    i = (u - X[0, 0]) / (X[0, 1] - X[0, 0])
    j = (v - Y[0, 0]) / (Y[1, 0] - Y[0, 0])
    keep = (i >= 0) & (i < X.shape[1] - 0.5) & (j >= 0) & (j < X.shape[0] - 0.5)
    layer = np.full_like(X, np.inf)
    np.minimum.at(
        layer, (np.rint(j[keep]).astype(int), np.rint(i[keep]).astype(int)), w[keep]
    )
    return np.where(np.isfinite(layer), layer, np.nan)


def combine(prior, new):
    agree = abs(prior - new) < 0.17
    overlap = cv2.blur(agree.astype("f"), (7, 7))
    # Do not infer missing geometry from a match on the other side of a jump.
    low = cv2.erode(np.nan_to_num(prior, nan=1.0e4), np.ones((5, 5), "u1"))
    high = cv2.dilate(np.nan_to_num(prior, nan=-1.0e4), np.ones((5, 5), "u1"))
    add = (
        (~np.isfinite(prior))
        & (overlap > 0.22)
        & (high - low < 0.32)
        & (abs(new - (high + low) * 0.5) < 0.13)
    )
    update = agree & (overlap > 0.5)
    z = np.where(add, new, np.where(update, 0.6 * prior + 0.4 * new, prior))
    return z, add, update


def main(prior, new, align, out):
    data = np.load(prior)
    x, y, z = [data[k] for k in "xyz"]
    b = np.load(new)
    transform = np.load(align)["display"]
    layer = project(b["x"], b["y"], b["strict"], transform, (x, y))
    value, add, update = combine(z, layer)
    print(
        "add/update, overlap p50/90",
        add.sum(),
        update.sum(),
        np.nanpercentile(abs(layer - z), [50, 90]),
    )
    chart = Chart.create([0, 0, 0], [0, 0, -1], [1, 0, 0], x, y)
    print(write_mesh(out + ".ply", [(chart, -value)]))
    with open(out + ".npz", "xb") as f:
        np.savez(f, x=x, y=y, z=value, added=add, updated=update, comparison=layer)


if __name__ == "__main__":
    main(*sys.argv[1:])
