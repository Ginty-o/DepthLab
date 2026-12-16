"""Recover independently oriented older observations near the local patch."""

from pathlib import Path

import cv2
import numpy as np
from cloud29 import display, stereo
from fit29 import apply, fit, metric, pyramid, raster, target
from sweep25 import load


def accepted(data, b):
    ref = raster(target())
    maps = list(pyramid(ref))
    for i in range(0, len(data), 4):
        f = data[i]
        p = f["P"] @ display
        if p[2, 2] < 0.55 or p[2, 3] < 128:
            continue
        c, _ = stereo(f, b, display)
        if len(c) < 12000:
            continue
        t = fit(maps, c[::13])
        result = apply(t, c[6::13])
        overlap, m, q, relief = metric(ref, result)
        if overlap > 0.55 and m < 0.31 and q < 1.25 and relief > 0.38:
            camera = p @ np.linalg.inv(t)
            print(i, len(c), round(m, 3), round(q, 3), round(relief, 3), flush=True)
            yield i, apply(t, c).astype("f"), camera


if __name__ == "__main__":
    cv2.setNumThreads(1)
    b, d = load("local/r28.rays")
    views = list(accepted(d, b))
    with Path("local/side30.npz").open("xb") as file:
        np.savez(
            file,
            P=[p for i, c, p in views],
            ids=[i for i, c, p in views],
            **{str(i): c for i, c, p in views},
        )
