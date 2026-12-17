"""Independent-split repeatability and structural checks on the D35 artifacts."""

import sys

import cv2
import numpy as np
from precision35 import denoise


def audit_mesh(path):
    with open(path) as f:
        header = [next(f) for i in range(10)]
        n = int(header[3].split()[-1])
        count = int(header[7].split()[-1])
        vertices = np.loadtxt(f, max_rows=n)
        triangles = np.loadtxt(f, dtype=int)
    if (
        vertices.shape != (n, 3)
        or triangles.shape != (count, 4)
        or not np.isfinite(vertices).all()
        or (triangles[:, 0] != 3).any()
    ):
        raise ValueError("invalid mesh records")
    idx = triangles[:, 1:]
    if idx.min() < 0 or idx.max() >= n:
        raise ValueError("invalid index")
    a, b, c = vertices[idx].transpose(1, 0, 2)
    areas = np.linalg.norm(np.cross(b - a, c - a), axis=1) * 0.5
    if areas.min() <= 0:
        raise ValueError("degenerate triangles")
    print(path, n, count, "area mm2", areas.sum())


def report(baseline, new, split):
    sets = []
    for fname in [baseline, new, split]:
        with np.load(fname) as f:
            a, b = f["a"], f["b"]
            if fname == split:
                a, b = denoise(a), denoise(b)
            sets.append(abs(a - b))
    common = np.isfinite(sets).all(0)
    for name, err in zip(
        ["D34", "pooled refinement", "separate refinement"], sets, strict=True
    ):
        print(
            name,
            "valid, <=.05 full, p50/95, common count/<=.05/p50/95",
            np.isfinite(err).mean(),
            (err <= 0.05).mean(),
            np.nanpercentile(err, [50, 95]),
            common.sum(),
            np.mean(err[common] <= 0.05),
            np.percentile(err[common], [50, 95]),
        )


if __name__ == "__main__":
    cv2.setNumThreads(1)
    report(*sys.argv[1:4])
    for name in sys.argv[4:]:
        audit_mesh(name)
