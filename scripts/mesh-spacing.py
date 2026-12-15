"""Report sampling and open edges of DepthLab ASCII meshes. Requires numpy."""
import sys
import numpy as np


def inspect(path):
    with open(path, encoding="ascii") as f:
        count = faces = 0
        for line in f:
            if line.startswith("element vertex "):
                count = int(line.split()[-1])
            if line.startswith("element face "):
                faces = int(line.split()[-1])
            if line.strip() == "end_header":
                break
        if min(count, faces) < 1:
            raise ValueError("Expected a nonempty triangle mesh")
        points = np.loadtxt(f, max_rows=count, usecols=(0, 1, 2), ndmin=2)
        tri = np.loadtxt(f, dtype=np.int64, ndmin=2)
    if tri.shape != (faces, 4) or not np.all(tri[:, 0] == 3):
        raise ValueError("Invalid triangle list")
    tri = tri[:, 1:]
    if tri.min() < 0 or tri.max() >= count or not np.isfinite(points).all():
        raise ValueError("Invalid vertex or index")
    pairs = np.vstack([tri[:, [0, 1]], tri[:, [1, 2]], tri[:, [2, 0]]])
    edges, counts = np.unique(np.sort(pairs, axis=1), axis=0, return_counts=True)
    lengths = np.linalg.norm(points[edges[:, 0]] - points[edges[:, 1]], axis=1)
    print(path, "faces", faces, "unique edges", len(edges),
          "p10/50/90", np.percentile(lengths, [10, 50, 90]).round(4),
          "open edges", (counts == 1).sum(), "shared by >2", (counts > 2).sum())


if __name__ == "__main__":
    for arg in sys.argv[1:]:
        inspect(arg)
