"""Rigid comparison of a new chart to DepthLab's archived patch coordinate system.
No external mesh or design information enters the alignment or reconstruction.
"""

import sys
from pathlib import Path

import cv2
import numpy as np
from cloud29 import display
from patch34 import Chart, triangles, unit
from scipy.optimize import minimize


def fit(xyz, old, start):
    # Fit only to DepthLab. Penalize lost overlap. Score relief and near-plane points.
    points = xyz[:, ::4, ::4].reshape(3, -1)
    points = points[:, np.isfinite(points).all(0)]

    def matrix(q):
        T = np.eye(4)
        T[:3, :3] = cv2.Rodrigues(q[:3])[0]
        T[:3, 3] = q[3:]
        return T @ start

    def loss(q):
        T = matrix(q)
        a, b, z = T[:3, :3] @ points + T[:3, 3, None]
        i, j = np.rint(10 * a + 360).astype(int), np.rint(10 * b + 360).astype(int)
        valid = (abs(a) < 34) & (abs(b) < 34)
        d = z[valid] - old[j[valid], i[valid]]
        r = np.nan_to_num(abs(d), nan=5.0)
        return -np.sum(0.7 / (1 + (r / 0.35) ** 2) + 0.3 / (1 + (r / 1.0) ** 2)) / len(
            a
        )

    q = np.zeros(6)
    for limits in [
        [0.015, 0.015, 0.055, 3.0, 3.0, 0.7],
        [0.008, 0.008, 0.022, 1.0, 1.0, 0.25],
    ]:
        q = minimize(
            loss,
            q,
            method="Powell",
            bounds=list(zip(q - limits, q + limits)),
            options={"maxiter": 9, "xtol": 0.00001},
        ).x
    print("rigid offsets", q, "overlap score", -loss(q))
    return matrix(q)


def main(path, previous, gauge, prefix):
    with np.load(path) as d:
        x, y, h = d["x"], d["y"], d["full"]
    p = np.load(gauge)["plane"]
    n = unit([*p[:2], 1])
    u = unit([1, 0.014, -p[0] - 0.014 * p[1]])
    origin = np.array([14.0, 2.0, -np.dot(p, [14, 2, 1])])
    start = np.eye(4)
    start[:3, :3] = np.stack([u, np.cross(n, u), n])
    start[:3, 3] = -start[:3, :3] @ origin
    chart = Chart.create([0, 0, 0], [0, 0, -1], [1, 0, 0], x, y)
    xyz = chart.world(h)
    T = fit(xyz, np.load(previous)["z"], start)
    local = (T[:3, :3] @ xyz.reshape(3, -1) + T[:3, 3, None]).reshape(xyz.shape)
    good = (
        (abs(local[0]) < 36)
        & (abs(local[1]) < 36)
        & (local[2] < 1.8)
        & (local[2] > -6.7)
    )
    verts, faces = triangles(chart, np.where(good, h, np.nan), 0.38)
    # Preserve physical connectivity and only transform the selected vertices.
    out = display @ T
    with Path(prefix + ".ply").open("x") as f:
        print(
            "ply\nformat ascii 1.0\ncomment D34 moving crop mm\nelement vertex",
            len(verts),
            file=f,
        )
        print(
            "property float x\nproperty float y\nproperty float z\nelement face",
            len(faces),
            file=f,
        )
        print("property list uchar int vertex_indices\nend_header", file=f)
        np.savetxt(f, verts @ out[:3, :3].T + out[:3, 3], fmt="%.5f")
        np.savetxt(f, faces, fmt="3 %d %d %d")
    with open(prefix + ".npz", "xb") as f:
        np.savez(f, T=T, display=out)


if __name__ == "__main__":
    main(*sys.argv[1:])
