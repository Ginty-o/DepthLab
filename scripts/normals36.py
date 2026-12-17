"""Robust pose updates against archived D31 tangent planes. Hold out spatial blocks."""

import sys
from pathlib import Path

import cv2
import numpy as np
from scipy.spatial import cKDTree


def reference(z):
    # Central differences across an 0.8 mm stencil. Keep slanted continuous regions.
    if z.shape != (720, 720):
        raise ValueError("unexpected reference")
    y, x = np.indices(z.shape, dtype="f") * 0.1 - 36
    points = np.stack([x, y, z], -1)
    a, b = np.roll(z, 4, 0), np.roll(z, -4, 0)
    c, d = np.roll(z, 4, 1), np.roll(z, -4, 1)
    normals = np.stack([(c - d) / 0.8, (a - b) / 0.8, np.ones_like(z)], -1)
    length = np.linalg.norm(normals, axis=2)
    ok = (
        (abs(x) < 35)
        & (abs(y) < 35)
        & (abs(a + b - 2 * z) < 0.23)
        & (abs(c + d - 2 * z) < 0.23)
        & (length < 2.8)
    )
    return cKDTree(points[ok]), normals[ok] / length[ok, None]


def step(p, n, r, prior):
    J = np.c_[np.cross(p, n), n]
    w = 1 / (1 + (r / 0.14) ** 2)
    A = J.T * w
    return np.linalg.solve(A @ J + np.diag(prior), -A @ r)


def rigid(delta):
    t = np.eye(4)
    t[:3, :3] = cv2.Rodrigues(delta[:3])[0]
    t[:3, 3] = delta[3:]
    return t


def align(points, ref):
    tree, normals = ref

    def match(p):
        d, k = tree.query(p)
        n = normals[k]
        r = ((p - tree.data[k]) * n).sum(1)
        return d, n, r

    def loss(p):
        d, _n, r = match(p)
        return np.mean(
            np.minimum(
                2, np.log1p((r / 0.16) ** 2) + 0.15 * np.minimum(4, (d / 0.3) ** 2)
            )
        )

    hold = (np.floor(points[:, 0] / 6) + np.floor(points[:, 1] / 5) * 3) % 5 == 0
    train = points[~hold]
    test = points[hold]
    if len(test) < 150 or len(train) < 800:
        return np.eye(4), np.array([np.nan, np.nan, 0, 0])
    initial = loss(test)
    pose = np.eye(4)
    for _ in range(6):
        x = train @ pose[:3, :3].T + pose[:3, 3]
        dist, n, r = match(x)
        mask = (dist < 0.6) & (abs(r) < 0.38)
        if mask.sum() < 500:
            break
        dx = step(x[mask], n[mask], r[mask], np.array([18000] * 3 + [35, 35, 160]))
        pose = rigid(dx) @ pose
    final = loss(test @ pose[:3, :3].T + pose[:3, 3])
    size = np.linalg.norm(pose[:3, 3])
    use = (
        final < initial * 0.998
        and size < 0.40
        and np.linalg.norm(pose[:3, :3] - np.eye(3)) < 0.014
    )
    return pose if use else np.eye(4), np.array([initial, final, size, use])


def local(d, t=None):
    p = d["P"]
    xyz = (d["xyz"] - p[:, 3]) @ p[:, :3]
    if t is not None:
        xyz = xyz @ t[:3, :3].T + t[:3, 3]
    return xyz


def run(src, prior, path):
    ref = reference(np.load(prior)["z"])
    files = sorted(Path(src).glob("*.npz"))
    trans = []
    stats = []
    for f in files:
        # Only move the newer sweep. Older observation sets built the reference.
        if int(f.name[0]) < 6:
            trans.append(np.eye(4))
            stats.append([np.nan, np.nan, 0, 0])
            continue
        with np.load(f) as d:
            pts = local(d)[d["w"] > 0.22]
        t, a = align(pts[:: max(1, len(pts) // 9500)], ref)
        trans.append(t)
        stats.append(a)
    i, j, size, used = np.array(stats).T
    print(
        "rows, held before/after, accepted, accepted p50/95 mm",
        np.isfinite(i).sum(),
        np.nanmean(i),
        np.nanmean(np.where(used, j, i)),
        used.sum(),
        np.percentile(size[used > 0], [50, 95]) if used.any() else "-",
    )
    with open(path, "xb") as f:
        np.savez(f, files=[s.name for s in files], T=trans, stats=stats)


if __name__ == "__main__":
    cv2.setNumThreads(1)
    run(*sys.argv[1:])
