"""Fit steep tangent planes to side observations independently of the front surface."""

import sys
from pathlib import Path

import numpy as np
from cloud29 import display
from scipy.spatial import cKDTree
from volume30 import export, extract


def bins(points, pitch=0.2):
    # Average within one view before combining views. Keep distinct view counts.
    ijk = np.floor(points / pitch).astype(np.int32)
    _, idx = np.unique(ijk, axis=0, return_inverse=True)
    return (
        np.stack([np.bincount(idx, v) for v in points.T], 1) / np.bincount(idx)[:, None]
    )


def scene(source):
    pts = []
    ids = []
    cams = []
    for k, (i, p) in enumerate(zip(source["ids"], source["P"], strict=True)):
        q = source[str(i)]
        keep = (abs(q[:, :2]) < 36).all(1) & (q[:, 2] > -6.6) & (q[:, 2] < 1.5)
        q = bins(q[keep])
        pts.append(q)
        ids.extend([k] * len(q))
        cams.append(-p[:, :3].T @ p[:, 3])
    return np.vstack(pts), np.array(ids), np.array(cams)


def tangent(q, idx, cams):
    # Each row has a set of near neighbours. Require support in both tangent axes.
    center = q.mean(1)
    v = q - center[:, None, :]
    d, R = np.linalg.eigh(v.swapaxes(1, 2) @ v / q.shape[1])
    n = R[:, :, 0]
    eye = cams[idx].mean(1) - center
    n *= np.where((n * eye).sum(1) > 0, 1.0, -1.0)[:, None]
    angle = np.sum(n * eye, axis=1) / np.maximum(0.001, np.linalg.norm(eye, axis=1))
    distinct = 1 + (np.diff(np.sort(idx, axis=1), axis=1) != 0).sum(1)
    ok = (
        (distinct >= 4)
        & (d[:, 1] > 0.009)
        & (d[:, 0] < d[:, 1] * 0.38)
        & (d[:, 0] < 0.018)
        & (angle > 0.20)
        & (abs(n[:, 2]) < 0.60)
    )
    return center, n, ok


def disks(p, n, q, radius=0.095):
    # Inscribe a hexagon in the projected support. Each 60 degree sector
    # must reach twice the radius, so even the worst adjacent gap is bounded.
    if not len(p):
        return np.empty((0, 3)), np.empty((0, 3), int)
    u = np.cross(n, [0, 0, 1])
    u /= np.linalg.norm(u, axis=1)[:, None]
    v = np.cross(n, u)
    dx = q - p[:, None]
    x, y = [(dx * d[:, None]).sum(2) for d in [u, v]]
    supported = (abs((dx * n[:, None]).sum(2)) < 0.14) & (np.hypot(x, y) > radius * 2)
    k = np.floor(3 * np.arctan2(y, x) / np.pi).astype(int) % 6
    ok = np.all([((k == i) & supported).any(1) for i in range(6)], axis=0)
    a = np.arange(6)[None, :, None] * np.pi / 3
    ring = p[ok, None] + radius * (np.cos(a) * u[ok, None] + np.sin(a) * v[ok, None])
    t = np.array([[0, i, i + 1] for i in range(1, 5)])
    return ring.reshape(-1, 3), (
        t[None] + np.arange(len(ring))[:, None, None] * 6
    ).reshape(-1, 3)


def reconstruct(pts, ids, cam, pitch=0.2):
    # Limit queries to neighborhoods with measured relief at this scale.
    keys = np.rint((pts + [36, 36, 7]) / pitch).astype(int)
    shape = (int(72 / pitch), int(72 / pitch), int(9 / pitch))
    if np.any(keys < 0) or np.any(keys > np.array(shape)):
        raise ValueError("outside chart")
    shape = tuple(np.array(shape) + 1)
    count = np.zeros(shape, "u2")
    np.add.at(count, tuple(keys.T), 1)
    from scipy.ndimage import maximum_filter, minimum_filter

    col = count > 0
    z = np.arange(shape[2])
    lo = minimum_filter(np.where(col, z, 999).min(2), size=5)
    hi = maximum_filter(np.where(col, z, -999).max(2), size=5)
    query = np.argwhere(
        (maximum_filter(count, size=3) > 1) & ((hi - lo)[:, :, None] >= 3)
    )
    tree = cKDTree(pts)
    valid = np.zeros(shape, bool)
    field = np.zeros(shape, "f")
    patches = []
    for start in range(0, len(query), 8192):
        block = query[start : start + 8192]
        target = block * pitch - [36, 36, 7]
        dist, near = tree.query(target, k=96, workers=4)
        mean, n, ok = tangent(pts[near], ids[near], cam)
        err = target - mean
        delta = (err * n).sum(1)
        ok &= (
            (dist[:, -1] < 0.80)
            & (abs(delta) < 0.30)
            & (np.linalg.norm(err - delta[:, None] * n, axis=1) < 0.30)
        )
        valid[tuple(block.T)] = ok
        field[tuple(block.T)] = delta
        near_center = ok & (abs(delta) < 0.1) & (np.linalg.norm(err, axis=1) < 0.14)
        for j in np.flatnonzero(near_center):
            patches.append((mean[j], n[j], near[j]))
    print("queries, steep nodes", len(query), valid.sum(), flush=True)
    if not valid.any():
        raise ValueError("no supported wall nodes")
    try:
        v, f = extract(field.T.copy(), valid.T.copy(), np.array([-36, -36, -7]), pitch)
    except RuntimeError as err:
        if "No surface found" not in str(err) or not patches:
            raise
        p, n, indices = map(np.stack, zip(*patches))
        keep = []
        for j in range(len(p)):
            if not keep or np.min(np.linalg.norm(p[keep] - p[j], axis=1)) >= 0.19:
                keep.append(j)
        print("no closed cube, testing individual supported tangent patches", len(keep))
        v, f = disks(p[keep], n[keep], pts[indices[keep]])
    a, b, c = v[f].transpose(1, 0, 2)
    n = np.cross(b - a, c - a)
    area = np.linalg.norm(n, axis=1) * 0.5
    keep = (area > 1e-7) & (abs(n[:, 2]) < 1.28 * area)
    print("triangles, area mm2", keep.sum(), area[keep].sum(), flush=True)
    used, ids = np.unique(f[keep].ravel(), return_inverse=True)
    if not len(used):
        raise ValueError("no steep triangles")
    return v[used], ids.reshape(-1, 3)


if __name__ == "__main__":
    with np.load(sys.argv[1]) as d:
        v, t = reconstruct(*scene(d))
    with open(sys.argv[2] + ".npz", "xb") as file:
        np.savez(file, v=v, t=t)
    export(
        Path(sys.argv[2] + ".ply"),
        v @ display[:3, :3].T + display[:3, 3],
        t,
        "D35 oblique patches only mm",
    )
