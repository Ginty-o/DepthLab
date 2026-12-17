"""Direct point-to-plane refinement across verified camera revisits."""

import sys
from pathlib import Path

import cv2
import numpy as np
from align38 import corrections
from graph38 import PIVOT, eye, move, sample, save
from rig31 import fast, rect
from scipy.sparse import coo_matrix, diags
from scipy.sparse.linalg import spsolve
from scipy.spatial.transform import Rotation
from sweep25 import load


def cloud(d):
    # Estimate normals with a 5-pixel span. Exclude missing and mixed depth.
    m = cv2.medianBlur(d, 5)
    ok = (m > 155) & (abs(m - d) < 0.7)
    z = cv2.GaussianBlur(m, (5, 5), 0.85)
    dx = (np.roll(z, -2, axis=1) - np.roll(z, 2, axis=1)) * 0.25
    dy = (np.roll(z, -2, axis=0) - np.roll(z, 2, axis=0)) * 0.25
    y, x = np.indices(d.shape, dtype="f")
    x -= 383.75
    y -= 315.75
    n = np.stack([-660 * dx, -660 * dy, z + x * dx + y * dy], axis=2)
    n /= np.maximum(1, np.linalg.norm(n, axis=2))[:, :, None]
    ok &= (n[:, :, 2] > 0.35) & (abs(dx) + abs(dy) < 1.25)
    ok &= cv2.erode((abs(m - d) < 0.7).astype("u1"), np.ones((3, 3), "u1")) > 0
    ids = np.flatnonzero(ok)
    if len(ids) > 2400:
        ids = ids[np.linspace(0, len(ids) - 1, 2400).astype(int)]
    rays = np.stack([x / 660, y / 660, np.ones_like(d)], -1).reshape(-1, 3)
    n[~ok] = 0
    return rays[ids] * d.ravel()[ids, None], n, z


def step(pair, views, poses, radius):
    i, j = pair
    a = poses[i]
    b = poses[j]
    pts = views[i][0]
    world = pts @ a[:, :3].T + a[:, 3]
    x, y, z = ((world - b[:, 3]) @ b[:, :3]).T
    u = np.rint(x * 660 / np.maximum(1, z) + 383.75).astype(int)
    v = np.rint(y * 660 / np.maximum(1, z) + 315.75).astype(int)
    m = (u >= 4) & (u < 764) & (v >= 4) & (v < 628)
    ij = v[m], u[m]
    n = views[j][1][ij]
    zz = views[j][2][ij]
    q = (
        np.c_[(u[m] - 383.75) / 660, (v[m] - 315.75) / 660, np.ones(m.sum())]
        * zz[:, None]
    )
    diff = (world[m] - b[:, 3]) @ b[:, :3] - q
    d = (diff * n).sum(1)
    ok = (abs(d) < 2.5 * radius) & (abs(diff[:, 2]) < 2.5) & (n[:, 2] > 0.35)
    if ok.sum() < 75:
        return
    r = d[ok]
    n = n[ok] @ b[:, :3].T
    jac = np.c_[np.cross(world[m][ok] - PIVOT, n) / 150.0, n]
    jtw = jac.T / (1 + (r / radius) ** 2)
    return jtw @ jac, jtw @ r, np.median(abs(r))


def run(src, maps, graph, checks, trace, out):
    _, frames = load(src)
    ids = frames["id"].astype(int)
    with np.load(checks) as k:
        if not np.array_equal(k["ids"], ids):
            raise ValueError("inconsistent rig")
        stats = k["stats"]
        keep = k["eligible"]
    ij = stats[keep, :2].astype(int)
    ij = ij[(ij[:, 0] * 47 + ij[:, 1] * 31) % 5 != 0]
    poses = eye(len(ids))
    poses[:, :3, :3] = frames["P"][:, :, :3].transpose(0, 2, 1)
    poses[:, :3, 3] = -(poses[:, :3, :3] @ frames["P"][:, :, 3, None])[..., 0]
    poses = corrections(ids, graph) @ poses
    views = [cloud(np.load(maps / f"{i}.npy")) for i in range(len(ids))]
    t = eye(len(ids))
    for rad in [0.70, 0.48, 0.34, 0.25]:
        links = []
        h = []
        err = []
        g = np.zeros((len(ids), 6))
        cam = (t @ poses)[:, :3]
        for i, j in ij:
            pair = (i, j) if (i + j) % 2 == 0 else (j, i)
            result = step(pair, views, cam, rad)
            if result is None:
                continue
            mat, res, dist = result
            links.append(pair)
            h.append(mat)
            err.append(dist)
            g[pair[0]] += res
            g[pair[1]] -= res
        if len(links) < 6:
            raise ValueError("too few supported views")
        i, j = np.array(links).T
        block = np.vstack((h, h, -np.array(h), -np.array(h)))
        row = (
            np.concatenate((i, j, i, j))[:, None, None] * 6
            + np.arange(6)[None, :, None]
        )
        col = np.concatenate((i, j, j, i))[:, None, None] * 6 + np.arange(6)
        size = len(ids) * 6
        rr, cc = np.broadcast_arrays(row, col)
        mat = coo_matrix(
            (block.ravel(), (rr.ravel(), cc.ravel())), shape=(size, size)
        ).tocsr()
        # Anchor the initial world frame and weak directions to the visual-inertial estimate.
        prior = np.tile([110.0, 110.0, 110.0, 45.0, 45.0, 45.0], len(ids))
        offset = np.c_[
            Rotation.from_matrix(t[:, :3, :3]).as_rotvec() * 150,
            move(t, np.tile(PIVOT, (len(t), 1))) - PIVOT,
        ]
        delta = spsolve(
            (mat + diags(prior))[6:, 6:], -(g.ravel() + prior * offset.ravel())[6:]
        )
        update = eye(len(ids))
        inc = delta.reshape(-1, 6)
        update[1:, :3, :3] = Rotation.from_rotvec(inc[:, :3] / 150.0).as_matrix()
        update[1:, :3, 3] = inc[:, 3:] + PIVOT - update[1:, :3, :3] @ PIVOT
        t = update @ t
        print("ICP", len(h), "median plane residual", np.median(err), flush=True)
    with np.load(graph) as data:
        knots = data["ids"]
        prev = data["t"]
    u = np.eye(4)
    u[:3, :3] = rect(fast())[0]
    change = u @ sample(ids, t, knots) @ u.T
    now = change @ prev
    offset = np.linalg.norm(
        change[:, :3, :3] @ PIVOT + change[:, :3, 3] - PIVOT, axis=1
    )
    if not np.isfinite(now).all() or offset.max() > 2:
        raise ValueError("unsafe surface step")
    print("p50,90,max pivot change", np.percentile(offset, [50, 90, 100]))
    save(trace, out.with_suffix(".csv"), knots, now)
    with out.with_suffix(".npz").open("xb") as f:
        np.savez(f, ids=knots, t=now)


if __name__ == "__main__":
    cv2.setNumThreads(1)
    run(*map(Path, sys.argv[1:]))
