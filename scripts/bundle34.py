"""Global small SE(3) corrections with one shared depth increment per site."""

import sys

import cv2
import numpy as np
from joint31 import linearize, move, normalize
from phase31 import views


def solve(blocks, regularizer, depth_precision):
    # Joint stereo alignment. Eliminate shared patch heights, keeping all off-diagonal camera blocks.
    n = len(blocks)
    r, w, J = blocks[0]
    m, d = J.shape
    H = np.zeros((n * d, n * d))
    rhs = np.zeros(n * d)
    C = np.zeros((n * d, m))
    D = np.full(m, depth_precision, dtype=float)
    q = np.zeros(m)
    for i, (r, w, J) in enumerate(blocks):
        if (
            J.shape != (m, d)
            or not np.isfinite(J).all()
            or not np.isfinite(w + r).all()
            or (w < 0).any()
        ):
            raise ValueError("invalid alignment terms")
        a = slice(i * d, (i + 1) * d)
        h = J[:, -1]
        W = J.T * w
        H[a, a] = W @ J + np.diag(regularizer)
        rhs[a] = -W @ r
        C[a] = W * h
        D += w * h * h
        q -= w * h * r
    scaled = C / D
    delta = np.linalg.solve(H - scaled @ C.T, rhs - scaled @ q)
    return delta.reshape(n, d), (q - C.T @ delta) / D


def loss(inputs, b, points, poses, proposal):
    before = []
    after = []
    for pair, p, c in zip(inputs, poses, proposal, strict=True):
        r, w, _ = linearize(pair, b, p, points)
        s, v, _ = linearize(pair, b, c, points)
        ok = (w > 0.25) & (v > 0.25)
        if ok.sum() < 150:
            raise ValueError("insufficient held support")
        for a, data in [(r, before), (s, after)]:
            data.append(np.log1p((a[ok] / 0.75) ** 2).mean())
    return np.array(before), np.array(after)


def adjust(frames, b, prior):
    # Local mm coordinates, extrinsics world -> rectified left camera.
    y, x = np.mgrid[-36:36:0.1, -36:36:0.1]
    pts = np.stack([x, y, prior], -1)[::7, ::7].reshape(-1, 3)
    pts = pts[np.isfinite(pts).all(1)]
    idx = np.random.default_rng(34).permutation(len(pts))
    validation, check, xyz = np.split(pts[idx], [len(idx) // 6, len(idx) // 3])
    pairs = [[normalize(a) for a in v["img"]] for v in frames]
    pose = np.array([v["P"] for v in frames], float)
    initial = pose.copy()
    for _ in range(3):
        rjw = []
        for pair, p in zip(pairs, pose, strict=True):
            r, w, j = linearize(pair, b, p, xyz)
            rjw.append((r, w / (1 + (r / 0.75) ** 2), j))
        delta, dz = solve(
            rjw, 12 / np.array([0.0015] * 3 + [0.06, 0.06, 0.04]) ** 2, 1 / 0.06**2
        )
        new = np.array([move(p, s) for p, s in zip(pose, delta, strict=True)])
        a, c = loss(pairs, b, validation, pose, new)
        moved = np.linalg.norm(new[:, :, 3] - initial[:, :, 3], axis=1)
        rotated = np.linalg.norm(new[:, :, :3] - initial[:, :, :3], axis=(1, 2))
        use = (c < a) & (moved < 0.18) & (rotated < 0.006)
        print(
            "accepted",
            use.sum(),
            "median proposed mm",
            np.median(moved),
            "delta z p90",
            np.percentile(abs(dz), 90),
            flush=True,
        )
        if not use.any():
            break
        pose[use] = new[use]
        xyz[:, 2] += np.clip(dz, -0.04, 0.04)
    a, c = loss(pairs, b, check, initial, pose)
    print(
        "audit old/new loss",
        a.mean(),
        c.mean(),
        "improved",
        sum(c < a),
        "of",
        len(c),
        "median/max translation mm",
        np.percentile(
            np.linalg.norm(initial[:, :, 3] - pose[:, :, 3], axis=1), [50, 100]
        ),
    )
    if c.mean() >= a.mean():
        pose = initial
    return pose.astype("f"), a, c


if __name__ == "__main__":
    cv2.setNumThreads(1)
    b, d = views()
    poses, old, new = adjust(d, b, np.load("local/direct31.npz")["z"])
    with open(sys.argv[1], "xb") as out:
        np.savez(out, P=poses, initial=[f["P"] for f in d], before=old, after=new)
