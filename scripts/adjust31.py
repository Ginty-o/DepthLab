"""Host-only regularized stereo bundle with an optional shared target error model."""

import cv2
import numpy as np
from rig31 import SITES, align, fast, group, metrics, triangulate


def cross(v):
    x, y, z = v.T
    o = np.zeros(len(v))
    return np.stack([o, z, -y, -z, o, x, y, -x, o], 1).reshape(-1, 3, 3)


def project(q, l):
    x, y = (q[:, :2] / q[:, 2:]).T
    fx, fy, cx, cy, k1, k2, p1, p2, k3 = l
    r = x * x + y * y
    f = 1 + r * (k1 + r * (k2 + r * k3))
    u = x * f + 2 * p1 * x * y + p2 * (r + 2 * x * x)
    v = y * f + p1 * (r + 2 * y * y) + 2 * p2 * x * y
    g = 2 * (k1 + r * (2 * k2 + 3 * k3 * r))
    d = x * y * g + 2 * (p1 * x + p2 * y)
    a = f + x * x * g + 2 * p1 * y + 6 * p2 * x
    b = f + y * y * g + 6 * p1 * y + 2 * p2 * x
    j = np.stack([a, d, -a * x - d * y, d, b, -d * x - b * y], 1).reshape(-1, 2, 3)
    j *= l[:2][None, :, None] / q[:, 2:, None]
    z = np.zeros(len(q))
    o = np.ones(len(q))
    lens = np.stack(
        [
            u,
            z,
            o,
            z,
            fx * x * r,
            fx * x * r * r,
            fx * 2 * x * y,
            fx * (r + 2 * x * x),
            fx * x * r**3,
            z,
            v,
            z,
            o,
            fy * y * r,
            fy * y * r * r,
            fy * (r + 2 * y * y),
            fy * 2 * x * y,
            fy * y * r**3,
        ],
        1,
    ).reshape(-1, 2, 9)
    return np.stack([fx * u + cx, fy * v + cy], 1), j, lens


def bundle(views, initial, learn=True, iterations=8):
    lenses, R, t = [a.copy() for a in initial]
    length = np.linalg.norm(t)
    sites = SITES.copy()
    poses = [align(sites, x) for x in triangulate(views, initial)[0]]
    # Shared pose-free board deviations plus two 9-term lenses and rigid baseline.
    # Use a strong mechanical prior. Every accepted view has 40 distinct sites.
    n = 24 + sites.size
    sig = np.r_[
        np.tile([1.0, 1.0, 0.6, 0.6, 0.002, 0.003, 0.0003, 0.0003, 0.005], 2),
        np.full(3, 0.0006),
        np.full(3, 0.07),
        np.tile([0.35, 0.35, 0.06] if learn else [1e-6] * 3, len(sites)),
    ]
    for it in range(iterations):
        diff = np.r_[
            (lenses - initial[0]).ravel(),
            cv2.Rodrigues(R @ initial[1].T)[0].ravel(),
            t - initial[2],
            (sites - SITES).ravel(),
        ]
        prior = (0.11 / sig) ** 2
        A = np.diag(prior)
        b = -prior * diff
        local = []
        for obs, (r, c) in zip(views, poses):
            xyz = sites @ r.T
            q = xyz + c
            H = np.zeros((2, len(sites), 2, n + 6))
            residual = []
            for eye, (mat, p) in enumerate([(np.eye(3), q), (R, q @ R.T + t)]):
                uv, j, k = project(p, lenses[eye])
                residual.append(obs[eye] - uv)
                h = H[eye]
                h[:, :, eye * 9 : eye * 9 + 9] = k
                if eye:
                    h[:, :, 18:21] = j @ cross(p - t)
                    h[:, :, 21:24] = j
                h[:, :, n : n + 3] = j @ mat @ cross(xyz)
                h[:, :, n + 3 :] = j @ mat
                idx = np.arange(len(sites))
                for axis in range(3):
                    h[idx, :, 24 + 3 * idx + axis] = (j @ mat @ r)[:, :, axis]
            err = np.ravel(residual)
            J = H.reshape(-1, n + 6)
            w = 1 / np.sqrt(1 + (err / (0.65 if it < 2 else 0.16)) ** 2)
            block = (J.T * w) @ J
            rhs = (J.T * w) @ err
            # Eliminate independent board poses before solving the shared block.
            B = block[n:, :n]
            inv = np.linalg.inv(block[n:, n:])
            A += block[:n, :n] - B.T @ inv @ B
            b += rhs[:n] - B.T @ inv @ rhs[n:]
            local.append((inv, B, rhs[n:]))
        delta = np.linalg.solve(A, b)
        lenses += delta[:18].reshape(2, 9)
        R = cv2.Rodrigues(delta[18:21])[0] @ R
        t += delta[21:24]
        t *= length / np.linalg.norm(t)
        sites += delta[24:].reshape(-1, 3)
        for i, (inv, B, rhs) in enumerate(local):
            dr = inv @ (rhs - B @ delta)
            r, c = poses[i]
            poses[i] = cv2.Rodrigues(dr[:3])[0] @ r, c + dr[3:]
    return (lenses, R, t), sites


def score(v, rig, sites):
    m = metrics(v, rig)
    pts, dy = triangulate(v, rig)
    errors = []
    for a in pts:
        r, c = align(sites, a)
        errors.append(np.linalg.norm(sites @ r.T + c - a, axis=1))
    return np.r_[
        np.sqrt(np.mean(dy**2)),
        np.median(m[:, 2]),
        np.median(abs(m[:, 3])),
        np.median(errors),
        np.percentile(errors, 90),
    ]


def fit():
    rig = fast()
    train = np.concatenate([group("e84b"), group("e85a")])
    candidates = [
        ("FAST", rig, SITES),
        ("nominal", *bundle(train, rig, False)),
        ("shared", *bundle(train, rig)),
    ]
    for tag in ["e86a", "old"]:
        v = group(tag)
        for name, profile, sites in candidates:
            print(tag, name, score(v, profile, sites).round(5))
        print(tag, "FAST+sites", score(v, rig, sites).round(5))
    for name, (l, r, t), sites in candidates[1:]:
        print(
            name,
            "marker offset rms xyz",
            np.sqrt(np.mean((sites - SITES) ** 2, 0)),
            "lens delta",
            (l - rig[0]).round(5),
        )
        with open("local/" + name + "31.npz", "xb") as f:
            np.savez(f, lenses=l, R=r, t=t, sites=sites)


if __name__ == "__main__":
    fit()
