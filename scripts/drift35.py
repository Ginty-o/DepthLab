"""Cross-view surface appearance alignment. Fix depth from stereo, solve in-plane drift only."""

import sys

import cv2
import numpy as np
from joint31 import gather, move
from rays32 import B, F
from scan34 import load
from wide35 import balance, origins


def prep(img):
    v = np.log1p(img.astype("f"))
    a = cv2.GaussianBlur(v, (0, 0), 2.5)
    b = cv2.GaussianBlur(a, (0, 0), 10)
    return cv2.merge([np.clip(a - b, -0.7, 0.7), np.ones_like(a)])


def sample(pairs, P, xyz):
    values = []
    jac = []
    for p, pair in zip(P, pairs, strict=True):
        x, y, z = (xyz @ p[:, :3].T + p[:, 3]).T
        s = F / z
        for j, img in enumerate(pair):
            u = x - j * B
            a, w, dx, dy = gather(img, u * s + 768, y * s + 632)
            if np.any(w <= 0):
                raise ValueError("site outside common image support")
            g = np.stack([dx, dy, -(dx * u + dy * y) / z], 1) * s[:, None] @ p[:, :3]
            values.append(a)
            jac.append(np.c_[g[:, 1] * xyz[:, 0] - g[:, 0] * xyz[:, 1], g[:, :2]])
    return np.array(values).reshape(len(P), -1), np.array(jac).reshape(len(P), -1, 3)


def delta_pose(P, steps):
    return np.stack(
        [
            move(p, np.r_[0.0, 0.0, r, x, y, 0.0])
            for p, (r, x, y) in zip(P, steps, strict=True)
        ]
    )


def update(values, J, weights):
    # Alternating robust centroids avoid tracking the projected pattern as scene texture.
    r = values - np.median(values, axis=0)
    w = weights[:, None] / (1 + (r / 0.075) ** 2)
    r -= (w * r).sum(0) / np.maximum(w.sum(0), 1e-9)
    A = J.transpose(0, 2, 1) * w[:, None, :]
    prior = np.diag([20000.0, 2.0, 2.0])
    return np.linalg.solve(A @ J + prior, -(A @ r[:, :, None]))[:, :, 0]


def adjust(inputs, prior, d, *, center=False):
    P = prior["poses"].astype(float)
    anchor = None if center else int(np.flatnonzero(prior["idx"] == 92)[0])
    xyz = np.stack([d["x"], d["y"], -d["strict"]], -1)[::8, ::8].reshape(-1, 3)
    xyz = xyz[np.isfinite(xyz).all(1)]
    # Spatial block split. Exclude outside the frame and its silhouette strips.
    xyz = xyz[(abs(xyz[:, 0] - 14) < 32) & (abs(xyz[:, 1] - 2) < 31)]
    # Keep the same sites throughout. Reserve a margin for small pose updates.
    x, y, z = (xyz @ P[:, :, :3].transpose(0, 2, 1) + P[:, None, :, 3]).transpose(
        2, 0, 1
    )
    common = (
        ((x - B) * F / z + 768 > 16)
        & (x * F / z + 768 < 1519)
        & (abs(y * F / z) < 615)
        & (z > 0)
    )
    xyz = xyz[common.all(0)]
    check = (np.floor(xyz[:, 0] / 6) + np.floor(xyz[:, 1] / 6) * 2) % 5 == 0
    if check.sum() < 250:
        raise ValueError("insufficient test support")
    pairs = [[prep(im) for im in f.images] for f in inputs]
    w = balance(origins(P)[:, 0, 0])

    def evaluate(c):
        d, _ = sample(pairs, c, xyz[check])
        return np.log1p(((d - np.median(d, axis=0)) / 0.075) ** 2).mean(1)

    a = evaluate(P)
    current = P.copy()
    for i in range(7):
        values, jac = sample(pairs, current, xyz[~check])
        dx = update(values, jac, w)
        dx -= np.average(dx, axis=0, weights=w) if center else dx[anchor]
        current = delta_pose(
            current, np.clip(dx, [-0.004, -0.3, -0.3], [0.004, 0.3, 0.3])
        )
    b = evaluate(current)
    delta = np.linalg.norm(current[:, :, 3] - P[:, :, 3], axis=1)
    print(
        "appearance test sites, before/after, better, median/max change",
        check.sum(),
        a.mean(),
        b.mean(),
        (b < a).sum(),
        np.percentile(delta, [50, 100]),
    )
    if delta.max() > 2 or b.mean() >= a.mean():
        raise ValueError("appearance correction rejected")
    return current.astype("f"), a, b


if __name__ == "__main__":
    cv2.setNumThreads(1)
    _, prior, dense, out = sys.argv
    with np.load(prior) as f, np.load(dense) as d:
        p, a, b = adjust(list(load("hdr33m", f)), f, d)
        with open(out, "xb") as dest:
            np.savez(dest, **{**dict(f), "poses": p, "pre": a, "post": b})
