"""Flatness at four archived ranges. Normals for the crop come from D32.
Fit a fresh plane on alternating spatial blocks and test on the rest.
This cannot check absolute scale or the shape of the physical sheet.
"""

import sys

import cv2
import numpy as np
from hdr33 import Pair
from rays32 import B, F
from stereo36 import match
from visibility36 import assess


def pose(p):
    # Plane d = a*u + b*v + c in centered left pixels. d = FB/Z.
    n = p * np.array([F, F, 1])
    distance = F * B / np.linalg.norm(n)
    n = n / np.linalg.norm(n)
    u = np.array([1, 0, 0]) - n * n[0]
    u /= np.linalg.norm(u)
    t = [B / 2, 0, (distance - n[0] * B / 2) / n[2]]
    return np.column_stack([u, np.cross(n, u), n, t]).astype("f")


def evaluate(pts, mask):
    x, y, h = pts.reshape(-1, 3).T
    m = mask.ravel()
    test = (np.floor(x / 6) + np.floor(y / 6)) % 2 == 0
    train = m & ~test
    X = np.c_[x, y, np.ones_like(x)]
    if train.sum() < 500 or np.sum(m & test) < 500:
        raise ValueError("too few samples")
    for limit in [2, 0.7, 0.4, 0.28]:
        fit = np.linalg.lstsq(X[train], h[train], rcond=None)[0]
        error = abs(h - X @ fit)
        train = m & ~test & (error < limit)
    return error.reshape(mask.shape), test.reshape(mask.shape)


def run(archive, centers):
    with np.load(archive) as d:
        P = pose(d["p"])
        images = tuple(d[k].clip(0, 255) for k in "ab")
    base = Pair(0, 0, 2000, 400, True, P, images, ((768, 632),) * 2)
    bounds = ((-36, -36, -2), (36, 36, 2))
    results = []
    for adaptive, tilted, regularize in [
        (False, False, False),
        (True, True, False),
        (False, False, True),
    ]:
        a, b = [
            match(base, k, bounds, 0.16, adaptive, tilted, regularize) for k in [0, 1]
        ]
        good = assess(a, b, centers)[0]
        # Freeze the scored rays using plane intersections, independent of match.
        z = F * B * a.distance / a.num
        q = np.stack([a.x * z / F, a.y * z / F, z], -1)
        xy = ((q - P[:, 3]) @ P[:, :3])[..., :2]
        region = (abs(xy) < 34).all(-1)
        mask = good & region
        err, test = evaluate(np.dstack([xy, a.h]), mask)
        ok = mask & test
        results.append((ok, err))
        print(
            archive,
            "robust" if regularize else "adaptive+tilted" if tilted else "wide",
            round(P[2, 3], 2),
            "mm, test, retained, <=.05, conditional p50/p95",
            np.sum(region & test),
            np.mean(good[test & region]),
            np.mean(((err <= 0.05) & good)[test & region]),
            np.percentile(err[ok], [50, 95]),
        )
    shared = np.logical_and.reduce([m for m, e in results])
    print(
        "common, p50/p95",
        shared.sum(),
        *[np.percentile(e[shared], [50, 95]) for _, e in results],
    )


if __name__ == "__main__":
    cv2.setNumThreads(1)
    centers = np.load(sys.argv[1])["centers"]
    for src in sys.argv[2:]:
        run(src, centers)
