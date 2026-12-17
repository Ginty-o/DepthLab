"""Synthetic end-to-end ablations on fixed ray intersections. No personal scans needed."""

import sys

import cv2
import numpy as np
from cloud36 import features
from rays32 import B, F
from scene36 import BOUNDS, CENTERS, render
from stereo36 import match
from visibility36 import assess


def observation(scene, adaptive=True, tilted=True, regularize=False):
    a, b = [
        match(scene.pair, k, BOUNDS, 0.12, adaptive, tilted, regularize) for k in (0, 1)
    ]
    accept, w, ok, pixel, metric, occ, dark = assess(a, b, CENTERS)
    X = features(a, pixel, metric, dark)
    idx = tuple(
        np.rint(s + c).astype(int)
        for s, c in [(a.y, a.principal[1]), (a.x, a.principal[0])]
    )
    h = scene.truth[idx]
    z = F * B * (a.distance - h) / a.num
    q = np.stack([a.x * z / F, a.y * z / F, z], -1)
    xyz = (q - scene.pair.pose[:, 3]) @ scene.pair.pose[:, :3]
    use = (abs(xyz[:, :, 0]) < 16) & (abs(xyz[:, :, 1]) < 7)
    masks = np.stack(
        [
            scene.side[idx],
            scene.hidden[idx],
            scene.shadow[idx] > 0,
            scene.glare[idx],
            scene.ink[idx],
            xyz[:, :, 0] < -7,
        ],
        -1,
    )
    consistent = ok & a.valid & (metric < 0.24) & (pixel < 0.48) & (a.margin > 0.03)
    stats = np.stack([a.valid, consistent, accept, occ, dark > 0], -1)
    return X[use], (h - a.h)[use], stats[use], masks[use], w[use]


def describe(err, ok):
    if not ok.any():
        return np.zeros(5)
    e = abs(err)
    return np.r_[
        ok.mean(),
        (ok & (e <= 0.05)).mean(),
        np.percentile(e[ok], [50, 95]),
        (e[ok] > 0.15).mean(),
    ]


def gather(ids, train):
    samples = []
    for k in ids:
        scene = render(k)
        X, y, s, m, w = observation(scene)
        if train:
            ids = np.flatnonzero(s[:, 2])
            if len(ids) > 4800:
                ids = np.random.default_rng(k).choice(ids, 4800, replace=False)
            samples.append((X[ids], y[ids], w[ids], np.full(len(ids), k)))
        else:
            _, fixed, base, _, _ = observation(scene, False, False)
            _, ada, ad, _, _ = observation(scene, True, False)
            rows = np.stack([fixed, ada, y, y, y], 1)
            good = np.stack([base[:, 2], ad[:, 2], s[:, 0], s[:, 1], s[:, 2]], 1)
            samples.append((X, y, w, np.full(len(y), k), rows, good, m, s))
    return [np.concatenate(items) for items in zip(*samples, strict=True)]


def run(out):
    X, y, w, ids = gather(range(100, 136), True)
    with open(out + "train.npz", "xb") as f:
        np.savez(f, X=X, y=y, w=w, ids=ids)
    X, y, w, ids, rows, good, m, s = gather(range(200, 212), False)
    print(
        "stored validation pixels",
        len(y),
        "support, full <=.05, conditional p50/95, >.15",
    )
    for j, name in enumerate(
        ["fixed", "adaptive", "one eye tilted", "reciprocal", "plus visibility"]
    ):
        print(name, describe(rows[:, j], good[:, j]).round(5))
    for j, name in enumerate(["side", "occlusion", "shadow", "glare", "ink", "dark"]):
        ix = m[:, j]
        print(name, ix.sum(), describe(y[ix], s[ix, 2]).round(5))
    with open(out + "test.npz", "xb") as f:
        np.savez(f, X=X, y=y, w=w, ids=ids, steps=rows, good=good, masks=m, stats=s)


if __name__ == "__main__":
    cv2.setNumThreads(1)
    run(sys.argv[1])
