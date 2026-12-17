"""Independent per-frame reconstruction. Camera-space xyz remains available for pose updates."""

import sys
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import cv2
import numpy as np
from groups35 import groups
from hdr33 import Pair
from rays32 import B
from stereo36 import match
from visibility36 import assess

BOUNDS = ((-38, -38, -7.0), (38, 38, 2.1))


def features(m, pixel, metric, dark):
    return np.stack(
        [
            m.q,
            m.margin,
            m.curve,
            m.narrow,
            m.contrast,
            abs(m.delta),
            np.minimum(pixel, 1),
            np.minimum(metric, 0.5),
            dark,
            abs(m.h - cv2.medianBlur(m.h, 5)),
        ],
        axis=-1,
    )


def reconstruct(
    pair,
    centers,
    bounds=BOUNDS,
    step=0.16,
    adaptive=True,
    tilted=True,
    regularize=False,
):
    a, b = [
        match(pair, eye, bounds, step, adaptive, tilted, regularize) for eye in [0, 1]
    ]
    valid, w, ok, pixel, metric, occ, dark = assess(a, b, centers)
    pts = a.points()
    local = (pts - pair.pose[:, 3]) @ pair.pose[:, :3]
    roi = np.all((local >= bounds[0]) & (local <= bounds[1]), axis=-1)
    accepted = valid & roi
    vec = features(a, pixel, metric, dark)
    counts = [
        (roi & a.valid).sum(),
        (roi & a.valid & ok).sum(),
        accepted.sum(),
        (accepted & (dark > 0)).sum(),
        (accepted & (a.delta != 0)).sum(),
        (roi & a.valid & ok & occ).sum(),
    ]
    return {
        "xyz": pts[accepted],
        "w": w[accepted],
        "X": vec[accepted],
        "P": pair.pose,
        "counts": counts,
    }


def views():
    for g, (baseline, rows) in enumerate(
        groups("local/bundle34.npz", "local/check35pose.npz", "local/check35align.npz")
    ):
        # Sample the most oblique archive separately. Include near and motion sweeps.
        if abs(baseline - B) > 1e-5:
            raise ValueError("incompatible rectification")
        for i, v in enumerate(rows):
            if g < 3 and (v["P"][2, 2] > 0.945 or i % 2):
                continue
            # Group cache has no timing/exposure metadata. Match normalized images only.
            yield g, i, Pair(i, -1, -1, -1, True, v["P"], v["img"], ((768, 632),) * 2)


def collect(folder):
    dest = Path(folder)
    dest.mkdir(exist_ok=False)
    centers = np.load("local/rig34.npz")["centers"]

    def write(row):
        k, i, f = row
        try:
            d = reconstruct(f, centers)
        except ValueError as e:
            print("excluded", k, i, e, flush=True)
            return
        with (dest / f"{k}-{i:03d}.npz").open("xb") as out:
            np.savez(out, **d)
        print(k, i, *d["counts"], flush=True)

    with ThreadPoolExecutor(4) as pool:
        list(pool.map(write, views()))


if __name__ == "__main__":
    cv2.setNumThreads(1)
    collect(sys.argv[1])
