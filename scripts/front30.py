"""Adaptive binocular matching and iterative sub-bin refinement."""

import sys
import time
from pathlib import Path

import cv2
import numpy as np
from cloud29 import display
from evidence30 import inputs, normalize, project, terms
from finish28 import blur
from patch28 import peak
from phase25 import mesh


def choose(scores, levels, adaptive=True):
    broad = blur(scores, 2.5)
    initial, _ = peak(broad, levels, 0.62, 0.20)
    if not adaptive:
        return initial
    # Narrow the spatial kernel where measured depth changes or close support
    # is more coherent. Optical edges alone cannot trigger relief.
    span = cv2.dilate(
        np.where(np.isfinite(initial), initial, -20), np.ones((7, 7), "u1")
    ) - cv2.erode(np.where(np.isfinite(initial), initial, 20), np.ones((7, 7), "u1"))
    small = blur(scores, 1.1)

    def best(s):
        return np.max(np.where(s[1] > 5, s[0] / np.maximum(1, s[1]), -1), 0)

    gain = best(small) - best(broad)
    mix = np.clip((span - 0.12) * 2, 0, 1) * np.clip((gain + 0.035) * 8, 0, 0.85)
    mix = cv2.GaussianBlur(mix, (5, 5), 1)
    broad += mix * (small - broad)
    return peak(broad, levels, 0.6, 0.2)[0]


def robust(z, rounds=3):
    good = np.isfinite(z)
    z = z.copy()
    for _ in range(rounds):
        pad = np.pad(z, 2, constant_values=np.nan)
        w = np.zeros_like(z)
        delta = np.zeros_like(z)
        for i, j in np.ndindex(5, 5):
            d = np.nan_to_num(pad[i : i + len(z), j : j + z.shape[1]] - z, nan=5)
            k = np.maximum(0, 1 - (d / 0.24) ** 2) ** 2
            delta += k * d
            w += k
        z += np.clip(delta / np.maximum(1, w), -0.04, 0.04)
        good &= w >= 4
    return np.where(good, z, np.nan)


def continuous(z, x, y, b, views, step):
    # Reproject at fractional-pixel positions around the current local estimate.
    # A common displacement across neighbours preserves surface slopes.
    good = np.isfinite(z)
    h = np.nan_to_num(z)
    sums = np.zeros((3, 2, *z.shape), "f")
    for f in views:
        pair = [normalize(a) for a in f["img"]]
        for j, s in enumerate([-step, 0, step]):
            l, r = terms(pair, project(f["P"], b, (x, y, h + s)))
            sums[j, 0] += l * good
            sums[j, 1] += r * good
    a, m, c = [s / np.maximum(w, 1) for s, w in blur(sums, 1.45)]
    curvature = 2 * m - a - c
    shift = 0.5 * step * (c - a) / np.maximum(0.001, curvature)
    accept = (m > 0.3) & (curvature > 0.015) & (sums[1, 1] > 4) & (abs(shift) < step)
    return np.where(accept, z + shift * 0.7, z), accept


def export(name, x, y, z):
    v = np.stack([x, y, z], -1) @ display[:3, :3].T + display[:3, 3]
    mesh(
        dict(zip("xyz", v.transpose(2, 0, 1))),
        np.isfinite(z),
        Path(name + ".ply"),
        label="D30 binocular mm",
    )
    with open(name + ".npz", "xb") as file:
        np.savez(file, z=z)
    print(name, "support", np.isfinite(z).mean(), flush=True)


if __name__ == "__main__":
    start = time.perf_counter()
    cv2.setNumThreads(1)
    old, new = (np.load("local/" + tag + "30.npz") for tag in ("old", "new"))
    scores = old["scores"] + float(sys.argv[2]) * new["scores"]
    y, x = np.mgrid[-36:36:0.1, -36:36:0.1].astype("f")
    prefix = sys.argv[1]
    z = robust(-choose(scores, old["levels"]))
    export(prefix, x, y, z)
    b, d = inputs()
    for step in [0.10, 0.055]:
        z, ok = continuous(z, x, y, b, d, step)
        print("continuous", step, ok.mean(), flush=True)
    export(prefix + "fine", x, y, robust(z, 2))
    print("seconds", time.perf_counter() - start)
