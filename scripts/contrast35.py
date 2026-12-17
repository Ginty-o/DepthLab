"""Offline paired ambient/lit evidence. Appearance categories are cues only."""

import sys
from dataclasses import replace

import cv2
import numpy as np
from gauge34 import estimate, render
from motion33 import align, flatten, support
from physical33 import frames, pair, rectified
from scan34 import load
from silhouette35 import gap, observations


def classify(step, ambient, active, occluded, glare):
    # Registered independent stereo observations take precedence over reflectance.
    labels = np.zeros_like(step, dtype="u1")
    labels[(step < 0.12) & ambient & active] = 1  # probable print
    labels[(step < 0.12) & ~ambient & active] = 2  # active-only contrast
    labels[(step >= 0.32) & ~occluded] = 3
    labels[glare] = 4
    return labels


def detect(dark, lit, z):
    def strength(a):
        a = cv2.GaussianBlur(a.astype("f"), (0, 0), 3.4)
        return np.hypot(*np.gradient(a)) / np.maximum(a, 3)

    ambient = strength(dark) > 0.035
    active = strength(lit - dark) > 0.035
    glare = cv2.dilate((lit >= 245).astype("u1"), np.ones((7, 7), "u1")) > 0
    kernel = np.ones((11, 11), "u1")
    lo = cv2.erode(np.nan_to_num(z, nan=1000), kernel)
    hi = cv2.dilate(np.nan_to_num(z, nan=-1000), kernel)
    missing = cv2.blur(np.isfinite(z).astype("f"), (11, 11)) < 0.6
    edge = classify(np.where(hi < lo, np.nan, hi - lo), ambient, active, missing, glare)
    edge[missing & ~glare] = 0
    return edge


def run(prior, plane, depth, dest):
    with np.load(prior) as d:
        idx = int(np.flatnonzero(d["idx"] == 92)[0])
        f = next(x for i, x in enumerate(load("hdr33m", d)) if i == idx)
    base = list(flatten(f.images, f.pose))
    p = np.load(plane)["plane"]
    # Apply the same exposure and pose to the ambient and active observations.
    data = frames("hdr33c")
    lit = next(rectified(data, [21]))
    s = support(lit)
    cv2.setRNGSeed(35)
    t, n, e = align(base, list(flatten(lit, s)))
    print("stationary support, median align", n, e)
    temp = pair(data, 21, 4000, lit, s @ t)
    views = render(
        [
            replace(temp, images=v)
            for v in rectified(data, [*range(4, 17), *range(18, 25)])
        ],
        p,
    )
    dark = views[:13].mean(0, dtype="f")
    lit = views[13:].mean(0, dtype="f")
    y, x = np.mgrid[-40:43:0.1, -28:58:0.1].astype("f")
    with np.load(depth) as d:
        z = cv2.remap(
            d["strict"],
            (x + 37.4) / 0.14,
            (y + 60.4) / 0.14,
            cv2.INTER_NEAREST,
            borderValue=float("nan"),
        )
    labels = np.stack([detect(a, b, z) for a, b in zip(dark, lit, strict=True)])
    print(
        "binocular same-label counts",
        np.bincount(labels[0][labels[0] == labels[1]], minlength=5),
    )
    for name, im in [("ambient", dark * 6), ("lit", lit), ("increment", lit - dark)]:
        edges = observations([im])[0]
        print(
            name,
            "width and height",
            *[gap(edges[:, 2 * j], edges[:, 2 * j + 1], p, j).round(4) for j in (0, 1)],
        )
        print(
            "profile",
            *[
                str([None if v is None else float(v[0]) for v in estimate(eye, p)])
                for eye in im
            ],
        )
    with open(dest, "xb") as f:
        np.savez(f, ambient=dark, lit=lit, labels=labels, z=z, p=p, pose=temp.pose)


if __name__ == "__main__":
    cv2.setNumThreads(1)
    run(*sys.argv[1:])
