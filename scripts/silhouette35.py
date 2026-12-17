"""Independent silhouette rays from D34's frame search regions. No size or CAD prior."""

import sys

import cv2
import numpy as np
from wide35 import origins

# axis, coordinate search (0.1 mm chart), polarity, usable tangent interval
SIDES = [
    (0, 28, 110, -1, 170, 660),
    (0, 740, 830, 1, 170, 660),
    (1, 40, 83, 1, 200, 620),
    (1, 714, 805, 1, 200, 670),
]
BASE = np.array([-28.0, -40.0])


def peak(a):
    i = np.arange(len(a))
    j = a.argmax(1).clip(1, a.shape[1] - 2)
    l, m, r = [a[i, j + k] for k in (-1, 0, 1)]
    return j + np.clip(0.5 * (r - l) / np.maximum(1e-7, 2 * m - l - r), -0.5, 0.5), m


def line(image, side):
    axis, start, end, sign, lo, hi = side
    roi = (image.T if axis else image)[lo:hi, start - 1 : end + 1]
    a = cv2.GaussianBlur(roi.astype("f"), (0, 0), 2.1, sigmaY=12)
    x, g = peak(sign * (a[:, 2:] - a[:, :-2]))
    t = (np.arange(lo, hi) - 415) * 0.1
    pos = (x + start) * 0.1 + BASE[axis]
    mask = (g > (0.38 if start == 40 else 1.25)) & (x > 2) & (x < end - start - 3)
    for tol in [1.2, 0.7, 0.45, 0.3, 0.25]:
        if mask.sum() < 0.42 * len(t) or np.ptp(t[mask]) < 26:
            return np.full(5, np.nan)
        s, c = np.polyfit(t[mask], pos[mask], 1)
        err = abs(pos - c - s * t)
        mask &= err < tol
    if mask.sum() < 0.4 * len(t) or abs(s) > 0.065:
        return np.full(5, np.nan)
    return [c, s, np.median(err[mask]), mask.mean(), np.median(g[mask])]


def rays(camera, edge, axis, plane):
    # Ray through each line's intersection with a transverse section. T is
    # the normal-axis displacement per mm behind the reference plane.
    x = edge[..., 0]
    s = edge[..., 1]
    t = BASE[1 - axis] + 41.5
    z = -plane[axis] * x - plane[1 - axis] * t - plane[2]
    ray = (x - camera[..., axis]) - s * (t - camera[..., 1 - axis])
    dz = (
        z
        - camera[..., 2]
        + plane[axis] * (x - camera[..., axis])
        + plane[1 - axis] * (t - camera[..., 1 - axis])
    )
    return -ray / dz


def robust(A, y):
    weights = np.ones(len(y))
    for _ in range(10):
        x = np.linalg.lstsq(A * weights[:, None], y * weights, rcond=None)[0]
        err = np.abs(y - A @ x)
        weights = np.sqrt(1 / np.maximum(1, err / 0.1))
    return x, np.percentile(err, [50, 90])


def intersect(k, x):
    ok = np.isfinite(k + x)
    k, x = k[ok], x[ok]
    if len(x) < 12 or np.ptp(k) < 0.12:
        return None
    return robust(np.stack([np.ones_like(k), k], 1), x)


def gap(a, b, p, j):
    s = 0.5 * (a[..., 1] + b[..., 1])
    scale = np.sqrt(1 + p[0] ** 2 + p[1] ** 2) / np.sqrt(
        1 + s * s + (s * p[j] + p[1 - j]) ** 2
    )
    return (b[..., 0] - a[..., 0]) * scale


def boundary(slopes, coordinates):
    """Return a qualified intersection only for a consistent pair of eye models."""
    pair = [intersect(slopes[:, j], coordinates[:, j]) for j in [0, 1]]
    joint = intersect(slopes, coordinates)
    if joint is None or any(r is None for r in pair):
        return None
    # Reject inconsistent depth, large tail error, or different intercepts even
    # when the union is well-conditioned. The residual is not absolute accuracy.
    if np.any(abs(pair[0][0] - pair[1][0]) > [0.10, 0.25]) or joint[1][1] > 0.15:
        return None
    return joint[0]


def observations(im):
    return np.array([[[line(v, side) for side in SIDES] for v in eye] for eye in im])


def run(cache, out):
    with np.load(cache) as c:
        im, cam, p = c["images"], origins(c["poses"]), c["p"]
    edges = observations(im)
    slopes = np.stack([rays(cam, edges[:, :, k], k // 2, p) for k in range(4)], axis=-1)
    qualified = np.full((4, 2), np.nan)
    for i in range(4):
        a = edges[:, :, i, 0]
        k = slopes[:, :, i]
        result = boundary(k, a)
        if result is not None:
            qualified[i] = result
        print("qualified boundary", i, result)
        print(
            "edge",
            i,
            "n",
            np.isfinite(a).sum(0),
            "range",
            np.nanpercentile(k, [0, 100]).round(3),
        )
        for u in [0, 1, slice(None)]:
            r = intersect(k[:, u], a[:, u])
            if r:
                print("intercept/depth and residual", r[0].round(4), r[1].round(4))
    for j in range(2):
        l, r = edges[:, :, 2 * j], edges[:, :, 2 * j + 1]
        for e in (0, 1):
            d = gap(l[:, e], r[:, e], p, j)
            print(
                "gap",
                j,
                e,
                np.isfinite(d).sum(),
                np.nanpercentile(d, [10, 50, 90]).round(4),
            )
    with open(out, "xb") as f:
        np.savez(f, edges=edges, k=slopes, p=p, cam=cam, boundaries=qualified)


if __name__ == "__main__":
    cv2.setNumThreads(1)
    run(*sys.argv[1:])
