"""Diagnostic dimension check for the D33 moving PCB. No CAD or caliper input."""

import sys

import cv2
import numpy as np
from patch34 import project
from scan34 import load


def fit_frame(x, y, h):
    # Boxes selected on the measured relief, away from silkscreen and cutouts.
    strips = (((abs(x + 18) < 1.4) | (abs(x - 47) < 1.4)) & (abs(y) < 28)) | (
        (abs(y - 34) < 1.4) & (abs(x - 14) < 28)
    )
    use = strips & np.isfinite(h)
    A = np.stack([x, y, x * 0 + 1], 2)
    if use.sum() < 500:
        raise ValueError("insufficient frame support")
    for tol in [0.5, 0.25, 0.14, 0.12]:
        p = np.linalg.lstsq(A[use], h[use], rcond=None)[0]
        use &= abs(h - A @ p) < tol
    print(
        "frame plane",
        p,
        "supported",
        use.sum(),
        "residual p50/p95",
        np.percentile(abs(h - A @ p)[use], [50, 95]),
    )
    return p


def render(data, p):
    y, x = np.mgrid[-40:43:0.1, -28:58:0.1].astype("f")
    h = p[0] * x + p[1] * y + p[2]
    images = []
    for f in data:
        q = np.stack([a * x + b * y - c * h + d for a, b, c, d in f.pose])
        views = project(q, f.principal)
        maps = [
            cv2.remap(im, *uv, cv2.INTER_LINEAR)
            for im, uv in zip(f.images, views, strict=True)
        ]
        images.append(np.stack(maps))
    return np.array(images)


def profile(im, start, stop, sign, lo, hi, min_strength=1.5):
    rows = np.arange(lo, hi)
    a = cv2.GaussianBlur(im.astype("f"), (0, 0), 2.2)
    grad = sign * (a[rows, start + 1 : stop + 1] - a[rows, start - 1 : stop - 1])
    j = grad.argmax(1).clip(1, grad.shape[1] - 2)
    left, peak, right = [grad[np.arange(len(j)), j + k] for k in (-1, 0, 1)]
    pos = start + j + 0.5 * (right - left) / np.maximum(1e-6, 2 * peak - left - right)
    mask = peak > min_strength
    for tol in [16, 9, 5, 3]:
        if mask.sum() < 100:
            return None
        fit = np.polyfit(rows[mask], pos[mask], 1)
        mask &= abs(pos - np.polyval(fit, rows)) < tol
    return fit, mask.sum()


def estimate(im, p):
    # The support above the horizontal rim is darker than the rim.
    a = profile(im, 28, 110, -1, 170, 660)
    b = profile(im, 740, 830, 1, 170, 660)
    c = profile(im.T, 40, 83, 1, 200, 620, 0.45)
    d = profile(im.T, 714, 805, 1, 200, 670)
    result = []
    for j, (l, r) in enumerate([(a, b), (c, d)]):
        if l is None or r is None:
            result.append(None)
            continue
        t = 0.5 * (l[0][0] + r[0][0])
        gap = 0.1 * np.polyval(r[0] - l[0], 415)
        u = np.array([1.0, 0.0, p[j]])
        v = np.array([t, 1.0, t * p[j] + p[1 - j]])
        result.append(
            [
                round(gap * np.linalg.norm(np.cross(u, v)) / np.linalg.norm(v), 3),
                l[1],
                r[1],
                round(float(abs(l[0][0] - r[0][0])), 4),
            ]
        )
    return result


def main(scan, poses, dense, path):
    with np.load(dense) as r:
        p = fit_frame(r["x"], r["y"], r["full"])
    with np.load(poses) as f:
        images = render(load(scan, f), p)
    print("per eye")
    for i in (0, 1):
        for a in [images[::2, i], images[1::2, i], images[:, i]]:
            print(i, estimate(a.mean(0, dtype="f"), p))
    with open(path, "xb") as f:
        np.savez(f, mean=images.mean(0, dtype="f"), plane=p)


if __name__ == "__main__":
    cv2.setNumThreads(1)
    main(*sys.argv[1:])
