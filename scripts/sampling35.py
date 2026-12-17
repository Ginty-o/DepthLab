"""Phase-diverse depth experiment. Explicit Gaussian optics and finite pixel aperture."""

import sys

import cv2
import numpy as np
from scipy.special import ndtr
from sheets35 import confidence, mesh


def spread(frames, edges):
    """Apparent edge spread includes pose and material effects. It bounds optical blur."""
    for k in (0, 1, 3):
        ans = []
        for a, edge in zip(
            frames.reshape(-1, 830, 860), edges.reshape(-1, 4, 5)[:, k], strict=True
        ):
            if not np.isfinite(edge[0]) or edge[4] < 3:
                continue
            t = np.arange(210, 620)
            x = (edge[0] + [28, 28, 40, 40][k]) * 10 + edge[1] * (t - 415)
            idx = np.rint(x[:, None] + np.arange(-15, 16)).astype(int)
            stripe = (a if k != 3 else a.T)[t[:, None], idx]
            b = stripe.mean(0)
            contrast = b[-3:].mean() - b[:3].mean()
            if abs(contrast) < 5:
                continue
            v = (b - b[:3].mean()) / contrast
            sig = np.arange(0.08, 0.65, 0.01)
            err = np.mean(
                (ndtr(np.arange(-15, 16) * 0.1 / sig[:, None]) - v) ** 2, axis=1
            )
            if err.min() < 0.007:
                ans.append(sig[err.argmin()])
        if len(ans) < 10:
            raise ValueError("insufficient clean edges")
        print("apparent spread mm", k, len(ans), np.percentile(ans, [10, 50, 90]))


def kernel(sigma, pitch=0.10, width=0.20):
    if min(sigma, pitch, width) <= 0:
        raise ValueError("positive optical dimensions required")
    radius = int(np.ceil((sigma * 3 + width * 0.5) / pitch))
    u = np.arange(-radius, radius + 1) * pitch
    y = ndtr((u + width * 0.5) / sigma) - ndtr((u - width * 0.5) / sigma)
    return (y / y.sum()).astype("f")


def blur(z, k):
    return cv2.sepFilter2D(z, -1, k, k, borderType=cv2.BORDER_CONSTANT)


def phases(z, w):
    # An intentionally decimated experiment on registered depth samples:
    # take one of four interleaved 0.20 mm grids from each disjoint group.
    if z.shape != w.shape or z.ndim != 3 or len(z) < 4:
        raise ValueError("need four phases")
    weights = np.zeros_like(z)
    for i in range(len(z)):
        s = (i, slice(i // 2 % 2, None, 2), slice(i % 2, None, 2))
        weights[s] = np.where(np.isfinite(z[s]), w[s], 0)
    return weights


def recover(seed, z, w, sigma, iterations=6):
    k = kernel(sigma)
    known = np.isfinite(seed)
    norm = blur(known.astype("f"), k)
    # Linear blur is only appropriate on a locally continuous sheet.
    win = np.ones((9, 9), "u1")
    span = cv2.dilate(np.nan_to_num(seed, nan=-1000.0), win) - cv2.erode(
        np.nan_to_num(seed, nan=1000.0), win
    )
    eligible = (span < 0.46) & (norm > 0.93) & known
    inv = 1 / np.maximum(norm, 0.001)
    obs = phases(z, w) * eligible
    data = np.nan_to_num(z)
    x0 = np.nan_to_num(seed)
    x = x0.copy()
    for i in range(iterations):
        r = data - blur(x, k) * inv
        a = obs * np.maximum(0, 1 - (r / 0.30) ** 2) ** 2
        correction = blur((r * a).sum(0) * inv, k)
        strength = blur(a.sum(0) * inv, k)
        x += eligible * (
            0.7 * correction / np.maximum(0.55, strength) - 0.14 * (x - x0)
        )
        x = x0 + np.clip(x - x0, -0.075, 0.075)
    return np.where(known, x, np.nan)


def simulated(sigma=0.18):
    rng = np.random.default_rng(83)
    y, x = np.indices((140, 160), dtype="f") * 0.10
    truth = 0.08 * np.sin(2 * np.pi * x / 1.45) + 0.12 * np.cos(2 * np.pi * y / 2.3)
    blurred = blur(truth, kernel(sigma))
    z = (blurred + rng.normal(0, 0.018, (12, *y.shape))).astype("f")
    w = phases(z, np.ones_like(z))
    seed = (w * z).sum(0) / w.sum(0)
    new = recover(seed, z, w, 0.18)
    sel = np.s_[12:-12, 12:-12]
    return np.array([np.percentile(abs(v - truth)[sel], [50, 95]) for v in [seed, new]])


def run(samples, layer, views, lines, dest):
    spread(np.load(views)["images"], np.load(lines)["edges"])
    for sigma in [0.14, 0.18, 0.26]:
        print("synthetic p50/95", sigma, simulated(sigma))
    g = np.load(samples, mmap_mode="r")
    h = np.load(layer)["h"]
    c = confidence(g)
    out = {}
    for sigma in [0.18, 0.26]:
        r = recover(h, g[:9, 0, 0], c[:9], sigma)
        mask = (abs(h - r) > 1e-6) & (c[9] > 0.5) & np.isfinite(g[9, 0, 0])
        print(
            "sigma, changed with held depth, displacement p50/95",
            sigma,
            mask.sum(),
            np.percentile(abs(r - h)[mask], [50, 95]),
        )
        for a in [h, r]:
            print(
                "held p50/90, within 50um",
                np.percentile(abs(a - g[9, 0, 0])[mask], [50, 90]),
                np.mean(abs(a - g[9, 0, 0])[mask] < 0.05),
            )
        out[str(sigma)] = r
    with open(dest + ".npz", "xb") as f:
        np.savez(f, **out)
    mesh(dest + ".ply", out["0.18"])


if __name__ == "__main__":
    cv2.setNumThreads(1)
    run(*sys.argv[1:])
