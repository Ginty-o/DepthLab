"""Iterative backprojection from fractional SGBM point positions to a finer height patch."""

import cv2
import numpy as np
from fuse29 import views
from scipy.sparse import csr_matrix


def sampling(xy, shape):
    h, w = shape
    x, y = xy.T
    i, j = np.floor(x).astype(int), np.floor(y).astype(int)
    if np.any((i < 0) | (i >= w - 1) | (j < 0) | (j >= h - 1)):
        raise ValueError("point outside support")
    a, b = x - i, y - j
    k = i + j * w
    data = np.stack([(1 - a) * (1 - b), a * (1 - b), (1 - a) * b, a * b], 1).astype("f")
    ids = k[:, None] + [0, 1, w, w + 1]
    return csr_matrix(
        (data.ravel(), ids.ravel(), np.arange(len(i) + 1) * 4), shape=(len(x), w * h)
    )


def solve(seed, xy, z, sigma, steps=10):
    # A symmetric PSF followed by detector sampling. Freeze missing support and
    # downweight residuals at discontinuities where this model breaks down.
    H = sampling(xy, seed.shape)
    T = H.T.tocsr()

    def blur(a):
        return cv2.GaussianBlur(a, (0, 0), sigma, borderType=cv2.BORDER_CONSTANT)

    known = np.isfinite(seed)
    weight = blur(known.astype("f"))
    norm = H @ weight.ravel()
    base = np.nan_to_num(seed)
    x = base.copy()
    for _ in range(steps):
        error = z - H @ blur(x).ravel() / np.maximum(0.01, norm)
        w = (norm > 0.8) * np.maximum(0, 1 - (error / 0.32) ** 2) ** 2
        update = blur((T @ (w * error)).reshape(seed.shape))
        count = blur((T @ w).reshape(seed.shape))
        x += known * (0.68 * update / np.maximum(count, 0.7) - 0.12 * (x - base))
        x = base + np.clip(x - base, -0.14, 0.14)
    return np.where(known, x, np.nan)


def main():
    sets = [[], []]
    for _, i, c in views():
        xy = (c[:, :2] - [-6, -30]) * 20
        ok = ((xy >= 0) & (xy < 719)).all(1)
        sets[int(i // 12 % 3 == 2)].append(np.c_[xy[ok], c[ok, 2]].astype("f"))
    seeds = np.load("local/phase31_1.npz")
    maps = []
    for k, chunks in enumerate(sets):
        p = np.vstack(chunks)
        estimate = solve(seeds["ab"[k]], p[:, :2], p[:, 2], 2.4)
        maps.append(estimate)
    with open("local/back31.npz", "xb") as f:
        np.savez(f, a=maps[0], b=maps[1])
    for a, b in [(seeds["a"], seeds["b"]), maps]:
        delta = abs(a - b)
        print(
            "split, p50/90, >.5",
            np.isfinite(delta).mean(),
            np.nanpercentile(delta, [50, 90]),
            np.mean(delta[np.isfinite(delta)] > 0.5),
        )


if __name__ == "__main__":
    main()
