"""Stereo likelihood features before learned scoring. Store two disjoint peaks per group."""

import sys

import cv2
import numpy as np
from finish28 import blur


def peaks(score, energy, levels):
    # Height axis first. Suppress adjacent samples of the winning peak.
    if len(levels) < 6 or len(levels) != score.shape[0] or score.shape != energy.shape:
        raise ValueError("inconsistent sweep")
    winners = np.full_like(score, -2.0)
    a, b, c = score[:-2], score[1:-1], score[2:]
    winners[1:-1] = np.where((b >= a) & (b > c) & (a > 0) & (c > 0), b, -2)
    index = np.arange(len(levels)).reshape((-1,) + (1,) * (score.ndim - 1))
    samples = []
    for _ in range(3):
        k = winners.argmax(0).clip(1, len(levels) - 2)

        def take(v, offset=0, k=k):
            return np.take_along_axis(v, k[None] + offset, axis=0)[0]

        a, b, c = [take(score, i) for i in (-1, 0, 1)]
        curve = 2 * b - a - c
        sub = np.clip(0.5 * (c - a) / np.maximum(curve, 1e-6), -0.5, 0.5)
        h = levels[k] + sub * (levels[1] - levels[0])
        q = take(winners)
        samples.append((h, q, curve, abs(sub), take(energy)))
        winners[abs(index - k) <= 2] = -2
    out = []
    for i in [0, 1]:
        h, q, curve, sub, ene = samples[i]
        other = np.maximum(0, samples[1 - i][1])
        out.append(
            np.stack([np.where(q > 0, h, np.nan), q, q - other, curve, sub, ene])
        )
    return np.array(out, dtype="f")


def collect(prefix, out):
    ans = []
    levels = np.arange(54, dtype="f") * 0.16 - 1.8
    for k in range(10):
        with np.load(prefix + str(k) + ".npz") as f:
            num, den = blur(f["cost"], 1.55)
            den /= float(f["n"])
            num /= float(f["n"])
        p = peaks(np.where(den > 0.065, num / np.maximum(0.001, den), -1), den, levels)
        print(
            k,
            "finite and q margin curve sub energy",
            np.isfinite(p[0, 0]).mean(),
            np.median(p[0, 1:].reshape(5, -1), axis=1),
            flush=True,
        )
        ans.append(p)
    with open(out, "xb") as f:
        np.save(f, np.array(ans))


if __name__ == "__main__":
    cv2.setNumThreads(1)
    collect(*sys.argv[1:])
