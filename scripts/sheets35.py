"""Separate competing depth modes. Each capture group votes once for each mode."""

import sys

import cv2
import numpy as np
from cloud29 import display
from front30 import choose, robust
from learn35 import predict
from patch34 import Chart, write_mesh
from update30 import edge_fit


def confidence(data, model=None):
    q, m, _, _, e = data[:, 0, 1:].swapaxes(0, 1)
    score = (
        np.clip((q - 0.17) / 0.45, 0, 1)
        * np.clip((m + 0.04) / 0.2, 0, 1)
        * np.clip(e / 0.32, 0, 1)
    )
    if model is not None:
        score *= np.stack([predict(row[0], model) for row in data])
    return score


def consensus(h, w, seed):
    delta = np.nan_to_num(h - seed, nan=5.0)
    weight = np.maximum(0, 1 - (delta / 0.32) ** 2) ** 2 * w
    strength = weight.sum(0)
    offset = (weight * delta).sum(0) / np.maximum(0.001, strength)
    return seed + offset, strength, (weight > 0.08).sum(0)


def separate(h, w, initial):
    # Strongest other mode outside the primary band. No hypothesis can count
    # twice in one mode, even when both its local maxima are plausible.
    h = np.where(np.isfinite(h), h, np.nan)
    best = np.zeros_like(initial)
    second = np.full_like(initial, np.nan)
    for candidate in h:
        ctr, mass, n = consensus(h, w, candidate)
        swap = (mass > best) & (abs(ctr - initial) > 0.55) & (n >= 2)
        second[swap], best[swap] = ctr[swap], mass[swap]
    return second, best


def mesh(path, h):
    y, x = np.mgrid[-36:36:0.1, -36:36:0.1].astype("f")
    chart = Chart.create(display[:3, 3], -display[:3, 2], display[:3, 0], x, y)
    print(path, write_mesh(path, [(chart, h)]))


def integrate(prefix, samples, model, out):
    levels = np.arange(54, dtype="f") * 0.16 - 1.8
    total = None
    # Reserve group 9 costs. Registration and the world basis remain shared.
    for i in range(9):
        with np.load(prefix + str(i) + ".npz") as data:
            tmp = data["cost"] * (1 if i < 3 else 3 if i < 6 else 1.75)
        if total is None:
            total = tmp
        else:
            total += tmp
    initial = robust(choose(total, levels), 2)
    del total
    groups = np.load(samples, mmap_mode="r")
    top = groups[:9, 0, 0]
    w = confidence(groups[:9])
    for tag, weights in [
        ("plain", w),
        ("learned", confidence(groups[:9], np.load(model))),
    ]:
        h, mass, num = consensus(top, weights, initial)
        alt, other = separate(top, weights, initial)
        # Keep a competing mode in the archive. Do not average or export it.
        reliable = (num >= 2) & (mass > 0.48) & (mass > other * 1.15)
        refined = edge_fit(
            np.where(reliable, initial + 0.4 * (h - initial), initial), 3
        )
        measured = np.where(reliable, refined, np.nan)
        print(
            tag,
            "coverage, trusted, two modes, alternate stronger",
            np.isfinite(initial).mean(),
            reliable.mean(),
            np.isfinite(alt).mean(),
            (other > mass).mean(),
        )
        test = groups[9, 0]
        ok = (test[1] > 0.4) & (test[2] > 0.13)
        err = np.where(ok, abs(test[0] - measured), np.nan)
        print(
            "paired, <=.05, p50,p90",
            np.isfinite(err).mean(),
            (err < 0.05).mean(),
            np.nanpercentile(err, [50, 90]),
            flush=True,
        )
        with open(out + tag + ".npz", "xb") as f:
            np.savez(
                f,
                h=refined,
                initial=initial,
                measured=measured,
                second=alt,
                mass=mass,
                other=other,
                num=num,
            )
        if tag == "plain":
            mesh(out + tag + ".ply", refined)


if __name__ == "__main__":
    cv2.setNumThreads(1)
    integrate(*sys.argv[1:])
