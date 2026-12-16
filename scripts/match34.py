"""Multi-hypothesis stereo in a local metric chart. No interpolation across frames."""

import cv2
import numpy as np
from finish28 import blur
from hdr33 import prepare
from optics34 import optical_terms, trust
from patch28 import aggregate
from patch34 import project, select, visibility, zbuffer


def sweep(frames, chart, levels, seed, limit=16, rig=None):
    if seed.shape != chart.base.shape[1:]:
        raise ValueError("chart size")
    weights = select(chart, frames, seed, limit)
    accum = np.zeros((3, len(levels), *seed.shape), "f")
    optics = np.zeros_like(accum[:2]) if rig is not None else None
    trusted = 0
    for f, w in zip(frames, weights, strict=True):
        if not w.any():
            continue
        left, right = prepare(f)
        origin, axis = chart.camera(f.pose)
        anchor = origin + axis * np.nan_to_num(seed)
        maps = [
            zbuffer(u, v, np.where(np.isfinite(seed), anchor[2], np.nan), im.shape)
            for (u, v), im in zip(project(anchor, f.principal), f.images, strict=True)
        ]
        mask = trust(rig, f, chart, seed) if rig is not None else None
        active = mask is not None and mask.any()
        if active:
            trusted += np.count_nonzero(mask * w)
        for j, h in enumerate(levels):
            q = origin + axis * h
            coords = project(q, f.principal)
            l, a = cv2.split(cv2.remap(left, *coords[0], cv2.INTER_LINEAR))
            r, b = cv2.split(cv2.remap(right, *coords[1], cv2.INTER_LINEAR))
            conf = a * b * w * visibility(maps, coords, q[2])
            accum[0, j] += conf * 2 * l * r
            accum[1, j] += conf * (l * l + r * r + 0.08)
            accum[2, j] += conf
            if active:
                num, den = optical_terms(rig, mask, coords, q[2], l, r)
                optics[0, j] += conf * num
                optics[1, j] += conf * den
    return accum, optics, trusted


def candidates(score, levels, rank=None, recenter=False):
    # Keep three local maxima, suppress neighbours of already chosen peaks.
    if (
        len(levels) < 3
        or levels[1] <= levels[0]
        or not np.allclose(np.diff(levels), levels[1] - levels[0], atol=1e-5)
    ):
        raise ValueError("need uniform increasing sweep")
    top = score if rank is None else rank
    winners = np.full_like(top, -2)
    wins = (top[1:-1] >= top[:-2]) & (top[1:-1] > top[2:]) & (score[1:-1] > 0)
    winners[1:-1] = np.where(wins, top[1:-1], -2)
    y, x = np.indices(score.shape[1:])
    ids = np.arange(len(levels))[:, None, None]
    peaks = []
    for _ in range(3):
        j = winners.argmax(0).clip(1, len(levels) - 2)
        value = winners[j, y, x]
        # Optional sensitivity experiment. Recentring on a neighbouring raw
        # maximum improved synthetic ridge height but worsened real splits.
        center = j
        if recenter:
            around = np.stack([score[j + i, y, x] for i in (0, -1, 1)])
            center = (j + np.array([0, -1, 1])[around.argmax(0)]).clip(
                1, len(score) - 2
            )
        a, b, c = (score[center + i, y, x] for i in (-1, 0, 1))
        shift = (0.5 * (c - a) / np.maximum(0.0001, 2 * b - c - a)).clip(-0.5, 0.5)
        h = levels[center] + shift * (levels[1] - levels[0])
        peaks.append((np.where((value > -2) & (a > 0) & (c > 0), h, np.nan), value, b))
        winners[np.abs(ids - j) <= 2] = -2
    return np.array(peaks)


def resolve(
    scores, levels, sigma=1.7, minimum=1.1, penalty=0.45, extra=None, recenter=False
):
    s, energy, weight = blur(scores, sigma)
    stereo = s / np.maximum(energy, 0.1)
    score = stereo
    if extra is not None:
        a, b = blur(extra, sigma)
        # Pattern may rank stereo-supported alternatives, never add coverage by itself.
        score = (s + 0.28 * a) / np.maximum(energy + 0.28 * b, 0.1)
    valid = (weight >= minimum) & (stereo > 0.08)
    score = np.where(valid, score, -1)
    ranks = -aggregate(-score, penalty)
    peaks = candidates(score, levels, ranks, recenter)
    z, q, raw = peaks[0]
    margin = q - peaks[1, 1]
    good = (margin > 0.09) & (raw > 0.43) & (q > 0.17) & (q >= ranks.max(0) - 0.001)
    if extra is not None:
        y, x = np.indices(z.shape)
        j = (
            np.rint((np.nan_to_num(z) - levels[0]) / (levels[1] - levels[0]))
            .astype(int)
            .clip(0, len(levels) - 1)
        )
        good &= stereo[j, y, x] > 0.42
    return np.where(good, z, np.nan), peaks, margin
