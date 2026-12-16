"""D33 offline pose-compensated fusion of exposure-weighted binocular costs."""

from dataclasses import dataclass

import cv2
import numpy as np
from rays32 import B, F


@dataclass(frozen=True)
class Pair:
    frame: int
    tick: int
    raw: int
    gain: int
    valid: bool
    pose: np.ndarray
    images: tuple
    principal: tuple


def normalize(im, raw):
    # Linearized contrast in sensor units. Scale noise before standardization.
    x = im.astype("f")
    scale = 2000 / raw
    rad = (x - 1) * scale
    mean = lambda a: cv2.blur(a, (9, 9))
    mu = mean(rad)
    var = np.maximum(0, mean(rad * rad) - mu * mu)
    noise = (0.45 + 0.12 * mean(x)) * scale**2
    snr = np.maximum(0, 1 - noise / np.maximum(noise, var))
    valid = (x < 248) & (x > 1)
    support = mean(valid.astype("f"))
    weight = (
        valid * snr * np.clip((support - 0.5) * 2, 0, 1) * np.clip((252 - x) / 32, 0, 1)
    )
    return cv2.merge([np.clip((rad - mu) / np.sqrt(var + noise), -2.5, 2.5), weight])


def recommend(images, current, flow_px=0, changes_verified=False):
    # Offline burst planner. Does not authorize applying any setting.
    if not changes_verified or not np.isfinite(flow_px) or flow_px < 0:
        return [current] * 4
    if flow_px > 1.5:
        return [650] * 4
    hot = max(float((im >= 248).mean()) for im in images) > 0.03
    dark = max(float((im <= 8).mean()) for im in images) > 0.07
    if hot and dark:
        return [650, 2000, 4000, 2000]
    if hot:
        return [650, 2000, 650, 2000]
    if dark:
        return [4000, 2000, 4000, 2000]
    return [2000] * 4


def prepare(f):
    if f.raw not in (650, 2000, 4000) or not f.valid or f.gain != 400:
        raise ValueError("uncertain exposure")
    if any(a.ndim != 2 or a.dtype != np.uint8 or min(a.shape) < 9 for a in f.images):
        raise ValueError("expected 8-bit mono images")
    if (
        len(f.images) != 2
        or len(f.principal) != 2
        or f.images[0].shape != f.images[1].shape
    ):
        raise ValueError("need equal stereo crops")
    if f.pose.shape != (3, 4) or not np.isfinite(f.pose).all():
        raise ValueError("bad pose")
    return [normalize(i, f.raw) for i in f.images]


def fuse(pairs, x, y, depths, sigma=1.7):
    # Replay in the common target frame. No across-time intensity comparisons.
    if x.ndim != 2 or x.shape != y.shape or not np.isfinite(x + y).all():
        raise ValueError("bad world grid")
    x, y = x.astype("f"), y.astype("f")
    depths = np.asarray(depths, dtype="f")
    if (
        len(depths) < 3
        or not np.allclose(np.diff(depths), depths[1] - depths[0], atol=1e-5)
        or depths[1] <= depths[0]
    ):
        raise ValueError("need increasing uniform hypotheses")
    accum = np.zeros((3, len(depths), *x.shape), "f")
    seen = set()
    ticks = set()
    for f in pairs:
        if not f.valid:
            continue
        if f.frame in seen or f.tick in ticks:
            raise ValueError("duplicate pair")
        seen.add(f.frame)
        ticks.add(f.tick)
        left, right = prepare(f)
        (lx, ly), (rx, ry) = f.principal
        p = f.pose
        s, t, w = [a * x + b * y + d for a, b, c, d in p]
        for i, z in enumerate(depths):
            depth = w + p[2, 2] * z
            k = F / np.maximum(depth, 1)
            u = (s + p[0, 2] * z) * k
            v = (t + p[1, 2] * z) * k
            l, a = cv2.split(cv2.remap(left, u + lx, v + ly, cv2.INTER_LINEAR))
            r, b = cv2.split(
                cv2.remap(right, u - float(B) * k + rx, v + ry, cv2.INTER_LINEAR)
            )
            weight = a * b * (depth > 1)
            accum[0, i] += weight * 2 * l * r
            accum[1, i] += weight * (l * l + r * r + 0.08)
            accum[2, i] += weight
    if sigma is not None:
        return resolve(accum, depths, sigma)
    broad = resolve(accum, depths, 1.7)
    narrow = resolve(accum, depths, 0.62)
    # Detect transitions in measured depth only. Dark ink alone cannot create an edge.
    z = broad[0]
    kern = np.ones((5, 5), "u1")
    span = cv2.dilate(np.where(np.isfinite(z), z, -1e3), kern) - cv2.erode(
        np.where(np.isfinite(z), z, 1e3), kern
    )
    choose = (span > 0.35) & np.isfinite(narrow[0]) & (narrow[1] >= broad[1] - 0.12)
    return tuple(np.where(choose, l, h) for l, h in zip(narrow, broad, strict=True))


def resolve(accum, depths, sigma):
    def blur(volume):
        return np.stack([cv2.GaussianBlur(row, (0, 0), sigma) for row in volume])

    cross, energy, wt = map(blur, accum)
    scores = np.where(wt >= 1.25, cross / np.maximum(energy, 0.25), -1)
    peak = scores.argmax(0)
    j = peak.clip(1, len(depths) - 2)
    yy, xx = np.indices(j.shape)
    a, b, c = [scores[j + q, yy, xx] for q in (-1, 0, 1)]
    offset = np.clip(0.5 * (c - a) / np.maximum(2 * b - a - c, 0.0001), -0.5, 0.5)
    z = depths[j] + offset * (depths[1] - depths[0])
    ok = (j == peak) & (b > 0.50) & (a > 0) & (c > 0) & (wt[j, yy, xx] > 1.5)
    return np.where(ok, z, np.nan), b, wt[j, yy, xx]
