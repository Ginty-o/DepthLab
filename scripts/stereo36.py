"""Offline bidirectional stereo in native rectified pixels, with a metric search envelope."""

from dataclasses import dataclass

import cv2
import numpy as np
from rays32 import B, F


@dataclass
class Match:
    # x,y are centered camera rays in focal pixels. h is local height in mm.
    x: np.ndarray
    y: np.ndarray
    h: np.ndarray
    q: np.ndarray
    margin: np.ndarray
    curve: np.ndarray
    narrow: np.ndarray
    contrast: np.ndarray
    delta: np.ndarray
    valid: np.ndarray
    eye: int
    num: np.ndarray
    distance: float
    principal: tuple

    def depth(self):
        return F * B * (self.distance - self.h) / self.num

    def points(self):
        z = self.depth()
        return np.stack([self.x * z / F + self.eye * B, self.y * z / F, z], -1)

    def other(self):
        return self.x + (2 * self.eye - 1) * self.num / (self.distance - self.h)


def grid(p, image, eye, principal, bounds):
    lo, hi = np.asarray(bounds, float)
    if not np.isfinite(p).all() or np.any(lo >= hi):
        raise ValueError("bad pose or extent")
    corners = np.where(np.array(list(np.ndindex(2, 2, 2))), hi, lo)
    a, b, z = (corners @ p[:, :3].T + p[:, 3]).T
    if z.min() <= 1:
        raise ValueError("behind camera")
    u = (a - eye * B) * F / z + principal[0]
    v = b * F / z + principal[1]
    i, j = np.maximum(0, np.floor([u.min(), v.min()]).astype(int) - 7)
    r, t = np.minimum(image.shape[::-1], np.ceil([u.max(), v.max()]).astype(int) + 8)
    if r - i < 15 or t - j < 15:
        raise ValueError("crop outside view")
    y, x = np.mgrid[j:t, i:r].astype("f")
    return x - principal[0], y - principal[1], np.s_[j:t, i:r]


def texture(img):
    # Mean-normalized log response suppresses sensitivity to local gain.
    a = np.log1p(img.astype("f"))
    mean = cv2.blur(a, (9, 9))
    c = np.sqrt(np.maximum(0, cv2.blur(a * a, (9, 9)) - mean * mean))
    out = np.clip((a - mean) / np.maximum(c, 0.105), -2.2, 2.2)
    return out, c


def refine(a, b, c):
    curve = 2 * b - a - c
    return np.clip(0.5 * (c - a) / np.maximum(curve, 1e-6), -0.5, 0.5), curve


def normal(h, w):
    # Weighted local plane h + gx*du + gy*dv, rejecting competing peaks.
    z = cv2.medianBlur(h, 5)
    good = w * (abs(z - h) < 0.32)

    def avg(a):
        return cv2.boxFilter(a, -1, (7, 7))

    def diff(a, vertical):
        u = np.ones(7, "f") / 7
        v = np.arange(-3, 4, dtype="f") / 28
        return cv2.sepFilter2D(a, -1, u if vertical else v, v if vertical else u)

    m = avg(good)
    center = avg(h * good) / np.maximum(m, 0.01)
    return [
        np.where(
            m > 0.32,
            np.clip(
                (diff(h * good, k) - center * diff(good, k)) / np.maximum(m, 0.01),
                -0.30,
                0.30,
            ),
            0,
        )
        for k in [False, True]
    ]


def orient(a, b, mx, my, num, distance, sign, h, quality, step):
    # Photometrically test a tilted local patch at three parallel offsets.
    # Tilt is mm per image pixel. Never use a bad match to propagate a plane.
    gx, gy = normal(h, (quality > 0.38).astype("f"))
    costs = [np.zeros_like(h) for _ in range(3)]
    for dx, dy in [
        (0, 0),
        (2, 0),
        (-2, 0),
        (0, 2),
        (0, -2),
        (2, 2),
        (-2, -2),
        (-2, 2),
        (2, -2),
    ]:
        left = np.roll(a, (-dy, -dx), (0, 1))
        base = np.roll(mx, (-dy, -dx), (0, 1))
        scale = np.roll(num, (-dy, -dx), (0, 1)) * sign
        dz = distance - h - gx * dx - gy * dy
        for k in range(3):
            r = cv2.remap(
                b, base + scale / (dz - (k - 1) * step), my + dy, cv2.INTER_LINEAR
            )
            costs[k] += np.minimum((left - r) ** 2, 2)
    off, curve = refine(*[-u for u in costs])
    active = (
        (gx * gx + gy * gy > 0.00035)
        & (quality > 0.38)
        & (curve > 0.24)
        & (costs[1] < 5)
        & (abs(off) < 0.5)
    )
    active[:3] = active[-3:] = False
    active[:, :3] = active[:, -3:] = False
    return np.where(active, off * step, 0)


def aggregate(h, score, valid):
    # Robust two-scale estimates, preserving isolated edges and missing support.
    def blur(a, s):
        return cv2.GaussianBlur(a, (0, 0), s)

    w = valid.astype("f") * np.clip((score - 0.3) / 0.4, 0.02, 1)

    def solve(w, s):
        mass = blur(w, s)
        mean = blur(w * h, s) / np.maximum(0.001, mass)
        scatter = np.sqrt(
            np.maximum(0, blur(w * h * h, s) / np.maximum(0.001, mass) - mean**2)
        )
        return mean, scatter, mass

    trend, _, _ = solve(w, 3)
    alt = w / (1 + ((h - trend) / 0.18) ** 2)
    mu, scatter, mass = solve(alt, 6)
    gate = np.clip((mass - 0.22) / 0.24, 0, 1) * np.clip((0.21 - scatter) / 0.06, 0, 1)
    gate *= np.clip((0.24 - abs(trend - mu)) / 0.17, 0, 1)
    # Bound the correction where a second surface or fine peak is plausible.
    gate *= np.clip((0.45 - abs(h - mu)) / 0.24, 0, 1)
    return h + gate * (mu - h)


def split_response(img, bounds):
    """Experimental two-tone support. Split on image intensity, never metric size."""
    response = cv2.GaussianBlur(img.astype("f"), (9, 9), 1.45)
    sample = np.clip(response, 0, 255).astype("u1")
    threshold, _ = cv2.threshold(
        sample[bounds], 0, 255, cv2.THRESH_BINARY | cv2.THRESH_OTSU
    )
    mask = (sample > threshold).astype("f")
    a = np.log1p(img.astype("f"))

    def local(field):
        v = cv2.blur(field * mask, (9, 9))
        return np.where(mask > 0, v, cv2.blur(field, (9, 9)) - v)

    mass = np.maximum(0.01, local(np.ones_like(a)))
    avg = local(a) / mass
    scatter = np.sqrt(np.maximum(0, local(a * a) / mass - avg * avg))
    return np.clip((a - avg) / np.maximum(scatter, 0.105), -2.2, 2.2), scatter, mask


def match(
    pair,
    eye,
    bounds,
    step=0.16,
    adaptive=True,
    tilted=True,
    regularize=False,
    split=False,
):
    if eye not in (0, 1) or not 0.035 <= step <= 0.5:
        raise ValueError("invalid stereo parameters")
    p = pair.pose
    img = pair.images[eye]
    x, y, crop = grid(p, img, eye, pair.principal[eye], bounds)
    n = p[:, 2].astype("f")
    distance = float(n @ p[:, 3] - n[0] * eye * B)
    num = (n[0] * x + n[1] * y + n[2] * F) * B
    if min(distance + bounds[0][2], num.min()) <= 0:
        raise ValueError("parallel or behind")
    cx, cy = pair.principal[1 - eye]
    mx = x + cx
    my = y + cy
    sign = 2 * eye - 1
    a, c = texture(img[crop])
    b, _ = texture(pair.images[1 - eye])
    if split:
        if adaptive:
            raise ValueError("choose one support strategy")
        other_image = pair.images[1 - eye]
        other_crop = grid(p, other_image, 1 - eye, pair.principal[1 - eye], bounds)[2]
        a, c, domain = [r[crop] for r in split_response(img, crop)]
        b, _, _ = split_response(other_image, other_crop)
    # Decrease support where large-scale intensity boundaries occur. Keep
    # a wide search window on poorly modulated regions.
    v = cv2.GaussianBlur(np.log1p(img[crop].astype("f")), (0, 0), 2.2)
    gy, gx = np.gradient(v)
    narrow = np.clip((np.hypot(gx, gy) - 0.012) * 10, 0, 0.82) * np.clip(
        (c - 0.10) * 5, 0, 1
    )
    if not adaptive:
        narrow *= 0
    levels = np.arange(-bounds[1][2], -bounds[0][2] + step * 0.5, step, dtype="f")
    if len(levels) < 6:
        raise ValueError("short search envelope")
    score = np.empty((len(levels), *x.shape), "f")
    aa = a * a
    for i, d in enumerate(levels):
        q = cv2.remap(b, mx + sign * num / (distance - d), my, cv2.INTER_LINEAR)
        cross = 2 * a * q
        energy = aa + q * q + 0.035
        dot, scale = cv2.blur(cross, (11, 11)), cv2.blur(energy, (11, 11))
        if split:
            # Select only samples on the same side of the observed transition.
            first, second = (
                cv2.blur(cross * domain, (11, 11)),
                cv2.blur(energy * domain, (11, 11)),
            )
            dot = np.where(domain, first, dot - first)
            scale = np.maximum(0.0001, np.where(domain, second, scale - second))
        wide = dot / scale
        if adaptive:
            small = cv2.blur(cross, (5, 5)) / cv2.blur(energy, (5, 5))
            wide += narrow * (small - wide)
        score[i] = wide
    peak = score.argmax(0)
    j = peak.clip(1, len(score) - 2)
    iy, ix = np.indices(x.shape)
    shift, curve = refine(*(score[j + k, iy, ix] for k in [-1, 0, 1]))
    h = levels[j] + step * shift
    q = score[j, iy, ix]
    for delta in range(-round(0.55 / step), round(0.55 / step) + 1):
        score[(j + delta).clip(0, len(score) - 1), iy, ix] = -1
    margin = q - score.max(0)
    del score
    delta = (
        orient(a, b, mx, my, num, distance, sign, h, q, step)
        if tilted
        else np.zeros_like(h)
    )
    h += delta
    other = mx + sign * num / (distance - h)
    valid = (
        (j == peak)
        & (q > 0.28)
        & (c > 0.075)
        & (img[crop] > 2)
        & (img[crop] < 248)
        & (other > 6)
        & (other < b.shape[1] - 7)
        & (my > 6)
        & (my < b.shape[0] - 7)
    )
    valid[:6] = valid[-6:] = False
    valid[:, :6] = valid[:, -6:] = False
    if regularize:
        h = aggregate(h, q, valid)
    return Match(
        x,
        y,
        h,
        q,
        margin,
        curve,
        narrow,
        c,
        delta,
        valid,
        eye,
        num,
        distance,
        pair.principal[eye],
    )
