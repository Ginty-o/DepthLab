"""Metric active stereo ray casting. Independent scene truth with side and shadow hits."""

from dataclasses import dataclass

import cv2
import numpy as np
from hdr33 import Pair
from rays32 import B, F

CENTERS = np.array([[32.26, -4.46, 6.80], [32.16, 4.43, 6.68]], "f")
BOUNDS = ((-17.0, -8.0, -5.8), (17.0, 8.0, 1.4))


@dataclass
class Scene:
    pair: Pair
    truth: np.ndarray
    side: np.ndarray
    shadow: np.ndarray
    glare: np.ndarray
    hidden: np.ndarray
    ink: np.ndarray


def box(origin, direction, lo, hi):
    safe = np.where(abs(direction) > 1e-8, direction, 1e-8)
    a, b = (np.array(v, "f") - origin for v in (lo, hi))
    a, b = a / safe, b / safe
    enter = np.minimum(a, b)
    near = enter.max(-1)
    far = np.maximum(a, b).min(-1)
    return np.where((near <= far) & (near > 0), near, np.inf), enter.argmax(-1)


def visibility(q, origin, boxes):
    return np.logical_or.reduce(
        [box(origin, q - origin, *bounds)[0] < 0.99997 for bounds in boxes]
    )


def render(seed, distance=None, angle=None, pattern=True):
    rng = np.random.default_rng(seed)
    distance = distance or rng.uniform(205, 360)
    if angle is None:
        angle = rng.uniform(-0.34, 0.34)
    R = cv2.Rodrigues(
        np.array([rng.uniform(-0.16, 0.16), angle, rng.uniform(-0.05, 0.05)])
    )[0].astype("f")
    t = np.array([B / 2 + rng.uniform(-3, 3), rng.uniform(-2, 2), distance], "f")
    shift = rng.uniform(-0.7, 0.7)
    boxes = [
        ([-15, -5, -rng.uniform(1.1, 3.6)], [-8, 5, 0.01]),
        ([-1.1 + shift, -6, -rng.uniform(0.9, 2.4)], [1.1 + shift, 6, 0.01]),
        ([8, -5, -rng.uniform(2.0, 4.6)], [15, 5, 0.01]),
        ([-6, -4, -rng.uniform(0.16, 0.68)], [-4.5, 1, 0.01]),
    ]
    principal = tuple((168 - round((0.5 - j) * F * B / distance), 94) for j in [0, 1])
    texture = []
    for _ in CENTERS:
        s = cv2.GaussianBlur(
            rng.standard_normal((720, 960)).astype("f"), (0, 0), rng.uniform(0.75, 1.6)
        )
        texture.append(s / s.std())
    origins = [(c - t) @ R for c in np.array([[0, 0, 0], [B, 0, 0]], "f")]
    imgs = []
    exposure = (650, 2000, 4000)[seed % 3]
    for j, (cx, cy) in enumerate(principal):
        v, u = np.mgrid[:188, :336].astype("f")
        origin = origins[j]
        direction = np.stack([(u - cx) / F, (v - cy) / F, np.ones_like(u)], -1) @ R
        z = -origin[2] / direction[:, :, 2]
        side = np.zeros(z.shape, bool)
        for limits in boxes:
            hit, axis = box(origin, direction, *limits)
            side = np.where(hit < z, axis != 2, side)
            z = np.minimum(z, hit)
        q = origin + direction * z[..., None]
        xyz = q @ R.T + t
        illumination = np.zeros_like(z)
        shadow = np.zeros_like(z)
        for center, layer in zip(CENTERS, texture, strict=True):
            x, y, d = np.moveaxis(xyz - center, -1, 0)
            tex = cv2.remap(layer, x * F / d + 480, y * F / d + 360, cv2.INTER_LINEAR)
            blocked = visibility(q, (center - t) @ R, boxes)
            shadow += blocked * 0.5
            illumination += (~blocked) * np.maximum(0.06, 1 + 0.63 * tex) * 0.5
        x, y, qz = np.moveaxis(q, -1, 0)
        ink = (abs(x - 4) < 0.82) & (abs(y) < 6)
        albedo = (
            np.where(x < -7, 0.13, 1.0)
            * np.where(ink, 0.15, 1)
            * np.where(side, 0.40, 1)
        )
        glint = 510 * np.exp(
            -((x - 11.7 + j * 1.2 - 5 * angle) ** 2 + (y + 1) ** 2) / 5
        )
        active = illumination * albedo * 48 * (280 / z) ** 2 + glint if pattern else 0
        signal = 1 + 2.7 * exposure / 2000 * albedo + active
        signal = cv2.GaussianBlur(signal, (5, 5), 0.68)
        im = signal + rng.normal(size=z.shape) * np.sqrt(0.55 + 0.12 * signal)
        imgs.append(np.clip(np.rint(im), 0, 255).astype("u1"))
        if j == 0:
            truth = (
                -qz,
                side,
                shadow,
                signal >= 248,
                visibility(q, origins[1], boxes),
                ink,
            )
    f = Pair(
        seed,
        seed * 250,
        exposure,
        400,
        True,
        np.column_stack([R, t]),
        tuple(imgs),
        principal,
    )
    return Scene(f, *truth)
