"""Synthetic calibrated stereo crops lit with D32 angular pattern maps."""

import cv2
import numpy as np
from hdr33 import Pair
from match32 import predict
from pattern32 import candidates, fit, plane, solve
from rays32 import B, F


def optics():
    a, b, c = map(plane, "abc")
    centers = fit(a, c, candidates(a, c))
    return a["p"], centers, solve([a, c, b], centers)


def surface(x, y):
    # Top faces, widths in mm. Ray test includes self-occlusion at steps.
    return (
        ((abs(x + 13) < 3.5) & (abs(y) < 4))
        | ((abs(x - 13) < 3.5) & (abs(y) < 4))
        | ((abs(x) < 1) & (abs(y) < 6))
    )


def scene(
    rig,
    k,
    raw,
    seed=0,
    distance=315,
    moving=True,
    glare=True,
    pattern_strength=1.0,
    fixed_pulse=False,
):
    rng = np.random.default_rng(seed * 100 + k)
    # Same pose at a given index across acquisition strategies.
    t = 2 * np.pi * k / 12
    angle = 0.042 * np.cos(t) if moving else 0
    R = cv2.Rodrigues(np.array([0.0, angle, 0.0]))[0]
    shift = np.array([B * 0.5, 0.0, distance])
    if moving:
        shift += np.array([2.1 * np.sin(t), 1.3 * np.cos(t), 1.8 * np.cos(2 * t)])
    pose = np.column_stack((R, shift)).astype("f")
    principal = tuple((160 - round((0.5 - j) * F * B / distance), 84) for j in range(2))
    images = []
    for j, (cx, cy) in enumerate(principal):
        v, u = np.mgrid[:168, :320].astype("f")
        rays = np.stack([(u - cx) / F, (v - cy) / F, np.ones_like(u)], -1)
        origin = ([B * j, 0, 0] - shift) @ R
        direction = rays @ R

        def hit(height, origin=origin, direction=direction):
            z = (-height - origin[2]) / direction[:, :, 2]
            x = origin[0] + z * direction[:, :, 0]
            y = origin[1] + z * direction[:, :, 1]
            return x, y, z

        top = hit(1.35)
        mask = surface(*top[:2])
        x, y, z = [
            np.where(mask, a, b).astype("f") for a, b in zip(top, hit(0), strict=True)
        ]
        # Project each eye's own intersection through the same virtual projectors.
        dots = predict(*rig, u - cx + 768 + F * B * j / z, v - cy + 632, F * B / z)
        albedo = np.where(x < -7, 0.085, np.where(x > 7, 7.5, 1.0))
        # Printed ink has no height. Glare shifts with viewpoint and eye.
        albedo[(abs(x - 4) < 0.85) & (abs(y) < 6)] *= 0.15
        spec = 0.0
        if glare:
            spec = 220 * np.exp(
                -((x - 11 - 1.2 * np.sin(t) - j * 2) ** 2 + (y + 2) ** 2) / 5.0
            )
        # E145 measured a nearly invariant additive projector response.
        # Retain E144's proportional hypothesis for reproduction only.
        signal = (1 if fixed_pulse else raw / 2000) * (
            pattern_strength
            * np.maximum(0.12, 1 + 0.46 * dots)
            * albedo
            * 50
            * (315 / z) ** 2
            + spec
        )
        if fixed_pulse:
            signal += (raw / 2000) * 2.7 * np.minimum(albedo, 2)
        # Angular maps already include the measured spot response.
        signal = cv2.GaussianBlur(signal, (5, 5), 0.45)
        im = 1 + signal + rng.standard_normal(z.shape) * np.sqrt(0.45 + 0.12 * signal)
        images.append(np.clip(np.rint(im), 0, 255).astype("u1"))
    return Pair(k, k * 250, raw, 400, True, pose, tuple(images), principal)
