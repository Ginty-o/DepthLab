"""Stereo round trips and virtual illumination visibility in the left camera frame."""

import cv2
import numpy as np
from rays32 import B, F


def sample(im, u, v):
    return cv2.remap(im, u, v, cv2.INTER_LINEAR, borderMode=cv2.BORDER_CONSTANT)


def roundtrip(src, dst):
    if src.eye == dst.eye:
        raise ValueError("expected opposite eye")
    u = src.other() - dst.x[0, 0]
    v = src.y - dst.y[0, 0]
    # Reject unsupported interpolation. Test both pixel and metric residuals.
    valid = sample(dst.valid.astype("f"), u, v) > 0.995
    return (
        valid,
        abs(sample(dst.other(), u, v) - src.x),
        abs(sample(dst.h, u, v) - src.h),
    )


def occluded(points, valid, origin, tolerance=0.58):
    # A nearest-depth test on observed rays. Empty bins supply no evidence.
    x, y, z = (points - np.array(origin, "f")).reshape(-1, 3).T
    if z.min() <= 1:
        raise ValueError("source behind samples")
    i = np.rint(F * x / z).astype(int)
    j = np.rint(F * y / z).astype(int)
    i -= i.min()
    j -= j.min()
    if i.max() > 4096 or j.max() > 4096:
        raise ValueError("bad projection bounds")
    buf = np.full((j.max() + 1, i.max() + 1), np.inf, "f")
    m = valid.ravel()
    np.minimum.at(buf, (j[m], i[m]), z[m])
    # Erode only the occlusion test around strong support, not output depth.
    near = cv2.erode(buf, np.ones((3, 3), "u1"))
    return ((z - near[j, i]) > tolerance).reshape(valid.shape)


def assess(src, dst, centers):
    ok, pixel, metric = roundtrip(src, dst)
    stereo = ok & src.valid & (pixel < 0.48) & (metric < 0.24) & (src.margin > 0.03)
    stable = stereo & (src.q > 0.65) & (src.margin > 0.115) & (metric < 0.12)
    xyz = src.points()
    occult = occluded(xyz, stable, [(1 - src.eye) * B, 0, 0])
    dark = np.mean([occluded(xyz, stable, c) for c in centers], axis=0, dtype="f")
    # Projector estimates are empirical. A possible shadow changes confidence only.
    qual = np.clip((src.q - 0.28) / 0.56, 0, 1) * np.clip(src.margin / 0.25, 0, 1)
    weight = qual / (1 + (metric / 0.14) ** 2 + (pixel / 0.35) ** 2) * (1 - 0.6 * dark)
    accepted = stereo & ~occult
    return accepted, weight, ok, pixel, metric, occult, dark
