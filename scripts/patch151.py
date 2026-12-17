"""Offline fusion for registered frontal surface samples in a 72 mm square."""

import sys
import warnings
from pathlib import Path

import cv2
import numpy as np
from phase25 import mesh

PITCH = 0.15
SIDE = 480


def project(v, strict):
    """Collapse all observations in one view to at most one vote per patch cell."""
    if v.ndim != 2 or v.shape[1] != 3 or not np.isfinite(v).all():
        raise ValueError("invalid sample cloud")
    uv = np.floor((v[:, :2] + 36) / PITCH).astype("i")
    ok = ((uv >= 0) & (uv < SIDE)).all(1) & (v[:, 2] > -7) & (v[:, 2] < 2)
    i, j = uv[ok].T
    z = v[ok, 2]
    size, sigma, limit, spread = (
        (5, 0.9, 0.082, 0.32) if strict else (3, 0.82, 0.035, 0.8)
    )

    def blur(w):
        a = (
            np.bincount(i + SIDE * j, weights=w, minlength=SIDE * SIDE)
            .reshape(SIDE, SIDE)
            .astype("f")
        )
        return cv2.GaussianBlur(a, (size, size), sigma, borderType=cv2.BORDER_CONSTANT)

    count = blur(None)
    zbar = blur(z) / np.maximum(count, 0.0001)
    variance = blur(z * z) / np.maximum(count, 0.0001) - zbar * zbar
    return np.where((count > limit) & (variance < spread**2), zbar, np.nan)


def combine(a):
    with warnings.catch_warnings():
        warnings.filterwarnings("ignore", "All-NaN slice encountered")
        z = np.nanmedian(a, 0)
    for cut in [0.5, 0.32]:
        delta = a - z
        weight = np.where(np.abs(delta) < cut, (1 - (delta / cut) ** 2) ** 2, 0)
        z = z + (weight * np.nan_to_num(delta)).sum(0) / np.maximum(
            weight.sum(0), 0.0001
        )
    live = np.isfinite(a).sum(0)
    support = (abs(a - z) < 0.27).sum(0)
    ok = (support >= 4) & (support >= 0.50 * live)
    return np.where(ok, z, np.nan)


def mode(z):
    # one depth per view per cell. Prefer a well-supported surface to a mixed median.
    valid = np.isfinite(z)
    height, width = valid.shape[1:]
    flat = height * width
    j, i = np.nonzero(valid.reshape(-1, flat))
    iz = np.floor((z.reshape(-1, flat)[j, i] + 7) * 8).astype(int).clip(0, 71)
    hist = np.bincount(72 * i + iz, minlength=72 * flat).reshape(-1, 72).astype("f")
    sm = cv2.GaussianBlur(hist, (9, 1), 1.3, borderType=cv2.BORDER_CONSTANT)
    start = (np.argmax(sm, axis=1).reshape(height, width) + 0.5) / 8 - 7
    result = start.astype("f")
    for cut in [0.48, 0.34, 0.28]:
        delta = z - result
        weight = np.where(abs(delta) < cut, (1 - (delta / cut) ** 2) ** 2, 0)
        result += (weight * np.nan_to_num(delta)).sum(0) / np.maximum(
            weight.sum(0), 0.001
        )
    support = (abs(z - result) < 0.26).sum(0)
    count = valid.sum(0)
    return np.where((support >= 4) & (support >= 0.20 * count), result, np.nan)


def fusion(z):
    return np.vstack([mode(z[:, i : i + 40]) for i in range(0, z.shape[1], 40)])


def run(root, out, strict):
    records = np.loadtxt(root / "prop.csv", delimiter=",", ndmin=2)
    if not np.array_equal(records[:, 0], np.arange(38, 4832, 20)):
        raise ValueError("expected unique E151 ordinals")
    ids = []
    slices = []
    for v in records:
        if not v[1]:
            continue
        k = int(v[0])
        path = root / (("new" if v[2] else "prop") + str(k) + ".npz")
        with np.load(path) as d:
            slices.append(project(d["v"], strict))
            ids.append(k)
    ids = np.array(ids)
    if (ids < 635).sum() < 4 or (ids >= 2435).sum() < 4:
        raise ValueError("insufficient temporal support")
    slices = np.stack(slices)
    y, x = np.indices((SIDE, SIDE), dtype="f") * PITCH + PITCH / 2 - 36
    method = combine if strict else fusion
    stem = "board" if strict else "mode"
    for limit in [15, 30, 60, 120]:
        pick = ids < 35 + limit * 40
        z = method(slices[pick])
        dest = out / f"{stem}-{limit}.ply"
        print(stem, limit, np.sum(pick), np.isfinite(z).mean(), flush=True)
        mesh(
            {"x": x, "y": y, "z": z},
            np.isfinite(z),
            dest,
            max_step=0.48,
            label="DepthLab local PCB patch in mm",
        )
    first = method(slices[ids < 2435])
    last = method(slices[ids >= 2435])
    dz = abs(first - last)
    shared = np.isfinite(dz)
    if not shared.any():
        raise ValueError("no common samples")
    print(
        "split coverage, median, p90 and fraction below .05",
        shared.mean(),
        np.percentile(dz[shared], [50, 90]),
        (dz[shared] < 0.05).mean(),
    )


if __name__ == "__main__":
    cv2.setNumThreads(1)
    src, dst = map(Path, sys.argv[1:])
    dst.mkdir(exist_ok=False)
    for strict in [False, True]:
        run(src, dst, strict)
