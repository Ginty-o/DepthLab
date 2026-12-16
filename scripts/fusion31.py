"""Confidence-weighted nested front layers plus multi-view signed distance updates."""

from pathlib import Path

import cv2
import numpy as np
from phase25 import mesh
from update30 import axial
from volume30 import main as volume


def confidence(data):
    delta = abs(data["a"] - data["b"])
    q = np.clip((data["confidence"] - 0.25) / 0.4, 0, 1)
    return np.nan_to_num(q / (1 + (delta / 0.11) ** 2))


def layers(direct, coarse, fine):
    # Do not promote a higher-density layer on split disagreement.
    z = direct.copy()
    w = confidence(coarse)
    good = (abs(z - coarse["z"]) < 0.19) & (w > 0.1)
    z[good] += 0.4 * w[good] * (coarse["z"][good] - z[good])
    tile = z[60:420, 300:660]
    local = w[60:420, 300:660]
    fine_w = confidence(fine)[::2, ::2]
    high = fine["z"][::2, ::2]
    agree = (abs(tile - high) < 0.13) & (fine_w > 0.5) & (local > 0.25)
    tile[agree] += 0.3 * fine_w[agree] * (high[agree] - tile[agree])
    print("agreed coarse/fine", good.sum(), agree.sum())
    return z, 12 + 44 * w


def update(prefix, surface, weight):
    old = np.load("local/edge30.npz")
    x, y, z = (old[k] for k in "xyz")
    pts = np.load(prefix + ".npz")["v"]
    depth = np.full_like(surface, np.inf)
    i, j = np.rint((pts[:, :2] + 36) * 10).astype(int).T
    np.minimum.at(depth, (j, i), pts[:, 2])
    depth[~np.isfinite(depth)] = np.nan
    f = axial(surface, x, y)
    v = axial(depth, x, y)
    agreement = abs(f - v) < 0.15
    close = (abs(z - f) < 0.23) & agreement
    support = cv2.blur(agreement.astype("f"), (3, 3))
    add = (~np.isfinite(z)) & agreement & (support > 0.5)
    w = np.where(close, 0.5 * support, 0)
    new = np.where(add, f, np.where(close, z + w * (f - z), z))
    print("update/add", close.sum(), add.sum())
    with open(prefix + "front.npz", "xb") as file:
        np.savez(file, x=x, y=y, z=new, close=close, added=add, prior=weight)
    mesh(
        {"x": x, "y": y, "z": new},
        np.isfinite(new),
        Path(prefix + "front.ply"),
        label="D31 supported local surface mm",
    )


if __name__ == "__main__":
    z, w = layers(
        np.load("local/direct31.npz")["z"],
        np.load("local/phase31_0.npz"),
        np.load("local/phase31_1.npz"),
    )
    prefix = "local/weighted31"
    volume(prefix, 0.1, surface=z, confidence=w)
    update(prefix, z, w)
