"""Illustrative implicit transitions only. Never use as measurement input."""

from pathlib import Path

import numpy as np
from scipy.ndimage import distance_transform_edt, gaussian_filter
from volume30 import export, extract


def preview(z):
    dist, idx = distance_transform_edt(~np.isfinite(z), return_indices=True)
    nearest = z[tuple(idx)]
    # Bound inferred side walls to within three samples of measured support.
    mask = dist <= 3
    y, x = np.indices(z.shape)
    base = 314.4 - 0.01 * (x * 0.2 - 18) + 0.16 * (y * 0.2 - 68)
    levels = np.arange(-7, 2, 0.2, dtype="f")
    sdf = np.clip(nearest - base - levels[:, None, None], -0.32, 0.32).astype("f")
    field = gaussian_filter(sdf * mask, (0.75, 1.15, 1.15))
    v, f = extract(field, np.broadcast_to(mask, field.shape), [-18, -68, -7], 0.2)
    v[:, 2] += 314.4 - 0.01 * v[:, 0] + 0.16 * v[:, 1]
    return v, f


if __name__ == "__main__":
    v, f = preview(np.load("local/edge30.npz")["z"])
    export(
        Path("local/implicit30.ply"),
        v,
        f,
        "D30 illustrative implicit transitions only mm",
    )
