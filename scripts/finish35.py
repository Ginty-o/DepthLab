"""Fuse supported layers. Retain missing cells and a separate optional display interpolation."""

import sys
from pathlib import Path

import cv2
import numpy as np
from combined34 import project
from phase25 import mesh
from precision35 import denoise
from update30 import axial, edge_fit


def filter_layer(h):
    # A neighbour with only a different height never contributes.
    pad = np.pad(h, 2, constant_values=np.nan)
    density = np.zeros_like(h)
    for a, b in np.ndindex(5, 5):
        q = pad[a : a + len(h), b : b + h.shape[1]]
        density += abs(q - h) < 0.23
    return np.where(density >= 7, h, np.nan)


def combine(z, a, b):
    # a is a multi-session joint estimate, b a repeat-qualified moving sweep.
    # The moving session contributes to both, so agreement is not independent.
    a, b = map(filter_layer, [a, b])
    repeat = abs(a - b) < 0.21
    replace = (abs(a - z) < 0.095) & (abs(b - z) < 0.095) & repeat
    # Preserve measured discontinuities and add direct measurements only where
    # the surrounding estimates are supported. Do not erode pre-existing data.
    missing = ~np.isfinite(z)
    add = missing & repeat
    blend = np.where(replace, 0.45 * z + 0.35 * a + 0.2 * b, z)
    joint = np.where(add, 0.6 * a + 0.4 * b, blend)
    return joint, add, replace


def inside(z, limit=6):
    # Non-recursive render pass. Two opposing pairs spanning <=1.2 mm
    # have to agree on a height after subtracting nominal grid tilt.
    h, w = z.shape
    pad = np.pad(z, limit, constant_values=np.nan)
    values = []
    for dx, dy in [(1, 0), (0, 1), (1, 1), (1, -1)]:

        def offset(k, dx=dx, dy=dy):
            y, x = limit + dy * k, limit + dx * k
            return pad[y : y + h, x : x + w]

        vote = np.full_like(z, np.nan)
        for span in range(2, int(limit / np.hypot(dx, dy)) + 1):
            for k in range(1, span):
                a, b = offset(-k), offset(span - k)
                ok = ~np.isfinite(z) & ~np.isfinite(vote) & (abs(a - b) < 0.18)
                vote[ok] = ((span - k) * a[ok] + k * b[ok]) / span
        values.append(vote)
    count = np.isfinite(values).sum(0)
    spread = np.max(np.nan_to_num(values, nan=-1e4), 0) - np.min(
        np.nan_to_num(values, nan=1e4), 0
    )
    ok = (count >= 2) & (spread < 0.13)
    return np.where(ok, np.nansum(values, 0) / np.maximum(count, 1), z), ok


def finish(base, layer, moving, alignment, out):
    with np.load(base) as f:
        x, y, z = [f[k] for k in "xyz"]
    with np.load(layer) as s:
        a = axial(-s["measured"], x, y)
    with np.load(moving) as d, np.load(alignment) as t:
        b = project(d["x"], d["y"], d["strict"], t["display"], (x, y))
    h, added, updated = combine(z, a, b)
    # Remove the local display chart tilt for filtering and bounded interpolation.
    tilt = -0.01 * x + 0.16 * y
    h = denoise(h - tilt, 4) + tilt
    value, inferred = inside(h - tilt)
    visual = edge_fit(edge_fit(value + tilt, 3), 3)
    print(
        "new measured, confirmed, display only",
        added.sum(),
        updated.sum(),
        inferred.sum(),
    )
    print("compared to D34 p50/95/max", np.nanpercentile(abs(h - z), [50, 95, 100]))
    for suffix, field in [("", h), ("display", visual)]:
        mesh(
            {"x": x, "y": y, "z": field},
            np.isfinite(field),
            Path(out + suffix + ".ply"),
            max_step=0.38,
            label="D35 "
            + (
                "display with bounded interpolation mm"
                if suffix
                else "measured fusion mm"
            ),
        )
    with open(out + ".npz", "xb") as f:
        np.savez(
            f,
            x=x,
            y=y,
            z=h,
            added=added,
            updated=updated,
            display=visual,
            inferred=inferred,
            a=a,
            b=b,
        )


if __name__ == "__main__":
    cv2.setNumThreads(1)
    finish(*sys.argv[1:])
