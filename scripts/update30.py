"""Supported updates in the old world grid. Store interpolated surfaces separately."""

from pathlib import Path

import cv2
import numpy as np
from cloud29 import display
from finish28 import bridge
from phase25 import mesh


def axial(z, x, y):
    t = np.linalg.inv(display).astype("f")
    depth = 314.4 - 0.01 * x + 0.16 * y
    for _ in range(5):
        u, v, h = (a * x + b * y + c * depth + d for a, b, c, d in t[:3])
        normal = cv2.remap(
            z, u * 10 + 360, v * 10 + 360, cv2.INTER_NEAREST, borderValue=float("nan")
        )
        delta = (normal - h) / t[2, 2]
        depth = depth + delta
    return np.where(abs(delta) < 0.06, depth, np.nan)


def edge_fit(z, radius=3):
    # Local robust planes on each side of a jump. Keep the centre on its own side.
    n = 2 * radius + 1
    pad = np.pad(z, radius, constant_values=np.nan)
    s = np.zeros((9, *z.shape), "f")
    for i, j in np.ndindex(n, n):
        x, y = j - radius, i - radius
        d = np.nan_to_num(pad[i : i + len(z), j : j + z.shape[1]] - z, nan=1)
        w = np.maximum(0, 1 - (d / 0.29) ** 2) ** 2
        for a, value in zip(s, [1, x, y, x * x, x * y, y * y, d, x * d, y * d]):
            a += w * value
    a, b, c, d, e, f, g, h, i = s
    det = a * (d * f - e * e) - b * (b * f - c * e) + c * (b * e - c * d)
    shift = (
        g * (d * f - e * e) - b * (h * f - i * e) + c * (h * e - i * d)
    ) / np.maximum(det, 1)
    return np.where((a > 8) & (det > 100), z + np.clip(shift, -0.055, 0.055), z)


def increment(z, front, volume):
    agree = abs(front - volume) < 0.24
    support = cv2.blur(agree.astype("f"), (3, 3))
    add = ~np.isfinite(z) & agree & (support > 0.42)
    change = agree & (abs(front - z) < 0.29) & (support > 0.55)
    value = np.where(add, front, np.where(change, 0.35 * z + 0.65 * front, z))
    return value, add, change


def main():
    previous = np.load("local/revise29.npz")
    x, y, z = (previous[k] for k in "xyz")
    fine = np.load("local/mix30fine.npz")["z"]
    pts = np.load("local/dense30.npz")["v"]
    depth = np.full_like(fine, np.inf)
    i, j = np.rint((pts[:, :2] + 36) * 10).astype(int).T
    np.minimum.at(depth, (j, i), pts[:, 2])
    depth[~np.isfinite(depth)] = np.nan
    updated, add, changed = increment(z, axial(fine, x, y), axial(depth, x, y))
    print("added, modified", add.sum(), changed.sum())
    direct = edge_fit(updated)
    with open("local/edge30.npz", "xb") as f:
        np.savez(f, x=x, y=y, z=direct, add=add, changed=changed)
    mesh(
        {"x": x, "y": y, "z": direct},
        np.isfinite(direct),
        Path("local/edge30.ply"),
        label="D30 consensus and local planes mm",
    )
    # Illustrative only. Bounded interpolation cannot establish a physical side face.
    a = bridge(direct, 7)

    def blur(v):
        return cv2.GaussianBlur(v, (5, 5), 0.9)

    sm = blur(np.nan_to_num(a)) / np.maximum(0.01, blur(np.isfinite(a).astype("f")))
    mesh(
        {"x": x, "y": y, "z": sm},
        np.isfinite(a),
        Path("local/edge30.display.ply"),
        max_step=2,
        label="D30 inferred edges for display only mm",
    )


if __name__ == "__main__":
    main()
