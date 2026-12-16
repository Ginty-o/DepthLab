"""Robust continuous per-surface stereo normal updates, with time split support."""

import cv2
import numpy as np
from front30 import export
from joint31 import gather, normalize
from phase31 import views
from update30 import edge_fit


def linear(pair, p, b, x, y, z):
    u, v, w = (a * x + c * y + d * z + e for a, c, d, e in p)
    s = 1320 / w
    data = []
    for k, im in enumerate(pair):
        col = (u - k * b) * s
        row = v * s
        a, wt, du, dv = gather(im, col + 768, row + 632)
        j = du * (p[0, 2] * s - col * p[2, 2] / w) + dv * (
            p[1, 2] * s - row * p[2, 2] / w
        )
        data.append((a, wt, j))
    (l, a, j), (r, c, k) = data
    residual = l - r
    grad = j - k
    wt = a * c / (1 + (residual / 0.65) ** 2)
    return np.stack([-residual * grad * wt, grad * grad * wt, wt]).astype("f")


def optimize(d, b, x, y, z, scale):
    valid = np.isfinite(z)
    xyz = [a[valid] for a in (x, y, z)]
    sums = np.zeros((2, 3, *z.shape), "f")
    for v in d:
        pair = [normalize(im) for im in v["img"]]
        group = sums[int(v["fold"] == 2)]
        group[:, valid] += linear(pair, v["P"], b, *xyz)
    update = []
    for a, c, n in sums:

        def filt(q):
            return cv2.GaussianBlur(q, (0, 0), scale)

        weight = filt(c)
        step = filt(a) / (weight + 1)
        update.append(np.where((weight > 9) & (filt(n) > 1.5), step, np.nan))
    same = np.abs(update[0] - update[1]) < 0.07
    delta = (update[0] + update[1]) * 0.5
    used = valid & same & (abs(delta) < 0.09)
    print(
        "agree count and median step",
        used.sum(),
        np.nanmedian(abs(delta[used])),
        flush=True,
    )
    return z + np.where(used, 0.75 * delta, 0), used


if __name__ == "__main__":
    cv2.setNumThreads(1)
    b, d = views()
    y, x = np.mgrid[-36:36:0.1, -36:36:0.1].astype("f")
    z = np.load("local/j31_1.npz")["z"]
    for scale in [2.0, 1.25]:
        z, used = optimize(d, b, x, y, z, scale)
    export("local/direct31", x, y, edge_fit(z))
