"""Subpixel surface fusion. Each independent exposure gets at most one vote per cell."""

import sys
from pathlib import Path

import cv2
import numpy as np
from phase25 import mesh


def project(v, pitch, n):
    """Preserve fractional XY phase while rasterizing a native metric point sample."""
    uv = ((v[:, :2] + 36) / pitch - 0.5).astype("f")
    ok = (
        (uv.min(1) >= 0)
        & (uv.max(1) < n - 1)
        & np.isfinite(v).all(1)
        & (v[:, 2] > -7)
        & (v[:, 2] < 2)
    )
    xy = uv[ok]
    z = v[ok, 2]
    x, y = xy.astype(np.int32).T
    u, w = (xy[:, 0] - x, xy[:, 1] - y)
    idx = y * n + x
    ids = (idx[:, None] + [0, 1, n, n + 1]).ravel()
    val = np.stack(((1 - u) * (1 - w), u * (1 - w), (1 - u) * w, u * w), 1).ravel()
    zz = np.repeat(z, 4)

    def binning(a):
        img = np.bincount(ids, weights=a, minlength=n * n).reshape(n, n).astype("f")
        return cv2.GaussianBlur(
            img, (0, 0), 0.087 / pitch, borderType=cv2.BORDER_CONSTANT
        )

    support = binning(val)
    norm = np.maximum(0.00001, support)
    h = binning(val * zz) / norm
    var = np.maximum(0, binning(val * zz * zz) / norm - h * h)
    weight = np.minimum(1, support * (0.18 / pitch) ** 2) / (1 + var / 0.27**2)
    weight[(var > 0.64) | (support < 0.035 * (pitch / 0.15) ** 2)] = 0
    return h, weight


def mode(z, w):
    # Histogram peak with continuous, redescending robust refinement in millimeters.
    n = z.shape[1]
    row, col = np.nonzero(w > 0)
    b = np.floor((z[row, col] + 7) * 8).astype(np.int32).clip(0, 71)
    h = (
        np.bincount(72 * col + b, weights=w[row, col], minlength=n * 72)
        .reshape(n, 72)
        .astype("f")
    )
    smooth = cv2.GaussianBlur(h, (11, 1), 1.4, borderType=cv2.BORDER_CONSTANT)
    center = (smooth.argmax(1).astype("f") + 0.5) / 8 - 7
    for rad in (0.56, 0.41, 0.34):
        err = z - center
        ww = w * np.maximum(0, 1 - (err / rad) ** 2) ** 2
        total = ww.sum(0)
        center += (err * ww).sum(0) / np.maximum(total, 0.0001)
    hits = ((abs(z - center) < 0.28) & (w > 0.025)).sum(0)
    ok = (hits >= 4) & (total > 0.56) & (total > 0.14 * w.sum(0))
    return np.where(ok, center, np.nan), hits


def polish(h, pitch):
    """Reduce within-surface noise while retaining gaps and downweighting steps."""
    k = int(np.ceil(0.38 / pitch))
    x = np.pad(h, k, constant_values=np.nan)
    height, width = h.shape
    norm = np.zeros_like(h)
    result = np.zeros_like(h)
    for y in range(-k, k + 1):
        for u in range(-k, k + 1):
            v = x[k + y : k + y + height, k + u : k + u + width]
            diff = np.nan_to_num(v - h)
            w = np.isfinite(v) * np.exp(
                -0.5 * ((diff / 0.145) ** 2 + (y * y + u * u) * (pitch / 0.20) ** 2)
            )
            result += w * diff
            norm += w
    return h + result / np.maximum(norm, 1)


def fuse(path, pitch, dst):
    if pitch not in (0.05, 0.10, 0.15):
        raise ValueError("select 0.05, 0.10 or 0.15 mm")
    n = round(72 / pitch)
    dst.mkdir(exist_ok=False)
    with np.load(path / "patch.npz") as data:
        ids = np.flatnonzero(data["valid"])
        p = data["P"][ids]
        half = ids < len(data["ids"]) // 2
    if len(ids) < 8:
        raise ValueError("too few views")
    # Cache projected views on disk and fuse in bands to limit peak memory.
    import tempfile

    with tempfile.TemporaryDirectory(dir=dst) as tmp:
        cache = np.memmap(
            Path(tmp) / "observations", mode="w+", dtype="f", shape=(len(ids), 2, n * n)
        )
        for i, k in enumerate(ids):
            z, w = project(np.load(path / f"v{k}.npy"), pitch, n)
            quality = np.clip((300 / p[i, 2, 3]) ** 2 * 0.85, 0.45, 1.0) * np.clip(
                p[i, 2, 2], 0.45, 1.0
            )
            cache[i, 0] = z.ravel()
            cache[i, 1] = w.ravel() * quality
        split = np.zeros((3, n * n), "f")
        votes = np.zeros(n * n, "u2")
        for start in range(0, n * n, 14000):
            sl = slice(start, start + 14000)
            z, w = cache[:, :, sl].copy().transpose(1, 0, 2)
            split[0, sl], votes[sl] = mode(z, w)
            for j, idx in enumerate([half, ~half], 1):
                split[j, sl] = mode(z[idx], w[idx])[0]
        del cache
    raw, first, last = split.reshape(3, n, n)
    result = polish(raw, pitch)
    dz = abs(polish(first, pitch) - polish(last, pitch))
    if np.isfinite(dz).any():
        print(
            "half coverage, p50,p90, fraction within .05",
            np.isfinite(dz).mean(),
            np.nanpercentile(dz, [50, 90]),
            (dz[np.isfinite(dz)] < 0.05).mean(),
            flush=True,
        )
    print(len(ids), "views", np.isfinite(result).mean(), "valid grid", flush=True)
    y, x = np.indices((n, n), dtype="f") * pitch + pitch / 2 - 36
    np.savez(
        dst / "surface.npz",
        raw=raw,
        z=result,
        first=first,
        last=last,
        votes=votes.reshape(n, n),
    )
    mesh(
        {"x": x, "y": y, "z": result},
        np.isfinite(result),
        dst / "local.ply",
        max_step=0.48,
        label="DepthLab D38 local mm",
    )


if __name__ == "__main__":
    cv2.setNumThreads(1)
    fuse(Path(sys.argv[1]), float(sys.argv[2]), Path(sys.argv[3]))
