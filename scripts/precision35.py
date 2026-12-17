"""Independent flat-patch denoising with curvature and missing-data limits."""

import sys

import cv2
import numpy as np
from patch34 import Chart, write_mesh
from update30 import edge_fit


def denoise(z, radius=6):
    # Do not assume paired data on new objects. Choose locally from just one map.
    if z.ndim != 2 or radius < 2:
        raise ValueError("need one height field")
    small = edge_fit(z, 3)
    large = edge_fit(z, radius)

    # The broad fit must agree with the narrow fit and nearby gradients.
    # Allow inclined planes by measuring curvature after removing a local tangent.
    def mean(a):
        return cv2.GaussianBlur(a, (0, 0), 1.45)

    w = mean(np.isfinite(small).astype("f"))
    base = mean(np.nan_to_num(small)) / np.maximum(0.01, w)
    yy, xx = np.gradient(base)
    bend = np.maximum(np.abs(np.gradient(xx, axis=1)), np.abs(np.gradient(yy, axis=0)))
    span = cv2.dilate(np.nan_to_num(z, nan=-1e4), np.ones((7, 7), "u1")) - cv2.erode(
        np.nan_to_num(z, nan=1e4), np.ones((7, 7), "u1")
    )
    gate = np.clip((0.20 - span) / 0.10, 0, 1) * np.clip((w - 0.86) / 0.12, 0, 1)
    # The shoulder of a discontinuity can appear locally flat. Preserve it too.
    gate *= cv2.dilate(span, np.ones((11, 11), "u1")) < 0.50
    amount = np.clip((0.022 - bend) / 0.014, 0, 1) * np.clip(
        (0.045 - abs(large - small)) / 0.02, 0, 1
    )
    return z + gate * ((small - z) + amount * (large - small))


def synthetic():
    rng = np.random.default_rng(3546)
    y, x = np.indices((240, 400), dtype="f") * 0.14
    z = 0.012 * x - 0.021 * y
    z += 0.15 * (abs(x - 10) < 0.42) + 0.50 * (abs(x - 23) < 0.7) + 1.7 * (x > 38)
    noise = cv2.GaussianBlur(rng.standard_normal(x.shape).astype("f"), (0, 0), 1.4)
    src = z + noise * (0.035 / noise.std())
    src[50:80, 100:120] = np.nan
    flat = (x > 28) & (x < 34)
    for name, h in [
        ("input", src),
        ("wide", edge_fit(src, 6)),
        ("guarded", denoise(src)),
    ]:
        ridge = []
        for c, width in [(10, 0.42), (23, 0.7)]:
            m = abs(x - c) < width
            ridge.append(np.median((h - 0.012 * x + 0.021 * y)[m]))
        print(
            name,
            "flat p50/95 and ridge medians",
            np.percentile(abs(h - z)[flat], [50, 95]),
            ridge,
        )


def run(input_path, out):
    synthetic()
    with np.load(input_path) as data:
        x, y = data["x"], data["y"]
        result = dict(data)
    for key in ["a", "b", "full"]:
        result[key] = denoise(result[key])
    a, b, full = [result[k] for k in ["a", "b", "full"]]
    err = abs(a - b)
    result["strict"] = np.where(
        (err < 0.23) & (abs(0.5 * (a + b) - full) < 0.12), full, np.nan
    )
    print(
        "paired, full crop <=.05 and p50/90/95",
        np.isfinite(err).mean(),
        (err <= 0.05).mean(),
        np.nanpercentile(err, [50, 90, 95]),
    )
    with open(out + ".npz", "xb") as f:
        np.savez(f, **result)
    print(
        write_mesh(
            out + ".ply", [(Chart.create([0, 0, 0], [0, 0, -1], [1, 0, 0], x, y), full)]
        )
    )


if __name__ == "__main__":
    cv2.setNumThreads(1)
    run(*sys.argv[1:])
