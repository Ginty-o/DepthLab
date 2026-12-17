"""Preserve the original measured footprint and avoid corrections near sharp relief."""

import sys

import cv2
import numpy as np
from audit36 import export
from precision35 import denoise
from repeat36 import compare
from view34 import draw


def preserve(prior, raw, filtered):
    # One time group at a time. Data across the split cannot vote here.
    stable = abs(prior - raw) < 0.135
    density = cv2.blur(stable.astype("f"), (9, 9))
    kernel = np.ones((9, 9), "u1")
    span = cv2.dilate(np.nan_to_num(prior, nan=-1e4), kernel) - cv2.erode(
        np.nan_to_num(prior, nan=1e4), kernel
    )
    # Prefer high-support interiors. Lock the previously measured discontinuities.
    ok = stable & (density > 0.65) & (span < 0.26)
    tmp = np.where(ok, 0.65 * prior + 0.35 * raw, prior)
    z = denoise(tmp)
    return np.where(ok & (abs(z - filtered) < 0.045), z, filtered)


def run(src, prefix):
    with np.load(src) as d:
        data = dict(d)
    for key in "ab":
        q = preserve(data[key + "prior"], data[key + "raw"], data[key + "filtered"])
        if not np.array_equal(np.isfinite(q), np.isfinite(data[key + "filtered"])):
            raise ValueError("support changed")
        data[key + "guarded"] = q
        data[key] = q
        data[key + "mix"] = np.where(data[key + "extra"], np.nan, data[key + "mix"])
        data[key + "extra"] = np.zeros_like(q, bool)
    a, b = data["a"], data["b"]
    data["full"] = np.where(abs(a - b) < 0.23, 0.5 * (a + b), np.nan)
    compare(data)
    with open(prefix + ".npz", "xb") as f:
        np.savez(f, **data)
    export(prefix + ".npz", prefix + ".ply")
    draw(prefix + ".npz", prefix + ".png")


if __name__ == "__main__":
    cv2.setNumThreads(1)
    run(*sys.argv[1:])
