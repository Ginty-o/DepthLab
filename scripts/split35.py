"""Audit the two time splits with separate refinement. Share only initial D34 calibration and registration basis."""

import sys
from dataclasses import replace

import cv2
import drift35
import numpy as np
import wide35
from finish34 import bands, result
from patch34 import Chart
from precision35 import denoise
from scan34 import load


def audit(prior, d, out):
    rows = list(load("hdr33m", prior))
    groups = ((prior["idx"] - 36) // 16) % 2
    x, y = d["x"], d["y"]
    chart = Chart.create([0, 0, 0], [0, 0, -1], [1, 0, 0], x, y)
    levels = np.arange(108, dtype="f") * 0.16 - 1.8
    results = {}
    for group, key in enumerate(["a", "b"]):
        mask = groups == group
        batch = [a for a, keep in zip(rows, mask, strict=True) if keep]
        tile = {"x": x, "y": y, "strict": d[key]}
        p, _, _ = wide35.adjust(batch, tile)
        q, _, _ = drift35.adjust(batch, {"poses": p}, tile, center=True)
        corrected = [replace(f, pose=pose) for f, pose in zip(batch, q, strict=True)]
        h = result(bands(corrected, chart), levels, len(batch))
        results[key] = h
        results[key + "Filtered"] = denoise(h)
        results[key + "Poses"] = q
    for suffix in ["", "Filtered"]:
        err = abs(results["a" + suffix] - results["b" + suffix])
        print(
            "split",
            suffix,
            "coverage, <=.05,p50/90/95",
            np.isfinite(err).mean(),
            (err <= 0.05).mean(),
            np.nanpercentile(err, [50, 90, 95]),
        )
    with open(out, "xb") as f:
        np.savez(f, **results, groups=groups, ids=prior["frame_ids"])


if __name__ == "__main__":
    cv2.setNumThreads(1)
    with np.load(sys.argv[1]) as prior, np.load(sys.argv[2]) as dense:
        audit(prior, dense, sys.argv[3])
