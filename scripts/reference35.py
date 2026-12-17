"""Rendered precision challenge with independent scene truth and known camera poses."""

import cv2
import numpy as np
from match34 import resolve, sweep
from patch34 import Chart
from precision35 import denoise
from scene33 import scene, surface
from test34 import fixture


def trial(distance, seed, rig):
    # Fixed-pulse scene. Use the measured D33 exposure choices only.
    frames = [
        scene(
            rig, i, (650, 2000, 4000)[i // 4], seed, distance=distance, fixed_pulse=True
        )
        for i in range(12)
    ]
    y, x = np.mgrid[-7:7:0.14, -18:18:0.14].astype("f")
    levels = np.arange(-0.8, 2.14, 0.10, dtype="f")
    chart = Chart.create([0, 0, 0], [0, 0, -1], [1, 0, 0], x, y)
    acc, _, _ = sweep(frames, chart, levels, x * 0, 10)
    h, _, _ = resolve(acc, levels, 1.65, minimum=0.6)
    # Use the known height function only for scoring.
    truth = 1.35 * surface(x, y)
    zones = [
        (abs(x) > 1.9) & (abs(x) < 3.0),
        (abs(x) < 0.5) & (abs(y) < 4),
        (abs(x - 4) < 0.7) & (abs(y) < 5),
        (abs(x + 13) < 2.5) & (abs(y) < 3),
        (abs(x - 13) < 2.5) & (abs(y) < 3),
    ]
    return np.stack([abs(a - truth) for a in [h, denoise(h)]]), zones


def benchmark():
    rig = fixture()
    trials = [
        trial(distance, 55 + i, rig) for i, distance in enumerate([270, 315, 375])
    ]
    for i, name in enumerate(["flat", "ridge", "ink", "dark", "glare"]):
        samples = np.concatenate([a[:, m[i]] for a, m in trials], axis=1)
        print(
            name,
            "coverage",
            np.isfinite(samples[1]).mean().round(5),
            "within .05",
            np.mean(samples <= 0.05, 1).round(5),
            "p50/95",
            np.nanpercentile(samples, [50, 95], axis=1).round(5)
            if np.isfinite(samples).any()
            else "unobserved",
        )


if __name__ == "__main__":
    cv2.setNumThreads(1)
    benchmark()
