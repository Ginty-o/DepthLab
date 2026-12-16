"""Reconstruct a 100.8 mm area across consecutive time blocks on the moving D33 replay."""

import sys

import cv2
import numpy as np
from finish28 import blur
from front30 import robust
from joint31 import gpu
from match34 import candidates
from patch28 import aggregate
from patch34 import Chart, write_mesh
from rays32 import B
from scan34 import load
from update30 import edge_fit


def result(xy, levels, n):
    num, den = blur(xy, 1.8)
    score = np.where(den > max(2, 0.14 * n), num / np.maximum(den, 1), -1)
    ranks = -aggregate(-score, 0.55)
    (z, q, raw), (_, second, _), _ = candidates(score, levels, ranks)
    good = (
        (q > 0.21) & (q >= ranks.max(0) - 0.001) & (q - second > 0.065) & (raw > 0.35)
    )
    return edge_fit(robust(np.where(good, z, np.nan), 2), 2)


def bands(rows, chart):
    def window(offset):
        records = []
        for f in rows:
            p = chart.local_pose(f.pose, 0.14)
            p[:, 3] -= p[:, 2] * offset
            records.append({"P": p, "img": f.images})
        return gpu(records, B, 0.14, [0, 0])

    return np.concatenate([window(offset) for offset in (0.0, 8.64)], axis=1)


def run(name, cache, prefix):
    with np.load(cache) as f:
        inputs = list(load(name, f))
        # Different contiguous 400 ms time blocks in the two groups.
        folds = ((f["idx"] - 36) // 16) % 2
    y, x = np.mgrid[:720, :720].astype("f") * 0.14
    chart = Chart.create([13, -10, 0], [0, 0, -1], [1, 0, 0], x - 50.4, y - 50.4)
    levels = np.arange(108, dtype="f") * 0.16 - 1.8
    maps = []
    total = None
    for group in [0, 1]:
        obs = [v for v, k in zip(inputs, folds, strict=True) if group == k]
        xy = bands(obs, chart)
        h = result(xy, levels, len(obs))
        maps.append(h)
        print(group, len(obs), np.isfinite(h).mean(), flush=True)
        if total is None:
            total = xy
        else:
            total += xy
    a, b = maps
    err = abs(a - b)
    print(
        "block split support, <=50um, p50 p90 p95",
        np.isfinite(err).mean(),
        (err <= 0.05).mean(),
        np.nanpercentile(err, [50, 90, 95]),
        flush=True,
    )
    full = result(total, levels, len(inputs))
    strict = np.where((err < 0.23) & (abs((a + b) * 0.5 - full) < 0.12), full, np.nan)
    with open(prefix + ".npz", "xb") as f:
        np.savez(
            f,
            x=x - 37.4,
            y=y - 60.4,
            full=full,
            a=a,
            b=b,
            strict=strict,
            counts=np.bincount(folds),
            source=name,
        )
    for tag, field in [("measured", full), ("repeat", strict)]:
        print(
            tag,
            np.isfinite(field).mean(),
            write_mesh(prefix + tag + ".ply", [(chart, field)]),
        )


if __name__ == "__main__":
    cv2.setNumThreads(1)
    run(*sys.argv[1:])
