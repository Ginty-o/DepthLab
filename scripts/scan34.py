"""Replay the new D33 moving and stationary data through three competing height estimates."""

import sys

import cv2
import numpy as np
from front30 import robust
from match34 import resolve, sweep
from patch34 import Chart, write_mesh
from physical33 import pair, rapid, rectified
from update30 import edge_fit


def load(name, prior):
    data, raw = rapid(name)
    ids = prior["idx"]
    if (
        str(prior["source"]) != name
        or np.any(np.diff(ids) <= 0)
        or np.any(ids < 0)
        or np.any(ids >= len(raw))
        or not np.all(raw[ids])
        or not np.array_equal(prior["frame_ids"], [data[0][i][0] for i in ids])
        or not np.isfinite(prior["poses"]).all()
        or prior["poses"].shape != (len(ids), 3, 4)
    ):
        raise ValueError("pose cache does not match usable frames")
    for i, p, im in zip(
        prior["idx"], prior["poses"], rectified(data, prior["idx"]), strict=True
    ):
        yield pair(data, i, raw[i], im, p)


def fixed(name):
    data, raw = rapid(name)
    for k in (0, 1):
        idx = []
        for j, value in enumerate([650, 2000, 4000]):
            ids = np.flatnonzero((raw == value) & (np.arange(len(raw)) // 114 == k))
            idx.append(ids[[1, len(ids) // 2, -2][j]])
        pose = np.eye(3, 4, dtype="f")
        pose[2, 3] = 263
        yield [
            pair(data, i, raw[i], im, pose)
            for i, im in zip(idx, rectified(data, idx), strict=True)
        ]


def compare(results):
    common = np.isfinite(list(results.values())).all((0, 1))
    print("all common", common.sum(), common.mean(), flush=True)
    for name, (a, b) in results.items():
        err = abs(a - b)
        print(
            name,
            "paired, full crop <=50um, p50/90/95, common p50/90/95",
            np.round([np.isfinite(err).mean(), (err <= 0.05).mean()], 4),
            np.nanpercentile(err, [50, 90, 95]).round(4),
            np.percentile(err[common], [50, 90, 95]).round(4) if common.any() else "-",
            flush=True,
        )


def calculate(prior, name, file, out, moving):
    with np.load(file) as o:
        rig = (o["p"], o["centers"], o["layers"])
    with np.load(prior) as a:
        x, y = a["x"], a["y"]
        if moving:
            frames = list(load(name, a))
            split = [frames[::2], frames[1::2]]
            seed = -a["mixed"]
            levels = np.arange(-1.8, 14.1, 0.2, dtype="f")
        else:
            split = list(fixed(name))
            seed = -np.stack([a["mixed"], a["mixedb"]])
            levels = np.arange(-10, 9.1, 0.2, dtype="f")
    chart = Chart.create([0, 0, 0], [0, 0, -1], [1, 0, 0], x, y)
    results = {"base": seed, "rank": [], "optical": [], "filtered": []}
    aux = {}
    for k, rows in enumerate(split):
        acc, extra, n = sweep(rows, chart, levels, seed[k], 7, rig)
        print("trusted projections", n, flush=True)
        minimum = 0.8 if moving else 0.48
        base, _, _ = resolve(acc, levels, minimum=minimum)
        pred, peaks, margin = resolve(acc, levels, minimum=minimum, extra=extra)
        results["rank"].append(base)
        results["optical"].append(pred)
        results["filtered"].append(edge_fit(robust(pred, 2)))
        aux["peaks" + str(k)] = peaks
        aux["margin" + str(k)] = margin
    compare(results)
    a, b = results["filtered"]
    # Keep split-supported observations only. Avoid closing holes across steps.
    z = np.where(abs(a - b) < 0.24, (a + b) / 2, np.nan)
    print(
        "strict support", np.isfinite(z).mean(), write_mesh(out + ".ply", [(chart, z)])
    )
    with open(out + ".npz", "xb") as f:
        np.savez(f, x=x, y=y, height=z, **aux, **results)


if __name__ == "__main__":
    cv2.setNumThreads(1)
    calculate(*sys.argv[2:], moving=sys.argv[1] == "motion")
