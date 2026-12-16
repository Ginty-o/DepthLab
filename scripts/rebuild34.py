"""Replay unchanged D28 rays plus reproject every D29 pair after coupled pose updates."""

import sys

import cv2
import numpy as np
from cloud29 import display
from front30 import choose, export, robust
from hdr33 import Pair
from joint31 import gpu
from match34 import resolve, sweep
from patch34 import Chart, write_mesh
from phase31 import views
from update30 import axial, edge_fit


def replay(cache):
    b, frames = views()
    with np.load(cache) as f:
        if not np.array_equal(f["initial"], [v["P"] for v in frames]):
            raise ValueError("pose cache is for a different set")
        return b, [dict(v, P=p) for v, p in zip(frames, f["P"], strict=True)]


def regenerate(path, prefix):
    b, frames = replay(path)
    y, x = np.mgrid[-36:36:0.1, -36:36:0.1].astype("f")
    chart = Chart.create([0, 0, 0], [0, 0, -1], [1, 0, 0], x, y)
    with np.load("local/old30.npz") as f:
        levels = f["levels"]
        scores = f["scores"]
    # Contributions from the 201 unchanged views are cached separately.
    # Make no use of the old 38-view aggregate here.
    scores += 3 * gpu(
        [dict(v, P=chart.local_pose(v["P"], 0.1)) for v in frames], b, 0.1, [0, 0]
    )
    z = robust(-choose(scores, levels))
    old = np.load("local/j31_1.npz")["z"]
    print(
        "same solver, corrected pose replay p50/90/95",
        np.nanpercentile(abs(z - old), [50, 90, 95]),
        flush=True,
    )
    export(prefix + "full", x, y, edge_fit(z))
    del scores
    small = Chart.create([0, 0, 0], [0, 0, -1], [1, 0, 0], x[::2, ::2], y[::2, ::2])
    # Short IR exposure fixed for the two D29 rapid takes. Select per tile and
    # re-score the actual stereo images. Avoid over-weighting consecutive frames.
    blocks = []
    for fold in range(3):
        pairs = [
            Pair(i, i, 650, 400, True, v["P"], v["img"], ((768, 632),) * 2)
            for i, v in enumerate(frames)
            if v["fold"] == fold
        ]
        acc, _, _ = sweep(pairs, small, levels, -z[::2, ::2], 7)
        blocks.append(acc)
        print("reprojected", fold, len(pairs), flush=True)
    a, b = [
        resolve(t, levels, 1.25, minimum=0.48)[0]
        for t in [blocks[0] + blocks[1], blocks[2]]
    ]
    h, peaks, margin = resolve(sum(blocks), levels, 1.18, minimum=0.9)
    err = abs(a - b)
    print(
        "angle-selected, split support, p50/90",
        np.isfinite(h).mean(),
        np.isfinite(err).mean(),
        np.nanpercentile(err, [50, 90]),
        flush=True,
    )
    with open(prefix + "observations.npz", "xb") as f:
        np.savez(f, a=a, b=b, height=h, peaks=peaks, margin=margin)


def finish(prefix, out):
    full = np.load(prefix + "full.npz")["z"]
    with np.load(prefix + "observations.npz") as f:
        a, b, h = f["a"], f["b"], f["height"]
    agree = (abs(a - b) < 0.17) & (abs(h - (a + b) * 0.5) < 0.11)
    # Conservative updates within one sheet. Never blend across a jump.
    good = agree & (abs(h + full[::2, ::2]) < 0.20)
    change = cv2.resize(
        np.where(good, h + full[::2, ::2], 0),
        full.shape[::-1],
        interpolation=cv2.INTER_NEAREST,
    )
    guided = edge_fit(full - 0.45 * change)
    y, x = np.mgrid[-36:36:0.1, -36:36:0.1].astype("f")
    chart = Chart.create(display[:3, 3], -display[:3, 2], display[:3, 0], x, y)
    print("direct resolution", write_mesh(out + "guided.ply", [(chart, -guided)]))
    with np.load("local/weighted31front.npz") as f:
        x, y, z = f["x"], f["y"], f["z"]
    projected = axial(guided, x, y)
    use = abs(z - projected) < 0.24
    filtered = edge_fit(np.where(use, 0.32 * z + 0.68 * projected, z), 2)
    print("accepted per-view", good.sum(), "supported updates", use.sum())
    # axial() has already converted to display coordinates.
    axial_chart = Chart.create([0, 0, 0], [0, 0, -1], [1, 0, 0], x, y)
    print(
        "consensus resolution",
        write_mesh(out + "front.ply", [(axial_chart, -filtered)]),
    )
    with open(out + "front.npz", "xb") as f:
        np.savez(f, x=x, y=y, z=filtered)


if __name__ == "__main__":
    cv2.setNumThreads(1)
    if sys.argv[1] != "finish":
        regenerate(*sys.argv[1:])
    finish(sys.argv[2], sys.argv[3] if len(sys.argv) > 3 else sys.argv[2])
