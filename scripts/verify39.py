"""Test rigid IR revisits with dense pixels and a separate color-only trajectory."""

import hashlib
import itertools
import sys
from pathlib import Path

import numpy as np
from graph38 import residual, sample, solve
from joint38 import split
from links38 import rigid
from rig31 import fast, rect
from sweep25 import load


def verify(src, ir, output, depth=None, studio=None):
    rgb, edges, _ = split(src)
    if len(np.unique(edges[:, :2])) < len(rgb) * 0.68:
        raise ValueError("too little color support")
    prior = solve(len(rgb), edges, studio=studio)
    axes = rect(fast())[0]
    _, frames = load(ir.with_suffix(".rays"), compact=True)
    if len(frames) > 600:
        raise ValueError("too many depth maps")
    maps = ir.parent / (ir.name + "-ir")
    ids = frames["id"].astype(int)
    with np.load(maps / "links.npz") as archive:
        if not np.array_equal(ids, archive["ids"]):
            raise ValueError("stereo ID mismatch")
        links = archive["edges"]
    if not len(links):
        raise ValueError("no IR revisits")
    split(maps / "links.npz")
    hint = sample(rgb, prior, ids)
    if depth is None:
        depth = [np.load(maps / f"{k}.npy") for k in range(len(frames))]
    world = []
    mat = frames["P"].astype(float)
    mat[:, :, :3] = mat[:, :, :3] @ axes.T
    # Grid independent of the detector. Ignore mixed pixels near discontinuities.
    for d, p in zip(depth, mat, strict=True):
        j, i = np.where(d[5:-5:10, 5:-5:10] > 0)
        j = j * 10 + 5
        i = i * 10 + 5
        z = d[j, i]
        good = (
            (abs(d[j, i - 2] - z) < 2)
            & (abs(d[j, i + 2] - z) < 2)
            & (abs(d[j - 2, i] - z) < 2)
            & (abs(d[j + 2, i] - z) < 2)
        )
        cam = (
            np.c_[(i + 0.25 - 384) / 660, (j + 0.25 - 316) / 660, np.ones(len(j))]
            * z[:, None]
        )
        world.append((cam[good] - p[:, 3]) @ p[:, :3])

    def direction(k, pts):
        u, v, z = (pts @ mat[k, :, :3].T + mat[k, :, 3]).T
        i = np.rint(u * 660 / np.maximum(z, 0.1) + 383.75).astype(int)
        j = np.rint(v * 660 / np.maximum(z, 0.1) + 315.75).astype(int)
        inside = (i >= 0) & (j >= 0) & (i < 768) & (j < 632) & (z > 0)
        d = depth[k][j[inside], i[inside]]
        e = abs(d - z[inside])
        return (d > 0).sum(), ((e < 1.6) & (d > 0)).sum()

    stats = []
    spans = np.r_[
        0, np.nonzero(np.any(np.diff(links[:, :2], axis=0) != 0, 1))[0] + 1, len(links)
    ]
    discrepancy = np.linalg.norm(residual(hint, links), axis=1)
    for start, stop in itertools.pairwise(spans):
        i, j = links[start, :2].astype(int)
        group = links[start:stop]
        r, t = rigid(group[:, 2:5], group[:, 5:8])
        check = np.array(
            [direction(j, world[i] @ r + t), direction(i, (world[j] - t) @ r.T)]
        )
        fraction = np.min(check[:, 1] / np.maximum(check[:, 0], 1))
        stats.append(
            [i, j, check[:, 0].min(), fraction, np.median(discrepancy[start:stop])]
        )
    stats = np.asarray(stats)
    good = gate(stats, links, hint, spans)
    print(
        "dense revisits",
        good.sum(),
        "/",
        len(good),
        "RGB conflict >4mm",
        np.sum(stats[:, 4] > 4),
        "dense fractions",
        np.percentile(stats[:, 3], [5, 50, 95]),
        flush=True,
    )
    with output.open("xb") as f:
        np.savez(
            f,
            digest=hashlib.sha256(links.tobytes()).hexdigest(),
            stats=stats,
            ids=ids,
            eligible=good,
            keep=np.repeat(good, np.diff(spans)),
        )


def gate(stats, links, hint, spans):
    # A short fast move can evade the slower color camera. Restore only when
    # several distinct training revisits predict the same missing displacement.
    i, j = stats[:, :2].astype(int).T
    ok = (stats[:, 2] >= 65) & (stats[:, 3] >= 0.48)
    held = (i * 47 + j * 31) % 5 == 0
    diff = residual(hint, links)
    median = np.array(
        [np.median(diff[a:b], axis=0) for a, b in itertools.pairwise(spans)]
    )
    offset = np.zeros((len(hint), 3))
    for k in np.unique(stats[ok & (stats[:, 4] >= 4), :2].astype(int)):
        chosen = ok & ~held & (stats[:, 3] > 0.8) & ((i == k) | (j == k))
        v = median[chosen] * np.where(i[chosen, None] == k, 1, -1)
        if len(v) >= 5:
            center = np.median(v, axis=0)
            if np.mean(np.linalg.norm(v - center, axis=1) < 1.8) > 0.65:
                offset[k] = center
    return ok & (
        (stats[:, 4] < 4)
        | (
            (stats[:, 3] > 0.8)
            & (np.linalg.norm(median - offset[i] + offset[j], axis=1) < 2)
        )
    )


if __name__ == "__main__":
    verify(*map(Path, sys.argv[1:]))
