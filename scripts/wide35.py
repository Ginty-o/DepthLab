"""Offline joint binocular pose update across a translation sweep. Units mm."""

import sys

import cv2
import numpy as np
from bundle34 import loss, solve
from gauge34 import render
from joint31 import linearize, move, normalize
from rays32 import B
from scan34 import load


def origins(poses):
    return np.einsum(
        "nji,nej->nei",
        poses[:, :, :3],
        np.array([[0, 0, 0], [B, 0, 0]])[None] - poses[:, None, :, 3],
    )


def balance(positions):
    # Give different parts of the sweep equal total weight. Ignore singletons.
    _, idx, cnt = np.unique(
        np.floor((positions - positions.min()) / 15),
        return_inverse=True,
        return_counts=True,
    )
    return np.clip(len(positions) / len(cnt) / cnt[idx], 0.4, 2.5)


def adjust(frames, d):
    xyz = np.stack([d["x"], d["y"], -d["strict"]], -1)[::7, ::7].reshape(-1, 3)
    xyz = xyz[np.isfinite(xyz).all(1)]
    if len(xyz) < 1800:
        raise ValueError("too little repeat support")
    train, validate, test = np.split(
        np.random.default_rng(35).permutation(xyz),
        [len(xyz) * 2 // 3, len(xyz) * 5 // 6],
    )
    pose = np.array([f.pose for f in frames], float)
    initial = pose.copy()
    views = origins(pose)[:, 0, 0]
    if np.ptp(views) < 40:
        raise ValueError("insufficient lateral diversity")
    weights = balance(views)
    print("span mm, sites", np.ptp(views), len(xyz), flush=True)
    inputs = [[normalize(im) for im in f.images] for f in frames]
    for _ in range(4):
        blocks = []
        for pair, p, k in zip(inputs, pose, weights, strict=True):
            r, w, j = linearize(pair, B, p, train)
            blocks.append((r, k * w / (1 + (r / 0.7) ** 2), j))
        dx, dz = solve(
            blocks, 6 / np.array([0.0015] * 3 + [0.075, 0.075, 0.04]) ** 2, 1 / 0.045**2
        )
        prop = np.array([move(p, dd) for p, dd in zip(pose, dx, strict=True)])
        a, c = loss(inputs, B, validate, pose, prop)
        ok = (
            (c < a)
            & (np.linalg.norm(prop[:, :, 3] - initial[:, :, 3], axis=1) < 0.2)
            & (np.linalg.norm(prop[:, :, :3] - initial[:, :, :3], axis=(1, 2)) < 0.006)
        )
        print(
            "accepted",
            ok.sum(),
            "weighted losses",
            np.average(a, weights=weights),
            np.average(c, weights=weights),
            flush=True,
        )
        if not ok.any():
            break
        pose[ok] = prop[ok]
        train[:, 2] += np.clip(dz, -0.04, 0.04)
    a, c = loss(inputs, B, test, initial, pose)
    print(
        "reserved site loss and pose change",
        a.mean(),
        c.mean(),
        (c < a).sum(),
        np.percentile(
            np.linalg.norm(pose[:, :, 3] - initial[:, :, 3], axis=1), [50, 100]
        ),
    )
    if c.mean() >= a.mean():
        raise ValueError("aggregate pose update failed audit")
    return pose.astype("f"), a, c


def cache(poses, plane, dest):
    fs = list(load("hdr33m", poses))
    im = render(fs, plane)
    with open(dest, "xb") as f:
        np.savez(
            f,
            images=im,
            p=plane,
            raw=[a.raw for a in fs],
            poses=poses["poses"],
            ids=poses["frame_ids"],
        )


if __name__ == "__main__":
    cv2.setNumThreads(1)
    _, mode, prior, depth, out = sys.argv
    with np.load(prior) as poses, np.load(depth) as dense:
        if mode == "adjust":
            p, a, c = adjust(list(load("hdr33m", poses)), dense)
            with open(out, "xb") as f:
                np.savez(f, **{**dict(poses), "poses": p, "old": a, "new": c})
        elif mode == "cache":
            cache(poses, dense["plane"], out)
        else:
            raise ValueError("adjust or cache")
