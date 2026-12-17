"""Project repeated color-camera edges using stereo ray measurements."""

import sys
from pathlib import Path

import cv2
import numpy as np
from align38 import corrections
from graph38 import load_trace, matrix
from rig31 import fast, rect


def run(rgb, trace, graph, patch, out):
    rows = {int(r["id"]): r for r in load_trace(trace)}
    images = load_trace(rgb / "frames.csv")
    axes = rect(fast())[0]
    nodes = np.array([int(r["id"]) for r in images])
    with np.load(patch / "patch.npz") as f:
        center = f["base"]
        ids = f["ids"][f["valid"]]
        local = f["d"][f["valid"]]
    transforms = np.linalg.inv(center) @ corrections(nodes, graph)
    total = np.zeros((720, 720), "f")
    count = np.zeros_like(total)
    for row, k, t in zip(images, nodes, transforms, strict=True):
        j = np.argmin(abs(k - ids.astype(int)))
        if abs(k - int(ids[j])) > 7 or rows[k]["status"] != "ok":
            continue
        r, v = matrix(rows[k])
        key = int(row["color"])
        rays = np.fromfile(rgb / f"{key}.xyz", "<f4").reshape(-1, 6)
        native = (rays[:, 2:5] @ r.T + v) @ axes
        m = local[j] @ t
        q = native @ m[:3, :3].T + m[:3, 3]
        valid = (
            (abs(q[:, :2]) < 35.95).all(1)
            & (q[:, 2] > -7)
            & (q[:, 2] < 2)
            & (rays[:, 5] > 0.8)
        )
        if valid.sum() < 100:
            continue
        im = np.fromfile(rgb / f"{key}.nv12", "u1", count=1920 * 1200).reshape(
            1200, 1920
        )
        edge = cv2.dilate(
            cv2.Canny(cv2.GaussianBlur(im, (5, 5), 1), 35, 82), np.ones((3, 3), "u1")
        )
        near = cv2.remap(
            edge, rays[valid, :2].copy()[:, None], None, cv2.INTER_LINEAR
        ).ravel()
        x, y = np.floor(10 * (q[valid, :2] + 36)).astype(int).T

        def smooth(values, x=x, y=y):
            grid = (
                np.bincount(y * 720 + x, weights=values, minlength=720**2)
                .reshape(720, 720)
                .astype("f")
            )
            return cv2.GaussianBlur(grid, (0, 0), 2.0)

        w = smooth(None)
        hit = w > 0.011
        total[hit] += smooth(near / 255.0)[hit] / w[hit]
        count += hit
    result = np.where(count >= 4, total / np.maximum(count, 1), 0)
    with out.open("xb") as f:
        np.save(f, result)
    print("supported edge fraction", np.mean(result > 0.34), flush=True)


if __name__ == "__main__":
    cv2.setNumThreads(1)
    run(*map(Path, sys.argv[1:]))
